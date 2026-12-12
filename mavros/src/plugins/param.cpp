/*
 * Copyright 2014,2015,2016,2021 Vladimir Ermakov.
 *
 * This file is part of the mavros package and subject to the license terms
 * in the top-level LICENSE file of the mavros repository.
 * https://github.com/mavlink/mavros/tree/master/LICENSE.md
 */
/**
 * @brief Parameter plugin
 * @file param.cpp
 * @author Vladimir Ermakov <vooon341@gmail.com>
 *
 * @addtogroup plugin
 * @{
 */

#include <algorithm>
#include <atomic>
#include <chrono>
#include <deque>
#include <limits>
#include <stdexcept>
#include <mutex>
#include <utility>
#include <condition_variable>
#include <string>
#include <set>
#include <unordered_map>
#include <map>
#include <memory>
#include <vector>

#include "rcpputils/asserts.hpp"
#include "mavros/mavros_uas.hpp"
#include "mavros/plugin.hpp"
#include "mavros/plugin_filter.hpp"

#include "mavros_msgs/srv/param_pull.hpp"
#include "mavros_msgs/srv/param_set_v2.hpp"
#include "mavros_msgs/msg/param_event.hpp"

namespace mavros
{
namespace std_plugins
{
using namespace std::placeholders;      // NOLINT
using namespace std::chrono_literals;   // NOLINT
using utils::enum_value;

// Copy from rclcpp/src/rclcpp/parameter_service_names.hpp
// They are not exposed to user's code.
namespace PSN
{
static constexpr const char * get_parameters = "~/get_parameters";
static constexpr const char * get_parameter_types = "~/get_parameter_types";
static constexpr const char * set_parameters = "~/set_parameters";
static constexpr const char * set_parameters_atomically = "~/set_parameters_atomically";
static constexpr const char * describe_parameters = "~/describe_parameters";
static constexpr const char * list_parameters = "~/list_parameters";

static constexpr const char * events = "/parameter_events";
}  // namespace PSN

/**
 * @brief Parameter storage
 *
 * Stores parameter value.
 *
 * APM uses:
 * - int8 (primary for bools)
 * - int16 ???
 * - int32 for int's
 * - real32 for float's
 *
 * PX4:
 * - int32 for int's
 * - real32 for float's
 *
 * So no reason to really use boost::any.
 * But feel free to fire an issue if your AP does not like it.
 */
class Parameter
{
public:
  using MT = mavlink::common::MAV_PARAM_TYPE;
  using PARAM_SET = mavlink::common::msg::PARAM_SET;

  rclcpp::Time stamp;
  std::string param_id;
  rclcpp::ParameterValue param_value;
  uint16_t param_index;
  uint16_t param_count;

  explicit Parameter(
    const std::string & param_id_,
    const uint16_t param_index_ = 0,
    const uint16_t param_count_ = 0,
    const rclcpp::ParameterValue & param_value_ = rclcpp::ParameterValue())
  : stamp{},
    param_id(param_id_),
    param_value(param_value_),
    param_index(param_index_),
    param_count(param_count_)
  {
  }

  explicit Parameter(const rclcpp::Parameter & param)
  : Parameter(param.get_name(), 0, 0, param.get_parameter_value())
  {
  }

  void set_value(mavlink::common::msg::PARAM_VALUE & pmsg)
  {
    mavlink::mavlink_param_union_t uv;
    uv.param_float = pmsg.param_value;

    // #170 - copy union value to itermediate var
    int int_tmp;
    float float_tmp;

    switch (pmsg.param_type) {
      // [[[cog:
      // param_types = [ (s, 'float' if s == 'real32' else s) for s in (
      //     'int8', 'uint8',
      //     'int16', 'uint16',
      //     'int32', 'uint32',
      //     'real32',
      // )]
      // unsupported_types = ('int64', 'uint64', 'real64')
      //
      // for a, b in param_types:
      //     btype = 'int' if 'int' in b else b
      //     cog.outl(f"case enum_value(MT::{a.upper()}):")
      //     cog.outl(f"  {btype}_tmp = uv.param_{b};")
      //     cog.outl(f"  param_value = rclcpp::ParameterValue({btype}_tmp);")
      //     cog.outl(f"  break;")
      // ]]]
      case enum_value(MT::INT8):
        int_tmp = uv.param_int8;
        param_value = rclcpp::ParameterValue(int_tmp);
        break;
      case enum_value(MT::UINT8):
        int_tmp = uv.param_uint8;
        param_value = rclcpp::ParameterValue(int_tmp);
        break;
      case enum_value(MT::INT16):
        int_tmp = uv.param_int16;
        param_value = rclcpp::ParameterValue(int_tmp);
        break;
      case enum_value(MT::UINT16):
        int_tmp = uv.param_uint16;
        param_value = rclcpp::ParameterValue(int_tmp);
        break;
      case enum_value(MT::INT32):
        int_tmp = uv.param_int32;
        param_value = rclcpp::ParameterValue(int_tmp);
        break;
      case enum_value(MT::UINT32):
        int_tmp = uv.param_uint32;
        param_value = rclcpp::ParameterValue(int_tmp);
        break;
      case enum_value(MT::REAL32):
        float_tmp = uv.param_float;
        param_value = rclcpp::ParameterValue(float_tmp);
        break;
      // [[[end]]] (sum: ngjPr0D9uG)

      default:
        RCLCPP_WARN(
          get_logger(), "PR: Unsupported param %.16s (%u/%u) type: %u",
          pmsg.param_id.data(), pmsg.param_index, pmsg.param_count, pmsg.param_type);
        param_value = rclcpp::ParameterValue();
    }
  }

  /**
   * Variation of set_value with quirks for ArduPilotMega
   */
  void set_value_apm_quirk(mavlink::common::msg::PARAM_VALUE & pmsg)
  {
    int32_t int_tmp;
    float float_tmp;

    switch (pmsg.param_type) {
      // [[[cog:
      // for a, b in param_types:
      //     btype = 'int' if 'int' in b else b
      //     cog.outl(f"case enum_value(MT::{a.upper()}):")
      //     cog.outl(f"  {btype}_tmp = pmsg.param_value;")
      //     cog.outl(f"  param_value = rclcpp::ParameterValue({btype}_tmp);")
      //     cog.outl(f"  break;")
      // ]]]
      case enum_value(MT::INT8):
        int_tmp = pmsg.param_value;
        param_value = rclcpp::ParameterValue(int_tmp);
        break;
      case enum_value(MT::UINT8):
        int_tmp = pmsg.param_value;
        param_value = rclcpp::ParameterValue(int_tmp);
        break;
      case enum_value(MT::INT16):
        int_tmp = pmsg.param_value;
        param_value = rclcpp::ParameterValue(int_tmp);
        break;
      case enum_value(MT::UINT16):
        int_tmp = pmsg.param_value;
        param_value = rclcpp::ParameterValue(int_tmp);
        break;
      case enum_value(MT::INT32):
        int_tmp = pmsg.param_value;
        param_value = rclcpp::ParameterValue(int_tmp);
        break;
      case enum_value(MT::UINT32):
        int_tmp = pmsg.param_value;
        param_value = rclcpp::ParameterValue(int_tmp);
        break;
      case enum_value(MT::REAL32):
        float_tmp = pmsg.param_value;
        param_value = rclcpp::ParameterValue(float_tmp);
        break;
      // [[[end]]] (sum: Xt7NCu7msn)

      default:
        RCLCPP_WARN(
          get_logger(),
          "PR: Unsupported param %.16s (%u/%u) type: %u",
          pmsg.param_id.data(), pmsg.param_index, pmsg.param_count, pmsg.param_type);
        param_value = rclcpp::ParameterValue();
    }
  }

  //! Make PARAM_SET message. Set target ids manually!
  PARAM_SET to_param_set() const
  {
    mavlink::mavlink_param_union_t uv{};
    PARAM_SET ret{};

    mavlink::set_string(ret.param_id, param_id);

    switch (param_value.get_type()) {
      // [[[cog:
      // parameter_types = (
      //     ('PARAMETER_BOOL', 'uint8', 'bool'),
      //     ('PARAMETER_INTEGER', 'int32', 'int32_t'),
      //     ('PARAMETER_DOUBLE', 'real32', 'double'),
      // )
      //
      // for a, b, c in parameter_types:
      //     uvb = 'float' if 'real32' == b else b
      //     cog.outl(f"case rclcpp::{a}:")
      //     cog.outl(f"  uv.param_{uvb} = param_value.get<{c}>();")
      //     cog.outl(f"  ret.param_type = enum_value(MT::{b.upper()});")
      //     cog.outl(f"  break;")
      // ]]]
      case rclcpp::PARAMETER_BOOL:
        uv.param_uint8 = param_value.get<bool>();
        ret.param_type = enum_value(MT::UINT8);
        break;
      case rclcpp::PARAMETER_INTEGER:
        uv.param_int32 = param_value.get<int32_t>();
        ret.param_type = enum_value(MT::INT32);
        break;
      case rclcpp::PARAMETER_DOUBLE:
        uv.param_float = param_value.get<double>();
        ret.param_type = enum_value(MT::REAL32);
        break;
      // [[[end]]] (sum: XuDBw3vKM4)

      default:
        RCLCPP_WARN_STREAM(
          get_logger(),
          "PR: Unsupported ParameterValue type: " << rclcpp::to_string(param_value.get_type()));
    }

    ret.param_value = uv.param_float;
    return ret;
  }

  //! Make PARAM_SET message. Set target ids manually!
  PARAM_SET to_param_set_apm_qurk() const
  {
    PARAM_SET ret{};

    mavlink::set_string(ret.param_id, param_id);

    switch (param_value.get_type()) {
      // [[[cog:
      // for a, b, c in parameter_types:
      //     cog.outl(f"case rclcpp::{a}:")
      //     cog.outl(f"  ret.param_value = param_value.get<{c}>();")
      //     cog.outl(f"  ret.param_type = enum_value(MT::{b.upper()});")
      //     cog.outl(f"  break;")
      // ]]]
      case rclcpp::PARAMETER_BOOL:
        ret.param_value = param_value.get<bool>();
        ret.param_type = enum_value(MT::UINT8);
        break;
      case rclcpp::PARAMETER_INTEGER:
        ret.param_value = param_value.get<int32_t>();
        ret.param_type = enum_value(MT::INT32);
        break;
      case rclcpp::PARAMETER_DOUBLE:
        ret.param_value = param_value.get<double>();
        ret.param_type = enum_value(MT::REAL32);
        break;
      // [[[end]]] (sum: uoltULeOAH)

      default:
        RCLCPP_WARN_STREAM(
          get_logger(),
          "PR: Unsupported ParameterValue type: " << rclcpp::to_string(param_value.get_type()));
    }

    return ret;
  }

  // for debugging
  std::string to_string() const
  {
    auto pv = rclcpp::to_string(param_value);
    return utils::format(
      "%s (%u/%u): %s",
      param_id.c_str(), param_index, param_count, pv.c_str());
  }

  mavros_msgs::msg::ParamEvent to_event_msg() const
  {
    mavros_msgs::msg::ParamEvent msg{};
    msg.header.stamp = stamp;
    msg.param_id = param_id;
    msg.value = param_value.to_value_msg();
    msg.param_index = param_index;
    msg.param_count = param_count;

    return msg;
  }

  rclcpp::Parameter to_rcl() const
  {
    return {param_id, param_value};
  }

  rcl_interfaces::msg::Parameter to_parameter_msg() const
  {
    return to_rcl().to_parameter_msg();
  }

  rcl_interfaces::msg::ParameterDescriptor to_descriptor() const
  {
    rcl_interfaces::msg::ParameterDescriptor msg{};
    msg.name = param_id;
    msg.type = param_value.get_type();
    msg.read_only = check_exclude_param_id(param_id);
#ifndef USE_OLD_DECLARE_PARAMETER
    msg.dynamic_typing = true;
#endif

    return msg;
  }

  /**
   * Exclude these parameters from ~param/push
   */
  static bool check_exclude_param_id(const std::string & param_id)
  {
    static const std::set<std::string> exclude_ids{
      "_HASH_CHECK",
      "SYSID_SW_MREV",
      "SYS_NUM_RESETS",
      "ARSPD_OFFSET",
      "GND_ABS_PRESS",
      "GND_ABS_PRESS2",
      "GND_ABS_PRESS3",
      "STAT_BOOTCNT",
      "STAT_FLTTIME",
      "STAT_RESET",
      "STAT_RUNTIME",
      "GND_TEMP",
      "CMD_TOTAL",
      "CMD_INDEX",
      "LOG_LASTFILE",
      "MIS_TOTAL",
      "FENCE_TOTAL",
      "FORMAT_VERSION"
    };

    return exclude_ids.find(param_id) != exclude_ids.end();
  }

  inline rclcpp::Logger get_logger() const
  {
    return rclcpp::get_logger("mavros.param");
  }
};


/**
 * @brief Parameter set transaction data
 */
class ParamSetOpt
{
public:
  struct Result
  {
    bool success;
    Parameter param;
  };

  ParamSetOpt(const Parameter & _p, size_t _rem)
  : param(_p),
    retries_remaining(_rem)
  {}

  Parameter param;
  std::atomic<size_t> retries_remaining;
  std::atomic<bool> completed{false};
  const std::chrono::steady_clock::time_point started = std::chrono::steady_clock::now();
  std::promise<Result> promise;
};


/**
 * @brief Parameter manipulation plugin
 * @plugin param
 *
 * Implements the
 * [MAVLink Parameter Protocol](https://mavlink.io/en/services/parameter.html).
 */
class ParamPlugin : public plugin::Plugin
{
public:
  explicit ParamPlugin(plugin::UASPtr uas_)
  : Plugin(uas_, "param", rclcpp::NodeOptions().start_parameter_services(
        false).start_parameter_event_publisher(false)),
    BOOTUP_TIME(10s),
    param_set_timeout(1s),
    param_list_timeout(30s),
    param_retries_count(3),
    param_count(-1),
    param_state(PR::IDLE),
    param_rx_retries(param_retries_count)
  {
    auto event_qos = rclcpp::ParameterEventsQoS();

#ifdef USE_OLD_RMW_QOS
    auto qos = rclcpp::ParametersQoS().get_rmw_qos_profile();
#else
    auto qos = rclcpp::ParametersQoS();
#endif

    //! Parameter change notifications (new/updated/changed).
    param_event_pub = node->create_publisher<mavros_msgs::msg::ParamEvent>("~/event", event_qos);
    //! Standard ROS parameter events (on /parameter_events).
    std_event_pub = node->create_publisher<rcl_interfaces::msg::ParameterEvent>(
      PSN::events,
      event_qos);

    srv_cg = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    read_cg = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    param_worker_cg = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    param_worker_timer = node->create_wall_timer(
      5ms, std::bind(&ParamPlugin::process_param_queue, this), param_worker_cg);

    // Custom parameter services
    //! Fetch all parameters from the device (PARAM_REQUEST_LIST).
    pull_srv =
      node->create_service<mavros_msgs::srv::ParamPull>(
      "~/pull",
      std::bind(&ParamPlugin::pull_cb, this, _1, _2), qos, srv_cg);
    //! Set a single parameter value (PARAM_SET).
    set_srv =
      node->create_service<mavros_msgs::srv::ParamSetV2>(
      "~/set",
      std::bind(&ParamPlugin::set_cb, this, _1, _2), qos, srv_cg);

    // Standard parameter services

    //! Get parameter values from the local cache.
    get_parameters_srv = node->create_service<rcl_interfaces::srv::GetParameters>(
      PSN::get_parameters,
      std::bind(&ParamPlugin::get_parameters_cb, this, _1, _2), qos, read_cg);
    //! Get parameter types from the local cache.
    get_parameter_types_srv = node->create_service<rcl_interfaces::srv::GetParameterTypes>(
      PSN::get_parameter_types,
      std::bind(&ParamPlugin::get_parameter_types_cb, this, _1, _2), qos, read_cg);
    //! Set parameter values (PARAM_SET for each).
    set_parameters_srv = node->create_service<rcl_interfaces::srv::SetParameters>(
      PSN::set_parameters,
      std::bind(&ParamPlugin::set_parameters_cb, this, _1, _2), qos, srv_cg);
    //! Unsupported: device-side atomic set, always reports failure.
    set_parameters_atomically_srv =
      node->create_service<rcl_interfaces::srv::SetParametersAtomically>(
      PSN::set_parameters_atomically,
      std::bind(&ParamPlugin::set_parameters_atomically_cb, this, _1, _2), qos, srv_cg);
    //! Describe parameter descriptors from the local cache.
    describe_parameters_srv = node->create_service<rcl_interfaces::srv::DescribeParameters>(
      PSN::describe_parameters,
      std::bind(&ParamPlugin::describe_parameters_cb, this, _1, _2), qos, read_cg);
    //! List parameter names from the local cache.
    list_parameters_srv = node->create_service<rcl_interfaces::srv::ListParameters>(
      PSN::list_parameters,
      std::bind(&ParamPlugin::list_parameters_cb, this, _1, _2), qos, read_cg);

    enable_node_watch_parameters();

    // Automatic full-list pulls can saturate a shared MAVLink telemetry link.
    // Preserve upstream behavior by default; autonomy deployments can disable
    // the scheduled pull and invoke ~/pull explicitly while disarmed.
    auto_pull = node->declare_parameter<bool>("auto_pull", true);
    if (!auto_pull) {
      RCLCPP_INFO(
        get_logger(),
        "Automatic parameter pull disabled; use ~/pull for explicit synchronization");
    }

    // Opt-in portable traffic pacing. Zero retains the standard bulk request.
    // Use a positive wall-clock interval and a sufficiently long list timeout
    // when link/FCU telemetry deadlines matter more than download speed.
    paced_interval_ms = node->declare_parameter<int>("paced_pull_interval_ms", 0);
    const auto queue_limit = node->declare_parameter<int>("param_queue_capacity", 2048);
    const auto window = node->declare_parameter<int>("paced_pull_window", 1);
    if (paced_interval_ms < 0 || paced_interval_ms > 60000 ||
      queue_limit < 1 || queue_limit > 65536 || window < 1 || window > 16)
    {
      throw std::invalid_argument("Invalid parameter pacing/queue capacity");
    }
    param_queue_capacity = static_cast<size_t>(queue_limit);
    paced_window = static_cast<size_t>(window);

    //! Timeout for a single PARAM_SET retry (seconds).
    node_declare_and_watch_parameter(
      "param_set_timeout", param_set_timeout.seconds(), [this](const rclcpp::Parameter & p) {
        param_set_timeout = rclcpp::Duration::from_seconds(p.as_double());
        // Recreate the retry timer so the new period takes effect for tests.
        timeout_timer.reset();
        timeout_timer =
        node->create_wall_timer(
          param_set_timeout.to_chrono<std::chrono::nanoseconds>(),
          std::bind(&ParamPlugin::timeout_cb, this));
        timeout_timer->cancel();
      });
    //! Timeout waiting for a full parameter list pull (seconds).
    node_declare_and_watch_parameter(
      "param_list_timeout", param_list_timeout.seconds(), [&](const rclcpp::Parameter & p) {
        param_list_timeout = rclcpp::Duration::from_seconds(p.as_double());
      });
    //! Number of retries before reporting a parameter operation as failed.
    node_declare_and_watch_parameter(
      "param_retries", param_retries_count, [&](const rclcpp::Parameter & p) {
        param_retries_count = p.as_int();
      });

    schedule_timer =
      node->create_wall_timer(BOOTUP_TIME, std::bind(&ParamPlugin::schedule_cb, this));
    schedule_timer->cancel();

    timeout_timer =
      node->create_wall_timer(
      param_set_timeout.to_chrono<std::chrono::nanoseconds>(),
      std::bind(&ParamPlugin::timeout_cb, this));
    timeout_timer->cancel();

    enable_connection_cb();
  }

  Subscriptions get_subscriptions() override
  {
    return {
      make_handler(&ParamPlugin::handle_param_value),
    };
  }

private:
  using lock_guard = std::lock_guard<std::recursive_mutex>;
  using unique_lock = std::unique_lock<std::recursive_mutex>;

  std::recursive_mutex mutex;

  struct QueuedParamValue
  {
    mavlink::common::msg::PARAM_VALUE message;
    rclcpp::Time stamp;
    uint64_t connection_epoch;
    std::chrono::steady_clock::time_point received;
  };

  std::atomic<uint64_t> connection_epoch{0};
  std::mutex param_queue_mutex;
  std::deque<QueuedParamValue> param_queue;
  size_t param_queue_capacity{2048};
  std::atomic<bool> queue_overflow{false};
  std::atomic<bool> accept_param_values{true};
  rclcpp::CallbackGroup::SharedPtr param_worker_cg;
  rclcpp::TimerBase::SharedPtr param_worker_timer;

  rclcpp::CallbackGroup::SharedPtr srv_cg;
  rclcpp::CallbackGroup::SharedPtr read_cg;
  rclcpp::Service<mavros_msgs::srv::ParamPull>::SharedPtr pull_srv;
  // rclcpp::Service<mavros_msgs::srv::ParamPush>::SharedPtr push_srv;
  rclcpp::Service<mavros_msgs::srv::ParamSetV2>::SharedPtr set_srv;
  // rclcpp::Service<mavros_msgs::srv::ParamGet>::SharedPtr get_srv;

  // NOTE(vooon): override standard ROS2 parameter services
  rclcpp::Service<rcl_interfaces::srv::GetParameters>::SharedPtr get_parameters_srv;
  rclcpp::Service<rcl_interfaces::srv::GetParameterTypes>::SharedPtr get_parameter_types_srv;
  rclcpp::Service<rcl_interfaces::srv::SetParameters>::SharedPtr set_parameters_srv;
  rclcpp::Service<rcl_interfaces::srv::SetParametersAtomically>::SharedPtr
    set_parameters_atomically_srv;
  rclcpp::Service<rcl_interfaces::srv::DescribeParameters>::SharedPtr describe_parameters_srv;
  rclcpp::Service<rcl_interfaces::srv::ListParameters>::SharedPtr list_parameters_srv;

  rclcpp::Publisher<mavros_msgs::msg::ParamEvent>::SharedPtr param_event_pub;
  rclcpp::Publisher<rcl_interfaces::msg::ParameterEvent>::SharedPtr std_event_pub;

  rclcpp::TimerBase::SharedPtr schedule_timer;   //!< for startup schedule fetch
  rclcpp::TimerBase::SharedPtr timeout_timer;   //!< for timeout resend

  const std::chrono::nanoseconds BOOTUP_TIME;
  rclcpp::Duration param_set_timeout;
  rclcpp::Duration param_list_timeout;
  int param_retries_count;
  bool auto_pull{true};
  int paced_interval_ms{0};
  using Steady = std::chrono::steady_clock;
  Steady::time_point pull_started{};
  Steady::time_point pull_deadline{};
  Steady::time_point next_request{};
  struct PendingRead
  {
    Steady::time_point deadline;
    size_t retries;
  };
  size_t paced_window{1};
  std::map<uint16_t, PendingRead> pending_reads;
  bool cache_complete{false};
  bool list_success{false};
  std::vector<std::string> received_indices;
  std::unordered_map<std::string, uint16_t> received_names;

  enum class PR
  {
    IDLE,
    RXLIST,
    RXPARAM,
    RXPARAM_TIMEDOUT,
    TXPARAM
  };

  std::unordered_map<std::string, Parameter> parameters;
  std::set<uint16_t> parameters_missing_idx;
  std::unordered_map<std::string, std::shared_ptr<ParamSetOpt>> set_parameters;
  ssize_t param_count;
  PR param_state;

  size_t param_rx_retries;
  std::condition_variable_any list_receiving;

  /* -*- message handlers -*- */

  void handle_param_value(
    const mavlink::mavlink_message_t * msg [[maybe_unused]],
    mavlink::common::msg::PARAM_VALUE & pmsg,
    plugin::filter::ComponentAndOk filter [[maybe_unused]])
  {
    const auto received = Steady::now();
    const auto epoch = connection_epoch.load();
    if (!accept_param_values.load()) {
      return;
    }
    QueuedParamValue queued{pmsg, node->now(), epoch, received};
    std::lock_guard<std::mutex> lock(param_queue_mutex);
    if (epoch != connection_epoch.load() || !accept_param_values.load()) {
      return;
    }
    if (param_queue.size() >= param_queue_capacity) {
      queue_overflow.store(true);
      return;
    }
    param_queue.emplace_back(std::move(queued));
  }

  void process_param_queue()
  {
    // A time budget limits sustained drain work, not individual DDS publish time.
    // Overflow is a visible transaction failure, never silent cache success.
    const auto deadline = Steady::now() + 2ms;
    {
      lock_guard lock(mutex);
      if (queue_overflow.exchange(false)) {
        {
          std::lock_guard<std::mutex> qlock(param_queue_mutex);
          param_queue.clear();
        }
        RCLCPP_ERROR(get_logger(), "PR: parameter receive queue overflow; cache invalidated");
        invalidate_transactions();
        clear_all_parameters();
      }
    }
    for (size_t i = 0; i < 64 && Steady::now() < deadline; ++i) {
      std::unique_lock<std::mutex> qlock(param_queue_mutex);
      if (param_queue.empty()) {
        break;
      }
      auto queued = std::move(param_queue.front());
      param_queue.pop_front();
      qlock.unlock();
      process_param_value(queued);
    }

    lock_guard lock(mutex);
    if (pull_in_progress() && Steady::now() >= pull_deadline) {
      finish_pull(false);
    } else if (paced_interval_ms > 0 && pull_in_progress()) {
      paced_tick();
    }
  }

  void process_param_value(QueuedParamValue & queued)
  {
    auto & pmsg = queued.message;
    lock_guard lock(mutex);
    if (queued.connection_epoch != connection_epoch.load() ||
      !accept_param_values.load() ||
      (pull_in_progress() && queued.received < pull_started))
    {
      return;
    }

    auto lg = get_logger();
    auto param_id = mavlink::to_string(pmsg.param_id);
    if (param_id.empty()) {
      return;
    }
    if (param_count > 0 && pmsg.param_count != UINT16_MAX &&
      pmsg.param_count != param_count)
    {
      cache_complete = false;
      if (pull_in_progress() && param_state != PR::RXLIST) {
        finish_pull(false);
      }
    }
    if (cache_complete && pmsg.param_index != UINT16_MAX &&
      (pmsg.param_index >= received_indices.size() ||
      received_indices[pmsg.param_index] != param_id))
    {
      cache_complete = false;
    }

    auto update_parameter = [this, &pmsg, &queued](Parameter & p, bool is_new) {
        p.stamp = queued.stamp;
        if (uas->is_ardupilotmega()) {
          p.set_value_apm_quirk(pmsg);
        } else {
          p.set_value(pmsg);
        }

        param_event_pub->publish(p.to_event_msg());
        {
          rcl_interfaces::msg::ParameterEvent evt{};
          evt.stamp = p.stamp;
          evt.node = node->get_fully_qualified_name();
          if (is_new) {
            evt.new_parameters.push_back(p.to_parameter_msg());
          } else {
            evt.changed_parameters.push_back(p.to_parameter_msg());
          }

          std_event_pub->publish(evt);
        }

        // check that ack required
        auto set_it = set_parameters.find(p.param_id);
        if (set_it != set_parameters.end() && queued.received >= set_it->second->started) {
          // PARAM_VALUE is the actual FCU value, not a transaction-ID ACK.
          // Reject a mismatching value (e.g. a read-only parameter), while
          // accepting the float32 wire rounding of a requested ROS double.
          const auto & expected = set_it->second->param.param_value;
          const auto & actual = p.param_value;
          bool matches = expected == actual;
          if (expected.get_type() == rclcpp::PARAMETER_DOUBLE &&
            actual.get_type() == rclcpp::PARAMETER_DOUBLE)
          {
            matches = static_cast<float>(expected.get<double>()) ==
              static_cast<float>(actual.get<double>());
          } else if (expected.get_type() == rclcpp::PARAMETER_BOOL &&
            actual.get_type() == rclcpp::PARAMETER_INTEGER)
          {
            matches = static_cast<int64_t>(expected.get<bool>()) == actual.get<int64_t>();
          }
          if (!set_it->second->completed.exchange(true)) {
            set_it->second->promise.set_value({matches, p});
          }
        }

        RCLCPP_WARN_STREAM_EXPRESSION(
          get_logger(), ((p.param_index != pmsg.param_index &&
          pmsg.param_index != UINT16_MAX) ||
          p.param_count != pmsg.param_count),
          "PR: Param " << p.to_string() << " different index: " << pmsg.param_index << "/" <<
            pmsg.param_count);
      };

    // search
    auto param_it = parameters.find(param_id);
    if (param_it != parameters.end()) {
      // parameter exists
      auto & p = param_it->second;

      update_parameter(p, false);
      RCLCPP_DEBUG_STREAM(lg, "PR: Update param " << p.to_string());

    } else {
      // insert new element
      auto pp =
        parameters.emplace(param_id, Parameter(param_id, pmsg.param_index, pmsg.param_count));
      auto & p = pp.first->second;

      update_parameter(p, true);
      RCLCPP_DEBUG_STREAM(lg, "PR: New param " << p.to_string());
    }

    if (!pull_in_progress()) {
      return;
    }
    // Unsolicited named replies do not prove indexed list coverage.
    if (pmsg.param_index == UINT16_MAX) {
      return;
    }
    if (paced_interval_ms > 0 && pending_reads.count(pmsg.param_index) == 0) {
      // Late duplicates cannot advance the current request window.
      return;
    }
    if (pmsg.param_count == 0 || pmsg.param_count == UINT16_MAX ||
      pmsg.param_count > static_cast<uint32_t>(std::numeric_limits<int16_t>::max()) + 1 ||
      pmsg.param_index >= pmsg.param_count)
    {
      finish_pull(false);
      return;
    }
    if (param_state == PR::RXLIST) {
      param_count = pmsg.param_count;
      param_state = PR::RXPARAM;
      received_indices.assign(param_count, {});
      received_names.clear();
      parameters_missing_idx.clear();
      for (uint32_t idx = 0; idx < static_cast<uint32_t>(param_count); ++idx) {
        parameters_missing_idx.insert(static_cast<uint16_t>(idx));
      }
    }
    if (pmsg.param_count != param_count) {
      RCLCPP_WARN(lg, "PR: parameter count changed during synchronization");
      finish_pull(false);
      return;
    }
    auto & known_name = received_indices[pmsg.param_index];
    auto known_index = received_names.find(param_id);
    if ((!known_name.empty() && known_name != param_id) ||
      (known_index != received_names.end() && known_index->second != pmsg.param_index) ||
      parameters.at(param_id).param_value.get_type() == rclcpp::PARAMETER_NOT_SET)
    {
      RCLCPP_WARN(lg, "PR: inconsistent parameter index, name or type");
      finish_pull(false);
      return;
    }
    known_name = param_id;
    received_names.emplace(param_id, pmsg.param_index);
    const bool first_missing = !parameters_missing_idx.empty() &&
      *parameters_missing_idx.begin() == pmsg.param_index;
    parameters_missing_idx.erase(pmsg.param_index);
    if (first_missing) {
      param_rx_retries = param_retries_count;
    }
    if (parameters_missing_idx.empty()) {
      finish_pull(true);
    } else if (paced_interval_ms > 0) {
      pending_reads.erase(pmsg.param_index);
    } else {
      restart_timeout_timer();
      if (param_state == PR::RXPARAM_TIMEDOUT && first_missing) {
        param_request_read("", *parameters_missing_idx.begin());
      }
    }
  }

  /* -*- low-level send function -*- */

  void param_request_list()
  {
    RCLCPP_DEBUG(get_logger(), "PR:m: request list");

    mavlink::common::msg::PARAM_REQUEST_LIST rql{};
    uas->msg_set_target(rql);

    uas->send_message(rql);
  }

  void param_request_read(const std::string & id, int16_t index = -1)
  {
    rcpputils::require_true(index >= -1);

    RCLCPP_DEBUG(get_logger(), "PR:m: request '%s', idx %d", id.c_str(), index);

    mavlink::common::msg::PARAM_REQUEST_READ rqr{};
    uas->msg_set_target(rqr);
    rqr.param_index = index;

    if (index == -1) {
      mavlink::set_string(rqr.param_id, id);
    }

    uas->send_message(rqr);
  }

  void param_set(const Parameter & param)
  {
    RCLCPP_DEBUG_STREAM(get_logger(), "PR:m: set param " << param.to_string());

    // GCC 4.8 can't type out lambda return
    auto ps = ([this, &param]() -> mavlink::common::msg::PARAM_SET {
        if (uas->is_ardupilotmega()) {
          return param.to_param_set_apm_qurk();
        } else {
          return param.to_param_set();
        }
      })();

    uas->msg_set_target(ps);

    uas->send_message(ps);
  }

  /* -*- mid-level functions -*- */

  void clear_all_parameters()
  {
    rcl_interfaces::msg::ParameterEvent evt{};
    evt.stamp = node->now();
    evt.node = node->get_fully_qualified_name();

    for (const auto & p : parameters) {
      evt.deleted_parameters.push_back(p.second.to_parameter_msg());
    }

    parameters.clear();
    std_event_pub->publish(evt);
  }

  bool pull_in_progress() const
  {
    return param_state == PR::RXLIST || param_state == PR::RXPARAM ||
           param_state == PR::RXPARAM_TIMEDOUT;
  }

  void finish_pull(bool success)
  {
    success = success && !queue_overflow.load() && accept_param_values.load();
    list_success = success;
    cache_complete = success;
    pending_reads.clear();
    go_idle();
    list_receiving.notify_all();
    if (success) {
      RCLCPP_INFO(get_logger(), "PR: parameters list received (%zu)", received_names.size());
    } else {
      RCLCPP_WARN(get_logger(), "PR: parameter synchronization incomplete");
    }
  }

  void invalidate_transactions()
  {
    cache_complete = false;
    list_success = false;
    if (pull_in_progress()) {
      finish_pull(false);
    }
    for (auto & entry : set_parameters) {
      auto & opt = entry.second;
      if (!opt->completed.exchange(true)) {
        opt->promise.set_value({false, opt->param});
      }
    }
    go_idle();
  }

  void connection_cb(bool connected) override
  {
    lock_guard lock(mutex);

    if (connected) {
      accept_param_values.store(true);
      if (auto_pull) {
        schedule_pull();
      }
    } else {
      accept_param_values.store(false);
      connection_epoch.fetch_add(1);
      {
        std::lock_guard<std::mutex> queue_lock(param_queue_mutex);
        param_queue.clear();
        queue_overflow.store(false);
      }
      schedule_timer->cancel();
      invalidate_transactions();
      clear_all_parameters();
    }
  }

  void schedule_pull()
  {
    schedule_timer->reset();
  }

  void begin_pull()
  {
    pull_started = Steady::now();
    pull_deadline = pull_started + param_list_timeout.to_chrono<std::chrono::nanoseconds>();
    list_success = false;
    cache_complete = false;
    param_count = -1;
    parameters_missing_idx.clear();
    received_indices.clear();
    received_names.clear();
    param_state = PR::RXLIST;
    param_rx_retries = param_retries_count;
    pending_reads.clear();
    next_request = pull_started;
    clear_all_parameters();
    schedule_timer->cancel();
    if (paced_interval_ms > 0) {
      RCLCPP_INFO(get_logger(), "PR: starting paced indexed pull (%d ms)", paced_interval_ms);
    } else {
      restart_timeout_timer();
      param_request_list();
    }
  }

  void schedule_cb()
  {
    lock_guard lock(mutex);
    schedule_timer->cancel();
    if (param_state != PR::IDLE) {
      schedule_pull();
      return;
    }
    begin_pull();
  }

  void paced_tick()
  {
    const auto now = Steady::now();
    if (now < next_request) {
      return;
    }

    // Prioritize expired requests. The minimum send interval applies equally
    // to first attempts and retries. Never send a burst to fill the window.
    for (auto & entry : pending_reads) {
      if (now >= entry.second.deadline) {
        if (entry.second.retries >= static_cast<size_t>(std::max(0, param_retries_count))) {
          finish_pull(false);
          return;
        }
        ++entry.second.retries;
        entry.second.deadline = now + param_set_timeout.to_chrono<std::chrono::nanoseconds>();
        next_request = now + std::chrono::milliseconds(paced_interval_ms);
        param_request_read("", static_cast<int16_t>(entry.first));
        return;
      }
    }

    if (pending_reads.size() >= paced_window) {
      return;
    }
    // First discover the current parameter count with one indexed read.
    uint16_t index = 0;
    if (param_state == PR::RXLIST) {
      if (!pending_reads.empty()) {
        return;
      }
    } else {
      auto missing = std::find_if(
        parameters_missing_idx.begin(), parameters_missing_idx.end(),
        [this](uint16_t idx) {return pending_reads.count(idx) == 0;});
      if (missing == parameters_missing_idx.end()) {
        return;
      }
      index = *missing;
    }
    pending_reads.emplace(
      index, PendingRead{now + param_set_timeout.to_chrono<std::chrono::nanoseconds>(), 0});
    next_request = now + std::chrono::milliseconds(paced_interval_ms);
    param_request_read("", static_cast<int16_t>(index));
  }

  void timeout_cb()
  {
    lock_guard lock(mutex);
    timeout_timer->cancel();

    auto lg = get_logger();
    if (pull_in_progress() && paced_interval_ms > 0) {
      return;
    }
    if (pull_in_progress() && Steady::now() >= pull_deadline) {
      finish_pull(false);
      return;
    }

    if (param_state == PR::RXLIST && param_rx_retries > 0) {
      --param_rx_retries;
      restart_timeout_timer();
      param_request_list();
    } else if (param_state == PR::RXLIST) {
      finish_pull(false);
    } else if (param_state == PR::RXPARAM || param_state == PR::RXPARAM_TIMEDOUT) {
      if (parameters_missing_idx.empty() || param_rx_retries == 0) {
        // Never report a truncated list as a successful pull.
        finish_pull(false);
        return;
      }
      param_state = PR::RXPARAM_TIMEDOUT;
      --param_rx_retries;
      restart_timeout_timer();
      param_request_read("", *parameters_missing_idx.begin());
    } else if (param_state == PR::TXPARAM) {
      auto it = set_parameters.begin();
      if (it == set_parameters.end()) {
        go_idle();
        return;
      }
      if (it->second->completed.load()) {
        return;
      }
      if (it->second->retries_remaining > 0) {
        --it->second->retries_remaining;
        RCLCPP_WARN(lg, "PR: Resend param set for %s", it->first.c_str());
        restart_timeout_timer();
        param_set(it->second->param);
      } else if (!it->second->completed.exchange(true)) {
        it->second->promise.set_value({false, it->second->param});
      }
    }
  }

  void restart_timeout_timer()
  {
    timeout_timer->reset();
  }

  void go_idle()
  {
    param_state = PR::IDLE;
    timeout_timer->cancel();
  }

  bool wait_fetch_all(unique_lock & lock)
  {
    // Predicate + shared state lock avoids missed notifications and races.
    if (!list_receiving.wait_until(lock, pull_deadline, [this]() {
        return !pull_in_progress();
      }))
    {
      finish_pull(false);
    }
    return list_success && !queue_overflow.load();
  }

  ParamSetOpt::Result wait_param_set_ack_for(const std::shared_ptr<ParamSetOpt> opt)
  {
    auto future = opt->promise.get_future();

    auto wres = future.wait_for(param_set_timeout.to_chrono<std::chrono::nanoseconds>() *
        (param_retries_count + 2));
    if (wres != std::future_status::ready) {
      return {false, opt->param};
    }

    return future.get();
  }

  ParamSetOpt::Result send_param_set_and_wait(const Parameter & param)
  {
    unique_lock lock(mutex);

    if (param_state != PR::IDLE || !accept_param_values.load() || queue_overflow.load()) {
      return {false, param};
    }

    // add to waiting list
    auto opt = std::make_shared<ParamSetOpt>(param, param_retries_count);
    set_parameters[param.param_id] = opt;

    param_state = PR::TXPARAM;
    restart_timeout_timer();
    param_set(param);

    lock.unlock();
    auto res = wait_param_set_ack_for(opt);
    lock.lock();

    // free opt data
    set_parameters.erase(param.param_id);
    if (param_state == PR::TXPARAM) {
      go_idle();
    }
    return res;
  }

  //! Find and copy parameter
  //  Would return new empty instance for unknown id's
  Parameter copy_parameter(const std::string & param_id)
  {
    unique_lock lock(mutex);

    auto it = parameters.find(param_id);
    if (it == parameters.end()) {
      return Parameter(param_id);
    }

    return it->second;
  }

  /* -*- ROS callbacks -*- */

  /**
   * @brief fetches all parameters from device
   * @service ~param/pull
   */
  void pull_cb(
    const mavros_msgs::srv::ParamPull::Request::SharedPtr req,
    mavros_msgs::srv::ParamPull::Response::SharedPtr res)
  {
    unique_lock lock(mutex);

    if (!accept_param_values.load() || param_state == PR::TXPARAM || queue_overflow.load()) {
      res->success = false;
    } else if (pull_in_progress()) {
      // Join the active download; do not reset its state mid-transaction.
      res->success = wait_fetch_all(lock);
    } else if (req->force_pull || !cache_complete) {
      begin_pull();
      res->success = wait_fetch_all(lock);
    } else {
      res->success = true;
    }
    res->param_received = parameters.size();
  }

  /**
   * @brief sets parameter value
   * @service ~param/set
   */
  void set_cb(
    const mavros_msgs::srv::ParamSetV2::Request::SharedPtr req,
    mavros_msgs::srv::ParamSetV2::Response::SharedPtr res)
  {
    {
      unique_lock lock(mutex);

      if (param_state == PR::RXLIST || param_state == PR::RXPARAM ||
        param_state == PR::RXPARAM_TIMEDOUT)
      {
        RCLCPP_ERROR(get_logger(), "PR: receiving not complete");
        // throw std::runtime_error("receiving in progress");
        res->success = false;
        return;
      }
      lock.unlock();
    }

    if (Parameter::check_exclude_param_id(req->param_id) && !req->force_set) {
      RCLCPP_INFO_STREAM(get_logger(), "PR: parameter set excluded: " << req->param_id);
      res->success = false;
      return;
    }

    auto to_send = copy_parameter(req->param_id);
    if (to_send.param_value.get_type() == rclcpp::PARAMETER_NOT_SET && !req->force_set) {
      RCLCPP_ERROR_STREAM(get_logger(), "PR: Unknown parameter to set: " << req->param_id);
      res->success = false;
      return;
    }

    to_send.param_value = rclcpp::ParameterValue(req->value);
    auto sres = send_param_set_and_wait(to_send);
    res->success = sres.success;
    res->value = sres.param.param_value.to_value_msg();
  }

  /**
   * @brief Get parameters (std)
   */
  void get_parameters_cb(
    const rcl_interfaces::srv::GetParameters::Request::SharedPtr req,
    rcl_interfaces::srv::GetParameters::Response::SharedPtr res)
  {
    unique_lock lock(mutex);

    for (auto name : req->names) {
      auto it = parameters.find(name);
      if (it == parameters.end()) {
        RCLCPP_WARN_STREAM(get_logger(), "PR: Failed to get parameter type: " << name);
        // return PARAMETER_NOT_SET
        res->values.emplace_back();
        continue;
      }

      res->values.push_back(it->second.param_value.to_value_msg());
    }
  }

  /**
   * @brief Get parameter types (std)
   */
  void get_parameter_types_cb(
    const rcl_interfaces::srv::GetParameterTypes::Request::SharedPtr req,
    rcl_interfaces::srv::GetParameterTypes::Response::SharedPtr res)
  {
    unique_lock lock(mutex);

    for (auto name : req->names) {
      auto it = parameters.find(name);
      if (it == parameters.end()) {
        RCLCPP_WARN_STREAM(get_logger(), "PR: Failed to get parameter type: " << name);
        res->types.emplace_back(rclcpp::PARAMETER_NOT_SET);
        continue;
      }

      res->types.emplace_back(it->second.param_value.get_type());
    }
  }

  /**
   * @brief Set parameters (std)
   */
  void set_parameters_cb(
    const rcl_interfaces::srv::SetParameters::Request::SharedPtr req,
    rcl_interfaces::srv::SetParameters::Response::SharedPtr res)
  {
    for (const auto & p : req->parameters) {
      rcl_interfaces::msg::SetParametersResult result;
      if (Parameter::check_exclude_param_id(p.name)) {
        RCLCPP_WARN_STREAM(get_logger(), "PR: parameter set excluded: " << p.name);

        result.successful = false;
        result.reason = "Parameter excluded. "
          "Use ~/set with force if you really need to send that value";
        res->results.push_back(result);
        continue;
      }

      auto to_send = copy_parameter(p.name);
      if (to_send.param_value.get_type() == rclcpp::PARAMETER_NOT_SET) {
        RCLCPP_ERROR_STREAM(get_logger(), "PR: Unknown parameter to set: " << p.name);

        result.successful = false;
        result.reason = "Undeclared parameter";
        res->results.push_back(result);
        continue;
      }

      to_send.param_value = rclcpp::ParameterValue(p.value);

      // NOTE(vooon): It is possible to fill-in send list at once.
      //              But then it's hard to wait for each result.
      auto sres = send_param_set_and_wait(to_send);
      result.successful = sres.success;
      res->results.push_back(result);
    }
  }

  /**
   * @brief Get parameters atomically (std)
   */
  void set_parameters_atomically_cb(
    const rcl_interfaces::srv::SetParametersAtomically::Request::SharedPtr req [[maybe_unused]],
    rcl_interfaces::srv::SetParametersAtomically::Response::SharedPtr res)
  {
    RCLCPP_ERROR(get_logger(), "PR: Client calls unsupported ~/set_parameters_atomically");
    res->result.successful = false;
    res->result.reason = "device do not support atomic set";
  }

  /**
   * @brief Describe parameters (std)
   */
  void describe_parameters_cb(
    const rcl_interfaces::srv::DescribeParameters::Request::SharedPtr req,
    rcl_interfaces::srv::DescribeParameters::Response::SharedPtr res)
  {
    unique_lock lock(mutex);

    for (auto name : req->names) {
      auto it = parameters.find(name);
      if (it == parameters.end()) {
        RCLCPP_WARN_STREAM(
          get_logger(), "PR: Failed to describe parameters: " << name);
        res->descriptors.emplace_back();
        continue;
      }

      res->descriptors.push_back(it->second.to_descriptor());
    }
  }

  /**
   * @brief List parameters (std)
   */
  void list_parameters_cb(
    const rcl_interfaces::srv::ListParameters::Request::SharedPtr req [[maybe_unused]],
    rcl_interfaces::srv::ListParameters::Response::SharedPtr res)
  {
    unique_lock lock(mutex);

    // NOTE(vooon): all fcu parameters are "flat", so no need to check req prefixes or depth
    for (auto p : parameters) {
      res->result.names.emplace_back(p.first);
    }
  }
};

}       // namespace std_plugins
}       // namespace mavros

#include <mavros/mavros_plugin_register_macro.hpp>  // NOLINT
MAVROS_PLUGIN_REGISTER(mavros::std_plugins::ParamPlugin)
