# MAVROS 2.16.0 parameter synchronization and IMU latency

**Status: experimental research only. Not a competition dependency or an upstream submission.**

Base: upstream MAVROS tag `2.16.0`, commit `5c68b905ab30de6ce630822dc46c33467e8f23ea`. Experiment date: 2026-12-12. Environment: ROS 2 Jazzy, ArduSub 4.7.3 SITL, GPS disabled, Gazebo Harmonic GUI, simulated clock, nominal ATTITUDE stream at 10 Hz. The AUV is disarmed. The recorded runs differ in real-time factor and duration; these are observed maxima, not deterministic guarantees or a statistical benchmark.

## Problem and evidence

During automatic full parameter synchronization after FCU connection, the MAVLink router continued receiving ATTITUDE packets while the UAS receive path queued them. The IMU topic subsequently delivered delayed/burst messages, sometimes with duplicate receipt-derived stamps. This breaks time-aligned visual odometry even though the IMU plugin itself is fast.

The stock run recorded an IMU header interval of 1958 ms (raw ATTITUDE boot-time interval maximum 634 ms). Instrumentation in a separate diagnostic build measured a maximum router-to-UAS callback delay of about 2401 ms, whereas the ATTITUDE callback and its IMU publish call took at most 3.47 ms and 3.22 ms respectively. A separate diagnostic run saw 1372 PARAM_VALUE messages, including 1105 in one 0.5 s simulation-time interval. Disabling the param plugin in the instrumented build reduced the measured maximum router-to-UAS delay from about 2390 ms to 3.857 ms. This supports parameter synchronization as a major cause of the observed receive backlog, not proof of the exact cost of each individual operation. There is also an upstream ATTITUDE stream gap during the parameter burst.

Relevant upstream code: `mavros/src/plugins/param.cpp` (ParamPlugin::handle_param_value, scheduled pull on connection); `mavros/src/lib/mavros_uas.cpp` (synchronous plugin routing); `mavros/src/plugins/imu.cpp`.

## Experimental patch

- Move PARAM_VALUE cache updates, timeout handling and ROS event publication from the UAS receive callback to a separate mutually exclusive ParamPlugin worker callback group.
- Queue received PARAM_VALUE messages in FIFO order with receipt-time ROS stamps; process batches of at most 64 per 5 ms wall timer.
- Use a connection epoch and clear pending work on disconnect to reduce stale-cache updates across reconnects.
- Add startup parameter `auto_pull` (default true to preserve upstream scheduling behavior). When false, scheduled full-list pulls are suppressed; manual pull remains available.

The patch is deliberately kept as tested. It is not a reviewed or production-ready implementation. The queue is currently unbounded; the batch count does not bound callback wall time. The connection epoch handling, disconnect/enqueue races, transaction ordering, timer interactions, shutdown, cache consistency, parameter get/set and compatibility with other FCUs need dedicated tests. The timestamp is a ROS receipt stamp, not sensor acquisition time. The patch does not solve upstream link or FCU scheduling gaps. It also does not change odometry metadata, VO thresholds or sensor timestamp synchronization.

## Measured results (recalculated from retained MCAP recordings)

| Configuration | ATTITUDE boot-time max step (ms) | IMU header max step (ms) | IMU recorder interval at largest header gap (ms) | Mean sim real-time factor |
|---|---:|---:|---:|---:|
| Stock, scheduled pull | 634 | 1958 | 3965.3 | 0.559 |
| Worker, scheduled pull | 402 | 402 | 620.8 | 0.734 |
| Worker, auto_pull false | 102 | 106 | 111.9 | 0.751 |
| Worker, explicit manual pull | 400 | 400 | 625.1 | 0.697 |

The explicit manual pull returned success with 1351 parameters. The worker with scheduled pull completed parameter-list synchronization too. With automatic pull disabled, 21 PARAM_VALUE packets still appeared (no full-list burst). The full GUI motion test in that mode still had localization epoch changes; the IMU mitigation does not establish complete VO acceptance. TIMESYNC status was absent in these recordings, and physical sensor acquisition timing is unverified. The stock configuration-only denylist remedy remains to be validated independently; it is not the same as the instrumented denylist experiment.

Evidence identifiers (MCAP and logs retained locally, not included in this public fork):
- `timing_followup/direct1`
- `mavros_diag/dedicated_group`, `mavros_diag/denyparam`
- `mavros_paramworker/paramworker`
- `mavros_paramworker_autooff/autooff2`
- `mavros_paramworker_manual/manualpull`

## Reproduction outline

1. Build upstream 2.16.0 and this branch separately against ROS 2 Jazzy; use a fresh shell and verify the selected MAVROS prefix for each run. Do not overwrite the system package. Use identical SITL parameters, topic rates and Gazebo GUI workload; keep the FCU disarmed.
2. Record from startup, through scheduled parameter synchronization and representative camera motion. Include /clock, /uas1/mavlink_source, /mavros/imu/data, /mavros/param/event (if available), /parameter_events, /diagnostics and the VO inputs/outputs. Use MCAP. Compare raw message IDs 30 and 31 and their boot timestamps, message ID 22 counts, IMU header intervals, monotonic receive intervals, queue latency and parameter-cache completeness. Report simulation time and wall time separately.
3. Repeat with the experimental worker at its default setting. Then test this startup YAML:

```yaml
/mavros/param:
  ros__parameters:
    auto_pull: false
```

4. While disarmed and not navigating, verify explicit parameter sync:

```sh
ros2 service call /mavros/param/pull mavros_msgs/srv/ParamPull "{force_pull: true}"
```

5. Repeat with stock 2.16.0 and its supported startup configuration (merge with existing denylist):

```yaml
/mavros:
  ros__parameters:
    plugin_denylist:
      - param
```

6. Repeat under idle and loaded conditions, across reconnects, with read/write transactions and with another GCS requesting parameters. Add automated unit/integration coverage for queue overload, disconnect, timeout and cache correctness before considering upstream use.

## SAUVC deployment decision

Use stock MAVROS 2.16.0, not this fork, for SAUVC. The proposed stock-only operational mitigation is to disable ParamPlugin through YAML, configure ArduSub separately before running, and avoid full parameter downloads during navigation. Validate this configuration with controller, telemetry, reconnect and Gazebo/SITL regressions. No VO timeout increase. Do not submit an issue or PR upstream from this research branch without separate approval.
