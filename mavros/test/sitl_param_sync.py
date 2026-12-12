#!/usr/bin/env python3
"""Isolated disarmed SITL parameter/telemetry benchmark. Run from a sourced ROS 2 shell.

Use a fresh working directory per trial, a dedicated ROS domain, and localhost
discovery. Never point this harness at a physical autopilot.
"""
import argparse
from collections import Counter
import json
import math
import os
from pathlib import Path
import signal
import select
import socket
import threading
import statistics
import subprocess
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from mavros_msgs.msg import Mavlink, State, ParamEvent
from mavros_msgs.srv import ParamPull, ParamSetV2, MessageInterval
from rcl_interfaces.msg import ParameterValue
from rcl_interfaces.srv import GetParameters, ListParameters
from sensor_msgs.msg import Imu


def stats(values):
    values = sorted(values)
    if not values:
        return {"n": 0}
    return {"n": len(values), "p50": round(statistics.median(values), 3),
            "p95": round(values[math.ceil(0.95 * len(values)) - 1], 3),
            "max": round(values[-1], 3)}


def intervals(rows, start, end, strict=False):
    return [(b[0] - a[0]) * 1000 for a, b in zip(rows, rows[1:])
            if ((a[0] >= start and b[0] <= end) if strict else (b[0] >= start and a[0] <= end))]


def stamp_intervals(rows, start, end, scale, strict=False):
    return [(b[1] - a[1]) * scale for a, b in zip(rows, rows[1:])
            if ((a[0] >= start and b[0] <= end) if strict else (b[0] >= start and a[0] <= end))]


class ParamFaultProxy:
    """Local SITL-only TCP relay that drops selected actual MAVLink replies."""

    def __init__(self, listen_port, fcu_port, drop_all=False, index=5):
        self.listener = socket.socket()
        self.listener.bind(("127.0.0.1", listen_port))
        self.listener.listen(1)
        self.listener.settimeout(.2)
        self.fcu_port = fcu_port
        self.drop_all = drop_all
        self.index = index
        self.dropped = 0
        self.error = None
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        try:
            while not self.stop.is_set():
                try:
                    client, _ = self.listener.accept()
                    break
                except socket.timeout:
                    continue
            else:
                return
            with client, socket.create_connection(("127.0.0.1", self.fcu_port), timeout=2) as fcu:
                client.settimeout(2)
                fcu.settimeout(2)
                pending = bytearray()
                while not self.stop.is_set():
                    readable, _, _ = select.select([client, fcu], [], [], .1)
                    for sock in readable:
                        data = sock.recv(65536)
                        if not data:
                            return
                        if sock is client:
                            fcu.sendall(data)
                            continue
                        pending.extend(data)
                        forwarding = bytearray()
                        while len(pending) >= 2:
                            if pending[0] not in (0xfd, 0xfe):
                                forwarding.append(pending.pop(0))
                                continue
                            v2 = pending[0] == 0xfd
                            header = 10 if v2 else 6
                            if len(pending) < header:
                                break
                            size = header + pending[1] + 2 + (13 if v2 and pending[2] & 1 else 0)
                            if len(pending) < size:
                                break
                            frame = bytes(pending[:size])
                            del pending[:size]
                            mid = int.from_bytes(frame[7:10], "little") if v2 else frame[5]
                            index = int.from_bytes(frame[header + 6:header + 8], "little")
                            if (mid == 22 and frame[1] >= 8 and index == self.index and
                                    (self.drop_all or self.dropped == 0)):
                                self.dropped += 1
                            else:
                                forwarding.extend(frame)
                        if forwarding:
                            client.sendall(forwarding)
        except (OSError, ValueError) as exc:
            if not self.stop.is_set():
                self.error = str(exc)
        finally:
            self.listener.close()

    def close(self):
        self.stop.set()
        self.thread.join(timeout=3)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--vehicle", choices=["sub", "copter", "rover", "plane", "px4"], required=True)
    parser.add_argument("--mode", choices=["stock", "worker", "paced"], required=True)
    parser.add_argument("--ardupilot", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--domain", type=int, required=True)
    parser.add_argument("--instance", type=int, required=True)
    parser.add_argument("--interval-ms", type=int, default=20)
    parser.add_argument("--window", type=int, default=1)
    parser.add_argument("--queue-capacity", type=int, default=2048)
    parser.add_argument("--timeout", type=int, default=300)
    parser.add_argument("--px4-image", default="")
    parser.add_argument("--fault", choices=["none", "drop-once", "drop-always", "heartbeat-pause", "overflow"],
                        default="none")
    parser.add_argument("--automatic", action="store_true",
                        help="Join the scheduled startup pull instead of initiating it manually")
    args = parser.parse_args()
    if not 100 <= args.domain <= 199 or not 10 <= args.instance <= 30:
        raise SystemExit("Use isolated domain 100-199 and SITL instance 10-30")
    if args.vehicle == "px4" and not args.px4_image.startswith("px4io/px4-sitl"):
        raise SystemExit("Use an explicitly pinned official PX4 SITL image")
    if args.fault != "none" and (args.vehicle == "px4" or args.mode == "stock"):
        raise SystemExit("Fault injection requires the candidate and a local ArduPilot SITL")
    if args.fault == "overflow" and (args.mode != "worker" or args.queue_capacity != 1):
        raise SystemExit("Overflow case deliberately uses bulk mode with capacity 1")
    if args.fault in ("drop-once", "drop-always", "heartbeat-pause") and args.mode != "paced":
        raise SystemExit("Use paced mode for reply loss and heartbeat faults")
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
    for key in ("ROS_LOCALHOST_ONLY", "ROS_STATIC_PEERS"):
        os.environ.pop(key, None)
    out = args.out.resolve()
    out.mkdir(parents=True)
    state_dir = out / "fcu"
    state_dir.mkdir()
    prefix = subprocess.check_output(["ros2", "pkg", "prefix", "mavros"], text=True).strip()
    assert (prefix == "/opt/ros/jazzy") == (args.mode == "stock"), prefix
    executable = Path(prefix) / "lib/mavros/mavros_node"
    procs = []
    container_name = f"mavros-param-sitl-{args.domain}-{os.getpid()}"
    proxy = None
    paused = False
    sitl = None
    summary = {"vehicle": args.vehicle, "mode": args.mode, "prefix": prefix,
               "domain": args.domain, "instance": args.instance, "fault": args.fault,
               "automatic": args.automatic, "window": args.window, "status": "incomplete"}
    raw, raw31, imu, requests, values, heartbeats, events = [], [], [], [], [], [], []
    initial = time.monotonic()

    def start(label, command, cwd):
        with (out / (label + ".log")).open("w") as log:
            p = subprocess.Popen([str(c) for c in command], cwd=cwd, stdin=subprocess.DEVNULL, stdout=log,
                                 stderr=subprocess.STDOUT, start_new_session=True)
        procs.append(p)
        return p

    def cleanup():
        if paused and sitl is not None and sitl.poll() is None:
            os.kill(sitl.pid, signal.SIGCONT)
        if proxy is not None:
            proxy.close()
        for p in reversed(procs):
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGINT)
                    p.wait(timeout=5)
                except (ProcessLookupError, subprocess.TimeoutExpired):
                    if p.poll() is None:
                        os.killpg(p.pid, signal.SIGKILL)
                        p.wait()
        if args.vehicle == "px4":
            subprocess.run(["docker", "rm", "-f", container_name], capture_output=True, timeout=15)

    try:
        if args.vehicle == "px4":
            port = 14540
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
                probe.bind(("127.0.0.1", port))
            fcu = "udp://127.0.0.1:14540@127.0.0.1:14580"
            start("sitl", ["docker", "run", "--rm", "--name", container_name, "--network", "host",
                           "-e", "PX4_SIM_MODEL=sihsim_quadx", args.px4_image, "-d"], state_dir)
        else:
            port = 5760 + args.instance * 10
            with socket.socket() as probe:
                probe.bind(("127.0.0.1", port))
            names = {"sub": ("ardusub", "vectored", "sub-6dof.parm"),
                     "copter": ("arducopter", "quad", "copter.parm"),
                     "rover": ("ardurover", "rover", "rover.parm"),
                     "plane": ("arduplane", "plane", None)}
            binary, model, defaults = names[args.vehicle]
            command = [args.ardupilot / "build/sitl/bin" / binary, "-M", model,
                       "-I", args.instance, "--home", "1.3099,103.7775,0,0", "--speedup", "1"]
            if defaults:
                command += ["--defaults", args.ardupilot / "Tools/autotest/default_params" / defaults]
            sitl = start("sitl", command, state_dir)
            for _ in range(150):
                if sitl.poll() is not None:
                    raise RuntimeError("SITL exited")
                # Do not connect to SITL before MAVROS. Observe the listener.
                listeners = subprocess.check_output(["ss", "-H", "-ltn", f"( sport = :{port} )"], text=True)
                if listeners.strip():
                    break
                time.sleep(.1)
            else:
                raise RuntimeError("No SITL listener")
            if args.fault in ("drop-once", "drop-always"):
                relay_port = 16000 + args.instance
                proxy = ParamFaultProxy(relay_port, port, args.fault == "drop-always")
                port = relay_port
            fcu = f"tcp://127.0.0.1:{port}"
        cfg = out / "mavros.yaml"
        cfg.write_text(
            f"/mavros_node:\n  ros__parameters:\n    fcu_url: '{fcu}'\n    gcs_url: ''\n"
            f"/mavros/param:\n  ros__parameters:\n    param_list_timeout: {float(args.timeout)}\n"
            + ("" if args.mode == "stock" else
               f"    auto_pull: true\n    paced_pull_interval_ms: {args.interval_ms if args.mode == 'paced' else 0}\n"
               f"    param_queue_capacity: {args.queue_capacity}\n    paced_pull_window: {args.window}\n")
            + ("    param_set_timeout: 5.0\n" if args.fault == "heartbeat-pause" else ""))
        rclpy.init()
        node = rclpy.create_node(f"param_sitl_probe_{args.domain}")
        qos = QoSProfile(depth=10000, reliability=ReliabilityPolicy.BEST_EFFORT)
        latest = {}
        def on_state(m):
            latest["state"] = m
            heartbeats.append((time.monotonic(), m.connected, m.armed))
        def on_source(m):
            if m.sysid != 1 or m.compid != 1:
                return
            t = time.monotonic()
            if m.msgid == 30 and m.payload64:
                raw.append((t, int(m.payload64[0]) & 0xffffffff))
            elif m.msgid == 31 and m.payload64:
                raw31.append((t, int(m.payload64[0]) & 0xffffffff))
            elif m.msgid == 22 and len(m.payload64) >= 3:
                data = b"".join(int(x).to_bytes(8, "little") for x in m.payload64)
                count = int.from_bytes(data[4:6], "little")
                index = int.from_bytes(data[6:8], "little")
                name = data[8:24].split(b"\0")[0].decode("ascii", errors="replace")
                values.append((t, index, count, name))
        def on_sink(m):
            if m.msgid in (20, 21, 23):
                requests.append((time.monotonic(), m.msgid))
        def on_imu(m):
            imu.append((time.monotonic(), m.header.stamp.sec * 10**9 + m.header.stamp.nanosec))
        def on_event(m):
            events.append((time.monotonic(), m.param_id, m.param_index, m.param_count))
        node.create_subscription(State, "/mavros/state", on_state, qos)
        node.create_subscription(Mavlink, "/uas1/mavlink_source", on_source, qos)
        node.create_subscription(Mavlink, "/uas1/mavlink_sink", on_sink, qos)
        node.create_subscription(Imu, "/mavros/imu/data", on_imu, qos)
        node.create_subscription(ParamEvent, "/mavros/param/event", on_event, qos)
        mv = start("mavros", [executable, "--ros-args", "--params-file", cfg], out)
        pull = node.create_client(ParamPull, "/mavros/param/pull")
        rate = node.create_client(MessageInterval, "/mavros/set_message_interval")
        list_cli = node.create_client(ListParameters, "/mavros/param/list_parameters")
        get_cli = node.create_client(GetParameters, "/mavros/param/get_parameters")
        set_cli = node.create_client(ParamSetV2, "/mavros/param/set")
        def spin_until(condition, timeout, desc):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                if mv.poll() is not None:
                    raise RuntimeError("MAVROS exited")
                rclpy.spin_once(node, timeout_sec=.02)
                if condition():
                    return
            raise RuntimeError(desc + " timeout")
        def spin_for(seconds):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.02)
        def call(cli, req, timeout=10):
            spin_until(cli.service_is_ready, 10, "service ready")
            future = cli.call_async(req)
            spin_until(future.done, timeout, "service result")
            return future.result()
        spin_until(lambda: latest.get("state") and latest["state"].connected and
                   not latest["state"].armed and pull.service_is_ready() and rate.service_is_ready(),
                   60, "disarmed FCU")
        result = call(rate, MessageInterval.Request(message_id=30, message_rate=10.0))
        summary["rate_request_success"] = result.success
        print(args.vehicle, args.mode, "connected, rate", result.success, flush=True)
        spin_until(lambda: len(raw) >= 10 and len(imu) >= 10, 25, "attitude and IMU")
        baseline_start = time.monotonic()
        spin_for(3)
        begin = time.monotonic()
        # A force request is sent before the normal scheduled automatic pull.
        # If startup was slow the candidate joins an in-flight pull; record it.
        summary["preexisting_requests"] = Counter(x[1] for x in requests)
        if args.automatic:
            spin_until(lambda: bool(requests), 30, "automatic parameter request")
            begin = requests[0][0]
        future = pull.call_async(ParamPull.Request(force_pull=not args.automatic))
        deadline = begin + args.timeout + 15
        last_print = begin
        read_probe = None
        read_probe_started = None
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.03)
            now = time.monotonic()
            if args.fault == "heartbeat-pause" and not paused and len(values) >= 10:
                os.kill(sitl.pid, signal.SIGSTOP)
                paused = True
                print("paused SITL during active pull", flush=True)
            if args.mode == "paced" and read_probe is None and len(values) >= 10:
                read_probe = list_cli.call_async(ListParameters.Request())
                read_probe_started = now
            if read_probe is not None and read_probe.done() and "active_cache_read_ms" not in summary:
                summary["active_cache_read_ms"] = round((now - read_probe_started) * 1000, 3)
                summary["active_cache_read_count"] = len(read_probe.result().result.names)
            if now - last_print >= 20:
                print(args.vehicle, args.mode, "sync", round(now-begin, 1),
                      "s", len(values), "parameter values", flush=True)
                last_print = now
        end = time.monotonic()
        spin_for(1)
        summary["pull_success"] = bool(future.done() and future.result().success)
        summary["received"] = int(future.result().param_received) if future.done() else None
        summary["pull_seconds"] = round(end - begin, 3)
        if proxy:
            summary["proxy_dropped"] = proxy.dropped
            summary["proxy_error"] = proxy.error
        if paused:
            os.kill(sitl.pid, signal.SIGCONT)
            paused = False
        summary["windows_monotonic"] = [baseline_start, begin, end]
        summary["baseline"] = {"raw_boot_ms": stats(stamp_intervals(raw, baseline_start, begin, 1, strict=True)),
                               "raw31_boot_ms": stats(stamp_intervals(raw31, baseline_start, begin, 1, strict=True)),
                               "raw_receipt_ms": stats(intervals(raw, baseline_start, begin, strict=True)),
                               "imu_header_ms": stats(stamp_intervals(imu, baseline_start, begin, 1e-6, strict=True)),
                               "imu_receipt_ms": stats(intervals(imu, baseline_start, begin, strict=True))}
        summary["sync"] = {"raw_boot_ms": stats(stamp_intervals(raw, begin, end, 1)),
                           "raw31_boot_ms": stats(stamp_intervals(raw31, begin, end, 1)),
                           "raw31_receipt_ms": stats(intervals(raw31, begin, end)),
                           "raw_receipt_ms": stats(intervals(raw, begin, end)),
                           "imu_header_ms": stats(stamp_intervals(imu, begin, end, 1e-6)),
                           "imu_receipt_ms": stats(intervals(imu, begin, end))}
        sync_values = [x for x in values if begin <= x[0] <= end+1 and x[1] != 65535]
        by_index = {i: name for _, i, _, name in sync_values}
        summary["wire_unique_indices"] = len(by_index)
        summary["wire_counts"] = sorted({c for _, _, c, _ in sync_values})
        summary["request_counts"] = Counter(x[1] for x in requests if begin <= x[0] <= end+1)
        summary["events"] = sum(begin <= e[0] <= end+1 for e in events)
        summary["disarmed"] = all(not armed for _, _, armed in heartbeats)
        summary["disconnects"] = sum(not connected for t, connected, _ in heartbeats if begin <= t <= end)
        print("SYNC", json.dumps(summary), flush=True)
        if summary["pull_success"]:
            listing = call(list_cli, ListParameters.Request())
            names = sorted(listing.result.names)
            summary["cache_count"] = len(names)
            summary["indexed_names_in_cache"] = set(by_index.values()).issubset(names)
            summary["cache_covers_reported_count"] = len(summary["wire_counts"]) == 1 and len(by_index) == summary["wire_counts"][0]
            (out / "parameter_names.json").write_text(json.dumps(names, indent=2))
            # Test a non-flight-control logging parameter only while disarmed.
            name = "SDLOG_MODE" if args.vehicle == "px4" else "LOG_DISARMED"
            if name in names:
                original = call(get_cli, GetParameters.Request(names=[name])).values[0]
                changed = ParameterValue(type=original.type, integer_value=0 if original.integer_value else 1)
                try:
                    changed_res = call(set_cli, ParamSetV2.Request(param_id=name, value=changed))
                    check = call(get_cli, GetParameters.Request(names=[name])).values[0]
                    summary["set_change"] = changed_res.success and check.integer_value == changed.integer_value
                finally:
                    restored = call(set_cli, ParamSetV2.Request(param_id=name, value=original))
                    check = call(get_cli, GetParameters.Request(names=[name])).values[0]
                    summary["set_restore"] = restored.success and check.integer_value == original.integer_value
            cached = call(pull, ParamPull.Request(force_pull=False))
            summary["cached_pull_success"] = cached.success
            summary["cached_pull_count"] = cached.param_received
        if args.fault in ("drop-always", "overflow"):
            before = len(requests)
            cached = call(pull, ParamPull.Request(force_pull=False), timeout=args.timeout + 5)
            summary["nonforce_retried"] = len(requests) > before
            summary["nonforce_success"] = cached.success
            summary["expected_failure_observed"] = not summary["pull_success"] and not cached.success and summary["nonforce_retried"]
        elif args.fault == "heartbeat-pause":
            summary["expected_failure_observed"] = not summary["pull_success"] and summary["disconnects"] > 0
            spin_until(lambda: latest.get("state") and latest["state"].connected, 30, "heartbeat recovery")
            recovery = call(pull, ParamPull.Request(force_pull=False), timeout=args.timeout + 10)
            summary["recovery_success"] = recovery.success
            summary["recovery_count"] = recovery.param_received
        summary["status"] = "completed"
    except Exception as exc:
        summary["error"] = str(exc)
        print("ERROR", repr(exc), flush=True)
    finally:
        (out / "result.json").write_text(json.dumps(summary, indent=2))
        (out / "trace.json").write_text(json.dumps({"t0": initial, "raw": raw, "raw31": raw31, "imu": imu,
            "requests": requests, "values": values, "events": events, "heartbeats": heartbeats}))
        print("RESULT", json.dumps(summary), flush=True)
        if rclpy.ok():
            rclpy.shutdown()
        cleanup()
    if args.fault in ("drop-always", "overflow", "heartbeat-pause"):
        passed = summary.get("expected_failure_observed", False)
        if args.fault == "heartbeat-pause":
            passed = passed and summary.get("recovery_success", False)
    else:
        passed = (summary.get("pull_success") and summary.get("cache_covers_reported_count") and
                  summary.get("indexed_names_in_cache") and summary.get("set_change") and
                  summary.get("set_restore") and summary.get("cached_pull_success"))
        if args.fault == "drop-once":
            passed = passed and summary.get("proxy_dropped") == 1 and not summary.get("proxy_error")
        if args.mode == "paced":
            passed = passed and 21 not in summary.get("request_counts", {})
    return 0 if passed and summary.get("status") == "completed" and summary.get("disarmed") else 1


if __name__ == "__main__":
    raise SystemExit(main())
