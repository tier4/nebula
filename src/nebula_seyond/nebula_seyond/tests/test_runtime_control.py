# Copyright 2026 TIER IV, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from http.server import BaseHTTPRequestHandler
from http.server import ThreadingHTTPServer
import os
from pathlib import Path
import socket
import socketserver
import struct
import subprocess
import threading
import time

from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray
from nebula_msgs.msg import NebulaPackets
import pytest
from rcl_interfaces.srv import GetParameters
from rcl_interfaces.srv import SetParametersAtomically
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_srvs.srv import Trigger

# Synthetic compact D1 packet from the independently tested C++ fixture builder.
D1_PACKET = bytes.fromhex(
    "6a1704000000c68695f87000000000000000000080842e41000000000000"
    "0000000000000000160100002a0000000000840800000000000000000000"
    "000000000000000000000000000000000000000000001900000000000000"
    "00000000000000000000000000000000000000000000"
)


@pytest.mark.parametrize("fetch_calibration", [False, True])
def test_active_runtime_control_and_partial_failure(tmp_path, fetch_calibration):
    """Real node/control sockets: validate, apply, and fail closed after partial writes."""
    pid = os.getpid()
    endpoint_id = 2 * pid + int(fetch_calibration)
    sensor_ip = f"127.{(endpoint_id >> 16) & 255}.{(endpoint_id >> 8) & 255}.{endpoint_id & 255}"
    namespace = f"/seyond_runtime_{endpoint_id}"
    requests = []
    lock = threading.Lock()
    fail_time_sync = threading.Event()
    fail_monitor = threading.Event()
    partial_monitor = threading.Event()
    block_monitor = threading.Event()
    monitor_blocked = threading.Event()
    release_monitor = threading.Event()
    block_restart = threading.Event()
    restart_blockers = []

    class HttpHandler(BaseHTTPRequestHandler):
        def do_GET(self):  # noqa: N802
            with lock:
                requests.append(self.path)
            if self.path == "/command/?get_return_mode" and block_monitor.is_set():
                monitor_blocked.set()
                release_monitor.wait(timeout=2)
            if self.path.startswith("/command/?get_") and (
                fail_monitor.is_set()
                or (partial_monitor.is_set() and self.path == "/command/?get_return_mode")
            ):
                self.send_response(503)
                self.send_header("Content-Length", "0")
                self.end_headers()
                return
            body = b"OK"
            if self.path == "/command/?get_v_angle_offset":
                body = b"0"
            elif self.path == "/command/?get_anglehv_table":
                # Invalid fetched data must not suppress local fallback; valid
                # fetched data must be saved when the configured file is absent.
                body = bytes(10 + 192 * 256 * 4 if fetch_calibration else 32)
                if block_restart.is_set():
                    blocker = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                    blocker.bind(("127.0.0.1", port))
                    restart_blockers.append(blocker)
            elif self.path == "/command/?get_udp_ports_ip":
                body = f"{port},0,0,127.0.0.1".encode()
            self.send_response(200)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass

    class TcpHandler(socketserver.StreamRequestHandler):
        def handle(self):
            command = self.rfile.readline(4096).decode().strip()
            with lock:
                requests.append(command)
            if command.startswith("set_i_config time time_stamping") and fail_time_sync.is_set():
                self.wfile.write(b"ERROR rejected\n\n")
            elif command.startswith(("download", "get_geo")):
                self.wfile.write(b"\0\0\0\0")
            elif command == "get_network":
                # A different netmask, so setup corrects it and keeps the gateway.
                self.wfile.write(
                    f"IP = {sensor_ip}\nmask = 255.255.255.0\ngateway = 0.0.0.0\n\n".encode()
                )
            else:
                self.wfile.write(b"OK\n\n")

    class TcpServer(socketserver.ThreadingTCPServer):
        allow_reuse_address = True

    def recorded():
        with lock:
            return list(requests)

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reservation:
        reservation.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        reservation.bind(("127.0.0.1", 0))
        port = reservation.getsockname()[1]
        http = ThreadingHTTPServer((sensor_ip, 8010), HttpHandler)
        tcp = TcpServer((sensor_ip, 8002), TcpHandler)
        http.daemon_threads = tcp.daemon_threads = True
        workers = [threading.Thread(target=server.serve_forever) for server in (http, tcp)]
        for worker in workers:
            worker.start()
        context = Context()
        rclpy.init(context=context)
        probe = rclpy.create_node("runtime_probe", namespace=namespace, context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(probe)
        executable = (
            Path(get_package_prefix("nebula_seyond")) / "lib/nebula_seyond/seyond_ros_wrapper_node"
        )
        arguments = [str(executable), "--ros-args", "-r", f"__ns:={namespace}"]
        calibration = tmp_path / "valid-local-calibration.bin"
        if not fetch_calibration:
            calibration.write_bytes(bytes(10 + 192 * 256 * 4))
        for name, value in {
            "sensor_model": "HummingbirdD1",
            "sensor_ip": sensor_ip,
            "host_ip": "127.0.0.1",
            "netmask": "255.0.0.0",
            "udp_port": port,
            "udp_message_port": 0,
            "udp_status_port": 0,
            "diag_span": 100,
            "diagnostic_updater.period": 0.05,
            "calibration_file": str(calibration),
            "recovery_timeout": 1.0,
        }.items():
            arguments.extend(["-p", f"{name}:={value}"])
        process = None
        sender_thread = None
        traffic_stop = threading.Event()
        malformed = threading.Event()
        try:
            if fetch_calibration:
                fail_time_sync.set()
                failed_start = subprocess.run(
                    [*arguments, "-p", "retry_hw:=false"],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    timeout=5,
                )
                assert failed_start.returncode != 0
                assert "Failed to configure Seyond sensor after 1 attempt(s)" in failed_start.stdout
                fail_time_sync.clear()
                with lock:
                    requests.clear()
            with (tmp_path / "node.log").open("w") as log:
                process = subprocess.Popen(arguments, stdout=log, stderr=subprocess.STDOUT)
                service = f"{namespace}/seyond_ros_wrapper"
                setter = probe.create_client(
                    SetParametersAtomically, f"{service}/set_parameters_atomically"
                )
                getter = probe.create_client(GetParameters, f"{service}/get_parameters")
                recovery = probe.create_client(Trigger, f"{service}/recover")
                assert setter.wait_for_service(timeout_sec=10)
                assert getter.wait_for_service(timeout_sec=10)
                assert recovery.wait_for_service(timeout_sec=10)
                reservation.close()  # The live receiver now owns the reserved endpoint.
                assert calibration.is_file()
                if fetch_calibration:
                    saved = calibration.read_bytes()
                    assert saved[:12] == b"SEYOND_CALIB"
                    assert struct.unpack_from("=IdIII", saved, 12) == (
                        1,
                        0.0,
                        10 + 192 * 256 * 4,
                        0,
                        0,
                    )
                    assert saved[36:] == bytes(10 + 192 * 256 * 4)
                clouds = []
                subscription = probe.create_subscription(
                    PointCloud2,
                    f"{namespace}/seyond_points",
                    clouds.append,
                    qos_profile_sensor_data,
                )
                recordings = []
                recording_subscription = probe.create_subscription(
                    NebulaPackets,
                    f"{namespace}/seyond_packets",
                    recordings.append,
                    qos_profile_sensor_data,
                )
                diagnostics = []
                monitor_diagnostics = {}

                def diagnostic(message):
                    for status in message.status:
                        if namespace in status.name and status.name.endswith("seyond_packets"):
                            diagnostics[:] = [status]
                        elif namespace in status.name:
                            monitor_diagnostics[status.name.rsplit(": ", 1)[-1]] = status

                diagnostic_subscription = probe.create_subscription(
                    DiagnosticArray, "/diagnostics", diagnostic, 10
                )

                def await_monitor(name, expected_level, expected_message):
                    monitor_diagnostics.pop(name, None)
                    deadline = time.monotonic() + 5
                    while time.monotonic() < deadline:
                        executor.spin_once(timeout_sec=0.02)
                        status = monitor_diagnostics.get(name)
                        if status is not None:
                            level = status.level
                            level = level[0] if isinstance(level, bytes) else int(level)
                            if level == expected_level and status.message == expected_message:
                                return status
                    raise AssertionError(f"Missing {name}: {monitor_diagnostics}")

                await_monitor("seyond_connection", 0, "sensor reachable")
                partial_monitor.set()
                partial = await_monitor("seyond_configuration", 1, "partial diagnostics")
                assert any("return_mode" in value.value for value in partial.values)
                partial_monitor.clear()
                await_monitor("seyond_configuration", 0, "configuration fetched")
                fail_monitor.set()
                await_monitor("seyond_connection", 2, "sensor unreachable")
                await_monitor("seyond_configuration", 1, "using cached data")
                fail_monitor.clear()
                await_monitor("seyond_connection", 0, "sensor reachable")
                block_monitor.set()
                assert monitor_blocked.wait(timeout=2)
                await_monitor("seyond_connection", 3, "diagnostics stale")
                release_monitor.set()
                block_monitor.clear()
                await_monitor("seyond_connection", 0, "sensor reachable")

                def change(settings):
                    request = SetParametersAtomically.Request()
                    request.parameters = [
                        Parameter(name, value=value).to_parameter_msg()
                        for name, value in settings.items()
                    ]
                    future = setter.call_async(request)
                    executor.spin_until_future_complete(future, timeout_sec=10)
                    assert future.done(), (tmp_path / "node.log").read_text()
                    return future.result().result

                baseline = recorded().count(
                    "set_network " + " ".join(sensor_ip.split(".")) + " 255 0 0 0 0 0 0 0"
                )
                assert baseline == 1
                assert not change({"frame_id": "invalid_batch", "frame_rate": 4.0}).successful
                assert change({"frame_id": "updated", "frame_rate": 10.0}).successful
                # Every model's rate goes to the one key the vendor SDK uses.
                assert "set_i_config motor galvo_framerate 10.000000" in recorded()
                # set_network is the whole operation; nothing commits it after.
                assert not any("save_config" in command for command in recorded())
                fail_time_sync.set()
                failed = change({"reflectance_mode": "Intensity", "time_sync": "PTP"})
                assert not failed.successful and "restart" in failed.reason
                assert (
                    "/command/?set_reflectance_mode=1" in recorded()
                )  # A partial write really occurred.
                assert not change({"frame_id": "must_not_resume"}).successful
                future = getter.call_async(
                    GetParameters.Request(names=["reflectance_mode", "frame_id"])
                )
                executor.spin_until_future_complete(future, timeout_sec=5)
                assert future.done()
                values = future.result().values
                assert [value.string_value for value in values] == [
                    "Reflectivity",
                    "updated",
                ]
                assert sum(command.startswith("set_network ") for command in recorded()) == baseline
                assert process.poll() is None

                def recover():
                    future = recovery.call_async(Trigger.Request())
                    executor.spin_until_future_complete(future, timeout_sec=10)
                    assert future.done(), (tmp_path / "node.log").read_text()
                    return future.result()

                assert not recover().success  # The device still rejects configuration.
                fail_time_sync.clear()
                timeout = recover()
                assert not timeout.success and "deadline" in timeout.message
                assert not change({"frame_id": "still_paused"}).successful
                block_restart.set()
                try:
                    restart_failure = recover()
                    assert not restart_failure.success
                    assert "UDP receiver restart failed" in restart_failure.message
                    assert not change({"frame_id": "must_remain_paused"}).successful
                finally:
                    block_restart.clear()
                    for blocker in restart_blockers:
                        blocker.close()
                    restart_blockers.clear()

                def traffic():
                    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
                        # The receiver only accepts the sensor's own address.
                        sender.bind((sensor_ip, 0))
                        while not traffic_stop.wait(0.01):
                            sender.sendto(
                                b"bad" if malformed.is_set() else D1_PACKET, ("127.0.0.1", port)
                            )

                sender_thread = threading.Thread(target=traffic)
                sender_thread.start()
                result = recover()
                assert result.success, result.message
                deadline = time.monotonic() + 3
                while not clouds and time.monotonic() < deadline:
                    executor.spin_once(timeout_sec=0.05)
                assert clouds and clouds[-1].header.frame_id == "updated"
                # Requests submitted together are serialized by the node's callback
                # group; each must independently validate a fresh restarted path.
                pending = [recovery.call_async(Trigger.Request()) for _ in range(2)]
                for future in pending:
                    executor.spin_until_future_complete(future, timeout_sec=10)
                    assert future.done(), (tmp_path / "node.log").read_text()
                    assert future.result().success, future.result().message
                assert change({"frame_id": "recovered"}).successful
                assert process.poll() is None  # No process/node replacement was needed.

                def await_diagnostic(level):
                    deadline = time.monotonic() + 5
                    while time.monotonic() < deadline:
                        executor.spin_once(timeout_sec=0.05)
                        if diagnostics:
                            value = diagnostics[-1].level
                            observed = value[0] if isinstance(value, bytes) else int(value)
                            if observed == level:
                                return diagnostics[-1]
                    raise AssertionError(f"No diagnostic level {level}: {diagnostics}")

                await_diagnostic(0)
                diagnostics.clear()
                malformed.set()
                status = await_diagnostic(2)
                assert "malformed" in status.message
                recordings.clear()
                with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as burst:
                    burst.bind((sensor_ip, 0))
                    for index in range(600):
                        burst.sendto(b"bad", ("127.0.0.1", port))
                        if index % 10 == 0:
                            time.sleep(0.001)
                deadline = time.monotonic() + 3
                while time.monotonic() < deadline and not any(
                    len(batch.packets) == 512 for batch in recordings
                ):
                    executor.spin_once(timeout_sec=0.02)
                bounded = [batch for batch in recordings if len(batch.packets) == 512]
                assert bounded, "Malformed traffic must flush at the recording buffer limit"
                assert all(bytes(packet.data) == b"bad" for packet in bounded[-1].packets)
                assert bounded[-1].header.frame_id == "recovered"
                assert bounded[-1].header.stamp == bounded[-1].packets[0].stamp
                malformed.clear()
                diagnostics.clear()
                await_diagnostic(0)  # Historical errors must not latch a healthy stream off.
                probe.destroy_subscription(subscription)
                probe.destroy_subscription(recording_subscription)
                probe.destroy_subscription(diagnostic_subscription)
        finally:
            release_monitor.set()
            for blocker in restart_blockers:
                blocker.close()
            traffic_stop.set()
            if sender_thread is not None:
                sender_thread.join(timeout=2)
            if process is not None:
                process.terminate()
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
            executor.shutdown()
            probe.destroy_node()
            rclpy.shutdown(context=context)
            for server in (http, tcp):
                server.shutdown()
                server.server_close()
            for worker in workers:
                worker.join(timeout=5)
