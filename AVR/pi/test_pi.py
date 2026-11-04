"""AVR Pi checks. Never commands PX4.

    python3 pi/test_pi.py            drivers, HTTP agent, generated rosbridge launcher
                                     (mocks: no sockets, drivers, sudo or ROS needed)
    python3 pi/test_pi.py --native   on the Pi with ROS sourced: also the DDS loopback
                                     and a read-only check of the live flight inputs
"""
import importlib.util
import io
import logging
import math
import shlex
import subprocess
import sys
import tempfile
import time
import types
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

HERE = Path(__file__).resolve().parent


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class PiHardware(unittest.TestCase):
    """Driver and HTTP failures must reach the laptop, never read as success."""

    def setUp(self):
        logger = logging.getLogger("pi-test")
        logger.addHandler(logging.NullHandler())
        logger.propagate = False
        self.modules = patch.dict(sys.modules, {
            "logsetup": types.SimpleNamespace(get_logger=lambda _: logger, LOG_PATH="test"),
            "config": types.SimpleNamespace(DEBUG_LOGGING=False, PI_AGENT_PORT=0),
        })
        self.modules.start()
        self.addCleanup(self.modules.stop)

    def test_missing_and_failed_drivers(self):
        mod = load("avr_hw", HERE / "hardware.py")
        hw = mod.LocalHardware.__new__(mod.LocalHardware)
        hw._ring, hw._gpio = None, {}
        with self.assertRaises(RuntimeError):
            hw.led_color("red")
        with patch.dict(sys.modules, {"gpiozero": None}):
            with self.assertRaises(RuntimeError):
                hw.gpio(21, True)
        hw._ring = Mock()
        hw._ring.show.side_effect = OSError("bus failed")
        with self.assertRaises(OSError):
            hw.led_color("red")
        with self.assertRaises(ValueError):
            hw.led_color("typo")
        # servos: no driver raises; a failed PCA9685 write must not fall back to raw GPIO PWM
        hw._servo_kit, hw._servos = None, {}
        hw._make_servo = Mock(return_value=None)
        with self.assertRaises(RuntimeError):
            hw.servo(1, 90)
        hw._servo_kit = types.SimpleNamespace(servo={})
        with self.assertRaises(KeyError):
            hw.servo(1, 90)
        self.assertEqual(hw._make_servo.call_count, 1, "failed PCA9685 must not switch physical outputs")
        for bad in ((7, 90), (0, 181), (0, "90")):
            with self.assertRaises(ValueError):
                hw.servo(*bad)

    def test_http_handler_reports_driver_failure(self):
        hardware = Mock()
        with patch.dict(sys.modules, {"hardware": types.SimpleNamespace(LocalHardware=lambda: hardware)}):
            agent = load("avr_agent", HERE / "pi_agent.py")
        for raw, fails, expected in ((b'{"cmd":"led","color":"red"}', True, 500),
                                     (b'{"cmd":"led","color":"red"}', False, 200),
                                     (b'[]', False, 400),
                                     (b'{"cmd":"gpio","pin":21,"state":"false"}', False, 400),
                                     (b'{"cmd":"servo","pin":0,"angle":"90"}', False, 400),
                                     (b'{"cmd":"servo","pin":0,"angle":130}', True, 500),
                                     (b'{"cmd":"servo","pin":0,"angle":130}', False, 200)):
            hardware.led_color.side_effect = OSError("no driver") if fails else None
            hardware.servo.side_effect = OSError("no PCA9685") if fails else None
            handler = agent.Handler.__new__(agent.Handler)
            handler.path, handler.client_address = "/hw", ("mock", 0)
            handler.headers = {"Content-Length": str(len(raw))}
            handler.rfile, handler.wfile = io.BytesIO(raw), io.BytesIO()
            handler.connection = Mock()
            handler.send_response, handler.end_headers = Mock(), Mock()
            handler.do_POST()
            handler.send_response.assert_called_once_with(expected)
        hardware.servo.assert_called_with(0, 130)


class RosbridgeLauncher(unittest.TestCase):
    """setup.sh's generated launcher keeps the whole overlay chain and refuses to start without it."""

    def test_overlay_chain_and_failures(self):
        setup = (HERE.parent / "setup.sh").read_text()
        start = setup.index("    # keep the full overlay chain")
        end = setup.index("    # a failed check leaves rosbridge down", start)
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "pi").mkdir()
            underlay = root / "underlay setup.bash"
            overlay = root / "overlay '$ setup.bash"
            underlay.write_text('export ROS_TEST_CHAIN=underlay\n')
            overlay.write_text('export ROS_TEST_CHAIN="$ROS_TEST_CHAIN:overlay"\n')
            generation = (
                'set -e\nsudo() { "$@"; }\n'
                f'ROOT={shlex.quote(directory)}\n'
                f'ROS_SETUP_FILES=({shlex.quote(str(underlay))} {shlex.quote(str(overlay))})\n'
                + setup[start:end]
            )
            subprocess.run(["/bin/bash", "-c", generation], check=True)
            launcher = root / "pi/run_rosbridge.sh"
            subprocess.run(["/bin/bash", "-n", str(launcher)], check=True)
            # stand-ins require the overlay before either dependency check succeeds
            for command in ("ros2", "python3"):
                stub = root / command
                stub.write_text(
                    '#!/bin/bash\n'
                    '[ "$ROS_TEST_CHAIN" = "underlay:overlay" ] || exit 21\n'
                    '[ "${ROS_TEST_FAIL:-}" != "$(basename "$0")" ] || exit 22\n'
                    'printf "%s\\n" "$*" >> "$ROS_TEST_LOG"\n'
                )
                stub.chmod(0o755)
            log = root / "commands"
            env = {"PATH": f"{root}:/usr/bin:/bin", "ROS_TEST_LOG": str(log)}
            result = subprocess.run(["/bin/bash", str(launcher), "--check"], env=env)
            self.assertEqual(result.returncode, 0)
            self.assertNotIn("launch", log.read_text())
            result = subprocess.run(["/bin/bash", str(launcher)], env=env)
            self.assertEqual(result.returncode, 0)
            self.assertIn("launch rosbridge_server", log.read_text())
            for failed in ("python3", "ros2"):
                log.write_text("")
                result = subprocess.run(["/bin/bash", str(launcher)], env={**env, "ROS_TEST_FAIL": failed})
                self.assertNotEqual(result.returncode, 0)
                self.assertNotIn("launch", log.read_text())
            overlay.unlink()
            result = subprocess.run(["/bin/bash", str(launcher)], env=env, capture_output=True)
            self.assertNotEqual(result.returncode, 0)


def native_check():
    """Native DDS loopback + read-only live topic check. Proves serialization and
    reports the live inputs the dashboard controller needs - not PX4 flight validation."""
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from px4_msgs.msg import (TrajectorySetpoint, OffboardControlMode, VehicleOdometry,
                              FailsafeFlags, VehicleControlMode, VehicleLandDetected,
                              VehicleStatus)
    from sensor_msgs.msg import CameraInfo, CompressedImage

    rclpy.init()
    node = rclpy.create_node('avr_flight_transport_check')
    received = {}
    live = {}
    arrivals = {}
    subscriptions = []
    point_pub = node.create_publisher(TrajectorySetpoint, '/avr/test/trajectory', 10)
    mode_pub = node.create_publisher(OffboardControlMode, '/avr/test/mode', 10)
    subscriptions.append(node.create_subscription(
        TrajectorySetpoint, '/avr/test/trajectory', lambda m: received.update(point=m), 10))
    subscriptions.append(node.create_subscription(
        OffboardControlMode, '/avr/test/mode', lambda m: received.update(mode=m), 10))
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE)
    topics = {
        'odometry': (VehicleOdometry, '/fmu/out/vehicle_odometry'),
        'failsafe': (FailsafeFlags, '/fmu/out/failsafe_flags'),
        'control': (VehicleControlMode, '/fmu/out/vehicle_control_mode'),
        'landed': (VehicleLandDetected, '/fmu/out/vehicle_land_detected'),
        'status': (VehicleStatus, '/fmu/out/vehicle_status'),
        'status_v1': (VehicleStatus, '/fmu/out/vehicle_status_v1'),
        'camera_info': (CameraInfo, '/cam0/camera_info'),
        'camera': (CompressedImage, '/cam0/image_raw/compressed'),
    }
    for name, (message_type, topic) in topics.items():
        def receive(message, key=name):
            live[key] = message
            arrivals[key] = time.monotonic()
        subscriptions.append(node.create_subscription(
            message_type, topic, receive, qos))
    message = TrajectorySetpoint()
    message.position = [math.nan, math.nan, -1.0]
    message.velocity = [0.1, -0.1, math.nan]
    message.acceleration = [math.nan, math.nan, math.nan]
    message.yaw = math.nan
    message.yawspeed = 0.0
    mode = OffboardControlMode()
    mode.position = True
    try:
        deadline = time.monotonic()+5
        while time.monotonic() < deadline:
            message.timestamp = mode.timestamp = node.get_clock().now().nanoseconds//1000
            point_pub.publish(message)
            mode_pub.publish(mode)
            rclpy.spin_once(node, timeout_sec=0.1)
        assert len(received) == 2, 'DDS loopback timed out'
        point = received['point']
        assert math.isnan(point.position[0]) and math.isnan(point.position[1])
        assert point.position[2] == -1.0 and math.isnan(point.velocity[2])
        assert abs(point.velocity[0]-.1) < 1e-6 and abs(point.velocity[1]+.1) < 1e-6
        assert all(math.isnan(v) for v in point.acceleration)
        assert received['mode'].position and not received['mode'].attitude
        print('PASS: native DDS setpoint and NaN loopback (not a PX4 flight validation)')
        for name, (_, topic) in topics.items():
            sample = live.get(name)
            fields = [] if sample is None else list(sample.get_fields_and_field_types())
            print(('PASS' if sample is not None else 'BLOCK')+f': native {topic} fields={fields}')
        for topic in ('/fmu/in/offboard_control_mode', '/fmu/in/trajectory_setpoint'):
            publishers = node.get_publishers_info_by_topic(topic)
            names = sorted((p.node_namespace.rstrip('/')+'/'+p.node_name).replace('//', '/') for p in publishers)
            print(f'INFO: publishers {topic}={names}')
        missing = [name for name in ('odometry', 'failsafe', 'control', 'landed', 'camera', 'camera_info')
                   if name not in live]
        if 'status' not in live and 'status_v1' not in live:
            missing.append('status or status_v1')
        assert not missing, 'flight inputs missing: '+', '.join(missing)
        now = node.get_clock().now().nanoseconds / 1e9
        for name in ('odometry', 'failsafe', 'control', 'landed', 'camera'):
            sample = live[name]
            stamp = (sample.header.stamp.sec + sample.header.stamp.nanosec / 1e9) if hasattr(sample, 'header') else getattr(sample, 'timestamp_sample', sample.timestamp) / 1e6
            age = now - stamp
            assert 0 <= age <= 1.0, f'{name} source age {age:.3f}s: stale or wrong clock (check UXRCE_DDS_SYNCT)'
            assert time.monotonic() - arrivals[name] <= 1.0, f'{name} stopped publishing'
        odometry = live['odometry']
        assert odometry.pose_frame == 1 and odometry.velocity_frame == 1, 'odometry must use NED pose and velocity'
        assert all(math.isfinite(v) for v in (*odometry.position, *odometry.velocity, *odometry.q, *odometry.angular_velocity)), 'nonfinite odometry'
        camera = live['camera_info']
        assert camera.width > 0 and camera.height > 0 and camera.k[0] > 0 and camera.k[4] > 0, 'camera calibration missing'
        print('PASS: required native inputs, source ages and basic frames/calibration (not flight authorization)')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    result = unittest.TextTestRunner(verbosity=1).run(unittest.TestSuite(
        unittest.defaultTestLoader.loadTestsFromTestCase(case) for case in (PiHardware, RosbridgeLauncher)))
    if not result.wasSuccessful():
        raise SystemExit(1)
    if "--native" in sys.argv:
        native_check()
    else:
        print("SKIP: native DDS loopback (rerun on the Pi with --native)")
