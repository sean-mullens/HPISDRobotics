"""Native DDS loopback + read-only live topic check; never commands PX4.

Run on the Pi with the DEXI ROS overlay sourced. This verifies serialization
and reports the live inputs used by the dashboard controller.
"""
import math
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from px4_msgs.msg import (TrajectorySetpoint, OffboardControlMode, VehicleOdometry,
                          FailsafeFlags, VehicleControlMode, VehicleLandDetected,
                          VehicleStatus)
from sensor_msgs.msg import CameraInfo, CompressedImage

rclpy.init()
node = rclpy.create_node('dexi_flight_transport_check')
received = {}
live = {}
subscriptions = []
point_pub = node.create_publisher(TrajectorySetpoint, '/dexi/test/trajectory', 10)
mode_pub = node.create_publisher(OffboardControlMode, '/dexi/test/mode', 10)
subscriptions.append(node.create_subscription(
    TrajectorySetpoint, '/dexi/test/trajectory', lambda m: received.update(point=m), 10))
subscriptions.append(node.create_subscription(
    OffboardControlMode, '/dexi/test/mode', lambda m: received.update(mode=m), 10))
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
    subscriptions.append(node.create_subscription(
        message_type, topic, lambda message, key=name: live.update({key: message}), qos))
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
    missing = [name for name in ('odometry', 'failsafe', 'control', 'camera')
               if name not in live]
    assert not missing, 'flight inputs missing: '+', '.join(missing)
finally:
    node.destroy_node()
    rclpy.shutdown()
