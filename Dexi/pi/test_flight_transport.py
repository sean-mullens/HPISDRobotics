"""Native DDS loopback check on private /dexi/test topics; never commands PX4.

Run on the Pi with the same ROS overlay as flight_owner.py. This verifies
serialization only. Installed-firmware SITL and controller-loss checks remain
required before setting the validation flags in config.py.
"""
import math
import time

import rclpy
from px4_msgs.msg import TrajectorySetpoint, OffboardControlMode
from stability import Stability

rclpy.init()
node = rclpy.create_node('dexi_flight_transport_check')
received = {}
point_pub = node.create_publisher(TrajectorySetpoint, '/dexi/test/trajectory', 10)
mode_pub = node.create_publisher(OffboardControlMode, '/dexi/test/mode', 10)
node.create_subscription(TrajectorySetpoint, '/dexi/test/trajectory', lambda m: received.update(point=m), 10)
node.create_subscription(OffboardControlMode, '/dexi/test/mode', lambda m: received.update(mode=m), 10)
core = Stability()
core.state, core.z_hold, core.velocity = 'center', -1.0, (0.1, -0.1)
message = TrajectorySetpoint()
for key, value in core.setpoint().items(): setattr(message, key, value)
mode = OffboardControlMode()
mode.position = True
try:
    deadline = time.monotonic()+5
    while len(received) < 2 and time.monotonic() < deadline:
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
finally:
    node.destroy_node()
    rclpy.shutdown()
