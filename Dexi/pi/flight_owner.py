"""Native Pi flight owner: local camera feedback, expiring laptop lease, PX4.

Run with the Pi ROS/px4_msgs environment sourced. Does not arm on startup.
The HTTP thread only queues intent under a lock; the ROS timer owns flight.
Camera decoding runs separately so it cannot hold up the watchdog.
"""
import hmac
import json
import math
import sys
import threading
import time
import uuid
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from config import FLIGHT_PORT, FLIGHT_TOKEN, STABILITY, ENABLE_PX4
from stability import Stability, euler, rotate, sample_pose


def marker_offset(points, matrix, distortion, size, mounting, offset):
    """Metric tag vector in body FRD; ambiguous or inaccurate poses are rejected."""
    import cv2
    import numpy as np
    s = float(size)/2
    square = np.array([[-s,s,0], [s,s,0], [s,-s,0], [-s,-s,0]], dtype=np.float64)
    ok, rotations, translations, errors = cv2.solvePnPGeneric(
        square, points, matrix, distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    solutions = sorted(zip(errors.flatten(), rotations, translations), key=lambda x: x[0])
    error, _, translation = solutions[0]
    if not math.isfinite(error) or error > 2.0 or not 0.15 <= translation[2, 0] <= 3.0:
        return None
    if len(solutions) > 1 and solutions[1][0] < error+0.5 and np.linalg.norm(solutions[1][2]-translation) > 0.05:
        return None
    body = rotate(mounting, translation.flatten())
    if len(offset) != 3 or not all(math.isfinite(v) and abs(v) < 0.5 for v in offset):
        raise ValueError('invalid camera mounting offset')
    body = [body[i]+offset[i] for i in range(3)]
    return body if 0.10 <= body[2] <= 3.0 else None


def main():
    import cv2
    import numpy as np
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from sensor_msgs.msg import CompressedImage, CameraInfo
    import px4_msgs.msg as px4

    class Owner(Node):
        def __init__(self):
            super().__init__('dexi_stability_owner')
            self.lock = threading.RLock()
            self.core = Stability(STABILITY.get('control', {}))
            self.history = deque(maxlen=200)
            self.pose = None
            self.flags = self.mode = self.landed = self.nav = None
            self.camera = self.frame = None
            self.camera_error = 'waiting for calibrated camera'
            self.last_frame = 0.0
            self.owner_clear = False
            self.owner_conflicts = []
            self.graph_at = 0.0
            self.state_reported = ''
            self.stop_worker = threading.Event()
            self.boot = uuid.uuid4().hex
            self.ticket, self.ticket_until = uuid.uuid4().hex, time.monotonic()+2.0
            self.requests = deque(maxlen=128)
            self.pending_kill = False
            qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE)
            self.pub_mode = self.create_publisher(px4.OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
            self.pub_setpoint = self.create_publisher(px4.TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10)
            self.pub_command = self.create_publisher(px4.VehicleCommand, '/fmu/in/vehicle_command', 10)
            self.create_subscription(px4.VehicleOdometry, '/fmu/out/vehicle_odometry', self.odometry, qos)
            self.create_subscription(px4.FailsafeFlags, '/fmu/out/failsafe_flags', lambda m: self.save('flags', m), qos)
            self.create_subscription(px4.VehicleControlMode, '/fmu/out/vehicle_control_mode', lambda m: self.save('mode', m), qos)
            self.create_subscription(px4.VehicleLandDetected, '/fmu/out/vehicle_land_detected', lambda m: self.save('landed', m), qos)
            self.create_subscription(px4.VehicleStatus, '/fmu/out/vehicle_status', lambda m: self.save('nav', m), qos)
            # This DEXI advertises both topic names with px4_msgs/VehicleStatus.
            self.create_subscription(px4.VehicleStatus, '/fmu/out/vehicle_status_v1', lambda m: self.save('nav', m), qos)
            self.create_subscription(CameraInfo, '/cam0/camera_info', self.info, qos)
            self.create_subscription(CompressedImage, '/cam0/image_raw/compressed', self.image, qos)
            self.create_timer(0.05, self.tick)
            self.create_timer(0.25, self.graph)
            self.worker = threading.Thread(target=self.vision, daemon=True)
            self.worker.start()

        def ros_time(self):
            return self.get_clock().now().nanoseconds / 1e9

        def save(self, key, message):
            if not -0.02 <= self.ros_time()-message.timestamp/1e6 <= 0.30:
                return
            with self.lock:
                previous = getattr(self, key)
                if previous and message.timestamp <= previous[1].timestamp:
                    return
                setattr(self, key, (time.monotonic(), message))

        def odometry(self, message):
            stamp = message.timestamp_sample/1e6
            now = time.monotonic()
            q, p, v, rates = map(list, (message.q, message.position, message.velocity, message.angular_velocity))
            if (message.pose_frame != 1 or message.velocity_frame != 1
                    or not all(math.isfinite(x) for x in q+p+v+rates)
                    or not 0.95 < sum(x*x for x in q) < 1.05
                    or not -0.02 <= self.ros_time()-stamp <= 0.15):
                return
            norm = math.sqrt(sum(x*x for x in q))
            with self.lock:
                if self.history and stamp <= self.history[-1]['stamp']:
                    return
                self.pose = dict(q=[x/norm for x in q], p=p, v=v, rates=rates,
                                 reset=message.reset_counter, received=now, stamp=stamp)
                self.history.append(dict(self.pose))

        def info(self, message):
            with self.lock:
                self.camera = message

        def image(self, message):
            stamp = message.header.stamp.sec+message.header.stamp.nanosec/1e9
            with self.lock:
                if stamp > self.last_frame:
                    self.frame = (stamp, bytes(message.data))

        def graph(self):
            clear = True
            conflicts = []
            for topic in ('/fmu/in/offboard_control_mode', '/fmu/in/trajectory_setpoint'):
                publishers = self.get_publishers_info_by_topic(topic)
                # two identically named nodes are still two owners
                if (len(publishers) != 1 or publishers[0].node_name != self.get_name()
                        or publishers[0].node_namespace != self.get_namespace()):
                    clear = False
                for publisher in publishers:
                    if publisher.node_name == self.get_name() and publisher.node_namespace == self.get_namespace():
                        continue
                    conflicts.append((publisher.node_namespace.rstrip('/')+'/'+publisher.node_name).replace('//', '/'))
            with self.lock:
                self.owner_clear, self.owner_conflicts = clear, sorted(set(conflicts))
                self.graph_at = time.monotonic()

        def snapshot(self, now):
            samples = (self.flags, self.mode, self.landed, self.nav)
            if not self.pose or any(not s or now-s[0] > self.core.cfg['state_age'] for s in samples):
                return None
            pose = dict(self.pose)
            pose.update(armed=self.mode[1].flag_armed, offboard=self.mode[1].flag_control_offboard_enabled,
                        landed=self.landed[1].landed, nav=self.nav[1].nav_state)
            return pose

        def healthy(self, now):
            flags = self.flags[1] if self.flags else None
            return bool(flags and not flags.local_position_invalid and not flags.local_velocity_invalid
                        and not flags.local_altitude_invalid and not flags.attitude_invalid
                        and not flags.angular_velocity_invalid and self.owner_clear and now-self.graph_at < 0.6)

        def blockers(self, now):
            reasons = []
            if not ENABLE_PX4:
                reasons.append('flight controls disabled')
            for field, label in (('camera_calibrated', 'camera calibration'),
                                 ('transport_validated', 'PX4 SITL/transport check'),
                                 ('fallback_validated', 'PX4 controller-loss check')):
                if not STABILITY.get(field):
                    reasons.append(label+' unverified')
            if not STABILITY.get('tag_size_m') or not STABILITY.get('camera_to_body_q'):
                reasons.append('tag size / camera mounting not configured')
            if not FLIGHT_TOKEN:
                reasons.append('flight token not configured')
            if not self.snapshot(now) or now-self.pose['received'] > 0.3:
                reasons.append('fresh NED pose, mode, nav and landed telemetry required')
            flags = self.flags[1] if self.flags else None
            if not flags or any((flags.local_position_invalid, flags.local_velocity_invalid,
                                 flags.local_altitude_invalid, flags.attitude_invalid,
                                 flags.angular_velocity_invalid)):
                reasons.append('estimator health flags invalid')
            if now-self.graph_at >= 0.6:
                reasons.append('Offboard publisher discovery stale')
            elif not self.owner_clear:
                detail = ', '.join(self.owner_conflicts) or 'unknown publisher'
                reasons.append('competing Offboard publisher: '+detail)
            if self.camera_error:
                reasons.append(self.camera_error)
            if now-getattr(self, 'vision_at', 0.0) > 0.5:
                reasons.append('camera capture clock / processing stale')
            return reasons

        def command(self, body):
            now = time.monotonic()
            action = body.get('action')
            with self.lock:
                if body.get('boot') != self.boot:
                    raise ValueError('owner restarted; refresh status')
                if action != 'lease':
                    request_id = body.get('request_id')
                    if not isinstance(request_id, str) or len(request_id) != 32 or request_id in self.requests:
                        raise ValueError('missing or replayed command identifier')
                    self.requests.append(request_id)
                if action == 'prepare':
                    return {'blockers': self.blockers(now)}
                if action == 'tune':
                    pose = self.snapshot(now)
                    if self.core.active or not pose or pose['armed'] or not pose['landed']:
                        raise ValueError('tuning requires confirmed disarmed/landed state')
                    keys = {'height': 'height', 'route_speed': 'speed', 'tag0_distance': 'first_distance'}
                    key = keys.get(body.get('key'))
                    if not key:
                        raise ValueError('unsupported onboard tuning key')
                    values = dict(self.core.cfg)
                    values[key] = float(body.get('value'))
                    checked = Stability(values)
                    self.core.cfg = checked.cfg
                    return {}
                if action in ('arm', 'takeoff', 'route') and not self.core.active:
                    if body.get('ticket') != self.ticket or now > self.ticket_until:
                        raise ValueError('flight-start ticket expired; refresh status')
                    self.ticket, self.ticket_until = uuid.uuid4().hex, now+2.0
                    blockers = self.blockers(now)
                    if blockers:
                        raise ValueError('; '.join(blockers))
                    self.core.start(now, self.snapshot(now), uuid.uuid4().hex, 0,
                                    route=action == 'route', takeoff=action != 'arm')
                    return {'session': self.core.session}
                if action == 'kill':
                    self.core.cancel(now)
                    self.pending_kill = True
                    return {}
                if action == 'land':
                    self.core.land(now)
                    return {}
                if action == 'disarm':
                    self.core.disarm(now, self.snapshot(now))
                    return {}
                session = body.get('session')
                if not session or session != self.core.session:
                    raise ValueError('no matching flight session')
                if action == 'lease':
                    seq = body.get('sequence')
                    if type(seq) is not int or not self.core.renew(now, session, seq):
                        raise ValueError('expired or replayed lease')
                elif action == 'takeoff':
                    self.core.takeoff(now)
                elif action == 'move':
                    self.core.nudge(now, body.get('direction'))
                elif action == 'route' and self.core.state in ('armed_hold', 'hold'):
                    self.core.route_requested = True
                    self.core.hold_offset = (0.0, 0.0)
                    if self.core.state == 'armed_hold':
                        self.core.takeoff(now)
                    else:
                        self.core.center_started = now
                        self.core.transition('center', now)
                elif action == 'stop':
                    self.core.stop_route(now)
                else:
                    raise ValueError('unsupported command while flight session is active')
                return {}

        def status(self):
            with self.lock:
                now = time.monotonic()
                if now > self.ticket_until:
                    self.ticket, self.ticket_until = uuid.uuid4().hex, now+2.0
                pose = self.snapshot(now)
                return dict(boot=self.boot, ticket=self.ticket, state=self.core.state, reason=self.core.reason,
                            blockers=self.blockers(now), target=self.core.target,
                            completed=list(self.core.completed), velocity=self.core.velocity,
                            tag_error=self.core.observation['error'] if self.core._fresh_tag(now) else None,
                            tag_age=now-self.core.observation['stamp'] if self.core.observation else None,
                            attitude=[math.degrees(a) for a in euler(pose['q'])] if pose else None,
                            armed=pose['armed'] if pose else None, position=pose['p'] if pose else None,
                            height=self.core.cfg['height'], speed=self.core.cfg['speed'],
                            first_distance=self.core.cfg['first_distance'])

        def send_command(self, command, fields):
            message = px4.VehicleCommand()
            message.timestamp = int(self.ros_time()*1e6)
            message.command = command
            message.target_system = message.target_component = message.source_system = 1
            message.source_component = 191
            message.from_external = True
            for key, value in fields.items():
                setattr(message, key, float(value))
            self.pub_command.publish(message)

        def tick(self):
            with self.lock:
                now = time.monotonic()
                pose = self.snapshot(now)
                point = self.core.tick(now, pose, self.healthy(now))
                if self.pending_kill:
                    self.send_command(400, {'param1': 0.0, 'param2': 21196.0})
                    self.pending_kill = False
                for command, fields in self.core.pending:
                    self.send_command(command, fields)
                self.core.pending.clear()
                if point is not None and self.owner_clear and now-self.graph_at < 0.6:
                    mode = px4.OffboardControlMode()
                    mode.timestamp = int(self.ros_time()*1e6)
                    mode.position = True  # z position; NaN x/y selects velocity per axis
                    self.pub_mode.publish(mode)
                    message = px4.TrajectorySetpoint()
                    message.timestamp = mode.timestamp
                    for field, value in point.items():
                        setattr(message, field, value)
                    self.pub_setpoint.publish(message)
                if self.core.state != self.state_reported:
                    self.get_logger().info(f'{self.core.state}: {self.core.reason}')
                    self.state_reported = self.core.state
                if self.core.active and now-getattr(self, 'logged_at', 0) >= 1.0:
                    self.logged_at = now
                    angles = [round(math.degrees(v), 1) for v in euler(pose['q'])] if pose else None
                    self.get_logger().info(f'flight state={self.core.state} tag={self.core.target} '
                                           f'error={self.core.observation} rpy={angles} '
                                           f'velocity={self.core.velocity} owner_clear={self.owner_clear}')

        def vision(self):
            dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
            detector = cv2.aruco.ArucoDetector(dictionary).detectMarkers if hasattr(cv2.aruco, 'ArucoDetector') else lambda gray: cv2.aruco.detectMarkers(gray, dictionary)
            while not self.stop_worker.wait(0.05):
                try:
                    self.process_image(detector)
                except Exception as exc:
                    with self.lock:
                        self.camera_error = 'vision: '+str(exc)

        def process_image(self, detector):
            with self.lock:
                frame, self.frame = self.frame, None
                info, history, pose = self.camera, list(self.history), self.pose
                target = self.core.target
            if not frame or not info or not pose:
                return
            stamp, data = frame
            age = self.ros_time()-stamp
            if not 0 <= age <= self.core.cfg['capture_age']:
                raise ValueError('capture timestamp outside age budget')
            with self.lock:
                self.last_frame = max(self.last_frame, stamp)
            sample = sample_pose(history, stamp)
            if sample is None or sample['reset'] != pose['reset']:
                raise ValueError('no matching capture-time pose')
            mounting = STABILITY.get('camera_to_body_q')
            size = STABILITY.get('tag_size_m')
            if not mounting or not size:
                raise ValueError('camera mounting and tag size required')
            if (len(mounting) != 4 or not all(math.isfinite(v) for v in mounting)
                    or abs(sum(x*x for x in mounting)-1) > 0.01 or not 0.03 <= float(size) <= 1.0):
                raise ValueError('camera mounting must be a unit quaternion')
            gray = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
            if gray is None or gray.shape != (info.height, info.width):
                raise ValueError('camera calibration resolution mismatch')
            if info.distortion_model not in ('plumb_bob', 'rational_polynomial'):
                raise ValueError('unsupported camera distortion model')
            matrix, distortion = np.array(info.k).reshape(3, 3), np.array(info.d)
            if not np.isfinite(matrix).all() or not np.isfinite(distortion).all() or matrix[0, 0] <= 0 or matrix[1, 1] <= 0:
                raise ValueError('camera intrinsics missing')
            corners, ids, _ = detector(gray)
            with self.lock:
                self.camera_error = ''
                self.vision_at = time.monotonic()
            if ids is None or list(ids.flatten()).count(target) != 1:
                return
            points = corners[list(ids.flatten()).index(target)].reshape(4, 2).astype(np.float64)
            offset = STABILITY.get('camera_offset_body', [0.0, 0.0, 0.0])
            body = marker_offset(points, matrix, distortion, size, mounting, offset)
            if body is None:
                return
            world = rotate(sample['q'], body)
            # Tag pose supplies metric distance to its own surface; no floor-range/local-z substitution.
            with self.lock:
                current = self.pose
                if not current or current['reset'] != sample['reset']:
                    return
                corrected = [world[i]-(current['p'][i]-sample['p'][i]) for i in range(2)]
                age = self.ros_time()-stamp
                now = time.monotonic()
                if target == self.core.target:
                    self.core.observe(target, corrected, now-age, now)

    rclpy.init()
    owner = Owner()

    class Handler(BaseHTTPRequestHandler):
        def respond(self, code, body):
            data = json.dumps(body, allow_nan=False).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def authorized(self):
            return bool(FLIGHT_TOKEN) and hmac.compare_digest(self.headers.get('Authorization', ''), 'Bearer '+FLIGHT_TOKEN)

        def do_GET(self):
            if self.path != '/status':
                return self.respond(404, {'error': 'not found'})
            # status has no token or renewable session identifier
            self.respond(200, owner.status())

        def do_POST(self):
            if self.path != '/command' or not self.authorized():
                return self.respond(403, {'error': 'flight authorization required'})
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 < length <= 4096:
                    raise ValueError('invalid body length')
                self.connection.settimeout(1.0)
                body = json.loads(self.rfile.read(length))
                if not isinstance(body, dict):
                    raise ValueError('JSON object required')
                result = owner.command(body)
                self.respond(200, result)
            except (ValueError, TypeError, TimeoutError) as exc:
                self.respond(409, {'error': str(exc)})

        def log_message(self, *_):
            pass

    server = ThreadingHTTPServer(('0.0.0.0', FLIGHT_PORT), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        rclpy.spin(owner)
    finally:
        owner.stop_worker.set()
        server.shutdown()
        owner.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
