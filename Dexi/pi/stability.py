"""Flight state machine shared by the Pi owner and deterministic flight tests.

Explicit start -> prestream -> arm -> offboard -> climb -> acquire/center/settle.
One tick owns all commands. Lost observations brake; expired leases land.
No ROS, HTTP, camera, or wall clock dependencies here.
"""
import math

DEFAULTS = {
    'height': 1.0, 'launch_tag': 7, 'route': list(range(7)),
    'first_distance': 1.5, 'spacing': 59 * 0.0254,
    'speed': 0.20, 'accel': 0.30, 'kp': 0.6, 'kd': 0.25,
    'deadband': 0.02, 'center_in': 0.10, 'center_out': 0.15,
    'settle_s': 1.0, 'settle_speed': 0.10, 'yaw_tol': math.radians(5),
    'rate_tol': math.radians(8), 'tilt_limit': math.radians(20),
    'lease_s': 1.0, 'telemetry_age': 0.30, 'state_age': 1.5, 'vision_age': 0.35, 'capture_age': 0.25,
    'prestream_s': 1.2, 'command_s': 3.0, 'climb_s': 10.0,
    'acquire_s': 5.0, 'center_s': 15.0, 'brake_s': 1.5,
    'corridor': 0.40, 'distance_extra': 0.35, 'drift_rate': 0.02,
    'margin': 0.08, 'search_radius': 0.0, 'search_s': 3.0, 'search_region': None,
}
NAV_OFFBOARD = 14
NAV_LAND = 18


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def limit(vector, maximum):
    norm = math.hypot(*vector)
    return tuple(v * min(1.0, maximum / norm) for v in vector) if norm else (0.0, 0.0)


def rotate(q, v):
    w, x, y, z = q
    return (
        (1-2*(y*y+z*z))*v[0] + 2*(x*y-z*w)*v[1] + 2*(x*z+y*w)*v[2],
        2*(x*y+z*w)*v[0] + (1-2*(x*x+z*z))*v[1] + 2*(y*z-x*w)*v[2],
        2*(x*z-y*w)*v[0] + 2*(y*z+x*w)*v[1] + (1-2*(x*x+y*y))*v[2],
    )


def euler(q):
    w, x, y, z = q
    return (math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)),
            math.asin(max(-1.0, min(1.0, 2*(w*y-z*x)))),
            math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))


def sample_pose(history, stamp, skew=0.06):
    """Bracket capture time; SLERP attitude, interpolate position. No extrapolation."""
    for a, b in zip(history, list(history)[1:]):
        if not a['stamp'] <= stamp <= b['stamp']:
            continue
        if max(stamp-a['stamp'], b['stamp']-stamp) > skew or a['reset'] != b['reset']:
            return None
        t = (stamp-a['stamp']) / max(1e-9, b['stamp']-a['stamp'])
        qa, qb = a['q'], b['q']
        dot = sum(x*y for x, y in zip(qa, qb))
        if dot < 0:
            qb, dot = [-v for v in qb], -dot
        if dot > 0.9995:
            q = [(1-t)*x+t*y for x, y in zip(qa, qb)]
        else:
            angle = math.acos(min(1.0, dot))
            q = [(math.sin((1-t)*angle)*x+math.sin(t*angle)*y)/math.sin(angle)
                 for x, y in zip(qa, qb)]
        norm = math.sqrt(sum(v*v for v in q))
        return {'q': [v/norm for v in q], 'reset': a['reset'],
                'p': [(1-t)*x+t*y for x, y in zip(a['p'], b['p'])]}
    return None


class Stability:
    def __init__(self, settings=None):
        self.cfg = dict(DEFAULTS, **(settings or {}))
        if set(self.cfg)-set(DEFAULTS):
            raise ValueError('unknown stability setting')
        for key, default in DEFAULTS.items():
            if isinstance(default, (int, float)):
                value = self.cfg[key]
                if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
                    raise ValueError('invalid stability setting: '+key)
                if default > 0 and key not in ('launch_tag', 'search_radius', 'drift_rate') and value == 0:
                    raise ValueError('zero stability setting: '+key)
        if not 0.2 <= self.cfg['height'] <= 1.5 or not 0.05 <= self.cfg['speed'] <= 0.5:
            raise ValueError('height or speed outside validated configuration range')
        route = self.cfg['route']
        if (not isinstance(route, list) or not route or len(set(route)) != len(route)
                or any(type(v) is not int or not 0 <= v <= 586 for v in route)
                or type(self.cfg['launch_tag']) is not int or not 0 <= self.cfg['launch_tag'] <= 586
                or self.cfg['launch_tag'] in route):
            raise ValueError('distinct launch and route AprilTag IDs required')
        if not self.cfg['deadband'] < self.cfg['center_in'] < self.cfg['center_out']:
            raise ValueError('centering tolerances must be ordered')
        region = self.cfg['search_region']
        if self.cfg['search_radius'] > 0 and (not isinstance(region, (list, tuple)) or len(region) != 3
                or not all(type(v) in (int, float) and math.isfinite(v) for v in region)
                or region[2] <= self.cfg['search_radius']):
            raise ValueError('search requires a measured clear region [forward, right, radius] from launch')
        self.state, self.reason = 'idle', 'not started'
        self.pose = None
        self.observation = None
        self.last_observation = None
        self.visual_speed = None
        self.hits = 0
        self.completed = []
        self.velocity = (0.0, 0.0)
        self.entered = self.last_tick = self.lease_until = 0.0
        self.sequence = -1
        self.session = None
        self.settle_since = None
        self.pending = []
        self.target = self.cfg['launch_tag']
        self.z_hold = self.yaw_hold = 0.0
        self.anchor = (0.0, 0.0)
        self.segment_distance = self.segment_started = 0.0
        self.center_started = 0.0
        self.reset = None
        self.route_requested = False
        self.hold_offset = (0.0, 0.0)
        self.route_index = -1
        self.offboard_seen = False
        self.recovering = False

    @property
    def active(self):
        return self.state not in ('idle', 'done', 'manual', 'fallback')

    def transition(self, state, now, reason=''):
        self.state, self.entered, self.reason = state, now, reason
        self.settle_since = None

    def start(self, now, pose, session, sequence, route=False, takeoff=True):
        if self.active or pose['armed'] or not pose['landed']:
            raise ValueError('start requires a disarmed, landed vehicle')
        self.pose = pose
        self.anchor = tuple(pose['p'][:2])
        self.launch_anchor = self.anchor
        self.z_hold, self.yaw_hold = pose['p'][2], euler(pose['q'])[2]
        self.reset = pose['reset']
        self.session, self.sequence = session, sequence
        self.lease_until = now + self.cfg['lease_s']
        self.target = self.cfg['launch_tag']
        self.completed, self.pending = [], []
        self.observation = self.last_observation = self.visual_speed = None
        self.hits, self.route_index = 0, -1
        self.hold_offset = (0.0, 0.0)
        self.route_requested, self.offboard_seen = route, False
        self.recovering = False
        self.auto_takeoff = takeoff
        self.velocity, self.last_tick = (0.0, 0.0), now
        self.transition('prestream', now)

    def renew(self, now, session, sequence):
        if (not self.active or session != self.session or sequence <= self.sequence
                or now >= self.lease_until or self.state == 'land'):
            return False
        self.sequence, self.lease_until = sequence, now + self.cfg['lease_s']
        return True

    def observe(self, tag, error, stamp, now):
        if tag != self.target or not all(math.isfinite(x) for x in (*error, stamp)):
            return False
        if not 0 <= now-stamp <= self.cfg['capture_age']:
            return False
        previous = self.last_observation
        if previous and stamp <= previous['stamp']:
            return False
        filtered = self.visual_speed
        self.visual_speed = None
        if previous and stamp-previous['stamp'] <= self.cfg['vision_age']:
            dt = stamp-previous['stamp']
            measured = tuple(-(error[i]-previous['error'][i])/dt for i in range(2))
            alpha = dt/(0.15+dt)
            self.visual_speed = tuple((1-alpha)*filtered[i]+alpha*measured[i] for i in range(2)) if filtered else measured
            self.hits += 1
        else:
            self.hits = 1
        self.observation = self.last_observation = {'error': tuple(error), 'stamp': stamp}
        return True

    def land(self, now, reason='land requested'):
        if self.state == 'land':
            return
        self.velocity = (0.0, 0.0)
        self.pending = [(21, {})]
        self.transition('land', now, reason)

    def disarm(self, now, pose):
        if not pose or not pose['landed']:
            raise ValueError('disarm requires confirmed landed state')
        self.pending = [(400, {'param1': 0.0})]
        self.transition('disarming', now)

    def cancel(self, now):
        self.pending = []
        self.velocity = (0.0, 0.0)
        self.session = None
        self.transition('manual', now, 'pilot took control')

    def stop_route(self, now):
        self.route_requested = False
        self.transition('brake', now, 'route stopped')

    def takeoff(self, now):
        if self.state != 'armed_hold':
            raise ValueError('arm and wait for armed hold first')
        self.z_hold -= self.cfg['height']
        self.transition('takeoff', now)

    def nudge(self, now, direction):
        if self.state != 'hold' or self.route_requested:
            raise ValueError('nudge requires a settled manual tag hold')
        moves = {'forward': (0.1, 0.0), 'backward': (-0.1, 0.0),
                 'left': (0.0, -0.1), 'right': (0.0, 0.1)}
        if direction in moves:
            fwd, right = moves[direction]
            cy, sy = math.cos(self.yaw_hold), math.sin(self.yaw_hold)
            self.hold_offset = limit((self.hold_offset[0]+fwd*cy-right*sy,
                                      self.hold_offset[1]+fwd*sy+right*cy), 0.25)
        elif direction in ('up', 'down'):
            change = 0.05 if direction == 'up' else -0.05
            height = self.cfg['height']+change
            if not 0.2 <= height <= 1.5:
                raise ValueError('height limit reached')
            self.cfg['height'], self.z_hold = height, self.z_hold-change
        else:
            raise ValueError('unknown nudge direction')
        self.center_started = now
        self.transition('center', now, 'nudge '+direction)

    def _fresh_tag(self, now):
        return self.observation and 0 <= now-self.observation['stamp'] <= self.cfg['vision_age']

    def _demand(self, desired, dt):
        desired = limit(desired, self.cfg['speed'])
        delta = limit(tuple(desired[i]-self.velocity[i] for i in range(2)), self.cfg['accel']*dt)
        self.velocity = tuple(self.velocity[i]+delta[i] for i in range(2))

    def _next_segment(self, now):
        self.route_index += 1
        if self.route_index >= len(self.cfg['route']):
            self.land(now, 'route complete')
            return
        self.target = self.cfg['route'][self.route_index]
        self.segment_distance = self.cfg['first_distance'] if self.route_index == 0 else self.cfg['spacing']
        self.anchor = tuple(self.pose['p'][:2])
        self.segment_started = now
        self.observation = self.last_observation = self.visual_speed = None
        self.hits = 0
        self.transition('transit', now)

    def search_clear(self, position):
        region = self.cfg['search_region']
        if not region:
            return False
        cy, sy = math.cos(self.yaw_hold), math.sin(self.yaw_hold)
        center = (self.launch_anchor[0]+region[0]*cy-region[1]*sy,
                  self.launch_anchor[1]+region[0]*sy+region[1]*cy)
        margin = self.cfg['margin']+self.cfg['speed']**2/(2*self.cfg['accel'])
        return math.dist(position[:2], center)+self.cfg['search_radius']+margin < region[2]

    def tick(self, now, pose, healthy=True):
        self.pose = pose
        dt = min(0.1, max(0.0, now-self.last_tick))
        self.last_tick = now
        if not self.active:
            return None
        c = self.cfg
        if self.state == 'disarming':
            if pose and now-pose['received'] <= c['telemetry_age'] and not pose['armed'] and pose['landed']:
                self.transition('done', now, 'disarm confirmed')
            elif now-self.entered >= c['command_s']:
                self.pending = []
                self.transition('fallback', now, 'disarm unconfirmed')
            return None
        if self.state == 'land':
            if pose and now-pose['received'] <= c['telemetry_age']:
                if not pose['armed'] and pose['landed']:
                    self.transition('done', now, self.reason)
                    return None
                # Control mode can arrive before status. Do not mistake that brief
                # OFFBOARD/false + nav 14 mismatch for a pilot takeover.
                if self.offboard_seen and not pose['offboard'] and pose['nav'] not in (NAV_OFFBOARD, NAV_LAND):
                    self.cancel(now)
                    return None
                if pose['nav'] == NAV_LAND:
                    return None  # PX4 owns landing; never resume offboard.
            if now-self.entered >= c['command_s']:
                self.pending = []
                self.transition('fallback', now, 'land unconfirmed; PX4 offboard-loss response')
                return None
            return self.setpoint() if pose and now-pose['received'] <= c['telemetry_age'] and pose['reset'] == self.reset else None
        if self.offboard_seen and pose and not pose['offboard']:
            self.cancel(now)
            return None
        if (not pose or not healthy or now-pose['received'] > c['telemetry_age']
                or pose['reset'] != self.reset):
            self.land(now, 'telemetry invalid, stale, or reset')
            return None
        if now >= self.lease_until and not self.recovering:
            self.recovering = True
            self.session = None
            self.route_requested = False
            self.transition('brake', now, 'command lease expired')
        if max(abs(v) for v in euler(pose['q'])[:2]) > c['tilt_limit']:
            self.land(now, 'tilt outside tested envelope')
            return self.setpoint()
        elapsed = now-self.entered
        if self.state == 'prestream' and elapsed >= c['prestream_s']:
            self.pending.append((400, {'param1': 1.0}))
            self.transition('arming', now)
        elif self.state == 'arming':
            if pose['armed']:
                self.pending.append((176, {'param1': 1.0, 'param2': 6.0}))
                self.transition('offboard', now)
            elif elapsed > c['command_s']:
                self.land(now, 'arm not confirmed')
        elif self.state == 'offboard':
            if pose['offboard']:
                self.offboard_seen = True
                self.transition('armed_hold', now)
                if self.auto_takeoff:
                    self.takeoff(now)
            elif elapsed > c['command_s']:
                self.land(now, 'offboard not confirmed')
        elif self.state == 'takeoff':
            if abs(pose['p'][2]-self.z_hold) < 0.12 and abs(pose['v'][2]) < 0.1:
                self.transition('acquire', now)
            elif elapsed > c['climb_s']:
                self.land(now, 'hover height not reached')
        elif self.state in ('acquire', 'transit', 'search'):
            if not self.recovering and self._fresh_tag(now) and self.hits >= 3:
                self.center_started = now
                self.transition('center', now)
            elif self.state == 'acquire' and elapsed > c['acquire_s']:
                self.land(now, 'launch tag unavailable')
            elif self.state == 'transit':
                dn, de = (pose['p'][i]-self.anchor[i] for i in range(2))
                cy, sy = math.cos(self.yaw_hold), math.sin(self.yaw_hold)
                along, side = dn*cy+de*sy, -dn*sy+de*cy
                uncertainty = c['margin'] + (now-self.segment_started)*c['drift_rate']
                stopping = c['speed']*c['vision_age'] + c['speed']**2/(2*c['accel'])
                remaining = self.segment_distance+c['distance_extra']-along-uncertainty
                deadline = (self.segment_distance+c['distance_extra'])/c['speed']
                if (remaining <= stopping or abs(side)+uncertainty+stopping >= c['corridor']
                        or elapsed >= deadline or along < -c['distance_extra']):
                    self.transition('brake', now, 'segment budget exhausted')
                else:
                    self._demand((cy*c['speed'], sy*c['speed']), dt)
            elif self.state == 'search':
                if (elapsed > c['search_s'] or math.dist(pose['p'][:2], self.anchor) >= c['search_radius']
                        or not self.search_clear(pose['p'])):
                    self.land(now, 'search budget exhausted')
                else:
                    self._demand((0.0, 0.05 if elapsed < c['search_s']/2 else -0.05), dt)
        elif self.state in ('center', 'settle', 'hold'):
            if not self._fresh_tag(now):
                self.transition('brake', now, 'tag lost')
            elif now-self.center_started > c['center_s'] and self.state != 'hold':
                self.land(now, 'centering timed out')
            else:
                error = tuple(self.observation['error'][i]+self.hold_offset[i] for i in range(2))
                radius = math.hypot(*error)
                visual = self.visual_speed or (0.0, 0.0)
                gain = max(0.0, 1-c['deadband']/max(radius, 1e-9))
                self._demand(tuple(c['kp']*gain*error[i]-c['kd']*visual[i] for i in range(2)), dt)
                roll, pitch, yaw = euler(pose['q'])
                settled = (radius <= c['center_in'] and self.visual_speed is not None
                           and math.hypot(*visual) < c['settle_speed']
                           and math.hypot(*pose['v'][:2]) < c['settle_speed']
                           and abs(wrap(yaw-self.yaw_hold)) < c['yaw_tol']
                           and max(abs(v) for v in pose['rates']) < c['rate_tol']
                           and max(abs(roll), abs(pitch)) < c['tilt_limit'])
                if self.state == 'center' and radius <= c['center_in']:
                    self.transition('settle', now)
                if self.state in ('settle', 'hold'):
                    if radius > c['center_out']:
                        self.center_started = now if self.state == 'hold' else self.center_started
                        self.transition('center', now)
                    elif not settled:
                        self.settle_since = None
                    else:
                        if self.settle_since is None:
                            self.settle_since = now
                        if now-self.settle_since >= c['settle_s'] and self.state != 'hold':
                            if self.target in c['route'] and self.target not in self.completed:
                                self.completed.append(self.target)
                            if self.route_requested:
                                self._next_segment(now)
                            else:
                                self.transition('hold', now, 'centered')
        if self.state == 'brake':
            self._demand((0.0, 0.0), dt)
            if not self.recovering and self._fresh_tag(now) and self.hits >= 3:
                self.center_started = now
                self.transition('center', now)
            elif now-self.entered >= c['brake_s']:
                if (not self.recovering and c['search_radius'] > 0 and self.search_clear(pose['p'])
                        and math.hypot(*pose['v'][:2]) < c['settle_speed']):
                    self.anchor = tuple(pose['p'][:2])
                    self.transition('search', now)
                else:
                    self.land(now, self.reason or 'brake complete')
        return self.setpoint()

    def setpoint(self):
        position_hold = self.state in ('prestream', 'arming', 'offboard', 'armed_hold', 'takeoff', 'acquire')
        nan = float('nan')
        return {'position': [*self.anchor, self.z_hold] if position_hold else [nan, nan, self.z_hold],
                'velocity': [nan, nan, nan] if position_hold else [*self.velocity, nan],
                'acceleration': [nan]*3, 'yaw': self.yaw_hold, 'yawspeed': 0.0}
