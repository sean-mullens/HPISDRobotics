"""Offline dynamics/fault checks. Does not connect to or command a drone.

Run: .venv/bin/python backend/test_stability.py
"""
import math
import sys
from collections import deque
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'pi'))
from stability import Stability, sample_pose, rotate, wrap


def pose(now=0.0, x=0.0, y=0.0):
    return dict(p=[x, y, -1.0], v=[0.0]*3, q=[1.0, 0.0, 0.0, 0.0], rates=[0.0]*3,
                armed=True, offboard=True, landed=False, nav=14, reset=0, received=now)


def flying(settings=None):
    flight = Stability(settings)
    p = pose()
    p.update(armed=False, offboard=False, landed=True)
    flight.start(0.0, p, 'test-session', 0)
    flight.state, flight.z_hold = 'center', -1.0
    flight.offboard_seen = True
    return flight


def simulate(delay=0.10, tag_loss=None, lease_loss=None, reset_at=None, bad_mode_at=None):
    flight = flying({'center_s': 30.0})
    world, velocity = [0.28, -0.18], [0.0, 0.0]
    queue = deque()
    max_error, hold_error = 0.0, []
    for step in range(1200):
        now = step*0.025
        p = pose(now, world[0]+now*0.005, world[1]-now*0.003)
        p['v'][:2] = velocity
        if reset_at is not None and now >= reset_at:
            p['reset'] = 1
        if bad_mode_at is not None and now >= bad_mode_at:
            p['offboard'], p['nav'] = False, 2
        if lease_loss is None or now < lease_loss:
            flight.renew(now, 'test-session', step+1)
        if step % 4 == 0 and (tag_loss is None or now < tag_loss):
            noise = 0.002*math.sin(step)
            queue.append((now+delay, now, (-world[0]+noise, -world[1]-noise)))
        while queue and queue[0][0] <= now:
            _, captured, error = queue.popleft()
            flight.observe(7, error, captured, now)
        setpoint = flight.tick(now, p)
        if flight.state in ('land', 'manual', 'fallback'):
            return flight, max_error, hold_error
        assert setpoint is not None
        assert all(math.isnan(v) for v in setpoint['position'][:2])
        assert setpoint['position'][2] == -1.0 and math.isnan(setpoint['velocity'][2])
        desired = setpoint['velocity'][:2]
        assert math.hypot(*desired) <= flight.cfg['speed']+1e-9
        # First-order velocity tracking with inertia, constant disturbance, and biased odometry.
        for axis in range(2):
            acceleration = (desired[axis]-velocity[axis])/0.25 + (0.02 if axis == 0 else -0.01)
            velocity[axis] += acceleration*0.025
            world[axis] += velocity[axis]*0.025
        error = math.hypot(*world)
        max_error = max(max_error, error)
        if now > 10:
            hold_error.append(error)
    return flight, max_error, hold_error


for delay in (0.0, 0.10, 0.20):
    flight, maximum, errors = simulate(delay)
    assert flight.state == 'hold', (delay, flight.state, flight.reason)
    assert maximum < 0.36 and max(errors) < 0.10, (delay, maximum, max(errors))
    assert flight.completed == []  # launch marker is never a route checkpoint

for fault in ({'delay': 0.40}, {'tag_loss': 5}, {'lease_loss': 5}, {'reset_at': 5}):
    flight, _, _ = simulate(**fault)
    assert flight.state == 'land', (fault, flight.state)
flight, _, _ = simulate(bad_mode_at=5)
assert flight.state == 'manual' and flight.pending == []

f = flying()
assert f.observe(7, (0.0, 0.0), 0.1, 0.1)
assert not f.observe(7, (1.0, 0.0), 0.1, 0.2)  # duplicate
assert not f.observe(7, (1.0, 0.0), 0.05, 0.2)  # reordered
assert not f.observe(0, (0.0, 0.0), 0.2, 0.2)  # wrong ID
assert not f.observe(7, (float('nan'), 0.0), 0.2, 0.2)
assert not f.renew(0.1, 'old-session', 100)
assert f.renew(0.1, 'test-session', 10)
assert not f.renew(0.2, 'test-session', 10)
assert not f.renew(2.0, 'test-session', 11)  # expired lease cannot revive

# No blind checkpoint completion; expected gaps may last beyond the vision freshness budget.
f = flying({'drift_rate': 0.0})
f.route_requested = True
f.pose = pose()
f._next_segment(0.0)
for step in range(20):
    now = step*0.05
    f.renew(now, 'test-session', step+1)
    f.tick(now, pose(now, 0.2*now))
assert f.state == 'transit' and f.completed == []
for step in range(20, 250):
    now = step*0.05
    f.renew(now, 'test-session', step+1)
    f.tick(now, pose(now, 0.2*now))
    if f.state == 'land': break
assert f.state == 'land' and f.completed == []

# Initial position hold does not contain zero velocity defaults or auto-takeoff on Arm.
f = Stability()
p = pose()
p.update(armed=False, offboard=False, landed=True)
f.start(0, p, 'test-session', 0, takeoff=False)
for step in range(40):
    now = step*0.05
    f.renew(now, 'test-session', step+1)
    p['received'] = now
    point = f.tick(now, p)
    assert all(math.isnan(v) for v in point['velocity'])
    for command, _ in f.pending:
        if command == 400: p['armed'] = True
        if command == 176: p['offboard'] = True
    f.pending.clear()
assert f.state == 'armed_hold' and f.z_hold == -1.0
f.takeoff(now)
assert f.z_hold == -2.0

# Landing is confirmed by mode and ground state, never a timer or an ACK alone.
f = flying()
f.land(0.0)
p = pose(0.1)
p.update(nav=18, offboard=False)
assert f.tick(0.1, p) is None and f.state == 'land'
p.update(armed=False, landed=True, received=1.0)
f.tick(1.0, p)
assert f.state == 'done'
f = flying()
f.land(0)
f.tick(4, pose(4))
assert f.state == 'fallback'

# State topics arrive independently: a fresh nav=OFFBOARD sample must not turn
# an accepted land request into a false manual-takeover report.
f = flying()
f.land(0)
p = pose(.1)
p.update(nav=14, offboard=False)
assert f.tick(.1, p) is not None and f.state == 'land'
p.update(nav=2, received=.2)
assert f.tick(.2, p) is None and f.state == 'manual'

# Normal disarm is always available once landed, even after the flight lease ends.
f = flying()
p = pose(.1)
p.update(landed=True)
f.disarm(.1, p)
assert f.state == 'disarming' and f.pending == [(400, {'param1': 0.0})]
p.update(armed=False, received=.2)
f.tick(.2, p)
assert f.state == 'done'
try:
    flying().disarm(.1, pose(.1))
except ValueError:
    pass
else:
    raise AssertionError('airborne disarm accepted')

# Capture-time interpolation crosses quaternion sign / yaw wrap without a spin.
a = dict(stamp=1.0, q=[math.cos(1.56), 0, 0, math.sin(1.56)], p=[0,0,0], reset=0)
b = dict(stamp=1.1, q=[math.cos(-1.56), 0, 0, math.sin(-1.56)], p=[1,0,0], reset=0)
sample = sample_pose([a, b], 1.05)
assert sample and abs(sample['p'][0]-0.5) < 1e-9
assert rotate(sample['q'], [1,0,0])[0] < -0.99
assert sample_pose([a, b], 1.2) is None
b['reset'] = 1
assert sample_pose([a, b], 1.05) is None
assert abs(wrap(math.pi+0.01)+math.pi-0.01) < 1e-8

print('PASS: stability dynamics, latency, leases, gaps, landing, frames and reset checks')

# Calibrated perspective geometry at different heights; camera x-right -> body right.
import cv2
import numpy as np
from flight_owner import marker_offset
matrix = np.array([[600.,0,320], [0,600.,240], [0,0,1.]])
distortion = np.zeros(5)
square = np.array([[-.08,.08,0], [.08,.08,0], [.08,-.08,0], [-.08,-.08,0]])
mounting = [math.sqrt(.5), 0, 0, math.sqrt(.5)]
for height in (.4, 1.0, 1.5):
    for pitch in (0.15, 0.3):
        rotation = np.array([math.pi-pitch, 0.0, 0.0])
        translation = np.array([.1, -.08, height])
        points, _ = cv2.projectPoints(square, rotation, translation, matrix, distortion)
        body = marker_offset(points.reshape(4,2), matrix, distortion, .16, mounting, [0,0,0])
        assert body is not None and np.linalg.norm(np.array(body)-[.08,.1,height]) < 0.005
assert marker_offset(points.reshape(4,2), matrix, distortion, .16, [0,1,0,0], [0,0,0]) is None
print('PASS: calibrated marker geometry across heights and tilt')

f = flying()
f.state = 'hold'
f.nudge(1.0, 'forward')
assert f.hold_offset == (.1, 0.0) and f.state == 'center'
for value in (float('nan'), 0.0, -1.0):
    try:
        Stability({'speed': value})
    except ValueError:
        pass
    else:
        raise AssertionError('invalid speed accepted')
try:
    Stability({'launch_tag': -1})
except ValueError:
    pass
else:
    raise AssertionError('invalid launch tag accepted')

# Two actual tag arrivals with an intervening blind gap and visual settling.
f = flying({'route': [0, 1], 'first_distance': .7, 'spacing': .7, 'drift_rate': .002})
f.route_requested = True
world, velocity = [0.02, 0.02], [0.0, 0.0]
tags = {7: 0.0, 0: .7, 1: 1.4}
states = set()
for step in range(2000):
    now = step*.025
    f.renew(now, 'test-session', step+1)
    p = pose(now, *world)
    p['v'][:2] = velocity
    error = (tags[f.target]-world[0], -world[1])
    if step % 4 == 0 and math.hypot(*error) < .25:
        f.observe(f.target, error, now, now)
    point = f.tick(now, p)
    states.add(f.state)
    if f.state == 'land': break
    for axis in range(2):
        velocity[axis] += (point['velocity'][axis]-velocity[axis])/.2*.025
        world[axis] += velocity[axis]*.025
assert f.completed == [0, 1] and f.reason == 'route complete', (f.state, f.reason, f.completed)
assert {'center', 'settle', 'transit'} <= states
print('PASS: two-tag route requires visual settling at every checkpoint')
