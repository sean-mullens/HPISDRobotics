"""Dashboard client for the single Pi flight owner. Never publishes PX4 setpoints."""
import json
import threading
import time
import urllib.error
import urllib.request
import uuid

from config import FLIGHT_PORT, FLIGHT_TOKEN, PI_ADDRESS, ENABLE_PX4
from logsetup import get_logger

log = get_logger('stability')


class StabilityControl:
    name = 'Onboard stability'
    ENABLED = False

    def __init__(self, ctx, route, flash):
        self.ctx, self.route, self.flash = ctx, route, flash
        self.url = f'http://{PI_ADDRESS}:{FLIGHT_PORT}'
        self.session = self.boot = None
        self.ticket = None
        self.sequence = 0
        self.lock = threading.RLock()
        self.closed = threading.Event()
        self.completed = set()
        self.notice, self.notice_until = '', 0.0
        self.ctx.bus.emit('ro_command', 'waiting for onboard flight owner')

    def request(self, action=None, **fields):
        headers = {'Content-Type': 'application/json', 'Authorization': 'Bearer '+FLIGHT_TOKEN}
        data = json.dumps(dict(action=action, boot=self.boot, session=self.session,
                               ticket=self.ticket, request_id=uuid.uuid4().hex, **fields)).encode() if action else None
        request = urllib.request.Request(self.url+('/command' if action else '/status'), data=data, headers=headers)
        try:
            with urllib.request.urlopen(request, timeout=0.4) as response:
                return json.load(response)
        except urllib.error.HTTPError as exc:
            raise ValueError(json.loads(exc.read()).get('error', str(exc))) from exc

    def command(self, action, **fields):
        if not ENABLE_PX4 and action not in ('prepare', 'land', 'kill'):
            self.ctx.bus.emit('ro_command', 'flight controls disabled')
            return False
        with self.lock:
            try:
                if not self.boot or action in ('arm', 'takeoff', 'route', 'land', 'kill'):
                    status = self.request()
                    self.boot, self.ticket = status['boot'], status['ticket']
                result = self.request(action, **fields)
                if result.get('session'):
                    self.session, self.sequence = result['session'], 0
                    self.completed.clear()
                    self.route.reset(autonomous=action == 'route')
                message = '; '.join(result.get('blockers', [])) or action+' requested'
                self.notice, self.notice_until = message, time.monotonic()+3.0
                self.ctx.bus.emit('ro_command', message)
                return result
            except Exception as exc:
                self.notice, self.notice_until = str(exc), time.monotonic()+5.0
                self.ctx.bus.emit('ro_command', self.notice)
                log.warning('%s: %s', action, exc)
                return False

    def start(self):
        threading.Thread(target=self.poll, daemon=True).start()

    def poll_once(self):
        with self.lock:
            if self.session:
                self.sequence += 1
                self.request('lease', sequence=self.sequence)
            status = self.request()
            if self.boot != status['boot']:
                self.session = None
            self.boot = status['boot']
            self.ticket = status['ticket']
        self.show(status)

    def poll(self):
        while not self.closed.wait(0.15):
            try:
                self.poll_once()
            except Exception as exc:
                # A failed lease cannot be revived by reconnecting. Explicit new flight required.
                with self.lock:
                    self.session = None
                self.ctx.bus.emit('ro_control', 'owner unavailable / lease ended')
                self.ctx.bus.emit('ro_command', str(exc))
                self.ctx.bus.emit('ro_armed', None)
                self.ctx.bus.emit('stability_blockers', str(exc))

    def show(self, status):
        bus = self.ctx.bus
        state = status['state']
        bus.emit('route_state', state)
        bus.emit('ro_control', state)
        bus.emit('ro_armed', status['armed'])
        bus.emit('ro_position', 'blocked' if status['blockers'] else 'ready')
        bus.emit('stability_blockers', '; '.join(status['blockers']))
        bus.emit('ro_command', self.notice if time.monotonic() < self.notice_until else status['reason'] or state)
        bus.emit('ro_mode', state)
        bus.emit('climb_m', status['height'])
        bus.emit('tune_route_speed', status['speed'])
        bus.emit('tune_tag0_distance', status['first_distance'])
        bus.emit('stability_error', '—' if status['tag_error'] is None else f"{status['tag_error'][0]:+.2f}, {status['tag_error'][1]:+.2f} m")
        if status['attitude']:
            bus.emit('stability_attitude', ', '.join(f'{v:.1f}°' for v in status['attitude']))
        if status['position']:
            for axis, value in zip('xyz', status['position']):
                bus.emit('ro_'+axis, round(value, 2))
        for tag in status['completed']:
            if tag not in self.completed:
                self.completed.add(tag)
                self.route.advance(tag)
                from flows.game_config import ROUTE_COLOR_BY_ID
                self.flash.set_external('routeState', ROUTE_COLOR_BY_ID[tag])
        bus.emit('route_next_id', self.route.next_id)
        if state == 'manual':
            self.route.mark_manual()
        if state in ('done', 'manual', 'fallback', 'land', 'disarming'):
            with self.lock:
                self.session = None

    def arm(self): return self.command('arm')
    def offboard_mode(self): return self.command('prepare')
    def takeoff(self): return self.command('takeoff')
    def land(self): return self.command('land')
    def disarm(self): return self.command('disarm')
    def run_route(self): return self.command('route')
    def stop_route(self): return self.command('stop')
    def kill(self): return self.command('kill')

    def move(self, direction):
        return self.command('move', direction=direction)

    def set_climb(self, value):
        return self.command('tune', key='height', value=value)

    def set_tuning(self, value):
        if isinstance(value, dict):
            return self.command('tune', key=value.get('key'), value=value.get('value'))

    def stop(self):
        self.closed.set()  # Pi lease expires independently; no blind disarm on shutdown
