"""Tab: "Container Pusher Motors" (AVRNodeBackup.json, enabled).

Extend/retract two servos that push shipping containers. Dashboard buttons and
an optional RC-aux channel both funnel through the same de-bounced path the
backup used ("onChange send message" -> "convert aux" -> "write servo request").

Flow variables preserved: previous_aux_state, container_servo_pin_numbers,
retract_angle, extend_angle.

CALIBRATION: the backup set these four flow variables from the Node-RED editor
at runtime, so they are not recorded in AVRNodeBackup.json - the values below
are the port's best guess. The Compute Kit Servo Control tab's own comment says
"Attach two servos to compute kit ports 0 and 1", so SERVO_PORTS is very likely
(0, 1) on this airframe. Check against pi/log.txt, which logs the port and
backend every servo call reaches.
"""
import threading

from logsetup import get_logger

log = get_logger("pusher")

# --- calibration knobs --------------------------------------------------------
SERVO_PORTS = [1, 2]        # ponytail: unrecorded in the backup; likely [0, 1]
RETRACT_ANGLE = 45
EXTEND_ANGLE = 130


def threshold(payload):
    """Port of the "threshold" function node. aux6 -> bool / None (no change)."""
    aux6 = (payload or {}).get("aux6")
    if aux6 is None:
        return None
    if aux6 > 0.75:
        return False
    if aux6 < 0.25:
        return True
    return None


class ContainerPusher:
    name = "Container Pusher Motors"
    ENABLED = True
    # Wire /fmu/out/manual_control_setpoint -> threshold -> on_change.
    # Off by default: in the backup that subscription only reached a debug node.
    RC_CONTROL = False

    def __init__(self, ctx, dexi, ros):
        self.ctx = ctx
        self.dexi = dexi
        self.ros = ros
        self._lock = threading.Lock()
        ctx.set("previous_aux_state", None)  # command delivery unknown; no position feedback
        ctx.set("container_servo_pin_numbers", list(SERVO_PORTS))
        ctx.set("retract_angle", RETRACT_ANGLE)
        ctx.set("extend_angle", EXTEND_ANGLE)

    def start(self):
        if self.RC_CONTROL:
            self.ros.subscribe("/fmu/out/manual_control_setpoint", self._on_rc)

    # -- entry points --------------------------------------------------------
    def set_extended(self, extended):
        """ui_buttons "Servo Extend" (True) / "Servo Retract" (False)."""
        self._on_change(bool(extended), force=True)

    def _on_rc(self, payload):
        state = threshold(payload)
        if state is not None:
            self._on_change(state)

    def _on_change(self, state, force=False):
        """Debounce RC only; explicit buttons always retry both servos."""
        with self._lock:
            if not force and state == self.ctx.get("previous_aux_state"):
                return
            self.ctx.set("previous_aux_state", None)
            self.ctx.bus.emit("servo_extended", None)
            try:
                self._write_servos(state)
            except Exception as exc:
                self.ctx.bus.emit("servo_status", f"delivery failed; position unknown: {exc}")
                raise
            self.ctx.set("previous_aux_state", state)
            self.ctx.bus.emit("servo_extended", state)
            self.ctx.bus.emit("servo_status", "command delivered; physical position unverified")

    def _write_servos(self, extended):
        """"convert aux to msg.payload" + "write servo request"."""
        angle = self.ctx.get("extend_angle") if extended else self.ctx.get("retract_angle")
        ports = self.ctx.get("container_servo_pin_numbers", [])
        log.info(f"{'extend' if extended else 'retract'} -> servo ports {ports} @ {angle} deg")
        for port in ports:
            self.dexi.servo(port, angle)


    def show_flow_vars(self):
        """"DONT DELETE: initialize flow variables + show all flow variables"."""
        snap = self.ctx.snapshot()
        log.info(f"flow vars: {snap}")
        return snap

    def stop(self):
        pass
