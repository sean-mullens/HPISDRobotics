"""Tab: "Container Pusher Motors" (flows.json id c625254b4847f6d8).

Extend/retract two servos that push shipping containers. Dashboard buttons and
an optional RC-aux channel both funnel through the same de-bounced path the flow
used ("onChange send message" -> "convert aux" -> "write servo request").

Flow variables preserved: previous_aux_state, container_servo_pin_numbers,
retract_angle, extend_angle.
"""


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
    # Wire /fmu/out/manual_control_setpoint -> threshold -> on_change.
    # Off by default: in flows.json that subscription only reached a debug node.
    RC_CONTROL = False

    def __init__(self, ctx, dexi, ros):
        self.ctx = ctx
        self.dexi = dexi
        self.ros = ros
        ctx.set("previous_aux_state", False)
        ctx.set("container_servo_pin_numbers", [1, 2])
        ctx.set("retract_angle", 45)
        ctx.set("extend_angle", 130)

    def start(self):
        if self.RC_CONTROL:
            self.ros.subscribe("/fmu/out/manual_control_setpoint", self._on_rc)

    # -- entry points --------------------------------------------------------
    def set_extended(self, extended):
        """ui_buttons "Servo Extend" (True) / "Servo Retract" (False)."""
        self._on_change(bool(extended))

    def _on_rc(self, payload):
        state = threshold(payload)
        if state is not None:
            self._on_change(state)

    def _on_change(self, state):
        """"onChange send message": only act on an actual state change."""
        if state == self.ctx.get("previous_aux_state"):
            return
        self.ctx.set("previous_aux_state", state)
        self._write_servos(state)

    def _write_servos(self, extended):
        """"convert aux to msg.payload" + "write servo request"."""
        angle = self.ctx.get("extend_angle") if extended else self.ctx.get("retract_angle")
        for pin in self.ctx.get("container_servo_pin_numbers", []):
            self.dexi.servo(pin, angle)
        self.ctx.bus.emit("servo_extended", extended)

    def show_flow_vars(self):
        """"DONT DELETE: initialize flow variables + show all flow variables"."""
        snap = self.ctx.snapshot()
        print(f"[container_pusher] flow vars: {snap}")
        return snap
