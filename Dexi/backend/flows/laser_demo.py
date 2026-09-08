"""Tab: "Laser Demo" (backup id 8c0ec1ac3b0c99c6, disabled).

Same behaviour as the "Laser" tab minus the toggle switch and the compute-kit
pin. Kept as its own class so every tab in the backup is represented; gated off
by ENABLED to match its disabled state.
"""
from flows.laser import Laser


class LaserDemo(Laser):
    name = "Laser Demo"
    ENABLED = False
