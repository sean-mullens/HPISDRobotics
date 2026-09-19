"""Tab: "LED Demo" (AVRNodeBackup.json, enabled).

Inject buttons -> `led` / `led-effect` node -> ros2-service-call. Nothing else.
The backup wired four colours and two effects; the earlier port only carried
purple/teal/off.
"""


class LedDemo:
    name = "LED Demo"
    ENABLED = True
    # dashboard action -> led colour, matching the `led` nodes
    COLORS = {"led_demo_purple": "purple",
              "led_demo_teal": "teal",
              "led_demo_pink": "pink",
              "led_demo_off": "black"}
    # dashboard action -> effect name, matching the `led-effect` nodes
    EFFECTS = {"led_demo_rainbow": "rainbow",
               "led_demo_galaxy": "galaxy"}

    def __init__(self, ctx, dexi):
        self.ctx = ctx
        self.dexi = dexi

    def start(self):
        pass

    def action(self, button):
        if button in self.COLORS:
            self.dexi.led_color(self.COLORS[button])
        elif button in self.EFFECTS:
            self.dexi.led_effect(self.EFFECTS[button])
