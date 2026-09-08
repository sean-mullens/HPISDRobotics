"""Tab: "LED Demo" (flows.json id 8291746360baeae7).

Three inject buttons -> `led` node -> ros2-service-call. Nothing else.
"""


class LedDemo:
    name = "LED Demo"
    # dashboard button id -> led colour, matching the three `led` nodes
    BUTTONS = {"led_demo_purple": "purple",
               "led_demo_teal": "teal",
               "led_demo_off": "black"}

    def __init__(self, ctx, dexi):
        self.dexi = dexi

    def start(self):
        pass

    def action(self, button):
        color = self.BUTTONS.get(button)
        if color is not None:
            self.dexi.led_color(color)
