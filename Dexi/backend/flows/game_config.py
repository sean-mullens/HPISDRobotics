"""AVR 2026 "From Runway to Roots" tag/image -> LED mappings (Game Manual v1.0,
Sections 4.1/4.2). One place for these so a rule tweak (or a randomized Hangar
draw at an event) never has to be fixed in three files at once.
"""

# Phase 1 DEXI April Tag route: 7 ordered checkpoints, ID -> LED colour.
# The same IDs 1/2/3 double as the Hangar Hustle active-Hangar tags
# (ID 1 = Red Sphero, ID 2 = Green Sphero, ID 3 = Blue Sphero) -> one map serves
# both the Phase 1 route and Hangar Hustle recognition.
ROUTE_CHECKPOINTS = [
    (0, "yellow"), (1, "red"), (2, "green"), (3, "blue"),
    (4, "purple"), (5, "orange"), (6, "magenta"),
]
ROUTE_COLOR_BY_ID = dict(ROUTE_CHECKPOINTS)
ROUTE_ORDER = [tag_id for tag_id, _ in ROUTE_CHECKPOINTS]
# 59" between neighbouring route tags, straight line (manual Fig. 56). The
# autonomous route treats the tags as a map on this spacing.
TAG_SPACING_M = 59 * 0.0254

# Object Recognition -> LED Signal (Barrel/Barn/Freight Car images, Figure 15).
MISSION_IMAGE_COLOR = {
    "wheat": "green",
    "water": "blue",
    "gasoline": "red",
    "toxic_fluid": "yellow",
}

# Bridge Images (Seeding Sprint) -> LED Signal / active Cultivated Row colour.
BRIDGE_IMAGE_COLOR = {1: "red", 2: "green", 3: "blue"}


class RouteProgress:
    """Enforces Rule 5.3.6: route checkpoints must be hit in order, no skipping.

    Tracks the next expected checkpoint in ROUTE_ORDER and whether the run has
    stayed hands-off since the last reset (for the full-route autonomy bonus).
    This only tracks *what the camera has seen so far* - a referee still makes
    the scoring call.
    """

    def __init__(self, order=None):
        self._order = list(order or ROUTE_ORDER)
        self.reset()

    def reset(self, autonomous=True, order=None):
        self._order = list(order or self._order)
        self._index = 0
        self.autonomous = autonomous

    @property
    def next_id(self):
        return self._order[self._index] if not self.done else None

    @property
    def done(self):
        return self._index >= len(self._order)

    def mark_manual(self):
        """Any manual stick input during this attempt kills the full-route bonus
        (Rule: manual intervention removes full-route autonomous bonus eligibility)."""
        self.autonomous = False

    def advance(self, tag_id):
        """Report a detected tag id. Returns True if it matched the next
        expected checkpoint and progress advanced; False otherwise (missed
        checkpoint - per 5.3.7 no points accrue until it's returned to)."""
        if self.done or tag_id != self.next_id:
            return False
        self._index += 1
        return True
