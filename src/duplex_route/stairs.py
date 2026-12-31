"""Indoor stair geometry for the known duplex building, in world metres."""
from dataclasses import dataclass

import numpy as np

RUN = 12 * .31
LANDING = 1.56
LENGTH = 2 * RUN + LANDING
RISE = 12 * .156
FLOOR = 2 * RISE
HEIGHT = 1.35
TOLERANCE = .20


def profile(s):
    """Height above world zero, using a ramp through each flight of treads."""
    first = np.clip(s / RUN, 0, 1)
    second = np.clip((s - RUN - LANDING) / RUN, 0, 1)
    return HEIGHT + RISE * (first + second)


@dataclass(frozen=True)
class Stair:
    x: float
    y: float       # bottom edge, ascending towards -Y
    width: float
    approach: float  # distance before the first riser

    def contains(self, point):
        # Include the short transition past the final riser for a mid-leg resume.
        return abs(point[0] - self.x) <= self.width / 2 and -.1 <= self.y - point[1] <= LENGTH+.6

    def centerline(self, start, end):
        """Clip to the remaining flights when starting or stopping on the stairs."""
        s = np.array([0, RUN/2, RUN, RUN+LANDING, 1.5*RUN+LANDING, LENGTH])
        path = np.column_stack((np.full(len(s), self.x), self.y-s, profile(s)))
        lo, hi = sorted((self.y-start[1], self.y-end[1]))
        middle = path[(s > lo+1e-6) & (s < hi-1e-6)]
        if start[1] < end[1]:
            middle = middle[::-1]
        return np.vstack((start, middle, end))

    def approach_point(self, upper):
        if upper:
            return (self.x, self.y - LENGTH - .9, HEIGHT + FLOOR)
        return (self.x, self.y + self.approach, HEIGHT)


# The east entrance has less space between the first tread and the opposite wall.
STAIRS = (Stair(-12.48, 2.55, 2.80, .6), Stair(31.10, -5.34, 2.68, .39))

# Approach the west stair from the main aisle, leaving its east side clear
# for people waiting along the southern edge of the corridor.
WEST_TURN = (STAIRS[0].x - STAIRS[0].width/4, 5.50, HEIGHT)


def stair_at(point):
    return next((stair for stair in STAIRS if stair.contains(point)), None)
