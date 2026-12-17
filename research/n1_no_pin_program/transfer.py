"""Swept-volume bounds from a measured bed, wrist and visible blade. Units mm."""

import numpy as np
from goal_harness import logrot, norm

# Half-width of X1C frame, maximum tool radius about the handle including
# the return lip, and half blade width plus allowance for the grip estimate.
CARRY = (
    "clear_rest",
    "near_frame",
    "over_fixture",
    "cross_frame",
    "raise_tool",
    "level_tool",
    "preinsert",
)
FRAME = 195
REACH = int(np.ceil(norm([281, 26, 83])))
HALF = 26 + 18


def paired(s):
    # Both finger banks must be obstructed. A loaded single bank, even
    # when the palm sees orange, does not constitute a grasp.
    if max(s.load) > 0.12:
        return min(max(s.load[:2]), s.load[2]) > 0.12
    return -0.12 < min(s.flex[:2]) < 0.10 and -0.12 < s.flex[2] < 0.10


class Transfer:
    def __init__(self, o, guard):
        s = o.hands["right"]
        self.rot = logrot(s.R)
        self.insert_rot = None
        self.link = o.points["link"].copy()
        bed = o.points["bed"]
        self.front = bed[0] - FRAME - 5
        self.lane = self.front - REACH - 6
        self.level = max(self.link[2] + 66, s.xyz[2] + 30)
        # The blade underside is visible above its rest. The lip extends
        # another 12 mm below it. Bound the remaining room for pitch error.
        self.room = guard.rise - 12
        self.guard = guard
        self.bed = bed.copy()

    def next(self, o, phase):
        s = o.hands["right"]
        if self.room < 12 or not paired(s):
            return None
        if phase == "steady":
            # Withdraw along the shaft, gaining clearance over the rack.
            return "clear_rest", [self.lane, s.xyz[1], self.level], self.rot
        if phase == "clear_rest":
            if self.guard.rise is None or self.guard.rise < 24 or s.xyz[0] + REACH > self.front:
                return None
            return "near_frame", [self.lane, self.bed[1] - FRAME - 100, self.level], self.rot
        if phase == "near_frame":
            return (
                "over_fixture",
                [self.lane, self.bed[1] - FRAME - 20, self.bed[2] + 171],
                self.rot,
            )
        if phase == "over_fixture":
            # Before crossing the fixture compare the measured edge, less
            # hook depth, with the visible build surface and an extra margin.
            if self.guard.rise is None or self.guard.base + self.guard.rise - 12 < self.bed[2] + 16:
                return None
            return "cross_frame", [self.lane, self.link[1] - 80, self.bed[2] + 171], self.rot
        if phase == "cross_frame":
            # Both the 51 mm blade and the 42 mm hook must be inside the opening.
            if abs(s.xyz[1] - self.bed[1]) + HALF >= FRAME - 24:
                return None
            if self.guard.rise is None:
                return None
            # The visible blade is centred 232 mm ahead of the grip.
            # Compensate measured pitch loss rather than undoing the wrist
            # support while the blade is crossing the front sill.
            self.insert_rot = self.rot.copy()
            self.insert_rot[1] -= np.clip(np.arctan2(self.guard.lag, 232), 0, 0.25)
            return "raise_tool", [self.lane + 45, self.link[1] - 65, self.bed[2] + 190], self.rot
        if phase == "raise_tool":
            # Keep clearance for the lip arc across the front sill.
            if (
                self.insert_rot is None
                or s.xyz[2] - 83 - REACH * norm(self.rot - self.insert_rot) < self.bed[2]
            ):
                return None
            return "level_tool", [self.link[0] - 320, self.link[1] - 50, s.xyz[2]], self.insert_rot
        if phase == "level_tool":
            return "preinsert", self.link + [-302, -10, 87], self.insert_rot
