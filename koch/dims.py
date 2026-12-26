"""Dimensions that more than one part shares (millimetres)."""

from __future__ import annotations

from dataclasses import dataclass

from cadbuildr.foundation.interfaces import Interface, NutSeat, mate_rule
from cadbuildr.vendors.robotis import MountSeat, OutputSeat, case_pattern
from cadbuildr.vendors.robotis.dims import IDLERS, SIZE_CLASSES


@dataclass(frozen=True)
class Servo:
    """What the arm needs to know about a servo."""

    name: str
    horn_circle: float  # diameter of the circle of the four horn screws used
    body_screws: tuple  # spacing of the four screws that hold the body, along and across
    case: tuple  # length, width and depth of the case, the depth along the horn axis
    axis_end: float  # from the horn axis to the near end of the case
    horn: tuple  # diameter, and height over the case
    idler: tuple  # the same for the idler wheel on the back
    horn_screw: str  # thread of the horn screws

    @property
    def fork(self):
        """Clear width of a fork over horn, case and idler."""
        return self.case[2] + self.horn[1] + self.idler[1]

    @property
    def middle(self):
        """Middle of the case and of its four screws, measured from the horn axis."""
        return self.axis_end - self.case[0] / 2

    @property
    def tail(self):
        """The two screws at the far end of the case, measured from the horn axis."""
        return self.middle - self.body_screws[0] / 2

    @property
    def horn_holes(self):
        r = self.horn_circle / 2
        return ((r, 0.0), (0.0, r), (-r, 0.0), (0.0, -r))

    def horn_seat(self):
        """Interface of a face that is screwed to the horn or to the idler wheel."""
        return OutputSeat(pattern=f"4x{self.horn_screw}@PCD{self.horn_circle:g}")

    def case_seat(self, side):
        """Interface of a face that holds the case by its screws at ``side``."""
        return MountSeat(pattern=case_pattern(self.name, side))


def _servo(size, idler):
    """The sizes of a DYNAMIXEL and its idler wheel, from the ROBOTIS part library."""
    d, wheel = SIZE_CLASSES[size], IDLERS[idler]
    near, far = d["case_hole_y"]
    return Servo(
        size,
        horn_circle=d["horn_pcd"],
        body_screws=(near - far, 2 * d["case_hole_x"]),
        case=(d["length"], d["width"], d["case_depth"]),
        axis_end=d["axis_to_top"],
        horn=(d["horn_d"], d["front_horn_h"]),
        idler=(wheel["d"], wheel["h"]),
        horn_screw=d["horn_screw"],
    )


#: The two servos of the arm.
XL330 = _servo("XL330", "X330-IDLER")
XL430 = _servo("XL430", "HN11-I101")

M2 = 2.4  # clearance hole
M2_HEAD = 5.0  # counterbore for the head
M2_NUT = 4.1  # pocket, across flats
UNDER_HEAD = 1.4  # plastic left under a screw head
#: ROBOTIS's own screws, by the wall they go through
HORN_SCREW = "PHS M2x6 TAP"  # horn or idler wheel of an XL330, through a full wall
SUNK_HORN_SCREW = "PHS M2x4 TAP"  # the same, with the head sunk
CASE_SCREW = "PHS M2x8 TAP"  # case of an XL330
WALL = 3.0

#: The servo board both bases carry on four posts, each with a pocket for a hex spacer.
BOARD_HOLES = (37.0, 28.0)
BOARD_POST = 8.0
BOARD_NUT = 5.0  # across the flats of an M2.5 spacer


class SpacerPocket(Interface):
    """Bottom of a pocket that a hex spacer is pressed into (+Z out of it)."""

    PARAMS = ("size",)
    ROLE = "female"


@mate_rule(NutSeat, SpacerPocket, equal=["size"])
def spacer_in_pocket(spacer, pocket, ctx):
    """A hex spacer stands on the bottom of its pocket."""
    return None


#: Screws between the leader's base and its platform.
PLATFORM_HOLES = (70.5, 28.0)


def grid(spacing, centre=(0.0, 0.0)):
    """The four corners of a hole rectangle."""
    a, b = spacing[0] / 2, spacing[1] / 2
    return [(centre[0] + i * a, centre[1] + j * b) for i in (-1, 1) for j in (-1, 1)]
