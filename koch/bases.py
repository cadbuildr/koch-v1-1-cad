"""The parts that stay on the table, and the follower's turning shoulder."""

from __future__ import annotations

from cadbuildr.foundation.interfaces import PlaneFace, ScrewHole
from cadbuildr.stdlib.fasteners import CountersunkSlottedScrew, PanHeadScrew

from ._geom import END, SIDE, TOP, X, Y, Z, Printed, corners, hexagon, join, neg, rect, sweep, through
from .dims import (
    BOARD_HOLES,
    BOARD_NUT,
    BOARD_POST,
    CASE_SCREW,
    M2,
    M2_HEAD,
    M2_NUT,
    PLATFORM_HOLES,
    UNDER_HEAD,
    WALL,
    XL330,
    XL430,
    SpacerPocket,
    grid,
)


class _Base(Printed):
    def board_posts(self, centre, foot, top, nut_floor):
        """Four posts, each with a pocket for the hex spacer that carries the servo board."""
        for k, (x, y) in enumerate(grid(BOARD_HOLES, centre), 1):
            self.add(
                TOP.disc(self, (x, y), BOARD_POST / 2, foot, top),
                TOP.prism(self, hexagon(x, y, BOARD_NUT), nut_floor, top + 1, cut=True),
            )
            self.anchor(f"spacer_{k}", (x, y, nut_floor), interface=SpacerPocket(size="M2.5"))


class FollowerBase(_Base):
    """T-shaped plate: shoulder servo upright in the middle, servo board on one side,
    voltage converter on the other.

    Origin in the middle of the servo's four screws, on the underside.
    """

    designation = "Koch follower base"
    arm = "follower"
    SCREW, SCREW_HEAD = 3.1, 7.0  # countersunk, from below
    FLAT_HEAD = 5.5  # M2.5: it sits where the countersink is this wide
    SCREWS = {"servo": (CountersunkSlottedScrew, "M2.5", 12)}
    RIB = (14.5, 18.5)
    RIB_TOP = 9.0
    BACK, FRONT = -56.0, 24.0
    BOARD_SIDE = (-67.5, -19.0)  # far edge and front edge of the board's wing
    CONVERTER = (23.5, 91.0, -56.0, -24.3)  # the converter's place, corner to corner
    STRAP = (-8.0, 4.0)  # openings for a strap or a clamp

    def __init__(self, servo=XL430):
        super().__init__()
        r0, r1 = self.RIB
        back, front = self.BACK, self.FRONT
        cx0, cx1, cy0, cy1 = self.CONVERTER
        outline = corners([
            (self.BOARD_SIDE[0], back), (cx1, back, 1), (cx1, cy1, 1), (r1, cy1), (r1, front), (-r1, front),
            (-r1, self.BOARD_SIDE[1]), (self.BOARD_SIDE[0], self.BOARD_SIDE[1]),
        ])  # fmt: skip
        self.add(TOP.prism(self, outline, 0, WALL))
        a, b = self.STRAP
        for s in (-1, 1):
            x0, x1 = sorted((s * r0, s * r1))
            self.add(TOP.prism(self, rect(x0, x1, back, front), 1, self.RIB_TOP))
        for s in (-1, 1):
            x0, x1 = sorted((s * 8.0, s * r0))
            self.add(TOP.prism(self, rect(x0, x1, a, b), -1, WALL + 1, cut=True))
            x0, x1 = sorted((s * (r0 - 0.1), s * (r1 + 1)))
            roof = corners([(a - 1, -1), (b + 1, -1), ((a + b) / 2, (b - a) / 2, 2)])
            self.add(SIDE.prism(self, roof, x0, x1, cut=True))
        self.board_posts((self.BOARD_SIDE[0] + 23.0, back + 18.5), 1, 8.0, 1.5)
        self._converter_corners(cx0, cx1, cy0, cy1)
        for x, y in grid(servo.body_screws[::-1]):
            r, h = self.SCREW / 2, self.SCREW_HEAD / 2
            self.add(TOP.disc(self, (x, y), r, -1, WALL + 1, cut=True))
            self.add(TOP.cone(self, (x, y), h + 0.5, -0.5, r, h - r, cut=True))
            self.takes_screw("servo", TOP, (x, y), WALL, (self.SCREW_HEAD - self.FLAT_HEAD) / 2, "M2.5")
        self.anchor("servo", (0, 0, WALL), x_axis=neg(Y), interface=servo.case_seat("case_rear"))
        self.anchor("table", (0, 0, 0), neg(Z))
        # the converter stands on its soldered pins, 1.9 mm under its board
        self.anchor("converter", ((cx0 + cx1) / 2, (cy0 + cy1) / 2, WALL + 2.0))

    def _converter_corners(self, x0, x1, y0, y1, leg=5.0, wall=2.0, top=8.0):
        for x, i in ((x0, 1), (x1, -1)):
            for y, j in ((y0, 1), (y1, -1)):
                shape = [(x, y, 1), (x + i * leg, y), (x + i * leg, y + j * wall), (x + i * wall, y + j * wall),
                         (x + i * wall, y + j * leg), (x, y + j * leg)]  # fmt: skip
                self.add(TOP.prism(self, corners(shape[:: i * j]), 1, top))


class FollowerShoulderRotation(Printed):
    """Tray that turns on the first servo's horn and holds the second one.

    Origin on the horn axis, on the underside.
    """

    designation = "Koch follower shoulder rotation"
    arm = "follower"
    HALF, BACK, FRONT, TOP_Z = 20.0, -38.25, 14.25, 10.9
    INSIDE = (17.2, -35.45, 11.45)  # half width, back and front of the tray
    FLOOR = 1.9
    STEP = 18.5  # outside of the thinner side walls
    BORE = 10.0
    SCREW, SCREW_Z = 2.9, 6.3
    SUNK = 1.2  # plastic left under the horn screws: the servo above leaves no room for heads
    # in front, where the upper arm swings past, the small flat heads of the servo's own screws
    SCREWS = {"horn": "PHS M2x4", "servo": (PanHeadScrew, "M2.5", 10), "servo_front": "FHS M2.5x10"}

    def __init__(self, servo=XL430):
        super().__init__()
        w, back, front, top = self.HALF, self.BACK, self.FRONT, self.TOP_Z
        half, in_back, in_front = self.INSIDE
        self.add(TOP.prism(self, rect(-w, w, back, front), 0, top))
        self.add(TOP.prism(self, rect(-half, half, in_back, in_front), self.FLOOR, top + 1, cut=True))
        # the side walls are cut down for the servo's cables, more on the outside
        over, low = top + 2, (-10.02, 4.64)
        slope = join(
            (-27.19, over), sweep((-27.19, top), -8, (-24.5, 8.47), -63), sweep((-24.5, 8.47), -63, (-22.8, 6.5), -38),
            sweep((-22.8, 6.5), -38, (-19.4, 5.3), -14), sweep((-19.4, 5.3), -14, low, 0),
        )  # fmt: skip
        dip = join(slope, through(low, (-4.2, 5.46), (1.39, 6.64)), through((1.39, 6.64), (5.6, 8.13), (8.64, top)), (8.64, over))
        recesses = {  # the two sides differ a little
            1: join(slope, sweep(low, 0, (4.62, 3.02), -10), sweep((4.62, 3.02), -10, (front, 2.0), 3)),
            -1: join(slope, sweep(low, 0, (3.66, 2.25), -14), sweep((3.66, 2.25), -14, (front, 1.52), 0)),
        }
        for s, recess in recesses.items():
            recess = join(recess, (front + 1, recess[-1][1]), (front + 1, over))
            self.add(
                SIDE.prism(self, dip, s * (half - 0.5), s * (w + 1), cut=True),
                SIDE.prism(self, recess, s * self.STEP, s * (w + 1), cut=True),
            )
        mid = (in_back + in_front) / 2
        for k, outside in ((-1, w), (1, self.STEP)):
            at = (mid + k * servo.body_screws[0] / 2, self.SCREW_Z)
            self.add(SIDE.disc(self, at, self.SCREW / 2, -w - 1, w + 1, cut=True))
            sunk = 0.3 if k == 1 else 0.0  # a head of 3.5 mm in the countersink
            for s in (-1, 1):
                self.takes_screw("servo_front" if k == 1 else "servo", SIDE, at, s * half, s * (outside - sunk), "M2.5")
            if k == 1:
                for s in (-1, 1):
                    r = self.SCREW / 2
                    self.add(SIDE.cone(self, at, r + 0.8, s * (outside + 0.2), r, s * (outside - 0.6), cut=True))
        self.add(TOP.disc(self, (0, 0), self.BORE / 2, -1, self.FLOOR + 1, cut=True))
        for hole in servo.horn_holes:
            self.screw_hole("horn", TOP, hole, 0, self.SUNK, self.FLOOR, M2, M2_HEAD)
        self.anchor("horn", (0, 0, 0), neg(Z), interface=servo.horn_seat())
        self.anchor("servo", (0, mid, self.SCREW_Z), x_axis=X, interface=servo.case_seat("case_left"))


class LeaderBase(_Base):
    """Plate for the first servo and the servo board, screwed to the platform.

    Origin in the middle of the servo's four screws, on the underside.
    """

    designation = "Koch leader base"
    arm = "leader"
    PLATE = (-73.0, 20.0)
    HALF, CORNER, THICK = 18.0, 4.0, 4.0
    PLATFORM_X = -26.5  # middle of the platform
    SCREWS = {"servo": CASE_SCREW, "platform": (PanHeadScrew, "M2", 5)}

    def __init__(self, servo=XL330):
        super().__init__()
        x0, x1 = self.PLATE
        self.add(TOP.prism(self, rect(x0, x1, -self.HALF, self.HALF, self.CORNER), 0, self.THICK))
        openings = [(-8.5, 5.5, 3.5, 14.0), (-8.5, 5.5, -14.0, -3.5), (-28.0, -18.0, -5.0, 5.0)]
        for window in openings:  # cables, and less plastic
            self.add(TOP.prism(self, rect(*window, 1.5), -1, self.THICK + 1, cut=True))
        self.board_posts((x0 + 22.5, 0), 1, 11.0, 4.5)
        for hole in grid(servo.body_screws):  # heads below
            self.screw_hole("servo", TOP, hole, self.THICK, self.THICK - UNDER_HEAD, 0, M2, M2_HEAD)
        for hole in grid(PLATFORM_HOLES, (self.PLATFORM_X, 0)):  # heads above
            self.screw_hole("platform", TOP, hole, 0, UNDER_HEAD, self.THICK, M2, M2_HEAD)
        self.anchor("servo", (0, 0, self.THICK), x_axis=neg(X), interface=servo.case_seat("case_rear"))
        self.anchor("platform", (self.PLATFORM_X, 0, 0), neg(Z), interface=PlaneFace(name="platform"))


class LeaderPlatform(Printed):
    """Hollow box that lifts the leader, so that the follower can reach the table.

    Origin in the middle of the foot; ``height`` is the lift.
    """

    designation = "Koch leader platform"
    arm = "leader"
    LENGTH, HALF, RADIUS, SLOT = 93.0, 21.0, 3.0, 10.0
    WINDOW_X = (4.0, 37.0)
    STRUT = 7.65  # width left, along X, for the diagonal between two windows
    NUT_DEPTH = 1.8

    def __init__(self, height: float = 50.0):
        super().__init__()
        n, w, r = self.LENGTH / 2, self.HALF, self.RADIUS
        self.add(SIDE.prism(self, rect(-w, w, 0, height, r), -n, n))
        self.add(SIDE.prism(self, rect(-w + WALL, w - WALL, WALL, height - WALL, r), -n - 1, n + 1, cut=True))
        self.add(SIDE.prism(self, rect(-self.SLOT, self.SLOT, height - WALL - 1, height + 1), -n - 1, n + 1, cut=True))
        (a, b), low, high = self.WINDOW_X, 9.0, height - 9.0
        for s in (-1, 1):
            upper = [(s * a, low, 2), (s * a, high, 2), (s * (b - self.STRUT), high, 2)]
            lower = [(s * b, high, 2), (s * b, low, 2), (s * (a + self.STRUT), low, 2)]
            for window in (upper, lower):
                self.add(END.prism(self, corners(window[::-s]), -w - 1, w + 1, cut=True))
        for k, (x, y) in enumerate(grid(PLATFORM_HOLES), 1):
            self.add(TOP.disc(self, (x, y), M2 / 2, height - WALL - 1, height + 1, cut=True))
            nut = hexagon(x, y, M2_NUT)
            self.add(TOP.prism(self, nut, height - WALL - 0.5, height - WALL + self.NUT_DEPTH, cut=True))
            seat = height - WALL + self.NUT_DEPTH
            self.anchor(f"nut_{k}", (x, y, seat), neg(Z), interface=ScrewHole(size="M2", depth=height - seat, thread=False))
        self.anchor("base", (0, 0, height), interface=PlaneFace(name="platform"))
        self.anchor("table", (0, 0, 0), neg(Z))


__all__ = ["FollowerBase", "FollowerShoulderRotation", "LeaderBase", "LeaderPlatform"]
