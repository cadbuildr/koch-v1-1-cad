"""The arm links. A longer or shorter arm is the ``length`` of a link: the distance
from the horn axis at one end to the first screws of the servo at the other."""

from __future__ import annotations

from ._geom import SIDE, TOP, X, Y, Z, Printed, arc, common, corners, join, neg, rect, sweep, symmetric, through
from .dims import CASE_SCREW, HORN_SCREW, M2, M2_HEAD, UNDER_HEAD, WALL, XL330, XL430, grid


class ElbowToWrist(Printed):
    """Fork on the elbow servo's horn that carries the next servo on its plate.

    Origin on the horn axis, X along it. The plate lies below, its outside at
    ``-height``. Both arms use the same part.
    """

    designation = "Koch elbow to wrist bracket"
    SCREWS = {"horn": HORN_SCREW, "idler": HORN_SCREW, "servo": CASE_SCREW}
    PLATE_X = (-17.75, 24.25)
    PLATE_Y = 11.0
    EAR = 9.0  # half width, and radius of the round end
    MOUNT_X = 6.15  # middle of the carried servo's screws
    WAIST_X, WAIST_Y = (1.15, 14.15), 5.0

    def __init__(self, height: float = 19.0, servo=XL330):
        super().__init__()
        x0, x1 = self.PLATE_X
        z0, z1, w, e = -height, -height + WALL, self.PLATE_Y, self.EAR
        inside = servo.fork / 2 + 0.25
        self.add(TOP.prism(self, rect(x0, x1, -w, w), z0, z1))
        ear = join((-e, z0 + 1), (e, z0 + 1), arc((0, 0), e, 0, 180))
        for side in (-1, 1):
            self.add(SIDE.prism(self, ear, side * inside, side * (inside + WALL)))
        for side in (-1, 1):  # room for the cables
            a, b = sorted((side * self.WAIST_Y, side * (w + 1)))
            self.add(TOP.prism(self, rect(*self.WAIST_X, a, b), z0 - 1, z1 + 1, cut=True))
        for hole in servo.horn_holes:
            self.add(SIDE.disc(self, hole, M2 / 2, -inside - WALL - 1, inside + WALL + 1, cut=True))
            self.takes_screw("horn", SIDE, hole, -inside, -inside - WALL)
            self.takes_screw("idler", SIDE, hole, inside, inside + WALL)
        for hole in grid(servo.body_screws, (self.MOUNT_X, 0)):
            self.screw_hole("servo", TOP, hole, z0, z0 + UNDER_HEAD, z1, M2, M2_HEAD)
        self.anchor("horn", (-inside, 0, 0), X, x_axis=Z, interface=servo.horn_seat())
        # where the idler wheel ends: the play of the fork is on this side
        self.anchor("idler", (servo.fork - inside, 0, 0), neg(X), x_axis=Z, interface=servo.horn_seat())
        self.anchor("servo", (self.MOUNT_X, 0, z0), neg(Z), interface=servo.case_seat("case_rear"))


class ElbowToWristExtension(Printed):
    """Solid link between two XL330 servos: a fork at one end, two cheeks at the other.

    Origin on the horn axis, X along it; the link runs towards -Y. Both arms use the
    same part.
    """

    designation = "Koch elbow to wrist extension"
    SCREWS = {"horn": HORN_SCREW, "idler": HORN_SCREW, "servo": CASE_SCREW}
    HEIGHT = 23.0
    AXIS_Z = 8.474  # horn axis above the underside
    CHEEK = 11.75  # half of the clear width between the cheeks
    FLOOR, END = 2.3, 3.7  # pocket floor and end, before and after the first screws
    SCREW_Z = 11.174  # middle of the two screws of a cheek
    MOUTH, CROWN = -8.63, -15.68  # where the fork's inside starts to round, and its bottom

    def __init__(self, length: float = 77.976, servo=XL330):
        super().__init__()
        gap, low, high = servo.fork / 2, -self.AXIS_Z, self.HEIGHT - self.AXIS_Z
        outer, floor, end = gap + WALL, self.FLOOR - length, -length - self.END
        cheek = self.CHEEK + WALL
        plan = symmetric(
            join(
                (0, floor), (self.CHEEK, floor), (self.CHEEK, end), (cheek, end),
                sweep((cheek, floor), 90, (outer, -8.75), 90), (outer, 12), (gap, 12),
                sweep((gap, self.MOUTH), -90, (0, self.CROWN), 180),
            )
        )  # fmt: skip
        # the fork's nose is cut back so that the wrist can fold
        side = corners([(end - 1, low), (1.37, low), (9.32, 0, 4), (5.35, 7.256, 4), (-18.4, high), (end - 1, high)])
        self.add(common(TOP.prism(self, plan, low, high), SIDE.prism(self, side, -outer - 1, outer + 1)))
        for hole in servo.horn_holes:
            self.add(SIDE.disc(self, hole, M2 / 2, -outer - 1, outer + 1, cut=True))
            self.takes_screw("horn", SIDE, hole, gap, outer)
            self.takes_screw("idler", SIDE, hole, -gap, -outer)
        pitch = servo.body_screws[1] / 2
        for s in (-1, 1):
            for k in (-1, 1):
                at = (-length, low + self.SCREW_Z + k * pitch)
                self.screw_hole("servo", SIDE, at, s * self.CHEEK, s * (self.CHEEK + UNDER_HEAD), s * cheek, M2, M2_HEAD)
        self.anchor("horn", (gap, 0, 0), neg(X), x_axis=Z, interface=servo.horn_seat())
        self.anchor("idler", (-gap, 0, 0), X, x_axis=Z, interface=servo.horn_seat())
        self.anchor("servo", (0, -length, low + self.SCREW_Z), neg(Y), interface=servo.case_seat("case_end"))


class FollowerShoulderToElbow(Printed):
    """The follower's upper arm: fork on the big shoulder servo, tray for the elbow servo.

    Origin on the horn axis, X along it; the link runs towards +Y.
    """

    designation = "Koch follower shoulder to elbow"
    SCREWS = {"horn": "PHS M2x5", "idler": "PHS M2x5", "servo": CASE_SCREW}
    arm = "follower"
    ROUND = 13.0  # radius of the fork's end, and height of the axis over the underside
    TRAY_TOP = 11.0  # above the underside
    TRAY = 11.75  # half of the clear width for the elbow servo
    WAIST = 11.35  # half width at the narrowest place
    WAIST_Y = 65.5
    SCREW_Z = 5.3
    BOSS = 9.0

    def __init__(self, length: float = 100.3, servo=XL430, carried=XL330):
        super().__init__()
        gap, r = servo.fork / 2, self.ROUND
        outer, floor, end = gap + WALL, length - 2.3, length + carried.body_screws[1] + 2.7
        cheek = self.TRAY + WALL
        plan = symmetric(
            join(
                sweep((0, 35), 0, (7.58, 34.28), -15), sweep((7.58, 34.28), -15, (12.67, 32.28), -34), sweep((12.67, 32.28), -34, (gap, 18), -90), (gap, -r - 1), (outer, -r - 1),
                sweep((outer, 35), 90, (19.76, 43.42), 115), sweep((19.76, 43.42), 115, (13.57, 55.5), 114),
                sweep((13.57, 55.5), 114, (self.WAIST, self.WAIST_Y), 90),
                sweep((self.WAIST, self.WAIST_Y), 90, (12.64, 75), 81), sweep((12.64, 75), 81, (14.18, 85.75), 84.5),
                sweep((14.18, 85.75), 84.5, (cheek, floor), 90), (cheek, end), (0, end),
            )
        )  # fmt: skip
        top = self.TRAY_TOP - r
        side = join(
            (0, -r), (end + 1, -r), (end + 1, top), (84, top),
            sweep((61.5, top - 0.38), 180, (45.5, 0.66), 156), sweep((45.5, 0.66), 156, (38.4, 4.6), 148.5),
            sweep((38.4, 4.6), 148.5, (30.44, 9.42), 152.5), sweep((30.44, 9.42), 152.5, (17.5, r), 180),
            (0, r, 0.41421356), through((-r, 0), (-12.99, -0.5), (-12.8, -2.25)),
        )  # fmt: skip
        self.add(common(TOP.prism(self, plan, -r, r), SIDE.prism(self, side, -outer - 1, outer + 1)))
        self.add(TOP.prism(self, rect(-self.TRAY, self.TRAY, floor, end + 1), WALL - r, r, cut=True))
        self.add(SIDE.disc(self, (0, 0), self.BOSS / 2, -outer - 1, outer + 1, cut=True))
        for hole in servo.horn_holes:
            self.add(SIDE.disc(self, hole, M2 / 2, -outer - 1, outer + 1, cut=True))
            self.takes_screw("horn", SIDE, hole, gap, outer)
            self.takes_screw("idler", SIDE, hole, -gap, -outer)
        for s in (-1, 1):
            for k in (0, 1):
                at = (length + k * carried.body_screws[1], self.SCREW_Z - r)
                self.screw_hole("servo", SIDE, at, s * self.TRAY, s * (self.TRAY + UNDER_HEAD), s * cheek, M2, M2_HEAD)
        self.anchor("horn", (gap, 0, 0), neg(X), x_axis=Y, interface=servo.horn_seat())
        self.anchor("idler", (-gap, 0, 0), X, x_axis=Y, interface=servo.horn_seat())
        self.anchor("servo", (0, length + carried.body_screws[1] / 2, self.SCREW_Z - r), Z, interface=carried.case_seat("case_end"))


class LeaderShoulderToElbow(Printed):
    """The leader's upper arm: a slim Y that meets in a neck and opens into a tray.

    Origin on the horn axis, X along it; the link runs towards +Y.
    """

    designation = "Koch leader shoulder to elbow"
    SCREWS = {"horn": HORN_SCREW, "idler": HORN_SCREW, "servo": CASE_SCREW}
    arm = "leader"
    AXIS_Z = 7.5
    ROUND = 8.5
    NECK_TOP, TRAY_TOP = 9.5, 13.0  # above the underside
    CROTCH_Y, NECK, NECK_Y = 40.2, 4.67, 48.7
    TRAY = 12.0
    SCREW_Z = 6.0

    def __init__(self, length: float = 92.5, servo=XL330):
        super().__init__()
        gap, low = servo.fork / 2, -self.AXIS_Z
        outer, tray, end = gap + WALL, length - 4.0, length + servo.body_screws[1] + 3.0
        cheek = self.TRAY + WALL
        k = (tray - self.NECK_Y) / 39.8  # the tray side of the neck follows the length
        plan = symmetric(
            join(
                through((0, self.CROTCH_Y), (3.09, 35.7), (6.12, 31.2)), through((6.12, 31.2), (10.9, 21.6), (gap, 11.5)),
                (gap, -12), (outer, -12),
                through((outer, 11.5), (16.74, 16.7), (15.58, 22.76)), through((15.58, 22.76), (12.8, 31.5), (10.92, 35.55)),
                through((10.92, 35.55), (7.94, 41.5), (self.NECK, self.NECK_Y)),
                through((self.NECK, self.NECK_Y), (11.4, self.NECK_Y + 18 * k), (cheek, tray)),
                (cheek, end), (0, end),
            )
        )  # fmt: skip
        neck, top = low + self.NECK_TOP, low + self.TRAY_TOP
        r = self.ROUND
        side = join(
            (end + 1, low), (end + 1, top), sweep((tray, top), 194, (60, neck), 180),
            sweep((60, neck), 180, (48.7, 2.73), 172), sweep((48.7, 2.73), 172, (38.3, 4.86), 161.5),
            sweep((38.3, 4.86), 161.5, (29.56, 7.34), 169), sweep((29.56, 7.34), 169, (20.3, 8.03), 180), sweep((20.3, 8.03), 180, (11.5, 7.5), 187), through((-4, 7.5), (-r, 0), (-4, low)),
        )  # fmt: skip
        self.add(common(TOP.prism(self, plan, low, 9), SIDE.prism(self, side, -outer - 1, outer + 1)))
        pocket = [(self.TRAY, tray), (self.TRAY, end + 1), (-self.TRAY, end + 1), (-self.TRAY, tray), (0, tray - 29.1)]
        self.add(TOP.prism(self, pocket, low + WALL, 12, cut=True))
        for hole in servo.horn_holes:
            self.add(SIDE.disc(self, hole, M2 / 2, -outer - 1, outer + 1, cut=True))
            self.takes_screw("horn", SIDE, hole, gap, outer)
            self.takes_screw("idler", SIDE, hole, -gap, -outer)
        for s in (-1, 1):
            for n in (0, 1):
                at = (length + n * servo.body_screws[1], low + self.SCREW_Z)
                self.screw_hole("servo", SIDE, at, s * self.TRAY, s * (self.TRAY + UNDER_HEAD), s * cheek, M2, M2_HEAD)
        self.anchor("horn", (gap, 0, 0), neg(X), x_axis=Y, interface=servo.horn_seat())
        self.anchor("idler", (-gap, 0, 0), X, x_axis=Y, interface=servo.horn_seat())
        self.anchor("servo", (0, length + servo.body_screws[1] / 2, low + self.SCREW_Z), Z, interface=servo.case_seat("case_end"))
