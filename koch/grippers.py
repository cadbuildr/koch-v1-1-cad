"""The follower's two fingers, and the handle and trigger the leader is held by."""

from __future__ import annotations

import math

from ._geom import END, SIDE, TOP, X, Y, Z, Printed, arc, common, corners, join, neg, rect, sweep, symmetric
from .dims import CASE_SCREW, HORN_SCREW, M2, M2_HEAD, SUNK_HORN_SCREW, UNDER_HEAD, WALL, XL330, grid


class FollowerGripperStatic(Printed):
    """Fixed finger. It hangs on the wrist's horn and holds the gripper servo.

    Origin on the horn axis, on the outside of the horn plate; the finger points to -Z.
    ``reach`` is the length of the finger under the servo tray.
    """

    designation = "Koch follower gripper, static part"
    SCREWS = {"horn": SUNK_HORN_SCREW, "servo": CASE_SCREW}
    arm = "follower"
    HALF = 14.75
    PLATE_X = (-17.5, 20.25)
    ARM_X = 9.25  # inner side of the arm that carries the servo
    POCKET = (17.25, 11.75)  # back wall and half width of the servo tray
    KNUCKLE = -32.0  # where the finger starts
    SCREW_X, SCREW_Z = 15.0, -13.15  # middle of the servo's side screws
    LUG, LUG_DEEP, LUG_FILLET = (-14.875, -5.0, 2.625), 1.6, 2.0

    def __init__(self, reach: float = 36.87, servo=XL330):
        super().__init__()
        w, (x0, x1), a, k = self.HALF, self.PLATE_X, self.ARM_X, self.KNUCKLE
        tip = k - reach
        (px, py), t = self.POCKET, WALL
        side = join(
            (x0, 0), (x0, -t), corners([(x0, -t), (a, -t, 2), (a, k)])[1:3],
            sweep((a, k), -90, (9.94, k - 3.45), -68), sweep((9.94, k - 3.45), -68, (11.6, k - 6.3), -59),
             sweep((11.6, k - 6.3), -59, (13.75, k - 14.8), -90),
            sweep((13.75, k - 14.8), -90, (12.2, tip + 15.35), -113), sweep((12.2, tip + 15.35), -113, (9.84, tip + 10.23), -108), sweep((9.84, tip + 10.23), -108, (8.74, tip + 4.9), -90),
            (8.74, tip), (11.53, tip),
            sweep((11.53, tip), 8, (14.33, tip + 1.1), 34), sweep((14.33, tip + 1.1), 34, (18.2, tip + 8.0), 74),
            sweep((18.2, tip + 8.0), 74, (19.4, tip + 15.3), 86), sweep((19.4, tip + 15.3), 86, (x1, k), 90), (x1, 0),
        )  # fmt: skip
        # the finger sits a little to one side of the servo's middle
        front = symmetric(*(
            join(
                (0, tip), (flat, tip), sweep((flat, tip), 0, (narrow, tip + 5.1), 76),
                sweep((narrow, tip + 5.1), 76, middle, 69), sweep(middle, 69, (w, k - wide), 54), (w, 1), (0, 1),
            )
            for flat, narrow, middle, wide in (
                (2.1, 5.95, (9.08, tip + 17.2), 9.4), (1.0, 4.87, (8.39, tip + 18.25), 7.85),
            )
        ))  # fmt: skip
        self.add(common(END.prism(self, side, -w - 1, w + 1), SIDE.prism(self, front, x0 - 1, x1 + 1)))
        tray = [(a - 2.5, -t), (a - 2.5, k), (a, k), (px, k + 6.72), (px, -t)]
        self.add(END.prism(self, tray, -py, py, cut=True))
        lx, lz, lr = self.LUG
        f, face = self.LUG_FILLET, py + self.LUG_DEEP
        # rounded into the plate towards the finger and on the outside
        lug = join(arc((lx, lz), lr, 180, 360), arc((lx + lr + f, -t - f), f, 180, 90), (lx + lr + f, -t + 0.5), (lx - lr, -t + 0.5))
        edge = math.degrees(math.acos((w - face - f) / f))
        outside = join((face - 0.5, -t - f), arc((face + f, -t - f), f, 180, edge), (w, -t + 0.5), (face - 0.5, -t + 0.5))
        for s in (-1, 1):
            self.add(END.prism(self, lug, s * py, s * face))
            fillet = [(s * p[0], p[1], *(s * b for b in p[2:])) for p in outside]
            self.add(SIDE.prism(self, fillet, lx - lr, lx + lr))
        self.add(END.disc(self, (-15.0, -5.15), M2 / 2, -w, w, cut=True))
        for hole in servo.horn_holes:
            self.screw_hole("horn", TOP, hole, 0, -UNDER_HEAD, -t, M2, M2_HEAD)
        for s in (-1, 1):
            for n in (-1, 1):
                at = (self.SCREW_X, self.SCREW_Z + n * servo.body_screws[1] / 2)
                self.screw_hole("servo", END, at, s * py, s * (w - 1.6), s * w, M2, M2_HEAD)
        self.anchor("horn", (0, 0, 0), Z, x_axis=neg(Y), interface=servo.horn_seat())
        self.anchor("servo", (self.SCREW_X, 0, self.SCREW_Z), neg(X), x_axis=Y, interface=servo.case_seat("case_end"))
        self.anchor("tip", (8.74, 0, tip + 2.5), neg(X))


class FollowerGripperMoving(Printed):
    """Moving finger: a fork on the gripper servo that runs out into the finger.

    Origin on the horn axis, Y along it; the finger points to -Z.
    """

    designation = "Koch follower gripper, moving part"
    SCREWS = {"horn": HORN_SCREW, "idler": HORN_SCREW}
    arm = "follower"
    ROUND = 8.0
    CLEAR = 15.5  # radius kept free for the servo's end
    CLEAR_AT = (-0.25, 0.02)

    def __init__(self, reach: float = 55.67, servo=XL330):
        super().__init__()
        gap, r, tip = servo.fork / 2 + 0.25, self.ROUND, -reach
        w = gap + WALL
        side = join(
            arc((0.13, 0.28), r, 0, 180), sweep((-7.87, 0.28), -90, (-7.71, -13.6), -88.7),
            sweep((-7.71, -13.6), -88.7, (-5.51, -30.3), -74), sweep((-5.51, -30.3), -74, (-0.9, tip + 13.0), -63), sweep((-0.9, tip + 13.0), -63, (5.89, tip + 2.7), -42),
            sweep((5.89, tip + 2.7), -42, (10.5, tip), 0),
            (13.14, tip), (13.14, tip + 5), sweep((13.14, tip + 5), 91, (12.13, tip + 9.75), 110),
            sweep((12.13, tip + 9.75), 110, (7.35, tip + 20.26), 108), sweep((7.35, tip + 20.26), 108, (6.12, -28.0), 90),
            sweep((6.12, -28.0), 90, (8.13, 0.28), 90),
        )  # fmt: skip
        # the finger sits a little to one side of the servo's middle
        right = join(
            (0, tip), (1.9, tip), sweep((1.9, tip), 15, (3.87, tip + 1.28), 43), sweep((3.87, tip + 1.28), 43, (6.1, tip + 5.6), 73),
            sweep((6.1, tip + 5.6), 73, (8.28, -41.14), 74), sweep((8.28, -41.14), 74, (10.14, -35.9), 66),
            sweep((10.14, -35.9), 66, (14.79, -28.19), 55), sweep((14.79, -28.19), 55, (w, -23.4), 63),
            (w, r + 2), (0, r + 2),
        )  # fmt: skip
        left = join(
            (0, tip), (0.8, tip), sweep((0.8, tip), 15, (2.78, tip + 1.28), 43), sweep((2.78, tip + 1.28), 43, (5.02, tip + 5.6), 73),
            sweep((5.02, tip + 5.6), 75, (7.83, -39.04), 69), sweep((7.83, -39.04), 69, (10.47, -33.1), 61), sweep((10.47, -33.1), 61, (16.62, -23.55), 62), sweep((16.62, -23.55), 62, (w, -18.85), 90),
            (w, r + 2), (0, r + 2),
        )  # fmt: skip
        front = symmetric(right, left)
        self.add(common(END.prism(self, side, -w - 1, w + 1), SIDE.prism(self, front, -20, 20)))
        self.add(END.disc(self, self.CLEAR_AT, self.CLEAR, -gap, gap, cut=True))
        for hole in servo.horn_holes:
            self.add(END.disc(self, hole, M2 / 2, -w - 1, w + 1, cut=True))
            self.takes_screw("horn", END, hole, -gap, -w)
            self.takes_screw("idler", END, hole, gap, w)
        self.anchor("horn", (0, gap, 0), neg(Y), x_axis=neg(Z), interface=servo.horn_seat())
        # where the idler wheel ends: the play of the fork is on this side
        self.anchor("idler", (0, gap - servo.fork, 0), Y, x_axis=neg(Z), interface=servo.horn_seat())
        self.anchor("tip", (13.14, 0, tip + 2.5), X)


class LeaderGripperHandle(Printed):
    """The grip of the leader: a shell round the last servo that runs out into a round
    handle.

    Origin on the horn axis, on the outside of the horn plate; the handle points to -Z.
    ``grip`` is its length under the shell.
    """

    designation = "Koch leader gripper handle"
    SCREWS = {"horn": SUNK_HORN_SCREW, "servo": CASE_SCREW}
    arm = "leader"
    SHELL_X, SHELL_Y = (-14.063, 12.937), (-9.0, 29.0)
    WALL_X = 2.0  # the shell's side walls
    SHELL = 25.0  # height
    EDGE_Y = 17.4  # front edge of the side walls at the grip
    GRIP_R, GRIP_Y = 12.5, 23.0
    SCREW, SCREW_SEAT = 2.6, 0.6
    SCREW_Y, SCREW_Z = 8.5, -13.3  # middle of the servo's side screws

    def __init__(self, grip: float = 50.0, servo=XL330):
        super().__init__()
        (x0, x1), (y0, y1), t = self.SHELL_X, self.SHELL_Y, self.WALL_X
        bottom, e, past = -self.SHELL, self.EDGE_Y, 0.3
        i0, i1, back = x0 + t, x1 - t, y1 - WALL
        self.add(TOP.prism(self, rect(x0, x1, y0, y1), bottom - past, 0))
        self.add(TOP.prism(self, rect(i0, i1, y0 - 1, back), bottom - past - 1, -WALL, cut=True))
        low = bottom - past - 1
        right = corners([(e, low), (e, -13.5, 11), (y0 + 0.6, -10.2, 5), (y0 + 0.2, -4.8), (y0 - 1, -4.8), (y0 - 1, low)])
        left = corners([(e, low), (e, -WALL, 11.5), (y0 - 1, -WALL), (y0 - 1, low)])
        self.add(SIDE.prism(self, right, i1 - 0.5, x1 + 1, cut=True))
        self.add(SIDE.prism(self, left, x0 - 1, i0 + 0.5, cut=True))

        # the grip: the shell's U-shaped edge, drawn out to a circle
        mid = (x0 + x1) / 2
        shell = [(x1, e), (x1, y1), (mid, y1), (x0, y1), (x0, e), (i0, e), (i0, back), (i1, back), (i1, e)]
        c, r = (mid + 0.48, self.GRIP_Y), self.GRIP_R
        angles = (-29.2, 16.6, 90, 163.4, 209.2, 214.6, 236.5, 303.5, 325.4)
        ring = []
        for a0, a1 in zip(angles, (*angles[1:], angles[0] + 360)):
            a = math.radians(a0)
            ring.append((c[0] + r * math.cos(a), c[1] + r * math.sin(a), math.tan(math.radians(a1 - a0) / 4)))
        self.add(TOP.loft(self, (ring, bottom - grip), (shell, bottom)))

        for hole in servo.horn_holes:
            self.screw_hole("horn", TOP, hole, 0, -UNDER_HEAD, -WALL, M2, M2_HEAD)
        for s, face, inner in ((1, x1, i1), (-1, x0, i0)):
            for at in grid(servo.body_screws, (self.SCREW_Y, self.SCREW_Z)):
                if at[0] < 0 and (s < 0 or at[1] < -10):
                    continue  # no wall there
                self.screw_hole("servo", SIDE, at, inner, face - s * self.SCREW_SEAT, face, self.SCREW, M2_HEAD)
        self.anchor("horn", (0, 0, 0), Z, x_axis=neg(Y), interface=servo.horn_seat())
        at = (mid, self.SCREW_Y + servo.body_screws[0] / 2, self.SCREW_Z)
        self.anchor("servo", at, neg(Y), x_axis=neg(X), interface=servo.case_seat("case_end"))


class LeaderGripperTrigger(Printed):
    """The lever that is squeezed against the handle, on the gripper servo's horn.

    Origin on the horn axis, X along it, on the lever's far side; the lever points to -Z.
    """

    designation = "Koch leader gripper trigger"
    SCREWS = {"horn": HORN_SCREW}
    arm = "leader"
    WIDTH, HORN, ROUND = 23.0, 10.0, 4.0
    STEP = 8.0  # how far the lever's root stands out, at 45 degrees
    BEND = -17.76  # height of the inside corner of the bend
    SHOULDER = -1.6  # top of the root
    BORE = 6.0

    def __init__(self, length: float = 40.0, servo=XL330):
        super().__init__()
        w, h, r = self.WIDTH, self.HORN, self.ROUND
        front, bend, top = h + self.STEP, self.BEND, h + 1
        # the finger side seen from the side: straight, a bend in, a bend out, straight.
        # Lofted through level sections, each with its two finger-side corners rounded.
        t = r * math.tan(math.pi / 8)
        path = [(h, -length)]
        for k in range(7):
            a = math.radians(180 - 7.5 * k)
            path.append((h + r + r * math.cos(a), bend - t + r * math.sin(a)))
        for k in range(7):
            a = math.radians(-45 + 7.5 * k)
            path.append((front - r + r * math.cos(a), bend + self.STEP + t + r * math.sin(a)))
        path.append((front, top))
        self.add(TOP.loft(self, *((corners([(0, -h), (w, -h), (w, y, r), (0, y, r)]), z) for y, z in path)))
        # round end over the horn
        above = join(
            arc((0, 0), h, 0, 180), (-h - 1, 0), (-h - 1, top + 1), (front + 1, top + 1),
            (front + 1, self.SHOULDER), (h, self.SHOULDER),
        )  # fmt: skip
        self.add(SIDE.prism(self, above, -1, w + 1, cut=True))
        # room for the servo
        floor = [(-h - 1, -14.6), (7.39, -14.6), (15, -7.0), (15, top + 1), (-h - 1, top + 1)]
        self.add(SIDE.prism(self, floor, -1, w - WALL, cut=True))
        self.add(SIDE.disc(self, (0, 0), self.BORE / 2, w - WALL - 1, w + 1, cut=True))
        for hole in servo.horn_holes:
            self.add(SIDE.disc(self, hole, M2 / 2, w - WALL - 1, w + 1, cut=True))
            self.takes_screw("horn", SIDE, hole, w - WALL, w)
        self.anchor("horn", (w - WALL, 0, 0), neg(X), x_axis=neg(Z), interface=servo.horn_seat())


__all__ = ["FollowerGripperMoving", "FollowerGripperStatic", "LeaderGripperHandle", "LeaderGripperTrigger"]
