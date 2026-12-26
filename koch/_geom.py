"""Sketch and solid helpers shared by the printed parts (millimetres, degrees).

Outlines are lists of ``(u, v[, bulge])``: ``bulge = tan(sweep / 4)`` of the edge that
leaves the point, positive counter-clockwise.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from cadbuildr.foundation import (
    BooleanOperation,
    Circle,
    CompactPolygon,
    Extrusion,
    Loft,
    Part,
    Point,
    Sketch,
    make_anchor,
    plane_from_normal,
)
from cadbuildr.foundation.gen.models import BooleanOp
from cadbuildr.foundation.interfaces import ScrewHole

X, Y, Z = (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)


def neg(v):
    return tuple(-c for c in v)


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


@dataclass(frozen=True)
class Frame:
    """A drawing direction: outlines lie in ``x``, ``y`` and are extruded along ``x`` cross ``y``."""

    x: tuple = X
    y: tuple = Y

    @property
    def z(self):
        return cross(self.x, self.y)

    def at(self, centre, level):
        """The point of the part at ``centre`` in the outline's plane, ``level`` along ``z``."""
        (u, v), w = centre, level
        return tuple(u * a + v * b + w * c for a, b, c in zip(self.x, self.y, self.z))

    def plane(self, part, level=0.0):
        return plane_from_normal(part, tuple(level * c for c in self.z), self.z, self.x)

    def _sketch(self, part, level=0.0):
        return Sketch(self.plane(part, level))

    def prism(self, part, outline, w0, w1, cut=False):
        lo, hi = sorted((float(w0), float(w1)))
        shape = CompactPolygon.from_points(self._sketch(part), list(outline))
        return Extrusion(shape, start=lo, end=hi, cut=cut)

    def disc(self, part, centre, r, w0, w1, cut=False):
        lo, hi = sorted((float(w0), float(w1)))
        circle = Circle(Point(self._sketch(part), float(centre[0]), float(centre[1])), float(r))
        return Extrusion(circle, start=lo, end=hi, cut=cut)

    def loft(self, part, *sections, cut=False):
        """Straight-sided loft through ``(outline, level)`` pairs with equal point counts."""
        rings = [CompactPolygon.from_points(self._sketch(part, w), list(o)) for o, w in sections]
        return Loft(rings, ruled=True, cut=cut)

    def cone(self, part, centre, r0, w0, r1, w1, cut=False):
        c = (float(centre[0]), float(centre[1]))
        rings = [Circle(Point(self._sketch(part, w), *c), float(r)) for r, w in ((r0, w0), (r1, w1))]
        return Loft(rings, ruled=True, cut=cut)


TOP = Frame()  # outlines (x, y), extruded along +Z
SIDE = Frame(Y, Z)  # outlines (y, z), extruded along +X
END = Frame(X, Z)  # outlines (x, z), extruded along -Y


# ── outlines ─────────────────────────────────────────────────────────────────
def corners(points):
    """Outline from corner points ``(u, v[, radius])``: a radius rounds the corner."""
    pts = [(float(p[0]), float(p[1]), float(p[2]) if len(p) > 2 else 0.0) for p in points]
    out = []
    for i, (x, y, r) in enumerate(pts):
        if not r:
            out.append((x, y))
            continue
        (ax, ay, _), (bx, by, _) = pts[i - 1], pts[(i + 1) % len(pts)]
        la, lb = math.hypot(ax - x, ay - y), math.hypot(bx - x, by - y)
        a, b = ((ax - x) / la, (ay - y) / la), ((bx - x) / lb, (by - y) / lb)
        turn = math.atan2(-a[0] * b[1] + a[1] * b[0], -a[0] * b[0] - a[1] * b[1])
        cut = r * math.tan(abs(turn) / 2)
        if cut > min(la, lb) + 1e-6:
            raise ValueError(f"radius {r} does not fit the corner at ({x}, {y})")
        out.append((x + a[0] * cut, y + a[1] * cut, math.tan(turn / 4)))
        out.append((x + b[0] * cut, y + b[1] * cut))
    return out


def rect(x0, x1, y0, y1, r=0.0):
    return corners([(x0, y0, r), (x1, y0, r), (x1, y1, r), (x0, y1, r)])


def hexagon(x, y, across_flats):
    """Nut pocket with two corners on the u axis."""
    r = across_flats / math.sqrt(3)
    return [(x + r * math.cos(k * math.pi / 3), y + r * math.sin(k * math.pi / 3)) for k in range(6)]


def arc(centre, r, a0, a1):
    """Arc from ``a0`` to ``a1`` degrees, last point included, split below 90 degrees."""
    n = max(1, math.ceil(abs(a1 - a0) / 90 - 1e-9))
    step = (a1 - a0) / n
    out = []
    for i in range(n + 1):
        a = math.radians(a0 + i * step)
        p = (centre[0] + r * math.cos(a), centre[1] + r * math.sin(a))
        out.append((*p, math.tan(math.radians(step) / 4)) if i < n else p)
    return out


def through(p, m, q):
    """Arc from ``p`` to ``q`` that passes the point ``m``; ``q`` is included."""
    a = math.atan2(p[1] - m[1], p[0] - m[0]) - math.atan2(q[1] - m[1], q[0] - m[0])
    half = math.pi - abs(math.remainder(a, 2 * math.pi))
    side = (m[0] - p[0]) * (q[1] - p[1]) - (m[1] - p[1]) * (q[0] - p[0])
    return [(p[0], p[1], math.copysign(math.tan(half / 2), side)), (q[0], q[1])]


def sweep(p, heading_p, q, heading_q):
    """Smooth curve of two tangent arcs that leaves ``p`` at ``heading_p`` degrees and
    reaches ``q`` at ``heading_q`` degrees. All three points are included."""
    t0, t1 = ((math.cos(math.radians(h)), math.sin(math.radians(h))) for h in (heading_p, heading_q))
    v = (q[0] - p[0], q[1] - p[1])
    vv, vt = v[0] ** 2 + v[1] ** 2, v[0] * (t0[0] + t1[0]) + v[1] * (t0[1] + t1[1])
    k = 2 * (1 - (t0[0] * t1[0] + t0[1] * t1[1]))
    d = vv / (2 * vt) if k < 1e-9 else (math.sqrt(vt * vt + k * vv) - vt) / k
    m = tuple((p[i] + d * t0[i] + q[i] - d * t1[i]) / 2 for i in (0, 1))

    def bulge(ux, uy, wx, wy):  # half the angle from u to w is a quarter of the sweep
        return math.tan(math.atan2(ux * wy - uy * wx, ux * wx + uy * wy) / 2)

    first = bulge(*t0, m[0] - p[0], m[1] - p[1])
    second = bulge(q[0] - m[0], q[1] - m[1], *t1)
    return [(p[0], p[1], first), (m[0], m[1], second), (q[0], q[1])]


def join(*pieces):
    """One outline from pieces that meet: a shared point is kept once."""
    out = []
    for piece in pieces:
        for p in piece if isinstance(piece, list) else [piece]:
            if out and math.dist(out[-1][:2], p[:2]) < 1e-6:
                out.pop()
            out.append(p)
    if math.dist(out[0][:2], out[-1][:2]) < 1e-6:
        out.pop()
    return out


def symmetric(half, other=None):
    """Closed outline from its right half (counter-clockwise), mirrored about u = 0.

    ``other`` is the left half, drawn as if it were on the right, when the sides differ.
    """
    other = half if other is None else other
    bulges = [p[2] if len(p) > 2 else 0.0 for p in other]
    left = []
    for i in range(len(other) - 1, -1, -1):
        left.append((-other[i][0], other[i][1], bulges[i - 1] if i else 0.0))
    return join(list(half), left)


# ── solids ───────────────────────────────────────────────────────────────────
def common(a, b):
    """The volume shared by two solids."""
    return BooleanOperation(target=a, tools=[b], op=BooleanOp.INTERSECT)


COLORS = {"follower": "#e8e4da", "leader": "#3d6fb4", "both": "#9aa3ad"}


class Printed(Part):
    """What the printed parts have in common: colour, screw holes and anchors.

    ``SCREWS`` names the screw of each group of holes: a ROBOTIS screw by its designation,
    or a standard one as ``(class, size, length)``.
    """

    designation = ""
    procurement = "make"
    material = "PLA+"
    arm = "both"
    SCREWS: dict = {}

    def __init__(self):
        super().__init__()
        self.paint(COLORS[self.arm])

    def add(self, *operations):
        for op in operations:
            self.add_operation(op)

    def takes_screw(self, group, frame, centre, inner, seat, size="M2"):
        """The next hole of ``group``: its head sits at the level ``seat`` and the screw runs
        to ``inner``. Adds the anchor ``<group>_hole_<k>`` with a :class:`ScrewHole`."""
        names = [a.name.value for a in self.anchors]
        k = 1 + sum(n.startswith(f"{group}_hole_") for n in names)
        out = frame.z if seat > inner else neg(frame.z)
        self.anchor(f"{group}_hole_{k}", frame.at(centre, seat), out)
        self.add_interface(ScrewHole(size=size, depth=abs(seat - inner), thread=False), f"{group}_hole_{k}", group=group)

    def screw_hole(self, group, frame, centre, inner, seat, outer, d, head_d):
        """Clearance hole ``d`` through a wall, from ``inner`` to ``outer``, with a
        counterbore ``head_d`` for the screw head from ``seat`` to ``outer``."""
        self.takes_screw(group, frame, centre, inner, seat)
        past = 0.5 if outer > inner else -0.5
        self.add(
            frame.disc(self, centre, d / 2, inner - past, outer + past, cut=True),
            frame.disc(self, centre, head_d / 2, seat, outer + past, cut=True),
        )

    def anchor(self, name, at=None, out=Z, x_axis=None, interface=None):
        """The anchor called ``name``. With ``at``, add it first: +Z points out of the
        part along ``out``, and ``interface`` says what mates there."""
        if at is None:
            return super().anchor(name)
        if x_axis is None:
            x_axis = X if abs(out[0]) < 0.5 else Y
        made = self.add_anchor(make_anchor(name, tuple(map(float, at)), z_axis=out, x_axis=x_axis))
        if interface is not None:
            self.add_interface(interface, name)
        return made
