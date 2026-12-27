"""The cables of the two arms, wired as in the original's wiring diagram.

A cable has a fixed length. It leaves each plug straight, follows the ``along`` points that lie
on the same part, and hangs in one smooth loop in between: the loop takes up what the joint
gives or needs. The wiring is the original's; the routes are chosen here.
"""

from __future__ import annotations

import math
import warnings
from dataclasses import dataclass

from cadbuildr.electronics.cables import End, Harness
from cadbuildr.electronics.cables.catalog import plug, section
from cadbuildr.foundation.compute_functions import component_frames
from cadbuildr.foundation.math_utils import quaternion_rotate_vector, tf_relative_to_frame
from cadbuildr.vendors.robotis.cables import ROBOT_CABLE_X3P

SERVO_PLUG, JUMPER = "jst-eh-3", "dupont-m-{}"
X3P = 180.0  # the cable in the box of every servo


@dataclass(frozen=True)
class Tip:
    """An end of a cable on the component ``on``. ``port``: a port's name, or a point with two
    directions, outwards and across, in the component's frame. ``shift``: along the port's
    width, for one pin of a socket. ``finish``: how wires without a plug end. ``along``: points of the route, from the plug on, in the
    frame of the component ``by`` (``on`` if left out), which must move with ``on``."""

    on: str
    port: object
    plug: str | None = None
    along: tuple = ()
    shift: float = 0.0
    by: str | None = None
    finish: str | None = None


@dataclass(frozen=True)
class Cable:
    name: str
    kind: object
    length: float | None  # over the plugs; None: a tail that leaves the arm
    a: Tip
    b: Tip


def _add(p, d, k=1.0):
    return tuple(a + k * b for a, b in zip(p, d))


def _unit(v):
    n = math.sqrt(sum(c * c for c in v))
    return tuple(c / n for c in v)


def _long(points):
    return sum(math.dist(p, q) for p, q in zip(points, points[1:]))


def hang(p, u, q, v, length, n=28):
    """Points of a smooth loop of a given length that leaves ``p`` along ``u`` and arrives at
    ``q`` against ``v``. The second value is False when the length does not reach."""

    def curve(h):
        c, d = _add(p, u, h), _add(q, v, h)
        out = []
        for i in range(n + 1):
            t = i / n
            w = ((1 - t) ** 3, 3 * t * (1 - t) ** 2, 3 * t * t * (1 - t), t**3)
            out.append(tuple(w[0] * a + w[1] * b + w[2] * c_ + w[3] * e for a, b, c_, e in zip(p, c, d, q)))
        return out

    low, high = 4.0, 600.0
    if _long(curve(low)) > length:
        return curve(low), False
    for _ in range(40):
        mid = (low + high) / 2
        low, high = (mid, high) if _long(curve(mid)) < length else (low, mid)
    return curve(low), True


def rounded(points, radius, step=15.0):
    """The points of a polyline with its corners on arcs; first and last stay."""
    out, last = [points[0]], len(points) - 1
    for k in range(1, last):
        a, b, c = points[k - 1 : k + 2]
        u, v = _unit(_add(a, b, -1)), _unit(_add(c, b, -1))
        half = (math.pi - math.acos(max(-1.0, min(1.0, sum(x * y for x, y in zip(u, v)))))) / 2
        if half < 1e-3:
            out.append(b)
            continue
        room = min(math.dist(a, b) * (0.99 if k == 1 else 0.49), math.dist(b, c) * (0.99 if k == last - 1 else 0.49))
        r = min(radius, room / math.tan(half))
        axis = _unit(_add(u, v))
        centre = _add(b, axis, r / math.cos(half))
        across = _unit(_add(v, u, -1))
        n = max(2, math.ceil(math.degrees(2 * half) / step))
        for m in range(n + 1):
            t = -half + 2 * half * m / n
            out.append(_add(_add(centre, axis, -r * math.cos(t)), across, r * math.sin(t)))
    return out + [points[-1]]


def _mover(part, frames):
    """Function that carries a point, or a direction, from a component's frame to the arm's."""
    at, q = tf_relative_to_frame(part.frame, frames)

    def move(point, turn=False):
        out = quaternion_rotate_vector(list(q), [float(c) for c in point])
        return tuple(float(c) + (0.0 if turn else float(t)) for c, t in zip(out, at))

    return move


def _end(tip, frames, parts):
    """Position, direction and width axis of a port in the arm, and the ``along`` points there."""
    if isinstance(tip.port, str):
        source = getattr(parts[tip.on], "_source_component", parts[tip.on])
        node = next(i for i in source.interfaces if i.anchor.name.value == tip.port)
        at, q = tf_relative_to_frame(node.anchor.frame, frames)
        at = tuple(map(float, at))
        z, x = (tuple(map(float, quaternion_rotate_vector(list(q), e))) for e in ([0.0, 0.0, 1.0], [1.0, 0.0, 0.0]))
    else:
        move = _mover(parts[tip.on], frames)
        at, z, x = move(tip.port[0]), move(tip.port[1], turn=True), move(tip.port[2], turn=True)
    move = _mover(parts[tip.by or tip.on], frames)
    return _add(at, x, tip.shift), z, x, [move(p) for p in tip.along]


def routes(arm, cables):
    """``{name: (points, reaches)}`` of every cable from plug to plug, in the arm's frame."""
    frames = component_frames(arm)
    parts = {c.name.value: c for c in arm.components}
    out = {}
    for c in cables:
        ends = [_end(t, frames, parts) for t in (c.a, c.b)]
        deep = [plug(t.plug).depth if t.plug else 0.0 for t in (c.a, c.b)]
        legs, bend = [], section(c.kind).min_bend_radius()
        for (at, z, _, along), d, tip in zip(ends, deep, (c.a, c.b)):
            legs.append(rounded([_add(at, z, d), *along], max(5.0 if tip.finish == "ferrule" else 9.0, 1.03 * bend)) if along else [_add(at, z, d)])
        go = [_unit(_add(leg[-1], leg[-2], -1)) if len(leg) > 1 else end[1] for leg, end in zip(legs, ends)]
        if c.length is None:
            points, reaches = legs[0] + legs[1][::-1], True
        else:
            free = c.length - sum(deep) - sum(map(_long, legs))
            loop, reaches = hang(legs[0][-1], go[0], legs[1][-1], go[1], free)
            points = legs[0][:-1] + loop + legs[1][::-1][1:]
        out[c.name] = (points, reaches, ends)
    return out


def harness(arm, cables, name):
    """All cables of an arm as one :class:`Harness`, built into the arm."""
    made = Harness(name, strict=True)
    arm.short_cables = []
    for c in cables:
        points, reaches, ends = arm.cable_routes[c.name]
        if not reaches:
            arm.short_cables.append(c.name)
        kind = section(c.kind)
        a, b = (End((at, z, x), connector=t.plug, label=t.on, lead=0.0, finish=t.finish) for (at, z, x, _), t in zip(ends, (c.a, c.b)))
        via = []
        for p in points:
            if min(math.dist(p, q) for q in (points[0], points[-1], *via[-1:])) > 0.4:
                via.append(p)
        made.run(c.name, kind, a, b, via=via, slack=1.0, bend_radius=kind.min_bend_radius())
    if arm.short_cables:
        warnings.warn(f"too short in this pose: {', '.join(arm.short_cables)}", stacklevel=3)
    made.build(arm)
    return made


def _hand(to_gripper):
    """The three robot cables after the elbow, the same on both arms."""
    link = lambda name, a, b: Cable(name, ROBOT_CABLE_X3P, X3P, a, b)  # noqa: E731
    gap = ((-13.2, -91.5, -5.4), (-13.2, -86.7, -10.8), (-30.0, -81.2, -12.6))  # out between the servo and the fork
    front = ((7.7, 8.1, -12.4), (7.7, 22.0, -12.4))  # out over the bracket's floor
    behind = ((7.7, -8.1, -12.4), (7.7, -16.8, -12.4), (26.0, -20.5, -12.4))
    return (
        link("BUS-WRIST", Tip("elbow_servo", "bus_b", SERVO_PLUG), Tip("wrist_servo", "bus_b", SERVO_PLUG)),
        link("BUS-ROLL", Tip("wrist_servo", "bus_a", SERVO_PLUG, gap, by="forearm"), Tip("roll_servo", "bus_a", SERVO_PLUG, front, by="wrist_bracket")),
        link("BUS-GRIPPER", Tip("roll_servo", "bus_b", SERVO_PLUG, behind, by="wrist_bracket"), Tip("gripper_servo", to_gripper, SERVO_PLUG)),
    )


FORWARD, SIDE, UP = (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0)


def _back(v):
    return tuple(-c for c in v)


# -- follower: 12 V straight to the two large servos, 5 V through the reducer to the small ones.
# The jumper wires lose their pin at the reducer: a ferrule goes into its screw terminal.
# A tail is "attached": the lead goes on, to the power supply or the computer.
_FLOOR = 1.4  # a cable that lies on the table
_JOIN_12 = ((-88.0, 75.0, 2.0), (-1.0, 0.0, 0.0), FORWARD)  # robot cable and jumper wires meet here
_JOIN_5 = ((40.0, -46.0, 56.0), UP, SIDE)
FOLLOWER_CABLES = (
    Cable("12V-BUS", "jumper-3c", 200.0, Tip("servo_board", "port_J-SERVO2", JUMPER.format(3), ((-42.8, -23.9, 43.0), (-58.0, -10.0, 43.0)), by="base"),
          Tip("base", (_JOIN_12[0], SIDE, FORWARD), JUMPER.format(3))),
    Cable("BUS-PAN", ROBOT_CABLE_X3P, X3P, Tip("base", _JOIN_12, SERVO_PLUG),
          Tip("pan_servo", "bus_a", SERVO_PLUG, ((-12.3, -2.0, _FLOOR), (-24.0, -2.0, _FLOOR)), by="base")),
    Cable("BUS-LIFT", ROBOT_CABLE_X3P, X3P, Tip("pan_servo", "bus_b", SERVO_PLUG, ((12.4, -2.0, _FLOOR), (24.0, -2.0, _FLOOR)), by="base"),
          Tip("lift_servo", "bus_a", SERVO_PLUG, ((18.5, -14.0, 6.4), (27.0, -14.0, 8.0)), by="shoulder")),
    Cable("REDUCER-IN", "jumper-2c", 200.0, Tip("servo_board", "port_J-SERVO1", JUMPER.format(2), (), 1.27),
          Tip("voltage_reducer", "port_J-IN", None, ((14.4, -33.35, 10.2), (14.4, -36.0, 22.0)), by="base", finish="ferrule")),
    Cable("REDUCER-OUT", "jumper-2c", 200.0, Tip("voltage_reducer", "port_J-OUT", None, ((100.1, -32.75, 10.2), (97.0, -40.0, 27.0)), by="base", finish="ferrule"),
          Tip("shoulder", (_JOIN_5[0], _back(UP), SIDE), JUMPER.format(2), (), 1.27)),
    Cable("5V-DATA", "jumper-1c", 200.0, Tip("servo_board", "port_J-SERVO1", JUMPER.format(1), ((-57.3, -23.9, 43.0), (-48.0, -40.0, 46.0)), -2.54, "base"),
          Tip("shoulder", (_JOIN_5[0], _back(UP), SIDE), JUMPER.format(1), (), -2.54)),
    Cable("BUS-ELBOW", ROBOT_CABLE_X3P, X3P, Tip("shoulder", _JOIN_5, SERVO_PLUG), Tip("elbow_servo", "bus_a", SERVO_PLUG)),
    *_hand("bus_a"),
    Cable("POWER-12V", "dc-power-cable", None, Tip("servo_board", "port_J-DC", "barrel-5.5x2.1"),
          Tip("base", ((-56.0, -135.0, 2.2), FORWARD, SIDE), None, ((-55.8, -105.0, 2.2), (-55.8, -90.0, 16.6)), finish="attached")),
    Cable("USB", "usb-c-cable", None, Tip("servo_board", "port_J-USB", "usb-c"),
          Tip("base", ((-33.0, -135.0, 2.0), FORWARD, SIDE), None, ((-33.2, -100.0, 2.0), (-33.2, -86.0, 12.7)), finish="attached")),
)  # fmt: skip

# -- leader: 5 V, one chain
_JOIN_L = ((-92.0, 48.0, 2.0), SIDE, FORWARD)
LEADER_CABLES = (
    Cable("5V-BUS", "jumper-3c", 200.0, Tip("servo_board", "port_J-SERVO2", JUMPER.format(3)),
          Tip("platform", (_JOIN_L[0], _back(SIDE), FORWARD), JUMPER.format(3))),
    Cable("BUS-PAN", ROBOT_CABLE_X3P, X3P, Tip("platform", _JOIN_L, SERVO_PLUG),
          Tip("pan_servo", "bus_a", SERVO_PLUG, ((25.0, 8.1, 36.0), (-20.0, 8.1, 34.0)), by="platform")),
    Cable("BUS-LIFT", ROBOT_CABLE_X3P, X3P, Tip("pan_servo", "bus_b", SERVO_PLUG, ((25.0, -8.1, 36.0), (52.0, -8.1, 36.0)), by="platform"),
          Tip("lift_servo", "bus_a", SERVO_PLUG)),
    Cable("BUS-ELBOW", ROBOT_CABLE_X3P, X3P,
          Tip("lift_servo", "bus_b", SERVO_PLUG, ((13.3, -1.5, 21.1), (13.2, -9.5, 11.5), (24.0, -19.0, 6.0)), by="side_frame"),
          Tip("elbow_servo", "bus_a", SERVO_PLUG)),
    *_hand("bus_b"),
    Cable("POWER-5V", "dc-power-cable", None, Tip("servo_board", "port_J-DC", "barrel-5.5x2.1"),
          Tip("platform", ((-35.0, -112.0, 2.2), FORWARD, SIDE), None, ((-35.3, -84.0, 2.2), (-35.3, -60.0, 69.6)), finish="attached")),
    Cable("USB", "usb-c-cable", None, Tip("servo_board", "port_J-USB", "usb-c"),
          Tip("platform", ((-12.0, -112.0, 2.0), FORWARD, SIDE), None, ((-12.7, -80.0, 2.0), (-12.7, -56.0, 65.7)), finish="attached")),
)  # fmt: skip

#: Range of the pan joint in which every cable reaches, the other joints at zero. The reducer
#: stands on the follower's base, so its wires bridge the joint.
PAN_WITH_CABLES = {"follower": (-95.0, 135.0), "leader": (-180.0, 180.0)}

__all__ = ["PAN_WITH_CABLES", "FOLLOWER_CABLES", "LEADER_CABLES", "Cable", "Tip", "hang", "harness", "routes"]
