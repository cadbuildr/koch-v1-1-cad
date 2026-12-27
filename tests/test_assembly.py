"""The two arms: joints land where they belong, and nothing clashes on the way."""

from functools import lru_cache
from itertools import combinations

import castiron
import numpy as np
import pytest
from cadbuildr.foundation.compute_functions import component_frames
from cadbuildr.foundation.interfaces import ScrewHole
from cadbuildr.foundation.interfaces.connect import spec_of
from cadbuildr.foundation.interference import solid_overlap
from cadbuildr.foundation.math_utils import quaternion_rotate_vector, tf_relative_to_frame
from cadbuildr.stdlib.fasteners import Fastener, HexNut, HexStandoff

import koch
from koch import JOINTS, Pose

ARMS = {"follower": (koch.FollowerArm, koch.FOLLOWER_LIMITS), "leader": (koch.LeaderArm, koch.LEADER_LIMITS)}
TOUCH = 0.6  # mm3 two parts may share: the ranges end where a clash of this size starts

HOME = Pose()
POSES = {
    "home": HOME,
    "reach": Pose(lift=45, elbow=-35, wrist=-65, gripper=30),
    "pick": Pose(pan=-35, lift=30, elbow=-15, wrist=-15, gripper=12),
    "tucked": Pose(lift=-35, elbow=30, wrist=0),
    "up": Pose(pan=25, lift=-10, elbow=-35, wrist=-50, gripper=40),
    "sideways": Pose(pan=-80, lift=20, elbow=-20, wrist=-40, roll=-45, gripper=15),
}


def ends(limits):
    """Every joint at both ends of its range, the others at zero."""
    return {f"{j}={v}": Pose(**{j: v}) for j in JOINTS for v in limits[j]}


CASES = [(arm, name, pose) for arm, (_, limits) in ARMS.items() for name, pose in {**POSES, **ends(limits)}.items()]


ELECTRONICS = {"servo_board", "voltage_reducer"}
BOARD = "electronics"


@lru_cache(maxsize=8)
def bodies(arm, pose, **size):
    """Every body of an arm by the name of its part; the electronics are made of many."""
    made = ARMS[arm][0](pose, cables=False, **size)
    names, found = {c.name.value for c in made.components}, {}
    for i, d in enumerate(castiron.compile_meshes(made)):
        name = d["name"] if d["name"] in names - ELECTRONICS else f"{BOARD} {i}"
        assert name not in found
        found[name] = (np.reshape(d["vertices"], (-1, 3)), np.reshape(d["triangles"], (-1, 3)))
    assert {n.split()[0] for n in found} == names - ELECTRONICS | {BOARD}
    return found


@lru_cache(maxsize=2)
def threads(arm):
    """Every screw with what it turns into, at rest: name -> (part, reach, hole, d)."""
    made = ARMS[arm][0](cables=False)
    frames = component_frames(made)

    def world(component, name):
        anchor = next(a for a in component.anchors if a.name.value == name)
        t, q = tf_relative_to_frame(anchor.frame, frames)
        return np.array(t), np.array(quaternion_rotate_vector(list(q), [0.0, 0.0, 1.0]))

    screws, holes = [], []
    for c in made.components:
        name, part = c.name.value, c._source_component
        if isinstance(part, Fastener):
            screws.append((name, part, *world(c, "head_seat")))
        elif isinstance(part, HexStandoff):
            holes.append((name, *world(c, "top"), part.length))
        elif isinstance(part, HexNut):
            # the shank comes in through the seat and may pass the nut
            holes.append((name, *world(c, "bottom"), 99.0))
        else:
            for node in getattr(part, "interfaces", []):
                spec = spec_of(node)
                if isinstance(spec, ScrewHole) and spec.thread:
                    holes.append((name, *world(c, node.anchor.name.value), spec.depth))
    found = {}
    for name, screw, seat, down in screws:
        into = []
        for part, face, out, deep in holes:
            along = (face - seat) @ down
            off = np.linalg.norm(face - seat - along * down)
            if off < 0.2 and down @ out < -0.999 and -1e-6 < along < screw.body_height:
                into.append((along, part, deep))
        found[name] = [(part, screw.body_height - along, deep, 2 * screw.body_radius) for along, part, deep in sorted(into)]
    return found


def clashes(solids, arm):
    into = {name: {part for part, *_ in found} for name, found in threads(arm).items()}
    found = {}
    for a, b in combinations(sorted(solids), 2):
        if a.startswith(BOARD) and b.startswith(BOARD):
            continue  # pins stand in the board's own holes
        if a in into.get(b, ()) or b in into.get(a, ()):
            continue  # a thread and its hole, checked below
        (va, _), (vb, _) = solids[a], solids[b]
        if (np.minimum(va.max(0), vb.max(0)) - np.maximum(va.min(0), vb.min(0)) > 1e-3).all():
            volume = solid_overlap(solids[a], solids[b])[0]
            if volume > TOUCH:
                found[a, b] = round(volume, 2)
    return found


@pytest.mark.parametrize("arm,name,pose", CASES, ids=[f"{a}-{n}" for a, n, _ in CASES])
def test_nothing_clashes(arm, name, pose):
    assert clashes(bodies(arm, pose), arm) == {}


@pytest.mark.parametrize("name", POSES)
@pytest.mark.parametrize("arm,size", [("follower", {"upper": 140.3}), ("leader", {"upper": 132.5, "height": 70.0})])
def test_longer_arms_do_not_clash(arm, size, name):
    assert clashes(bodies(arm, POSES[name], **size), arm) == {}


def test_the_check_finds_a_part_that_is_moved():
    solids = dict(bodies("follower", HOME))
    v, t = solids["elbow_servo"]
    solids["elbow_servo"] = (v + [2.0, 0.0, 0.0], t)  # 0.25 mm of play on each side
    assert any("elbow_servo" in pair for pair in clashes(solids, "follower"))


@pytest.mark.parametrize("arm", ARMS)
@pytest.mark.parametrize("joint", JOINTS)
def test_joints_stop_at_their_range(arm, joint):
    make, limits = ARMS[arm]
    for value in (limits[joint][0] - 1, limits[joint][1] + 1):
        if abs(value) <= 180:
            with pytest.raises(Exception):
                make(Pose(**{joint: value}))


def centre(arm, name):
    v = bodies(arm, HOME)[name][0]
    return (v.min(0) + v.max(0)) / 2


@pytest.mark.parametrize("arm,height,upper", [("follower", 56.31, 109.31), ("leader", 93.0, 102.67)])
def test_joint_axes_are_where_they_belong(arm, height, upper):
    """Height of the shoulder axis, and the distances from shoulder to elbow to wrist."""
    level = [0, 1, 1] if arm == "follower" else [1, 0, 1]  # leaves out the direction of the axes
    lift, elbow, wrist = (centre(arm, f"{j}_servo_idler") * level for j in ("lift", "elbow", "wrist"))
    assert lift[2] == pytest.approx(height, abs=0.05)
    assert np.linalg.norm(elbow - lift) == pytest.approx(upper, abs=0.05)
    assert np.linalg.norm(wrist - elbow) == pytest.approx(100.51, abs=0.05)


def test_the_gripper_opens():
    def gap(pose):
        solids = bodies("follower", pose)
        low = [solids[n][0][solids[n][0][:, 2] < 62] for n in ("fixed_finger", "moving_finger")]
        return low[0][:, 0].min() - low[1][:, 0].max()

    assert 0 < gap(HOME) < 5
    assert gap(HOME.turned(gripper=20)) > gap(HOME) + 10


@pytest.mark.parametrize("arm", ARMS)
def test_every_screw_turns_into_one_thread(arm):
    for name, found in threads(arm).items():
        assert len(found) == 1, (name, found)
        _, reach, deep, d = found[0]
        assert reach >= d - 1e-6, (name, reach)
        assert reach <= deep + 1e-6, (name, reach, deep)


@pytest.mark.parametrize("arm", ARMS)
def test_every_hole_of_the_printed_parts_has_its_screw(arm):
    made = ARMS[arm][0]()
    names = {c.name.value for c in made.components}
    for c in made.components:
        part = c._source_component
        for node in getattr(part, "interfaces", []) if hasattr(part, "SCREWS") else ():
            if node.group is not None:
                group, k = node.anchor.name.value.rsplit("_hole_", 1)
                assert {f"{c.name.value}_{group}_screw_{k}", f"{group}_screw_{k}"} & names, (c.name.value, group, k)


@pytest.mark.parametrize("arm", ARMS)
def test_the_joints_are_sound(arm):
    found = ARMS[arm][0](POSES["pick"]).check(recursive=False)
    assert [i for i in found if i["severity"] == "error"] == []


@pytest.mark.parametrize("arm", ARMS)
@pytest.mark.parametrize("joint", ("lift", "elbow", "wrist", "roll", "gripper"))
def test_screws_and_horn_turn_with_the_part(arm, joint):
    """Each keeps its place on the part it holds when the joint turns."""
    part = {"lift": "upper_arm", "elbow": "forearm", "wrist": "wrist_bracket", "roll": {"follower": "fixed_finger", "leader": "handle"}[arm], "gripper": {"follower": "moving_finger", "leader": "trigger"}[arm]}[joint]
    places = []
    for pose in (HOME, Pose(**{joint: 20.0})):
        made = ARMS[arm][0](pose, cables=False)
        frames, by_name = component_frames(made), {c.name.value: c for c in made.components}

        def points(name):
            t, q = tf_relative_to_frame(by_name[name].frame, frames)
            return np.array([np.add(t, quaternion_rotate_vector(list(q), p)) for p in ([0.0, 0.0, 0.0], [50.0, 0.0, 0.0], [0.0, 50.0, 0.0])], dtype=float)

        places.append({n: points(n) for n in (part, f"{part}_horn_screw_1", f"{joint}_servo_horn", f"{joint}_servo")})
    for name in (f"{part}_horn_screw_1", f"{joint}_servo_horn", f"{joint}_servo"):
        spans = [np.linalg.norm(p[part][:, None] - p[name][None], axis=2) for p in places]
        assert (np.abs(spans[0] - spans[1]).max() < 1e-6) == (name != f"{joint}_servo")
