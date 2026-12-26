"""The two arms: joints land where they belong, and nothing clashes on the way."""

from functools import lru_cache
from itertools import combinations

import castiron
import numpy as np
import pytest
from cadbuildr.foundation.interference import solid_overlap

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


BOARD = "servo_board"


@lru_cache(maxsize=8)
def bodies(arm, pose, **size):
    """Every body of an arm by the name of its part; the servo board is made of many."""
    made = ARMS[arm][0](pose, **size)
    names, found = {c.name.value for c in made.components}, {}
    for i, d in enumerate(castiron.compile_meshes(made)):
        name = d["name"] if d["name"] in names - {BOARD} else f"{BOARD} {i}"
        assert name not in found
        found[name] = (np.reshape(d["vertices"], (-1, 3)), np.reshape(d["triangles"], (-1, 3)))
    assert {n.split()[0] for n in found} == names
    return found


def clashes(solids):
    found = {}
    for a, b in combinations(sorted(solids), 2):
        if a.startswith(BOARD) and b.startswith(BOARD):
            continue  # pins stand in the board's own holes
        (va, _), (vb, _) = solids[a], solids[b]
        if (np.minimum(va.max(0), vb.max(0)) - np.maximum(va.min(0), vb.min(0)) > 1e-3).all():
            volume = solid_overlap(solids[a], solids[b])[0]
            if volume > TOUCH:
                found[a, b] = round(volume, 2)
    return found


@pytest.mark.parametrize("arm,name,pose", CASES, ids=[f"{a}-{n}" for a, n, _ in CASES])
def test_nothing_clashes(arm, name, pose):
    assert clashes(bodies(arm, pose)) == {}


@pytest.mark.parametrize("name", POSES)
@pytest.mark.parametrize("arm,size", [("follower", {"upper": 140.3}), ("leader", {"upper": 132.5, "height": 70.0})])
def test_longer_arms_do_not_clash(arm, size, name):
    assert clashes(bodies(arm, POSES[name], **size)) == {}


def test_the_check_finds_a_part_that_is_moved():
    solids = dict(bodies("follower", HOME))
    v, t = solids["elbow_servo"]
    solids["elbow_servo"] = (v + [2.0, 0.0, 0.0], t)  # 0.25 mm of play on each side
    assert any("elbow_servo" in pair for pair in clashes(solids))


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
