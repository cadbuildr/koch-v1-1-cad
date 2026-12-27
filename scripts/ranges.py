"""How far every joint turns before two parts touch.

Builds an arm once with all joints at zero, then turns everything behind a joint about its
axis, the other joints staying put, and looks for the first shared volume. Prints the
clashes at zero, the free range of each joint and what stops it.
Usage: ranges.py [follower|leader]
"""
import sys
import time

import castiron
import manifold3d as mf
import numpy as np

sys.path.insert(0, ".")
import koch  # noqa: E402

TOUCH = 0.5  # mm3 that count as contact
#: joint -> the first part it moves, and the servo it turns on; parts come in chain order
FIRST = {
    "follower": dict(pan="shoulder", lift="upper_arm", elbow="forearm", wrist="wrist_bracket", roll="fixed_finger", gripper="moving_finger"),
    "leader": dict(pan="side_frame", lift="upper_arm", elbow="forearm", wrist="wrist_bracket", roll="handle", gripper="trigger"),
}


BOARD, REDUCER = "servo_board", "voltage_reducer"  # made of many bodies, joined here into one


def solids(arm):
    out, names = {}, {c.name.value for c in arm.components}
    for d in castiron.compile_meshes(arm):
        v, f = np.reshape(d["vertices"], (-1, 3)), np.reshape(d["triangles"], (-1, 3))
        m = mf.Manifold(mf.Mesh(np.asarray(v, np.float32), np.asarray(f, np.uint32)))
        if m.status() != mf.Error.NoError:  # weld the corners first
            u, i = np.unique(v.round(4), axis=0, return_inverse=True)
            t = i.ravel()[f]
            t = t[(t[:, 0] != t[:, 1]) & (t[:, 1] != t[:, 2]) & (t[:, 0] != t[:, 2])]
            m = mf.Manifold(mf.Mesh(np.asarray(u, np.float32), np.asarray(t, np.uint32)))
        name = d["name"] if d["name"] in names else BOARD
        out[name] = (v, out[name][1] + m if name in out else m)
        if m.status() != mf.Error.NoError:
            print("not solid:", d["name"], m.status())
    return out


def turn(p, axis, degrees):
    a, k = np.radians(degrees), np.array(axis, float)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    R = np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K
    return np.column_stack([R, np.array(p) - R @ p])


def shared(a, b):
    A, B = a.bounding_box(), b.bounding_box()
    if any(min(A[i + 3], B[i + 3]) - max(A[i], B[i]) < 1e-3 for i in range(3)):
        return 0.0
    return (a ^ b).volume()


def matrix(frame):
    """Placement of a frame in the arm."""
    w, x, y, z = (float(getattr(v, "value", v)) for v in getattr(frame.quaternion, "value", frame.quaternion))
    m = np.eye(4)
    m[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    m[:3, 3] = [float(getattr(v, "value", v)) for v in getattr(frame.position, "value", frame.position)]
    return m if frame.top_frame is None else matrix(frame.top_frame) @ m


def axis_of(kind, joint):
    """Point and direction of a joint's axis: the anchors that meet there, at zero."""
    make = {"follower": koch.FollowerArm, "leader": koch.LeaderArm}[kind]
    a, b = (
        next(matrix(c.frame) for c in make(pose).components if c.name.value == FIRST[kind][joint])
        for pose in (koch.Pose(), koch.Pose(**{joint: 20.0}))
    )
    m = b @ np.linalg.inv(a)
    R = m[:3, :3]
    k = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2 * np.sin(np.radians(20)))
    return np.linalg.lstsq(np.eye(3) - R, m[:3, 3], rcond=None)[0], k


def main(kind):
    t0 = time.time()
    arm = {"follower": koch.FollowerArm, "leader": koch.LeaderArm}[kind]
    at0 = solids(arm(cables=False))
    names = [c.name.value for c in arm(cables=False).components if c.name.value != REDUCER]  # base first
    # a screw belongs in the threads and holes around it: only what is new counts below
    print(kind, len(names), "parts", round(time.time() - t0, 1), "s")
    base = {}
    for i, a in enumerate(names):
        for b in names[i + 1 :]:
            x = shared(at0[a][1], at0[b][1])
            if x > 0.01:
                base[a, b] = x
                print("   at zero:", a, b, round(x, 2))
    for joint, first in FIRST[kind].items():
        p, k = axis_of(kind, joint)
        i = names.index(first)
        moved, still = names[i:], names[:i]
        cells = {}

        def hit(angle):
            if angle not in cells:
                T = turn(p, k, angle)
                worst = (0.0, None)
                for a in moved:
                    A = at0[a][1].transform(T)
                    for b in still:
                        x = shared(A, at0[b][1]) - base.get((b, a), base.get((a, b), 0.0))
                        if x > worst[0]:
                            worst = (x, (a, b))
                cells[angle] = worst
            return cells[angle]

        ends = []
        for s in (-1, 1):
            last = 0.0
            for step in range(4, 184, 4):
                if hit(s * step)[0] > TOUCH:
                    lo, hi = last, float(step)
                    while hi - lo > 0.2:
                        mid = (lo + hi) / 2
                        lo, hi = (lo, mid) if hit(s * mid)[0] > TOUCH else (mid, hi)
                    ends.append((round(s * lo, 1), hit(s * hi)[1]))
                    break
                last = float(step)
            else:
                ends.append((s * 180, None))
        print(joint, "axis", np.round(k, 3).tolist(), "through", np.round(p, 2).tolist(), "free", ends, round(time.time() - t0, 1), "s", flush=True)


for kind in sys.argv[1:] or ("follower", "leader"):
    main(kind)
