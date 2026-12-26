"""The follower reaching out over the table, its gripper open."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from cadbuildr.foundation import show

from koch import FollowerArm, Pose

show(FollowerArm(Pose(pan=20, lift=45, elbow=-35, wrist=-65, gripper=30)))
