"""The Koch v1.1 leader and follower robot arms, as parametric CAD."""

from .assembly import FOLLOWER_LIMITS, JOINTS, LEADER_LIMITS, FollowerArm, LeaderArm, Pose
from .bases import FollowerBase, FollowerShoulderRotation, LeaderBase, LeaderPlatform
from .dims import XL330, XL430, Servo
from .grippers import FollowerGripperMoving, FollowerGripperStatic, LeaderGripperHandle, LeaderGripperTrigger
from .links import ElbowToWrist, ElbowToWristExtension, FollowerShoulderToElbow, LeaderShoulderToElbow

__all__ = [
    "FOLLOWER_LIMITS",
    "JOINTS",
    "LEADER_LIMITS",
    "FollowerArm",
    "LeaderArm",
    "Pose",
    "XL330",
    "XL430",
    "ElbowToWrist",
    "ElbowToWristExtension",
    "FollowerBase",
    "FollowerGripperMoving",
    "FollowerGripperStatic",
    "FollowerShoulderRotation",
    "FollowerShoulderToElbow",
    "LeaderBase",
    "LeaderGripperHandle",
    "LeaderGripperTrigger",
    "LeaderPlatform",
    "LeaderShoulderToElbow",
    "Servo",
]
