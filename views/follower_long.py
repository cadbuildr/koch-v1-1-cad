"""The follower with an upper arm 40 mm longer."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from cadbuildr.foundation import show

from koch import FollowerArm

show(FollowerArm(upper=140.3))
