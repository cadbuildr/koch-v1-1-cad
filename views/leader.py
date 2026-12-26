"""The leader arm, all joints at zero."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from cadbuildr.foundation import show

from koch import LeaderArm

show(LeaderArm())
