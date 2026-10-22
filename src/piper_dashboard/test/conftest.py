import os
import sys

# run from the source tree without installing: python3 -m pytest src/piper_dashboard/test
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "piper_teleop_bridge"))
