"""Compatibility entry point: main motion buttons now use distance mode."""
import runpy
from pathlib import Path
runpy.run_path(str(Path(__file__).with_name("test_distance_controls.py")),run_name="__main__")
