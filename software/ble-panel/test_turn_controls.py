"""Compatibility entry point for the current SP motion regression suite."""
import runpy
from pathlib import Path
runpy.run_path(str(Path(__file__).with_name("test_sp_motion_controls.py")), run_name="__main__")
