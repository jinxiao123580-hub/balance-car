"""Compatibility entry point; the active estimator is x-io Fusion.

The former Kalman fixture remains in attitude_host/attitude_guard_test.cpp as
historical evidence; the pre-Fusion runner is archived with the 20261130 build.
"""
from pathlib import Path
import runpy

runpy.run_path(str(Path(__file__).with_name('run_fusion_attitude_regressions.py')), run_name='__main__')
