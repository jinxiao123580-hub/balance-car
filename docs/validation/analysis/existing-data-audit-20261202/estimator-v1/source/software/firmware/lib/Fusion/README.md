# x-io Fusion (vendored AHRS subset)

Official upstream: https://github.com/xioTechnologies/Fusion
Pinned commit: `e660a6fdbc1663a99855c680be6683fbfc95e840` (retrieved 2026-11-30).
MIT license: see LICENSE.md. File hashes: upstream.json.

The AHRS source and its five dependency headers are unmodified upstream files.
No FusionBias is included: startup calibration remains in control/imu.cpp.
The BMI270 axis/rate/unit adapter is in src/control/attitude.cpp, outside this library.
Local library.json only enables PlatformIO's project-local library discovery.
