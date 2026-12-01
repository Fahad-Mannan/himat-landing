# tag36h11 source images

From https://github.com/AprilRobotics/apriltag-imgs (BSD 2-Clause, see LICENSE),
commit `f3fd9a7add5bfd82a886fc65240fdb8e3c9ac5a1` (2026-01-19), directory `tag36h11/`.

| File | sha256 |
|------|--------|
| tag36_11_00000.png (ID 0) | 48d811f770fc3595aaf5650a5fd8007843e7fece1f8fdcb94e0f113b4c9ed0c6 |
| tag36_11_00001.png (ID 1) | 2b30c316b3f8f32d80ba4e83feee8471c41a04aeba75bf1a23f1cf9c990394ce |

Each image is 10x10 px: a 1-cell white ring around the 8x8-cell black-bordered core.
The generator crops the 8x8 core, upscales it with nearest-neighbour, and models the white
border as a separate plate of the exact measured width (it is not 1 cell on our prints).
