# Depth Anything V2 Small on the Chestnut

Only for the speed test `tools/ev6/depth_speed.py`. Nothing that drives or shows something loads it.

`depth_small_294x518.pkl`: weights of Depth Anything V2 Small (Apache 2.0, see LICENSE; github.com/DepthAnything/Depth-Anything-V2), 16 bit, for a picture of
518 x 294. Changed by us: the position table is cut to its middle 21 of 37 rows, and it was compiled for the Chestnut (gfx1200) with `plain_artifact_compiler.py`
on tinygrad's simulated AMD device. In: uint8 RGB, 294 x 518 x 3. Out: inverse depth without a scale.
