# Semantic segmentation layer fixes

AnyTraverse's traversability reaches Nav2 through
[semantic_segmentation_layer](https://github.com/karthiknambiar29/semantic_segmentation_layer), a costmap layer
that projects lidar points into the camera image and marks the costmap with the class of each pixel. Two bugs
were found and fixed on the fork branch
[`sattwik-sahu/semantic_segmentation_layer@fix/sim-eval`](https://github.com/sattwik-sahu/semantic_segmentation_layer/tree/fix/sim-eval),
which the containers repo now uses as its submodule.

## 1. Clearing the costmap didn't clear the layer

`SemanticSegmentationLayer::reset()` reset the grid but not the `SegmentationBuffer`'s temporal tile map. After
`clear_entirely_*_costmap` the old cells came back on the next update, so laps weren't independent.

**Fix**: `reset()` also clears every buffer's tile map (`SegmentationTileMap::clear()`).

## 2. Projection into the image was done twice

With `camera_optical_frame: ""` (as in the Warthog config) the layer transformed points into the CameraInfo
`frame_id` and then always applied an extra physical → optical axis swap. Most drivers, Isaac Sim included, already
publish CameraInfo in an optical (REP-103) frame, so the swap happened twice and points landed on the wrong pixels.

**Fix**: a CameraInfo frame named `*optical_frame` / `*_optical` is treated as optical
(`SegmentationBuffer::isOpticalFrameName()`), and an explicit `camera_optical_frame` is used for the projection.
All sim configs set `camera_optical_frame: camera_optical_frame` explicitly.

## Tests

Three new gtests (tile map clear, optical-name detection, projection frame choice). All pass: 15/15
segmentation buffer tests and 7/7 layer tests, run in a `ros:jazzy-ros-base` container.

!!! warning "Real robots"
    Check that `camera_optical_frame` is set in `config/warthog` and `config/hound` of the containers repo. Also,
    in `config/warthog`, the global costmap's `tile_map_decay_time` is 3.0 s although its comment says "whole run",
    and the local vs. global `pointcloud_topic` differ (`/warthog/ouster/points` vs `/warthog/lidar/points`).
    These were left unchanged.
