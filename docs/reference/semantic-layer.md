# Semantic segmentation layer fixes

AnyTraverse's traversability reaches Nav2 through
[semantic_segmentation_layer](https://github.com/karthiknambiar29/semantic_segmentation_layer), a costmap layer
that projects lidar points into the camera image and marks the costmap with the class of each pixel. Three bugs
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

## 3. Ditches were only marked at the far wall

The layer marks a cell when a lidar point lands on it. At a ditch the beams pass over the near edge and hit the far
wall, so the opening and the near edge stayed free, even when AnyTraverse marked the whole ditch. Plans then clipped
the near edge and robots fell in.

**Fix** (`drop_fill_distance`, metres, `0` = off): going outwards along one lidar column, if a traversable point is
followed by an obstacle point that is at most this far away and at least 15 cm lower, the cells between them are marked
too. Obstacles that stand up from the ground aren't affected, and nothing happens if AnyTraverse calls the far wall
traversable.

!!! warning "Keep it near 2 m"
    Far away the lidar rings are metres apart. With a larger limit, normal ground on hills looks like a drop and free
    ground gets blocked: robots circle near the start.

## Also added

`footprint_clearing_enabled` / `footprint_clearing_padding`: frees the ground under the robot, like Nav2's obstacle layer.

## Tests

Four new gtests (tile map clear, optical-name detection, projection frame choice, ditches against rocks and slopes).
All 23 of the layer's tests pass.

!!! warning "Real robots"
    Check that `camera_optical_frame` is set in `config/warthog` and `config/hound` of the containers repo. Also,
    in `config/warthog`, the global costmap's `tile_map_decay_time` is 3.0 s although its comment says "whole run",
    and the local vs. global `pointcloud_topic` differ (`/warthog/ouster/points` vs `/warthog/lidar/points`).
    These were left unchanged.
