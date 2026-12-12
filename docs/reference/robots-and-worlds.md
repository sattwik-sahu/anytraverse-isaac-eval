# Robots and worlds

## Robots

Every robot has the same sensors: an onboard camera (OAK-D Pro W optics, 640×480, 95° HFOV, tilted 10° down) at
the front top, and an Ouster OS1-32 lidar on a mast.

| | | |
|---|---|---|
| ![Jackal](../assets/robots/jackal.jpg) **Clearpath Jackal**: small, skid-steer, 1.5 m/s | ![Husky](../assets/robots/husky.jpg) **Clearpath Husky**: medium, skid-steer, 1.0 m/s | ![Warthog](../assets/robots/warthog.jpg) **Clearpath Warthog**: large, skid-steer, 2.0 m/s |
| ![Scout Mini](../assets/robots/scout_mini.jpg) **AgileX Scout Mini**: small, skid-steer, 1.5 m/s | ![Spot](../assets/robots/spot.jpg) **Boston Dynamics Spot**: legged, 1.2 m/s | ![Go2](../assets/robots/go2.jpg) **Unitree Go2**: legged, 1.0 m/s |

| Robot | Footprint (m) | Drive | Locomotion | Physics |
|---|---|---|---|---|
| Jackal | 0.50 × 0.43 | differential (4 wheels) | — | 60 Hz |
| Husky | 0.87 × 0.67 | differential (4 wheels) | — | 60 Hz |
| Warthog | 1.52 × 1.39 | differential (4 wheels) | — | 60 Hz |
| Scout Mini | 0.62 × 0.59 | differential (4 wheels) | — | 60 Hz |
| Spot | 0.87 × 0.44 | legged | Isaac Sim's bundled flat-terrain policy | 500 Hz |
| Go2 | 0.57 × 0.32 | legged | blind offroad policy trained for these worlds ([details](../parameters/policies.md)) | 200 Hz |

!!! note "The Jackal is black"
    Clearpath's Jackal model is black (with a dark grey top plate), like the real robot. That's correct, not a
    missing texture.

## Worlds

Six 120 × 120 m procedurally generated offroad worlds with rolling terrain (slopes mostly under 12°, a few
up to ~18°), vegetation, rocks, logs and water.

| World | | Start → goal |
|---|---|---|
| **w1 subtropical, wet, overcast**: dense forest, mud, wet grass, water | ![](../assets/worlds/w1_subtropical_wet__route0_35.jpg) | s1 → g1, 126 m path |
| **w2 open woodland, dry summer afternoon**: dry grass, dry soil, scattered trees | ![](../assets/worlds/w2_woodland_dry__route0_35.jpg) | s1 → g1, 123 m |
| **w3 rocky foothills, clear morning**: compact soil, grass, boulders | ![](../assets/worlds/w3_foothills_morning__route0_35.jpg) | s1 → g1, 126 m |
| **w4 mixed forest trail, fog, low light**: forest floor, mud, dense trees | ![](../assets/worlds/w4_forest_trail_fog__route0_35.jpg) | s1 → g1, 125 m |
| **w5 rocky scrubland, windy**: dry soil, gravel, sand, thorn trees, boulders | ![](../assets/worlds/w5_scrubland_windy__route0_35.jpg) | s1 → g1, 124 m |
| **w6 subalpine conifers, winter**: snow, frozen ponds, conifers | ![](../assets/worlds/w6_snow_conifer__route0_35.jpg) | s1 → g1, 123 m |

Each world folder (`assets/worlds/<world>/`) has the world (`<world>.usdz`, 0.5–1.1 GB, LFS) and `nav/`:
`experiments.yaml` (spawn/goal points s1–s8, g1–g8), `heightmap.npy` (0.25 m grid, used for spawn heights),
occupancy maps and `metadata.json` (surfaces, object counts, route checks).
