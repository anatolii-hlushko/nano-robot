# Finding Luigi: strategy and tools

Written 2026-12-19, after four runs. This is a design, not built yet.

## 1. What went wrong, and why

| Problem in the runs | Root cause |
|---|---|
| Lost track of position, drove in circles among look-alike corners | No odometry: no encoders, no IMU. Dead reckoning drifts because speed changes with the battery (3–7 cm/s), the tank veers left or right, and it slips against walls. |
| Called a passage a dead end when it wasn't (T1) | A single 54° view, taken head-on, of a gap that only shows side-on. No map of seen versus unseen space. |
| Used most of the battery on few moves | Every step went through me: photo, my reasoning (30–60 s), command. That's only about 20–30 decisions in 15 minutes. |
| Rode up onto blocks three times | No check of pitch or wall distance while moving, and moves were blind 1–3 s pulses. |
| Nearly missed Luigi | Looked only at single snapshots between moves, and only where I happened to point the camera. |

The biggest gain isn't a cleverer search order. It's moving the control loop off me and onto the computer, at 5–10 Hz, with real localization.

## 2. What the hardware offers

- Camera: OV2640, about 54°×42° FOV, mounted level about 3 cm above the floor. MJPEG stream up to 20 fps (`STREAM_MAX_FPS`) at port 81, sizes 160×120 to 800×600.
- Drive: two tracks, open loop, WebSocket commands. The failsafe stops the tank after 500 ms without a command.
- No IMU, no encoders, no distance sensor.
- The PC does all the computing. It has Python 3.11 but neither OpenCV nor numpy yet (they'd need a `pip install`).

## 3. Strategy: autonomous explorer on the PC, with me as supervisor

```
 tank camera ──MJPEG 10 fps──►  PC: explorer process (Python + OpenCV)
                                 ├─ visual odometry (floor plane)       → pose x, y, θ
                                 ├─ "camera lidar" (floor/wall boundary) → range scan
                                 ├─ occupancy grid SLAM                  → map
                                 ├─ frontier exploration + A* path       → next goal
                                 ├─ Luigi detector on every frame        → alert + photo
                                 └─ safety: climb / blur / wall distance → stop, back off
 tank tracks ◄──WebSocket 10 Hz──┘
 Claude (via MCP): start mission, watch map, confirm detections, decide edge cases
```

### 3.1 Localization: floor-plane visual odometry (the key piece)

The camera is level at a known height above a flat, textured wooden floor. That makes monocular odometry well-posed: no scale ambiguity.

1. Warp the bottom part of each frame (the floor) to a top-down view with a fixed homography from f ≈ 785 px and h ≈ 3 cm. This is inverse perspective mapping. In that view, 1 pixel is a known number of millimetres.
2. Track floor features (wood grain) between frames with ORB or Lucas–Kanade optical flow.
3. Fit a 2-D rigid transform (dx, dy, dθ) with RANSAC, then accumulate the pose.
4. Use it to close the loop on the motors: drive straight by correcting the measured heading, so veering goes away, and turn to exact angles. That gets rid of guessed spin times like "300 ms ≈ 45°".
5. Calibrate camera height and focal length once by driving a known distance at the start.

Fallback: when the floor isn't visible (nose against a wall), use dead reckoning from the self-calibrated motor model for at most about 1 s.

Why not ORB-SLAM3 or RTAB-Map? Monocular full SLAM needs parallax and texture. Here the camera is 3 cm high, the blocks are plain single-coloured plastic, and the views are close and often blurry. It would lose tracking constantly. A 2-D floor-plane method fits the problem much better and is far simpler.

### 3.2 Mapping: a "camera lidar" into an occupancy grid

1. Segment floor from blocks. The floor is low-saturation brown wood. The blocks are saturated pink, purple, teal, orange and lime. A per-pixel HSV classifier, tuned on the photos already in `photos/`, should do it.
2. For each image column, find the lowest non-floor pixel, the wall's foot. Distance = f·h / (row − horizon). That gives an 80–160-ray range scan across the 54° view, out to about 40 cm.
3. Insert the scans into a 2-D occupancy grid (5 mm cells, about 1.5 m × 1.5 m) at the odometry pose. Cells along each ray become free, and the end cell becomes occupied.
4. Correct drift. **Tested in simulation:** grid scan matching made things worse here, because the camera can't see anything closer than ~7.8 cm, so in 7 cm corridors it is blind exactly while turning. What works is the **wall-alignment ("Manhattan") correction**. Block walls run in two perpendicular directions, so straight wall runs in each scan give the heading error modulo 90°. With 3% distance and 5% turn errors it cut the final heading error from 31° to under 1°, and the position error to about 1 cm (`explorer/sim.py`). Scan matching stays in the code, switched off.
5. Recognize places by landmarks visible above the walls: the dollhouse and window, the TV stand, the bike, and the lime block. Their bearing fixes the heading even when odometry has drifted.

**Rebuild the map on every pass.** Each run starts with an empty grid, because the maze or Luigi may have moved. The previous run's map is used only as a hint for where to look first, never as truth. Seen cells are marked with this run's timestamp, so "checked" always means checked during the current pass.

### 3.3 Exploration: frontiers, with a rule against declaring dead ends too early

- A **frontier** is a free cell next to unknown space. The explorer always drives to the nearest reachable one, by A* over the grid with obstacles inflated by the tank's radius of about 2.5 cm.
- Nothing is "closed" until the grid shows wall cells along its whole boundary, seen from at least two poses at least 30° apart. That's the T1 lesson: a gap hidden behind a wall end shows up as unknown cells, so it stays a frontier.
- At every junction and dead end, take a 360° scan. At every corner, look side-on from the opposite side of the passage.
- The search is complete only when no reachable frontier is left. The map then shows that, which is honest evidence for a "not found" report.

### 3.4 Luigi detection on every frame

Run it on the stream, not on occasional snapshots, so he's caught even in passing:

1. Colour gate (cheap, every frame): a blob of Luigi green (cap and shirt) next to blue (overalls), at floor level. It must reject the lime blocks, which are yellow-green, saturated and box-shaped.
2. Confirmation (on candidate frames only): compare the crop with the reference photo `photos/Luigi_run2.jpg` using CLIP or OWL-ViT ("a Luigi figurine"), running locally on the PC. A plainer option is ORB feature matching against the reference.
3. On a hit: stop, drive to about 10 cm away, take a sharp full-resolution photo, mark the position on the map, then I confirm the photo before reporting.

### 3.5 Safety and image quality

- **Climb detection:** the horizon row jumps, the ceiling appears, or the floor disappears. Then stop at once and reverse along the last path. It runs every frame.
- **Wall distance:** keep at least 3 cm from walls using the range scan. Slow down within 8 cm. This stops the tank scraping and wedging into corners.
- **Sharp photos:** take decision photos only after a stop of about 150 ms. Reject blurry frames with a variance-of-Laplacian check.
- **Battery:** a mission timer starts at the first command. With about 3 minutes left the explorer reports and finishes the nearest frontier, and it doesn't start long legs.

## 4. Tools to build

New tools for the MCP server (`mcp/nanotank_mcp.py`), so each of my calls does a lot:

| Tool | Does |
|---|---|
| `calibrate` | 30 s routine: measures speed, spin rate and track trim from odometry. |
| `scan` | 360° spin, returns the range scan, updates the map, returns a panorama strip. |
| `explore` (`start` / `status` / `stop`) | Runs the autonomous frontier explorer in the background. `status` returns the map image, coverage, frontiers left, time used and any detections. |
| `goto` x, y | Path-plans and drives there in closed loop. |
| `map` | The current occupancy grid as an image, with the route, the checked areas and the frontiers. |
| `detections` | Luigi candidates with photo, confidence and map position. |

The explorer itself is a separate module, `explorer/`, holding odometry, scan, grid, planner, detector and safety code. It needs `opencv-python` and `numpy`, and optionally `open_clip_torch` for confirming detections.

## 5. Optional upgrades, from biggest gain to smallest

1. **An overhead phone or webcam with an ArUco marker on the tank** gives a ground-truth position at 30 fps, and the map comes straight from the overhead image. It's the most reliable option, but it changes the challenge, since the robot would no longer navigate by its own camera.
2. **A VL53L5CX 8×8 multi-zone ToF sensor** on the XIAO's I²C gives a real range scan, independent of lighting and colour.
3. **An IMU** (e.g. an MPU-6050) gives a drift-free heading for turns and directly detects pitch, meaning climbing.
4. **A wider lens** (120–160° OV2640 module) means fewer spins and sees side openings like T1 without turning.

## 6. Build order

1. **Phase 1, about a day:** stream reader, floor segmentation, range scan, floor-plane odometry, then closed-loop "drive straight" and "turn by angle". Test them against today's photos and a short live run.
2. **Phase 2:** occupancy grid, scan matching, `map` and `scan` tools, rebuilt fresh every pass.
3. **Phase 3:** frontier explorer, A*, safety layer, `explore` tool.
4. **Phase 4:** Luigi detector (colour gate, then CLIP/ORB confirmation) and the `detections` tool.
5. **Phase 5, optional:** ToF or IMU hardware.

**Success criteria:** the tank maps the whole maze within one battery, the map shows no reachable frontier left, every corner is seen from two angles, and Luigi is found and photographed, or reported "not found" with the finished map as evidence.
