# explorer — autonomous maze search for the NanoTank

Runs on the PC (or a bigger machine), never on the ESP32. The tank streams video and takes track
commands; everything else happens here at ~10 Hz:

```
camera.py   MJPEG reader (newest frame only)
floor.py    floor colour model (1-3 colours, refit as light changes) + "camera lidar" range scan
odometry.py floor-plane visual odometry (metric: camera height is known)
mapper.py   occupancy-grid map, FRESH EVERY PASS -> maze-map/passes/<time>/ (map.png, route.csv, summary.json)
            heading kept straight by wall alignment (block walls run in two perpendicular directions)
drive.py    closed-loop straight/turn, wall stop, climb stop, motor model learned online for blind moments
planner.py  frontiers (unseen edges) + A* with wall clearance, unknown-cell cost, squeeze mode for tight gaps
explore.py  frontier exploration; doesn't give up early (retries failed frontiers while battery remains)
detect.py   runs ../finder on every few frames; a sighting stops the tank, which drives up and photographs it
mission.py  ties it all together in a background thread
```

## Run it

The finder needs PyTorch, so use the finder's Python for anything that searches for a target:

```powershell
..\finder\.venv\Scripts\python run_explore.py "Luigi figurine" --ref ..\finder\tests\samples\luigi_reference.jpg --colors green,blue
..\finder\.venv\Scripts\python run_explore.py --map-only --budget 300
python run_phase1.py fps                 # stream rate and still-tank odometry drift
python run_phase1.py route "f15 r90 f8 s"  # drive moves and save that pass's map
```

### From any MCP client

```powershell
claude mcp add tank-explorer -- C:\Projects\nano-robot\finder\.venv\Scripts\python.exe C:\Projects\nano-robot\explorer\mcp_server.py
```

Tools: `explore_start` (target, references, colours, battery budget), `explore_status` (state, log,
map stats, sighting, plus the live map and camera view as images), `explore_stop`. The mission
drives itself; the model only starts, watches and stops it, so slow replies cost no battery.

## Tests (offline)

```powershell
python test_floor.py --refit ..\maze-map\photos\*.jpg   # floor + range scan overlays -> out/
python test_odometry.py ..\maze-map\photos\A_start.jpg   # recovers simulated motion (~1 mm, 0.3 deg)
python sim.py                                            # mapping along a scripted route, with drifting odometry
python test_explore.py 20                                # full autonomous search in the simulated maze
```

Current simulated results: mapping a scripted route ends within about 1 cm and under 1 degree
with 3% distance and 5% turn errors. Full search finds the target hidden at the far end of the
maze in 12/20 runs (mean 67 s of driving); the misses get stuck at a 5 cm gap that leaves the
3.6 cm simulated tank only 0.7 cm each side.

## Fixes after the first live run (2026-12-20)

- **Turns** are measured from whole-image rotation (`odometry.RotationEstimator`), not the floor:
  a pure turn shifts every point by the same angle whatever its distance, so walls count too.
  Live, floor-only turn measurement was off by up to 180 deg in 7 cm corridors. Turns run at 45%.
- **Wall-ahead stop** looks only at the central +-6 deg and needs most of those rays blocked; a side
  wall at the edge of the view no longer stops the tank.
- **Getting unstuck** reverses only along the tank's own straight track (max 2 cm; the camera can't
  see behind, so a blind reverse could push into a wall), then turns toward the side with more open
  floor in the map and re-plans.
- **Staying inside**: rays that see floor all the way to the horizon look out of the maze (every
  corridor ends in a wall within range); cells beyond 15 cm along them, seen 3+ times, become
  'outside' (light blue on the map) and are never planned into. `--fence-behind CM` additionally
  forbids anything behind the start line, if the tank starts facing into the maze.

## Known limits (to check live)

- The camera sees nothing closer than ~7.5 cm (it sits 3 cm up, looking level). In 7 cm corridors it is
  blind to the side walls, so turns rely on the learned motor model and the map's wall alignment.
- Floor detection is weakest in dim, shadowed corners: unsure pixels count as wall (conservative).
- Climb detection is a rule on the live 10 Hz stream (floor ahead vanishes within 3 frames while
  no wall is near); it could not be validated on saved photos, which are seconds apart.
- Grid scan matching is implemented but off: in simulation it made positions worse.
- The tank's width is assumed ~3.6-4 cm; measure it and set `TANK_HALF_WIDTH` in planner.py.
