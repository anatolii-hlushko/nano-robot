# Luigi maze map (built from the tank's camera, 2026-12-19)

Approximate, in centimetres. Origin (0, 0) is the tank's start position, the camera at
the mouth of corridor A. **+y points into corridor A, toward the window. +x points to the
tank's right at the start.** Headings: 0° = +y, 90° = +x (clockwise is positive).

The photo each place is drawn from is in `photos/`, and `index.html` shows the map with them.
`route.csv` logs every move and photo with the tank's estimated position (written by the drive script).

```
 y (cm)                                  WINDOW / dollhouse side (outside)
  40 |   ┌─────────── low pink / purple outer wall ────────────────┐
     |   │ G  pocket behind      F  long passage behind far wall    │
  33 |   │  lime column  <────────────────────────────────────  E │  P pocket by window
     |   │ [lime/purple]═══════ FAR WALL (tall) ════════╗ (cont.) │  (purple/teal low wall)
  29 |   │ [column    ]                                 ║ behind   │
     |   │  closed    ▲                         T1 ──>  ║ tall     │
  24 |   │  corner    │                     gap ~5 cm   ╚═╗ wall   │
     |   │  (pink)    │  A  start corridor              ║ end     │
     |   │  low pink  │  7 cm wide                      ║ B       │  E  open strip up
  12 |   │  outer     │                          TALL   ║ passage │     the right side
     |   │  wall      │                          RIGHT  ║ behind  │     (route unclear)
     |   │            │                          WALL   ║ tall    │
   0 |   └── ENTRANCE ┴─ (room, bike, TV stand) ──────────╜ wall    │
     |                ● start (0,0), facing +y          C ─> narrow channel along
  -5 |                                                    the low purple wall ─> D1 dead end
     +----------------------------------------------------------------------------- x (cm)
        -10        -3.5   0   +3.5                   +5 … +12      +20 … +30
```

## Places

| Id | Place | Where (approx.) | Status |
|----|-------|-----------------|--------|
| A  | Start corridor, ~7 cm wide, ~28–30 cm long. Left: low pink outer wall. Right: tall wall (orange near the entrance, then teal/pink/teal). | x −3.5…+3.5, y 0…29 | Fully checked, floor empty |
| A-L | Far-left corner: purple block under the lime block, against the far wall | x −3.5…−1.5, y 23…29 | Closed, from 3 angles. Luigi was photographed here in run 2 (likely placed there during the run) |
| T1 | **Turn**: the tall right wall ends ~5 cm before the far wall. From straight on it looks like a crack; seen side-on from the left of A at ~45° it is a passage | x +3.5, y 24…29, leads +x | Confirmed, used |
| B  | Passage behind the tall wall, parallel to A, running back toward the entrance side (TV stand ahead). **Dark low block on its right near the start: the tank climbs it** | x +5…+12, y 29 → ~0 | Partly checked; the stretch by the dark block is **not seen clearly** |
| C  | Narrow channel along the low purple outer wall at the end of B, then a passage of pink/red blocks | y ≈ 0…−5, x +12 → +25 | Checked |
| D1 | Dead end: purple outer wall meets red blocks | end of C | Closed |
| E  | Open strip leading from the end of C up toward the window | x ≈ +25…+30, y 0 → 33 | Route seen, not driven end to end |
| P  | Pocket by the window bounded by a purple-over-teal low wall; dollhouse beyond | x ≈ +20…+30, y ≈ 33…40 | Closed, empty |
| F  | Long passage behind the far wall (far wall's back on one side, pink/teal blocks on the other) heading −x toward a lime block with two studs | y ≈ 33, x +20 → −5 | Driven, empty |
| G  | Pocket behind the lime/purple column, closed by the low pink outer wall | x ≈ −5, y ≈ 30…35 | Closed, empty |

## Turns

1. **T1** at the far-right end of A: turn right into B (look at it from the left side of A, at ~45°).
2. End of **B**: turn right along the low purple wall into channel **C**.
3. End of **C**: dead end **D1** ahead; the open strip **E** goes toward the window.
4. **E → P / F**: at the window side, pocket P is ahead; passage F turns left behind the far wall.
5. End of **F**: turn left at the lime block into pocket **G** (closed).

## Not yet checked

- **B near its start**, beside the dark low block (the tank rode up on it twice).
- The exact junction between **C** and **E** (it may hide a side pocket).

## Driving notes

- Speed varies with the battery: 3–7 cm/s at 100%. A 300 ms spin at 100% turns about 45°.
- The tank veers: use `d:85:100` or `d:95:100` to drive straight. Check which way it drifts with one photo first.
- Distance to a wall: about 2355 / (row of the wall's floor line − 300) cm (800×600 image).
- Corners in B, C, F and G look alike (low pink/purple walls, a pink block on the corner). Before trusting your position, check for the landmarks: dollhouse = window side (+y), TV stand / bike = entrance side (−y), lime block = west end of F.
