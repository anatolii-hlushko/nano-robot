"""3D visualisation of a simulated search: records a run, writes a self-contained HTML viewer.

  python sim_viz.py [--seed N] [--open] [--start X,Y,H] [--maze-seed M [--cols C --rows R]] [--out out/sim_3d.html]

The page needs no internet or libraries: drag to orbit, scroll to zoom, play/scrub the timeline.
It shows the maze walls, the tank (with its camera's field of view), its real path and the path
it believes it drove, the map it builds over time (floor seen, walls, 'outside'), and Luigi.
"""
import argparse
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from explore import Explorer  # noqa: E402
from mapper import Mapper  # noqa: E402
from sim import FOV, MAZE, MAZE_OPEN, SimRobot, make_maze  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
TARGET = (7.0, -3.5)


def map_snapshot(grid, box, cell_cm=1.0):
    """The map inside box (x0, y0, x1, y1) as rows of chars: ' ' unknown, '.' free, '#' wall, 'o' outside."""
    x0, y0, x1, y1 = box
    xs = np.arange(x0, x1, cell_cm)
    ys = np.arange(y1, y0, -cell_cm)
    free, occ, out = grid.free_mask(), grid.occupied_mask(), grid.outside_mask()
    rows = []
    for y in ys:
        row = []
        for x in xs:
            c, r = (int(v) for v in grid.cell(x, y))
            if not (0 <= c < grid.n and 0 <= r < grid.n):
                row.append(" ")
            elif occ[r, c]:
                row.append("#")
            elif out[r, c]:
                row.append("o")
            elif free[r, c]:
                row.append(".")
            else:
                row.append(" ")
        rows.append("".join(row))
    return rows


def record(seed=3, open_maze=True, start=(0.0, 2.0, 0.0), every=6, maze=None, target=TARGET, box=None, label=None,
           strategy="map"):
    size = math.hypot(box[2] - box[0], box[3] - box[1]) if box else 35.0
    if maze is None:
        maze = MAZE_OPEN if open_maze else MAZE
    mapper = Mapper(out_dir=os.path.join(HERE, "out", "sim_viz"), maze_size_cm=size)
    robot = SimRobot(mapper, start=start, target=target, seed=seed, maze=maze, max_hit=size + 5 if box else 40.0)
    frames, snaps = [], []
    box = (box[0] - 8, box[1] - 8, box[2] + 8, box[3] + 8) if box else (-30.0, -35.0, 35.0, 40.0)
    orig = robot._frame

    def tracked(*a):
        orig(*a)
        t, e = robot.true, mapper.pose
        frames.append([round(robot.sim_time, 2), round(t[0], 2), round(t[1], 2), round(t[2], 1),
                       round(e[0], 2), round(e[1], 2), round(e[2], 1), 1 if robot.detection else 0])
        if len(frames) % every == 0:
            snaps.append([len(frames) - 1, map_snapshot(mapper.grid, box)])

    robot._frame = tracked
    if strategy == "wall":
        from wallfollow import WallFollower
        ex = WallFollower(robot, time_budget_s=600, log=lambda s: None, clock=lambda: robot.sim_time)
    else:
        ex = Explorer(robot, time_budget_s=600, log=lambda s: None, clock=lambda: robot.sim_time)
    status = ex.run()
    snaps.append([len(frames) - 1, map_snapshot(mapper.grid, box)])
    model_path = os.path.join(HERE, "tank_model.json")
    tank = json.load(open(model_path)) if os.path.exists(model_path) else None
    return {"tank": tank, "maze": [list(s) for s in maze], "target": target, "fov": FOV, "box": box, "cell": 1.0,
            "frames": frames, "snaps": snaps, "status": status, "found": bool(robot.detection),
            "seed": seed, "open": open_maze,
            "label": label or ("open entrance" if open_maze else "closed maze")}


PAGE = r"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><title>Tank search — 3D simulation</title>
<style>
 html,body{margin:0;height:100%;background:#11151b;color:#d8dee9;font:13px system-ui,sans-serif;overflow:hidden}
 #c{display:block;width:100%;height:100%;cursor:grab}
 #ui{position:absolute;left:12px;right:12px;bottom:12px;display:flex;gap:10px;align-items:center;
     background:rgba(17,21,27,.85);padding:8px 12px;border-radius:8px}
 #ui input[type=range]{flex:1}
 button{background:#2b6cb0;color:#fff;border:0;border-radius:5px;padding:5px 12px;cursor:pointer}
 #info{position:absolute;left:12px;top:10px;background:rgba(17,21,27,.85);padding:8px 12px;border-radius:8px;line-height:1.5}
 .k{display:inline-block;width:12px;height:12px;border-radius:2px;vertical-align:middle;margin-right:4px}
 label{white-space:nowrap}
</style></head><body>
<canvas id="c"></canvas>
<div id="info"></div>
<div id="ui"><button id="play">Play</button><input id="t" type="range" min="0" value="0">
 <span id="tt"></span>
 <label><input type="checkbox" id="showMap" checked> map</label>
 <label><input type="checkbox" id="showEst" checked> believed path</label>
 <label><input type="checkbox" id="showWalls" checked> walls</label>
 <label title="draw the tank's map so its believed position sits on its real one"><input type="checkbox" id="align" checked> align map to tank</label>
 <select id="speed"><option value="1">1x</option><option value="3" selected>3x</option><option value="10">10x</option></select></div>
<script>
const D = __DATA__;
const cv = document.getElementById('c'), g = cv.getContext('2d');
let W, H; function resize(){ W = cv.width = innerWidth*devicePixelRatio; H = cv.height = innerHeight*devicePixelRatio; draw(); }
let yaw = -0.35, pitch = 0.95, zoom = 9, panX = 4, panY = 10, idx = 0, playing = false;
const WALL_H = 4, N = D.frames.length;
const slider = document.getElementById('t'); slider.max = N-1;

function proj(x, y, z){            // world cm (x right, y forward, z up) -> screen px, plus depth
  const cx = x - panX, cy = y - panY;
  const rx = cx*Math.cos(yaw) - cy*Math.sin(yaw);
  const ry = cx*Math.sin(yaw) + cy*Math.cos(yaw);
  // pitch = viewing elevation (0 = from the side, pi/2 = straight down); up on screen = forward + height
  const sy = ry*Math.sin(pitch) + z*Math.cos(pitch);
  const depth = ry*Math.cos(pitch) - z*Math.sin(pitch);    // larger = farther from the viewer
  const s = zoom*devicePixelRatio;
  return [W/2 + rx*s, H/2 - sy*s, depth];
}
function poly(pts, fill, stroke){ g.beginPath(); pts.forEach((p,i)=> i?g.lineTo(p[0],p[1]):g.moveTo(p[0],p[1])); g.closePath();
  if (fill){ g.fillStyle = fill; g.fill(); } if (stroke){ g.strokeStyle = stroke; g.lineWidth = 1; g.stroke(); } }

// The map and the believed path live in the tank's own (drifting) coordinates. With 'align' on,
// they are moved so the tank's believed pose sits on its real pose at the current frame.
function aligner(f){
  // shift only: the heading estimate lags by tens of degrees mid-turn (then wall alignment fixes it),
  // and rotating the whole map by that momentary error looked wrong
  if (!document.getElementById('align').checked) return (x, y) => [x, y];
  const sx = f[1] - f[4], sy = f[2] - f[5];
  return (x, y) => [x + sx, y + sy];
}
function snapAt(i){ let s = D.snaps[0]; for (const x of D.snaps){ if (x[0] <= i) s = x; else break; } return s[1]; }

function draw(){
  if (!W) return;
  g.fillStyle = '#11151b'; g.fillRect(0,0,W,H);
  const f = D.frames[idx];
  // floor grid
  for (let x = -30; x <= 35; x += 5){ const a = proj(x,-35,0), b = proj(x,40,0); g.strokeStyle='#1d2530'; g.beginPath(); g.moveTo(a[0],a[1]); g.lineTo(b[0],b[1]); g.stroke(); }
  for (let y = -35; y <= 40; y += 5){ const a = proj(-30,y,0), b = proj(35,y,0); g.strokeStyle='#1d2530'; g.beginPath(); g.moveTo(a[0],a[1]); g.lineTo(b[0],b[1]); g.stroke(); }
  // the map the tank has built so far (on the floor)
  if (document.getElementById('showMap').checked){
    const rows = snapAt(idx), [x0,y0,x1,y1] = D.box, c = D.cell;
    const col = {'.':'rgba(225,232,240,0.75)', '#':'rgba(25,25,25,0.95)', 'o':'rgba(120,170,240,0.45)'};
    const al = aligner(f), P = (x, y) => { const q = al(x, y); return proj(q[0], q[1], 0.05); };
    for (let r = 0; r < rows.length; r++){ const y = y1 - r*c; const row = rows[r];
      for (let k = 0; k < row.length; k++){ const ch = row[k]; if (ch === ' ') continue; const x = x0 + k*c;
        poly([P(x,y),P(x+c,y),P(x+c,y-c),P(x,y-c)], col[ch], col[ch]); } }
  }
  // paths: true (orange) and believed (cyan)
  const path = (ix, iy, color, upto, al) => { g.strokeStyle = color; g.lineWidth = 2*devicePixelRatio; g.beginPath();
    for (let i = 0; i <= upto; i += 2){ let x = D.frames[i][ix], y = D.frames[i][iy]; if (al) [x, y] = al(x, y);
      const p = proj(x, y, 0.3); i ? g.lineTo(p[0],p[1]) : g.moveTo(p[0],p[1]); } g.stroke(); };
  path(1, 2, '#f6ad55', idx);
  if (document.getElementById('showEst').checked) path(4, 5, '#4fd1c5', idx, aligner(f));
  // 3D objects sorted back to front: wall faces, tank, Luigi
  const items = [];
  const [tx,ty,th] = [f[1], f[2], f[3]];
  const box3 = (cx, cy, hd, w, l, h, color, z0 = 0) => {           // box centred at cx,cy, heading hd (deg clockwise from +y)
    const a = hd*Math.PI/180, fx = Math.sin(a), fy = Math.cos(a), rx = Math.cos(a), ry = -Math.sin(a);
    const pt = (u,v) => [cx + rx*u + fx*v, cy + ry*u + fy*v];
    const base = [pt(-w/2,-l/2), pt(w/2,-l/2), pt(w/2,l/2), pt(-w/2,l/2)];
    for (let e = 0; e < 4; e++){ const p = base[e], q = base[(e+1)%4];
      const pts = [proj(p[0],p[1],z0),proj(q[0],q[1],z0),proj(q[0],q[1],z0+h),proj(p[0],p[1],z0+h)];
      items.push({d: pts.reduce((s,v)=>s+v[2],0)/4, pts, fill: color, stroke: '#111'}); }
    const top = base.map(p=>proj(p[0],p[1],z0+h)); items.push({d: top.reduce((s,v)=>s+v[2],0)/4+0.01, pts: top, fill: color, stroke:'#111'});
  };
  // walls: Mega-Bloks-style blocks, two rows, seams between blocks, studs on top, maze colours
  if (document.getElementById('showWalls').checked){
    const COLORS = ['#e0779b', '#2f9e95', '#7d5ba6', '#e98b3a', '#a6c83a', '#d9545f'];
    const BLOCK = 6.4, ROW = WALL_H/2, THICK = 1.4;
    D.maze.forEach(([ax,ay,bx,by], si) => {
      const len = Math.hypot(bx-ax, by-ay), hd = Math.atan2(bx-ax, by-ay)*180/Math.PI;
      const n = Math.max(1, Math.round(len/BLOCK)), bl = len/n;
      for (let row = 0; row < 2; row++){
        const off = row ? bl/2 : 0;                      // running bond: upper row shifted half a block
        for (let k = 0; k < n + (row ? 1 : 0); k++){
          let a0 = k*bl - off, a1 = a0 + bl; a0 = Math.max(0, a0); a1 = Math.min(len, a1); if (a1 - a0 < 0.3) continue;
          const mid = (a0 + a1)/2, cx = ax + (bx-ax)*mid/len, cy = ay + (by-ay)*mid/len;
          const color = COLORS[(si*7 + k*3 + row*5) % COLORS.length];
          box3(cx, cy, hd, THICK, a1 - a0 - 0.08, ROW - 0.06, color, row*ROW);
          if (row === 1){                                 // two studs per block on the top row
            for (const u of [-0.25, 0.25]){ const sm = mid + u*(a1-a0); if (sm < 0.6 || sm > len-0.6) continue;
              box3(ax + (bx-ax)*sm/len, ay + (by-ay)*sm/len, hd, 0.9, 0.9, 0.5, color, WALL_H); }
          }
        }
      }
    });
  }
  const a = th*Math.PI/180;
  if (D.tank){
    // the Blender model of the real tank (cad/blender), placed so its camera lens is the simulated camera
    const fx = Math.sin(a), fy = Math.cos(a), lx = -Math.cos(a), ly = Math.sin(a);
    const [ox, oy] = D.tank.lens;
    const L = [0.35, -0.45, 0.82];                       // light from the front-left, above
    for (const t of D.tank.tris){
      const w = [];
      for (let k = 0; k < 9; k += 3){
        const mx = t[k] - ox, my = t[k+1] - oy, mz = t[k+2];
        w.push([tx + fx*mx + lx*my, ty + fy*mx + ly*my, mz]);
      }
      const u = [w[1][0]-w[0][0], w[1][1]-w[0][1], w[1][2]-w[0][2]], v = [w[2][0]-w[0][0], w[2][1]-w[0][1], w[2][2]-w[0][2]];
      const n = [u[1]*v[2]-u[2]*v[1], u[2]*v[0]-u[0]*v[2], u[0]*v[1]-u[1]*v[0]];
      const nl = Math.hypot(n[0], n[1], n[2]) || 1;
      const lit = 0.38 + 0.62*Math.abs((n[0]*L[0] + n[1]*L[1] + n[2]*L[2])/nl);
      const gamma = c => Math.round(255*Math.min(1, Math.pow(c, 1/2.2)*lit));
      const pts = w.map(q => proj(q[0], q[1], q[2]));
      items.push({d: (pts[0][2]+pts[1][2]+pts[2][2])/3, pts, fill: `rgb(${gamma(t[9])},${gamma(t[10])},${gamma(t[11])})`});
    }
  } else {
    box3(tx - 2.5*Math.sin(a), ty - 2.5*Math.cos(a), th, 3.6, 4.6, 2.6, '#718096');
    box3(tx - 0.4*Math.sin(a), ty - 0.4*Math.cos(a), th, 1.8, 0.6, 3.6, '#2d3748');
  }
  // Luigi: green cap on blue body
  const [lx, ly] = D.target;
  box3(lx, ly, 0, 2.2, 2.2, 3.5, '#2b6cb0'); box3(lx, ly, 0, 2.6, 2.6, 1.2, '#38a169', 3.5);
  // camera field of view on the floor (under the 3D objects)
  const fov = D.fov*Math.PI/180;
  const wedge = [proj(tx,ty,0.2)]; for (let k = -1; k <= 1; k += 0.25){ const b = a + k*fov; wedge.push(proj(tx+30*Math.sin(b), ty+30*Math.cos(b), 0.2)); }
  poly(wedge, 'rgba(250,240,137,0.12)', 'rgba(250,240,137,0.35)');
  items.sort((p,q)=>q.d-p.d).forEach(it=>poly(it.pts, it.fill, it.stroke));
  // info
  const seen = D.frames.findIndex(x=>x[7]===1);
  document.getElementById('info').innerHTML =
    `<b>Simulated search</b> — ${D.label}, seed ${D.seed}<br>` +
    `result: ${D.status}${D.found ? ' — <b style="color:#68d391">Luigi found</b>' : ''}<br>` +
    `<span class="k" style="background:#f6ad55"></span>real path <span class="k" style="background:#4fd1c5"></span>believed path ` +
    `<span class="k" style="background:rgba(230,235,240,.7)"></span>floor seen <span class="k" style="background:#282828;border:1px solid #555"></span>wall mapped ` +
    `<span class="k" style="background:rgba(120,170,240,.6)"></span>outside<br>` +
    `position error now: ${Math.hypot(f[1]-f[4], f[2]-f[5]).toFixed(1)} cm` + (seen >= 0 && idx >= seen ? ' — <b style="color:#68d391">Luigi in view</b>' : '');
  document.getElementById('tt').textContent = `${f[0].toFixed(1)} s / ${D.frames[N-1][0].toFixed(0)} s`;
  slider.value = idx;
}
let drag = null;
cv.onmousedown = e => { drag = [e.clientX, e.clientY, yaw, pitch, panX, panY, e.shiftKey || e.button === 2]; cv.style.cursor = 'grabbing'; };
onmouseup = () => { drag = null; cv.style.cursor = 'grab'; };
onmousemove = e => { if (!drag) return; const dx = e.clientX - drag[0], dy = e.clientY - drag[1];
  if (drag[6]){ // pan: the view moves the way the mouse moves (the scene slides the other way), at any view angle
    const dr = dx/zoom, df = -dy/(zoom*Math.max(0.2, Math.sin(pitch)));
    panX = drag[4] + (dr*Math.cos(yaw) + df*Math.sin(yaw));
    panY = drag[5] + (-dr*Math.sin(yaw) + df*Math.cos(yaw)); } else { yaw = drag[2] + dx*0.008; pitch = Math.min(1.55, Math.max(0.15, drag[3] + dy*0.008)); } draw(); };
cv.oncontextmenu = e => e.preventDefault();
cv.onwheel = e => { e.preventDefault(); zoom = Math.min(40, Math.max(2, zoom*Math.exp(-e.deltaY*0.001))); draw(); };
slider.oninput = () => { idx = +slider.value; playT = D.frames[idx][0]; draw(); };
document.querySelectorAll('input[type=checkbox]').forEach(c => c.onchange = draw);
document.getElementById('play').onclick = () => { playing = !playing; document.getElementById('play').textContent = playing ? 'Pause' : 'Play';
  if (playing && idx >= N-1) idx = 0; playT = D.frames[idx][0]; };
let last = performance.now(), playT = 0;
function tick(now){ if (playing){ const sp = +document.getElementById('speed').value; playT += (now-last)/1000*sp;
    while (idx < N-1 && D.frames[idx+1][0] <= playT) idx++; if (idx >= N-1) { playing = false; document.getElementById('play').textContent = 'Play'; } draw(); }
  last = now; requestAnimationFrame(tick); }
addEventListener('resize', resize); resize(); requestAnimationFrame(tick);
</script>
<p style="position:absolute;right:12px;top:4px;opacity:.6">drag: orbit · shift/right-drag: pan · wheel: zoom</p>
</body></html>
"""


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--seed", type=int, default=3)
    p.add_argument("--open", action="store_true", help="maze with an open entrance")
    p.add_argument("--start", default=None, help="x,y,heading of the start (default: corridor A's end)")
    p.add_argument("--maze-seed", type=int, default=None, help="random generated maze (sim.make_maze) instead of the copy of the real one")
    p.add_argument("--cols", type=int, default=6)
    p.add_argument("--rows", type=int, default=5)
    p.add_argument("--out", default=os.path.join(HERE, "out", "sim_3d.html"))
    a = p.parse_args()
    if a.maze_seed is not None:
        segs, start, target, box = make_maze(a.cols, a.rows, seed=a.maze_seed)
        if a.start:
            start = tuple(float(v) for v in a.start.split(","))
        data = record(a.seed, False, start, maze=segs, target=target, box=box,
                      label=f"generated {a.cols}x{a.rows} maze #{a.maze_seed}")
    else:
        start = tuple(float(v) for v in a.start.split(",")) if a.start else ((0.0, 2.0, 0.0) if a.open else (0.0, 0.0, 0.0))
        data = record(a.seed, a.open, start)
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    with open(a.out, "w", encoding="utf-8") as f:
        f.write(PAGE.replace("__DATA__", json.dumps(data, separators=(",", ":"))))
    print(f"{a.out}: {len(data['frames'])} frames, {data['status']}, found={data['found']}")


if __name__ == "__main__":
    main()
