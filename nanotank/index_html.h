#pragma once

// The control page, built into the firmware (no filesystem upload needed).
static const char INDEX_HTML[] = R"rawliteral(<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>NanoTank</title>
<style>
*{box-sizing:border-box}
[hidden]{display:none!important}
html,body{margin:0;height:100%;background:#111;color:#ddd;font:14px system-ui,sans-serif;-webkit-user-select:none;user-select:none}
main{display:flex;flex-direction:column;height:100%;gap:8px;padding:8px}
#view{position:relative;flex:1 1 auto;min-height:0;display:flex;align-items:center;justify-content:center;background:#000;border-radius:8px;overflow:hidden}
#video{max-width:100%;max-height:100%;object-fit:contain}
#chips{position:absolute;top:6px;left:6px;display:flex;gap:6px}
.chip{background:#000a;padding:3px 8px;border-radius:10px;font-size:12px}
.chip b{display:inline-block;width:8px;height:8px;border-radius:50%;background:#c33;margin-right:5px}
.chip.ok b{background:#3c6}
#side{display:flex;flex-direction:column;align-items:center;gap:8px}
#pad{position:relative;width:min(62vw,240px);aspect-ratio:1;border-radius:50%;background:#222;border:2px solid #333;touch-action:none}
#pad:before,#pad:after{content:"";position:absolute;background:#2c2c2c}
#pad:before{left:50%;top:8%;bottom:8%;width:2px;margin-left:-1px}
#pad:after{top:50%;left:8%;right:8%;height:2px;margin-top:-1px}
#knob{position:absolute;left:50%;top:50%;width:64px;height:64px;margin:-32px 0 0 -32px;border-radius:50%;background:#4a7;z-index:1;pointer-events:none}
.row{display:flex;align-items:center;justify-content:space-between;gap:10px;width:100%}
input[type=range]{flex:1}
details{width:100%;background:#1b1b1b;border-radius:8px;padding:6px 10px}
summary{cursor:pointer;padding:4px 0}
#settings{display:grid;gap:8px;padding:6px 0}
select,button{background:#2a2a2a;color:#ddd;border:1px solid #444;border-radius:6px;padding:4px 6px}
.hint{color:#888;font-size:12px}
@media (orientation:landscape){main{flex-direction:row}#side{width:280px;overflow-y:auto}#pad{width:min(40vh,240px)}}
</style>
</head>
<body>
<main>
  <div id="view">
    <img id="video" alt="">
    <div id="chips"><span class="chip" id="linkChip"><b></b>control</span><span class="chip" id="camChip"></span></div>
  </div>
  <div id="side">
    <div id="pad"><div id="knob"></div></div>
    <label class="row">Speed <input id="speed" type="range" min="20" max="100" value="70"><span id="speedVal"></span></label>
    <div class="row" id="soundRow" hidden><button id="sound">Sound: off</button><input id="volume" type="range" min="0" max="300" value="100" title="Volume"></div>
    <div class="hint">Drag the pad, or use W A S D / arrow keys. Tap the video to reconnect it.</div>
    <details>
      <summary>Camera settings</summary>
      <div id="settings">
        <label class="row">Resolution <select data-key="framesize"></select></label>
        <label class="row">Quality <input data-key="quality" type="range" min="8" max="40"></label>
        <div class="hint">Quality: lower is sharper but larger. 12-20 streams best.</div>
        <label class="row">Brightness <input data-key="brightness" type="range" min="-2" max="2"></label>
        <label class="row">Contrast <input data-key="contrast" type="range" min="-2" max="2"></label>
        <label class="row">Saturation <input data-key="saturation" type="range" min="-2" max="2"></label>
        <label class="row">Exposure level <input data-key="ae_level" type="range" min="-2" max="2"></label>
        <label class="row">Auto exposure <input data-key="aec" type="checkbox"></label>
        <label class="row">Auto gain <input data-key="agc" type="checkbox"></label>
        <label class="row">Gain ceiling <select data-key="gainceiling"><option value="0">2x</option><option value="1">4x</option><option value="2">8x</option><option value="3">16x</option><option value="4">32x</option><option value="5">64x</option><option value="6">128x</option></select></label>
        <label class="row">Auto white balance <input data-key="awb" type="checkbox"></label>
        <label class="row">White balance <select data-key="wb_mode"><option value="0">Auto</option><option value="1">Sunny</option><option value="2">Cloudy</option><option value="3">Office</option><option value="4">Home</option></select></label>
        <label class="row">Effect <select data-key="special_effect"><option value="0">None</option><option value="1">Negative</option><option value="2">Grayscale</option><option value="3">Red tint</option><option value="4">Green tint</option><option value="5">Blue tint</option><option value="6">Sepia</option></select></label>
        <label class="row">Mirror <input data-key="hmirror" type="checkbox"></label>
        <label class="row">Flip <input data-key="vflip" type="checkbox"></label>
        <button id="reset">Reset camera settings</button>
      </div>
    </details>
  </div>
</main>
<script>
const $ = s => document.querySelector(s);
const host = location.hostname;

// ---- Video ----
const video = $('#video');
let retry;
function startVideo() {
  clearTimeout(retry);
  video.src = `http://${host}:81/stream?t=${Date.now()}`;
}
video.onerror = () => { retry = setTimeout(startVideo, 1000); };
$('#view').onclick = startVideo;

// ---- Drive link ----
let ws;
function connect() {
  ws = new WebSocket(`ws://${location.host}/ws`);
  ws.onopen = () => $('#linkChip').classList.add('ok');
  ws.onclose = () => { $('#linkChip').classList.remove('ok'); setTimeout(connect, 500); };
  ws.onerror = () => ws.close();
}

let cmd = { l: 0, r: 0 }, sent = { l: 0, r: 0 }, lastSend = 0;
// Always send the latest command and never queue: if the previous message is
// still in the socket buffer, skip, and the next tick sends the newest value.
function send(force) {
  if (!ws || ws.readyState !== 1) return;
  const now = performance.now();
  const same = cmd.l === sent.l && cmd.r === sent.r;
  if (!force) {
    if (ws.bufferedAmount > 0 || now - lastSend < 30) return;
    if (same && now - lastSend < 100) return;
  }
  ws.send(cmd.l + ',' + cmd.r);
  sent = { ...cmd };
  lastSend = now;
}
// Resends every 100 ms while moving, so the tank's failsafe stays fed.
setInterval(() => { if (cmd.l || cmd.r || sent.l || sent.r) send(false); }, 50);

const speed = $('#speed');
speed.value = localStorage.speed || 70;
const showSpeed = () => { $('#speedVal').textContent = speed.value + '%'; localStorage.speed = speed.value; };
speed.oninput = showSpeed; showSpeed();

// x: -1 left .. 1 right, y: -1 back .. 1 forward
function drive(x, y) {
  const curve = v => v * (0.35 + 0.65 * Math.abs(v));  // finer control near the centre
  x = curve(x); y = curve(y);
  let l = y + x, r = y - x;
  const m = Math.max(1, Math.abs(l), Math.abs(r));
  const k = 255 * speed.value / 100 / m;
  cmd = { l: Math.round(l * k), r: Math.round(r * k) };
  send(false);
}
function stop() {
  cmd = { l: 0, r: 0 };
  knob.style.transform = '';
  send(true);
}

// ---- Touch / mouse pad ----
const pad = $('#pad'), knob = $('#knob');
let padActive = false;
function padMove(e) {
  const b = pad.getBoundingClientRect();
  let x = (e.clientX - b.left) / b.width * 2 - 1;
  let y = 1 - (e.clientY - b.top) / b.height * 2;
  const d = Math.hypot(x, y);
  if (d > 1) { x /= d; y /= d; }
  knob.style.transform = `translate(${x * b.width / 2}px,${-y * b.height / 2}px)`;
  drive(x, y);
}
pad.addEventListener('pointerdown', e => { pad.setPointerCapture(e.pointerId); padActive = true; padMove(e); });
pad.addEventListener('pointermove', e => { if (padActive) padMove(e); });
['pointerup', 'pointercancel', 'lostpointercapture'].forEach(t =>
  pad.addEventListener(t, () => { if (padActive) { padActive = false; stop(); } }));

// ---- Keyboard ----
const keyMap = { w: 'u', arrowup: 'u', s: 'd', arrowdown: 'd', a: 'l', arrowleft: 'l', d: 'r', arrowright: 'r' };
const held = new Set();
function keyDrive() {
  const y = (held.has('u') ? 1 : 0) - (held.has('d') ? 1 : 0);
  const x = (held.has('r') ? 1 : 0) - (held.has('l') ? 1 : 0);
  if (!x && !y) { if (!padActive) stop(); return; }
  drive(x * (y ? 0.6 : 0.8), y);
}
addEventListener('keydown', e => {
  const k = keyMap[e.key.toLowerCase()];
  if (!k || e.target.tagName === 'SELECT') return;
  e.preventDefault();
  if (!held.has(k)) { held.add(k); keyDrive(); }
});
addEventListener('keyup', e => {
  const k = keyMap[e.key.toLowerCase()];
  if (k) { held.delete(k); keyDrive(); }
});
addEventListener('blur', () => { held.clear(); padActive = false; stop(); });
document.addEventListener('visibilitychange', () => { if (document.hidden) { held.clear(); padActive = false; stop(); } });

// ---- Sound (off until the user turns it on) ----
let micRate = 0, soundOn = false, actx, gain, audioWs, playAt = 0;
const soundBtn = $('#sound'), volume = $('#volume');
volume.value = localStorage.volume || 100;
volume.oninput = () => { localStorage.volume = volume.value; if (gain) gain.gain.value = volume.value / 100; };

function playChunk(buf) {
  const pcm = new Int16Array(buf);
  if (!pcm.length) return;
  const now = actx.currentTime;
  if (playAt > now + 0.4) return;               // too far behind: drop rather than lag
  if (playAt < now + 0.02) playAt = now + 0.08; // (re)start with a small buffer
  const b = actx.createBuffer(1, pcm.length, micRate);
  const ch = b.getChannelData(0);
  for (let i = 0; i < pcm.length; i++) ch[i] = pcm[i] / 32768;
  const src = actx.createBufferSource();
  src.buffer = b;
  src.connect(gain);
  src.start(playAt);
  playAt += b.duration;
}
function openAudio() {
  const sock = new WebSocket(`ws://${location.host}/audio`);
  sock.binaryType = 'arraybuffer';
  sock.onmessage = e => playChunk(e.data);
  sock.onclose = () => { if (soundOn && audioWs === sock) setTimeout(openAudio, 1000); };
  sock.onerror = () => sock.close();
  audioWs = sock;
}
function setSound(on) {
  soundOn = on;
  soundBtn.textContent = 'Sound: ' + (on ? 'on' : 'off');
  if (on) {
    // Audio must start from a tap or click, so it is created here.
    if (!actx) {
      actx = new (window.AudioContext || window.webkitAudioContext)();
      gain = actx.createGain();
      gain.gain.value = volume.value / 100;
      gain.connect(actx.destination);
    }
    actx.resume();
    playAt = 0;
    openAudio();
  } else {
    if (audioWs) audioWs.close();
    if (actx) actx.suspend();
  }
}
soundBtn.onclick = () => setSound(!soundOn);

// ---- Camera settings ----
const sensors = { 0x26: 'OV2640', 0x3660: 'OV3660', 0x5640: 'OV5640' };
function applyStatus(s) {
  if (s.mic) { micRate = s.mic; $('#soundRow').hidden = false; }
  if (!s.ready) { $('#camChip').textContent = 'no camera'; return; }
  $('#camChip').textContent = sensors[s.pid] || 'camera';
  const fs = $('[data-key=framesize]');
  if (!fs.options.length) for (const [v, label] of s.sizes) fs.add(new Option(label, v));
  document.querySelectorAll('[data-key]').forEach(el => {
    const v = s[el.dataset.key];
    if (v === undefined) return;
    if (el.type === 'checkbox') el.checked = !!v; else el.value = v;
  });
}
function loadStatus() {
  fetch('/status').then(r => r.json()).then(applyStatus).catch(() => setTimeout(loadStatus, 2000));
}
document.querySelectorAll('[data-key]').forEach(el => {
  el.onchange = () => {
    const v = el.type === 'checkbox' ? (el.checked ? 1 : 0) : el.value;
    fetch(`/control?var=${el.dataset.key}&val=${v}`)
      .then(r => r.ok ? r.json() : Promise.reject())
      .then(applyStatus)
      .catch(loadStatus);
  };
});
$('#reset').onclick = () => {
  if (!confirm('Reset all camera settings and restart the tank?')) return;
  fetch('/control?var=reset').finally(() => setTimeout(() => location.reload(), 5000));
};

connect();
loadStatus();
startVideo();
</script>
</body>
</html>)rawliteral";
