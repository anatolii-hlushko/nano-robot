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
.vid{max-width:100%;max-height:100%;object-fit:contain}
#chips{position:absolute;top:6px;left:6px;display:flex;gap:6px}
.chip{background:#000a;padding:3px 8px;border-radius:10px;font-size:12px}
.chip b{display:inline-block;width:8px;height:8px;border-radius:50%;background:#c33;margin-right:5px}
.chip.ok b{background:#3c6}
.chip.rec{background:#b22c;color:#fff}
button.on{background:#b22;border-color:#d44;color:#fff}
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
#diagPanel{padding:0;background:none}
#diagPanel[open]{display:grid;gap:8px}
#settings{display:grid;gap:8px;padding:6px 0}
select,button{background:#2a2a2a;color:#ddd;border:1px solid #444;border-radius:6px;padding:4px 6px}
.hint{color:#888;font-size:12px}
#meterBox{width:48px;height:8px;background:#2a2a2a;border-radius:4px;overflow:hidden;flex:none}
#meter{width:0;height:100%;background:#4a7;transition:width .1s}
@media (orientation:landscape){main{flex-direction:row}#side{width:280px;overflow-y:auto}#pad{width:min(40vh,240px)}}
</style>
</head>
<body>
<main>
  <div id="view">
    <canvas id="video" class="vid" width="320" height="240"></canvas>
    <img id="videoImg" class="vid" alt="" hidden>
    <div id="chips"><span class="chip" id="linkChip"><b></b>control</span><span class="chip" id="camChip"></span><span class="chip" id="fpsChip"></span><span class="chip rec" id="recChip" hidden></span></div>
  </div>
  <div id="side">
    <div id="pad"><div id="knob"></div></div>
    <label class="row">Speed <input id="speed" type="range" min="20" max="100" value="70"><span id="speedVal"></span></label>
    <div class="row" id="soundRow" hidden><button id="sound">Sound: off</button><div id="meterBox" title="Sound level"><div id="meter"></div></div><input id="volume" type="range" min="0" max="300" value="100" title="Volume"></div>
    <div class="row"><button id="rec">Record</button><span class="hint" id="recHint">Saves a video file on this device. Turn Sound on to include audio.</span></div>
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
        <div class="hint" id="version"></div>
        <details id="diagPanel">
          <summary>Diagnostics</summary>
          <div class="hint" id="diag"></div>
          <div id="micTestRow" hidden>
            <button id="micTest">Test microphone (1 s)</button>
            <div class="hint" id="micTestResult"></div>
            <audio id="micTestAudio" controls hidden></audio>
          </div>
        </details>
      </div>
    </details>
  </div>
</main>
<script>
const $ = s => document.querySelector(s);
const host = location.hostname;

// ---- Video ----
// The MJPEG stream is read with fetch and each frame is drawn on a canvas.
// An <img> cannot be recorded, and a canvas showing an image from another
// port can only be recorded if the pixels arrive through CORS like this.
const canvas = $('#video'), g = canvas.getContext('2d');
const headerEnd = new Uint8Array([13, 10, 13, 10]), textDec = new TextDecoder();
let videoCtl = null, lastFrameAt = 0, frameCount = 0, decoding = false, pendingJpeg = null;

function findSeq(a, seq) {
  outer: for (let i = 0; i <= a.length - seq.length; i++) {
    for (let j = 0; j < seq.length; j++) if (a[i + j] !== seq[j]) continue outer;
    return i;
  }
  return -1;
}
function join(a, b) {
  if (!a.length) return b;
  const c = new Uint8Array(a.length + b.length);
  c.set(a); c.set(b, a.length);
  return c;
}
// Pulls every complete JPEG out of the buffer; returns what is left over.
function takeFrames(buf) {
  for (;;) {
    const h = findSeq(buf, headerEnd);
    if (h < 0) return buf.length > 4096 ? new Uint8Array(0) : buf;
    const m = /Content-Length:\s*(\d+)/i.exec(textDec.decode(buf.subarray(0, h)));
    const start = h + 4;
    if (!m) { buf = buf.subarray(start); continue; }
    const end = start + Number(m[1]);
    if (buf.length < end) return buf;
    showJpeg(buf.slice(start, end));
    buf = buf.subarray(end);
  }
}
async function decodeJpeg(blob) {
  if (window.createImageBitmap) return createImageBitmap(blob);
  const img = new Image(), url = URL.createObjectURL(blob);
  img.src = url;
  try { await img.decode(); } finally { URL.revokeObjectURL(url); }
  return img;
}
// Draws the newest frame; frames that arrive while one is decoding replace each other.
async function showJpeg(bytes) {
  lastFrameAt = performance.now();
  frameCount++;
  connFrames++;
  if (decoding) { pendingJpeg = bytes; return; }
  decoding = true;
  while (bytes) {
    try {
      const pic = await decodeJpeg(new Blob([bytes], { type: 'image/jpeg' }));
      const w = pic.width, h = pic.height;
      // While recording, the canvas keeps its size and frames are scaled into it.
      if (!recorder && (canvas.width !== w || canvas.height !== h)) { canvas.width = w; canvas.height = h; }
      g.drawImage(pic, 0, 0, canvas.width, canvas.height);
      if (pic.close) pic.close();
    } catch (e) { /* skip a broken frame */ }
    bytes = pendingJpeg;
    pendingJpeg = null;
  }
  decoding = false;
}
// If this browser cannot read the stream from a script (no frame on two tries
// while the camera works), the page falls back to the browser's own MJPEG
// display in an <img>. Video then works everywhere; only recording is lost.
const videoImg = $('#videoImg');
let imgMode = false, readerFails = 0, connFrames = 0, cameraOk = false;
function useImgFallback() {
  imgMode = true;
  if (videoCtl) { const c = videoCtl; videoCtl = null; c.abort(); }
  canvas.hidden = true;
  videoImg.hidden = false;
  videoImg.src = `http://${host}:81/stream?t=${Date.now()}`;
  $('#fpsChip').textContent = 'basic video';
  recBtn.disabled = true;
  $('#recHint').textContent = 'Recording is not available in this browser.';
}
videoImg.onerror = () => { if (imgMode) setTimeout(() => { videoImg.src = `http://${host}:81/stream?t=${Date.now()}`; }, 1000); };
function readerFailed() {
  if (cameraOk && ++readerFails >= 2) useImgFallback();
  else startVideo();
}
async function startVideo() {
  if (imgMode) return;
  if (videoCtl) videoCtl.abort();
  const ctl = videoCtl = new AbortController();
  lastFrameAt = performance.now();
  connFrames = 0;
  try {
    const res = await fetch(`http://${host}:81/raw`, { signal: ctl.signal, cache: 'no-store' });
    if (!res.body || !res.body.getReader) throw new Error('no stream reader');
    const reader = res.body.getReader();
    let buf = new Uint8Array(0);
    for (;;) {
      const { value, done } = await reader.read();
      if (done) break;
      buf = takeFrames(join(buf, value));
    }
  } catch (e) { /* aborted, dropped or unsupported */ }
  if (videoCtl === ctl) setTimeout(() => { if (videoCtl === ctl) (connFrames ? startVideo() : readerFailed()); }, 1000);
}
// Once a second: show fps, and reconnect if no frame came for 4 seconds.
setInterval(() => {
  if (!imgMode) {
    $('#fpsChip').textContent = frameCount + ' fps';
    if (performance.now() - lastFrameAt > 4000) (connFrames ? startVideo() : readerFailed());
  }
  frameCount = 0;
  if (recorder) $('#recChip').textContent = 'REC ' + clock((Date.now() - recStart) / 1000);
}, 1000);
$('#view').onclick = () => {
  if (imgMode) videoImg.src = `http://${host}:81/stream?t=${Date.now()}`;
  else { readerFails = 0; startVideo(); }
};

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
// Sound path: chunks -> mix -> gain (volume) -> speakers
//                          \-> recDest (recording, unaffected by volume)
let micRate = 0, soundOn = false, actx, mix, gain, recDest, audioCtl = null, playAt = 0;
const soundBtn = $('#sound'), volume = $('#volume');
volume.value = localStorage.volume || 100;
volume.oninput = () => { localStorage.volume = volume.value; if (gain) gain.gain.value = volume.value / 100; };

let audioPackets = 0;
const meter = $('#meter');
function playChunk(buf) {
  const pcm = new Int16Array(buf);
  if (!pcm.length) return;
  audioPackets++;
  let peak = 0;
  for (let i = 0; i < pcm.length; i++) { const v = Math.abs(pcm[i]); if (v > peak) peak = v; }
  meter.style.width = Math.min(100, Math.sqrt(peak / 32768) * 100) + '%';  // sqrt: quiet sounds still show
  const now = actx.currentTime;
  // A 150 ms buffer absorbs WiFi jitter; past 0.6 s behind, drop rather than lag.
  if (playAt > now + 0.6) return;
  if (playAt < now + 0.01) playAt = now + 0.15;
  const b = actx.createBuffer(1, pcm.length, micRate);
  const ch = b.getChannelData(0);
  for (let i = 0; i < pcm.length; i++) ch[i] = pcm[i] / 32768;
  const src = actx.createBufferSource();
  src.buffer = b;
  src.connect(mix);
  src.start(playAt);
  playAt += b.duration;
}
// Sound is a plain HTTP stream on port 82 (raw 16-bit PCM), read the same
// way as the video. Network chunks can split a sample in two, so an odd
// trailing byte is carried over to the next chunk.
async function openAudio() {
  if (audioCtl) audioCtl.abort();
  const ctl = audioCtl = new AbortController();
  try {
    const res = await fetch(`http://${host}:82/pcm`, { signal: ctl.signal, cache: 'no-store' });
    const reader = res.body.getReader();
    let carry = new Uint8Array(0);
    for (;;) {
      const { value, done } = await reader.read();
      if (done) break;
      let bytes = join(carry, value);
      const even = bytes.length & ~1;
      carry = bytes.slice(even);
      if (even) playChunk(bytes.slice(0, even).buffer);
    }
  } catch (e) { /* stopped or dropped */ }
  if (soundOn && audioCtl === ctl) setTimeout(() => { if (soundOn && audioCtl === ctl) openAudio(); }, 1000);
}
// Audio must start from a tap or click, so this runs from button handlers.
function audioGraph() {
  if (!actx) {
    actx = new (window.AudioContext || window.webkitAudioContext)();
    mix = actx.createGain();
    gain = actx.createGain();
    gain.gain.value = volume.value / 100;
    mix.connect(gain);
    gain.connect(actx.destination);
    if (actx.createMediaStreamDestination) {
      recDest = actx.createMediaStreamDestination();
      mix.connect(recDest);
    }
  }
  actx.resume();
}
function setSound(on) {
  soundOn = on;
  soundBtn.textContent = 'Sound: ' + (on ? 'on' : 'off');
  if (on) {
    audioGraph();
    playAt = 0;
    openAudio();
  } else {
    if (audioCtl) { const c = audioCtl; audioCtl = null; c.abort(); }
    // A recording keeps the audio clock running (silent) so it stays in sync.
    if (actx && !recorder) actx.suspend();
  }
}
soundBtn.onclick = () => setSound(!soundOn);

// ---- Recording (saved on this device) ----
let recorder = null, recChunks = [], recStart = 0, recError = null;
const recBtn = $('#rec');
const clock = s => `${String(Math.floor(s / 60)).padStart(2, '0')}:${String(Math.floor(s % 60)).padStart(2, '0')}`;
function recordType() {
  const types = ['video/mp4;codecs=avc1,mp4a.40.2', 'video/mp4', 'video/webm;codecs=vp9,opus', 'video/webm;codecs=vp8,opus', 'video/webm'];
  return types.find(t => MediaRecorder.isTypeSupported(t)) || '';
}
async function startRecording() {
  if (!window.MediaRecorder || !canvas.captureStream) {
    alert('This browser cannot record video. Try Chrome, or Safari 15 or newer.');
    return;
  }
  // Video encoders need even sizes and reject very large frames, so the
  // canvas is fixed at an even size of at most 1280 px wide while recording.
  const scale = Math.min(1, 1280 / canvas.width);
  const w = Math.round(canvas.width * scale / 2) * 2, h = Math.round(canvas.height * scale / 2) * 2;
  if (w !== canvas.width || h !== canvas.height) { canvas.width = w; canvas.height = h; }
  const stream = canvas.captureStream(30);
  // When the tank has a microphone the sound track is always included: it
  // carries audio while Sound is on and silence while it is off. It is left
  // out if the browser keeps audio blocked, since a silent-but-stopped track
  // can stall the recorder.
  if (micRate) {
    audioGraph();
    try { await actx.resume(); } catch (e) {}
    if (recDest && actx.state === 'running') recDest.stream.getAudioTracks().forEach(t => stream.addTrack(t));
  }
  const type = recordType();
  try {
    recorder = new MediaRecorder(stream, type ? { mimeType: type, videoBitsPerSecond: 1500000 } : {});
  } catch (e) {
    alert('Recording failed to start: ' + e.message);
    return;
  }
  recChunks = [];
  recorder.ondataavailable = e => { if (e.data && e.data.size) recChunks.push(e.data); };
  recorder.onerror = e => { recError = (e.error && e.error.message) || 'unknown error'; };
  recorder.onstop = saveRecording;
  recError = null;
  recorder.start(1000);
  recStart = Date.now();
  recBtn.textContent = 'Stop';
  recBtn.classList.add('on');
  $('#recChip').hidden = false;
  $('#recChip').textContent = 'REC 00:00';
}
function saveRecording() {
  const type = (recorder && recorder.mimeType) || 'video/webm';
  const blob = new Blob(recChunks, { type });
  if (blob.size) {
    const stamp = new Date(recStart - new Date().getTimezoneOffset() * 60000).toISOString().slice(0, 19).replace(/[:T]/g, '-');
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = `nanotank-${stamp}.${type.includes('mp4') ? 'mp4' : 'webm'}`;
    document.body.appendChild(a);
    a.click();
    setTimeout(() => { URL.revokeObjectURL(a.href); a.remove(); }, 60000);
  } else {
    alert('Recording failed' + (recError ? ': ' + recError : '') + '. Nothing was saved.');
  }
  recorder = null;
  recChunks = [];
  recBtn.textContent = 'Record';
  recBtn.classList.remove('on');
  $('#recChip').hidden = true;
  if (actx && !soundOn) actx.suspend();
}
recBtn.onclick = () => {
  if (recorder) { recorder.stop(); return; }
  if (recBtn.disabled) return;
  recBtn.disabled = true;  // starting is async; ignore double taps
  startRecording().finally(() => { recBtn.disabled = false; });
};

// ---- Camera settings ----
const sensors = { 0x26: 'OV2640', 0x3660: 'OV3660', 0x5640: 'OV5640' };
function applyStatus(s) {
  if (s.mic) { micRate = s.mic; $('#soundRow').hidden = false; $('#micTestRow').hidden = false; }
  else if (!imgMode) $('#recHint').textContent = 'Saves a video file on this device.';
  if (s.version) $('#version').textContent = 'Firmware ' + s.version;
  cameraOk = !!s.ready;
  if (s.grabs !== undefined) {
    $('#diag').textContent = `Camera frames sent: ${s.grabs}, failed grabs: ${s.grabFails}. ` +
      `Video viewer: ${s.viewer ? 'connected' : 'none'}. PSRAM: ${(s.psram / 1048576).toFixed(1)} MB. ` +
      `Free memory: ${Math.round(s.heap / 1024)} KB. Video mode: ${imgMode ? 'basic' : 'full'}.`;
    if (s.mic) {
      $('#diag').textContent += ` Microphone: ${s.micRunning ? 'running' : 'off'}, listener ${s.micListener ? 'connected' : 'none'}, packets sent ${s.micChunks}` +
        ` (failed sends ${s.micSendFails}, failed starts ${s.micStartFails}, failed reads ${s.micReadFails},` +
        ` last error ${s.micErr}), loudest ${Math.round(s.micPeak / 327.67)}%.` +
        ` Packets received here: ${audioPackets}. Audio ${actx ? actx.state : 'not started'}.`;
    }
  }
  if (!s.ready) {
    $('#camChip').textContent = 'camera failed' + (s.error ? ': ' + s.error : '');
    $('#camChip').classList.add('rec');
    return;
  }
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

// One-second microphone test, straight from the tank (no WebSocket involved).
$('#micTest').onclick = () => {
  const out = $('#micTestResult'), player = $('#micTestAudio');
  if (soundOn) setSound(false);  // the test needs the microphone to itself
  out.textContent = 'Recording 1 second…';
  player.hidden = true;
  setTimeout(() => fetch('/mictest').then(r => r.json()).then(t => {
    if (!t.ok) { out.textContent = 'Microphone test failed: ' + (t.error || 'no samples'); return; }
    out.textContent = `Samples: ${t.samples}. Raw min ${t.rawMin}, max ${t.rawMax}, mean ${t.rawMean}. ` +
      `Loudest after gain: ${Math.round(t.peak / 327.67)}%. ` +
      (t.rawMin === t.rawMax ? 'The microphone sent a flat signal: no sound reaches the chip.' : 'Press play to listen.');
    player.src = '/mic.wav?t=' + Date.now();
    player.hidden = false;
  }).catch(() => { out.textContent = 'Microphone test failed: no answer from the tank'; }), 300);
};

// Diagnostics stay closed by default, and refresh only while they are open.
const settingsPanel = $('details'), diagPanel = $('#diagPanel');
settingsPanel.addEventListener('toggle', () => { if (settingsPanel.open) loadStatus(); });
diagPanel.addEventListener('toggle', () => { if (diagPanel.open) loadStatus(); });
setInterval(() => { if (settingsPanel.open && diagPanel.open) loadStatus(); }, 3000);

connect();
loadStatus();
startVideo();
</script>
</body>
</html>)rawliteral";
