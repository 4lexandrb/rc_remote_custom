#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <WebServer.h>
#include <Preferences.h>
#include <Adafruit_NeoPixel.h>

constexpr uint16_t PACKET_MAGIC = 0x5243;

// For a DRV8833, connect these two GPIOs to IN1 and IN2 for one motor.
// Direction is selected by PWM-driving one input and holding the other low.
constexpr int SERVO_PWM_PIN = 7;
constexpr int MOTOR_IN1_PIN = 6;
constexpr int MOTOR_IN2_PIN = 4;
constexpr int WS2812_PIN = 21;
constexpr uint8_t WS2812_BRIGHTNESS = 32;

constexpr uint8_t SERVO_LEDC_CHANNEL = 0;
constexpr uint8_t MOTOR_IN1_LEDC_CHANNEL = 1;
constexpr uint8_t MOTOR_IN2_LEDC_CHANNEL = 2;
constexpr uint8_t SERVO_PWM_RESOLUTION = 14;
constexpr uint32_t SERVO_PWM_FREQUENCY = 50;
constexpr uint32_t MOTOR_PWM_FREQUENCY = 20000;
constexpr uint8_t MOTOR_PWM_RESOLUTION = 8;

constexpr uint32_t COMMAND_TIMEOUT_MS = 500;
constexpr uint32_t SERVO_PULSE_MIN_US = 800;
constexpr uint32_t SERVO_PULSE_MAX_US = 2100;
constexpr char WIFI_AP_SSID[] = "RC-RX-Control";
constexpr char WIFI_AP_PASSWORD[] = "rc-control";
constexpr uint32_t LED_UPDATE_INTERVAL_MS = 50;
constexpr uint32_t ESPNOW_ACTIVITY_TIMEOUT_MS = 500;

struct __attribute__((packed)) ControlPacket {
  uint16_t magic;
  uint16_t sequence;
  int16_t trigger;
  int16_t steering;
};

constexpr int DEFAULT_MAX_SPEED = 770;     // 77%
constexpr int DEFAULT_SPEED_TRIM = 0;
constexpr int DEFAULT_THROTTLE_DEADZONE = 500;  // 50%
constexpr int DEFAULT_MAX_STEERING = 530;  // 53%
constexpr int DEFAULT_ANGLE_TRIM = -225;

struct ControlSettings {
  int maxSpeed = DEFAULT_MAX_SPEED;
  int speedTrim = DEFAULT_SPEED_TRIM;
  int throttleDeadzone = DEFAULT_THROTTLE_DEADZONE;
  int maxSteering = DEFAULT_MAX_STEERING;
  int angleTrim = DEFAULT_ANGLE_TRIM;
};

WebServer server(80);
Preferences preferences;
ControlSettings settings;
Adafruit_NeoPixel onboardLed(1, WS2812_PIN, NEO_GRB + NEO_KHZ800);

uint32_t lastCommandMs = 0;
uint32_t lastEspNowPacketMs = 0;
uint32_t lastLedUpdateMs = 0;
uint32_t lastLedColor = UINT32_MAX;
int16_t currentThrottle = 0;
int16_t currentSteering = 0;
bool hasActiveCommand = false;
bool preferencesReady = false;
bool startupError = false;
bool wifiReady = false;
bool receiverReady = false;
bool serialWasConnected = false;
const char* fatalError = nullptr;
const char* warning = nullptr;

void setServo(int16_t steering);
void setMotor(int16_t throttle);
void applyControls();
void stopCar();
void setLed(uint8_t red, uint8_t green, uint8_t blue);
void updateStatusLed();
bool parseRequestInt(const char* name, long minimum, long maximum, long& result);
void handleControl();
void handleSettings();
void handleNotFound();

const char CONTROL_PAGE[] PROGMEM = R"HTML(
<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
  <meta name="mobile-web-app-capable" content="yes">
  <meta name="apple-mobile-web-app-capable" content="yes">
  <title>RC RX Control</title>
  <style>
    :root{color-scheme:dark;--bg:#10151d;--panel:#1b2430;--line:#344253;--text:#edf3fa;--muted:#9aabbd;--accent:#56c2ff;--rev:#ffb454;--danger:#ff6868;--knob:#2c3e52}
    *{box-sizing:border-box}
    html,body{height:100%;margin:0;overflow:hidden;overscroll-behavior:none}
    body{position:fixed;inset:0;display:flex;flex-direction:column;background:var(--bg);color:var(--text);font:16px system-ui,sans-serif;touch-action:manipulation;user-select:none;-webkit-user-select:none;-webkit-touch-callout:none;-webkit-tap-highlight-color:transparent}
    header{display:flex;align-items:center;gap:10px;padding:max(8px,env(safe-area-inset-top)) max(12px,env(safe-area-inset-right)) 4px max(12px,env(safe-area-inset-left))}
    .status{flex:1;min-width:0;display:flex;align-items:baseline;flex-wrap:wrap;gap:4px 16px}
    #modeName{font-weight:750;font-size:1.05rem}
    #readout{color:var(--muted);font-size:.9rem;font-variant-numeric:tabular-nums}
    #connection{color:#8ce6a1;font-size:.9rem}
    #connection.offline{color:var(--danger)}
    button{font:inherit;color:var(--text);background:#263444;border:1px solid #46596f;border-radius:12px;cursor:pointer}
    button:active{background:#17628a}
    .iconbtn{flex:none;width:48px;height:48px;padding:0;font-size:1.45rem;line-height:1}
    #hand[aria-pressed=true]{background:#17628a;border-color:var(--accent)}
    #hand span{display:inline-block}
    #hand[aria-pressed=true] span{transform:scaleX(-1)}

    .pad{flex:1;min-height:0;display:none;gap:20px;padding:8px max(16px,env(safe-area-inset-right)) max(14px,env(safe-area-inset-bottom)) max(16px,env(safe-area-inset-left))}
    .pad.shown{display:flex}
    body.lefty .pad.mirror{flex-direction:row-reverse}
    .side{flex:1;min-width:0;min-height:0;display:flex;flex-direction:column;align-items:center;gap:8px}
    .side.center{justify-content:center}
    .cap{flex:none;color:var(--muted);font-size:.78rem;letter-spacing:.08em;text-transform:uppercase}
    .cap b{color:var(--text);font-variant-numeric:tabular-nums}

    .track{position:relative;background:var(--panel);border:1px solid var(--line);border-radius:22px;touch-action:none}
    .track.v{flex:1;min-height:0;width:min(120px,22vw)}
    .track.h{width:100%;max-width:560px;height:min(120px,26vh)}
    .rail{position:absolute;pointer-events:none}
    .v .rail{inset:34px 0}
    .h .rail{inset:0 34px}
    .mid{position:absolute;background:var(--line)}
    .v .mid{left:12%;right:12%;top:50%;height:2px;margin-top:-1px}
    .h .mid{top:12%;bottom:12%;left:50%;width:2px;margin-left:-1px}
    .fill{position:absolute;background:rgba(86,194,255,.35);border-radius:6px}
    .fill.neg{background:rgba(255,180,84,.35)}
    .v .fill{left:22%;right:22%}
    .h .fill{top:22%;bottom:22%}
    .knob{position:absolute;background:var(--knob);border:2px solid var(--accent);border-radius:16px;transform:translate(-50%,-50%);box-shadow:0 4px 14px rgba(0,0,0,.45)}
    .knob.neg{border-color:var(--rev)}
    .v .knob{left:50%;width:86%;height:60px}
    .h .knob{top:50%;width:60px;height:86%}

    .stick,.wheel{position:relative;flex:none;width:min(100%,calc(100vh - 140px));width:min(100%,calc(100dvh - 140px));aspect-ratio:1/1;margin:auto;border-radius:50%;touch-action:none}
    .stick{background:radial-gradient(circle,#223041 0 58%,var(--panel) 59%);border:1px solid var(--line)}
    .stick::before,.stick::after{content:"";position:absolute;background:var(--line)}
    .stick::before{left:50%;top:8%;bottom:8%;width:2px;margin-left:-1px}
    .stick::after{top:50%;left:8%;right:8%;height:2px;margin-top:-1px}
    .nub{position:absolute;z-index:1;left:33%;top:33%;width:34%;height:34%;border-radius:50%;background:var(--knob);border:2px solid var(--accent);box-shadow:0 4px 14px rgba(0,0,0,.45);pointer-events:none}
    .wheel{border:16px solid #2c3e52;background:radial-gradient(circle,#2c3e52 0 16%,transparent 17%)}
    .wheel::before{content:"";position:absolute;top:-19px;left:50%;width:14px;height:22px;margin-left:-7px;background:var(--accent);border-radius:4px}
    .wheel::after{content:"";position:absolute;top:50%;left:0;right:0;height:12%;transform:translateY(-50%);background:#2c3e52}

    .pedals{flex:1;min-height:0;width:100%;max-width:380px;display:flex;gap:14px}
    body.lefty .pedals{flex-direction:row-reverse}
    .pedal{position:relative;flex:1;overflow:hidden;display:flex;align-items:flex-end;justify-content:center;padding-bottom:16px;background:var(--panel);border:1px solid var(--line);border-radius:20px;font-weight:750;letter-spacing:.08em;touch-action:none}
    .pedal.gas{flex:1.4}
    .pedal.on{border-color:var(--accent)}
    .pedal.rev.on{border-color:var(--rev)}
    .pfill{position:absolute;left:0;right:0;bottom:0;height:0;background:rgba(86,194,255,.35)}
    .rev .pfill{background:rgba(255,180,84,.35)}
    .pedal span{position:relative}

    .overlay{position:fixed;inset:0;z-index:10;display:flex;align-items:center;justify-content:center;padding:16px;background:rgba(5,8,12,.72)}
    .overlay[hidden]{display:none}
    .sheet{width:min(580px,100%);max-height:100%;overflow:auto;padding:16px 18px 18px;background:var(--panel);border:1px solid var(--line);border-radius:16px;touch-action:pan-y}
    .sheethead{display:flex;align-items:center;justify-content:space-between;margin-bottom:12px}
    .sheethead h2{margin:0;font-size:1.15rem}
    .modes{display:grid;grid-template-columns:1fr 1fr;gap:10px}
    .modes button{display:flex;flex-direction:column;gap:4px;min-height:70px;padding:12px;text-align:left}
    .modes button span{color:var(--muted);font-size:.85rem}
    .modes button.current{background:#17405a;border-color:var(--accent)}
    .modes .wide{grid-column:1/-1}
    .settings{display:grid;grid-template-columns:1fr auto;align-items:center;gap:6px 16px}
    .settings label{font-weight:600}
    .settings output{color:var(--accent);font-variant-numeric:tabular-nums}
    input[type=range]{grid-column:1/3;width:100%;margin:0 0 12px;accent-color:var(--accent)}
    .row{display:flex;gap:10px;margin-top:8px}
    .row button{flex:1;padding:14px 8px}
    .primary{background:#17628a;border-color:var(--accent)}
    button:disabled{opacity:.55}
    .hint{color:var(--muted);font-size:.9rem;min-height:1.2em;margin-top:8px}
  </style>
</head>
<body>
<header>
  <div class="status" aria-live="polite">
    <span id="modeName"></span>
    <span id="readout">THR 0% · STR 0%</span>
    <span id="connection">Connecting...</span>
  </div>
  <button id="hand" class="iconbtn" aria-pressed="false" aria-label="Left-hand layout" title="Left-hand layout"><span>✋</span></button>
  <button id="menuBtn" class="iconbtn" aria-label="Menu" title="Menu">☰</button>
</header>

<section class="pad mirror" data-mode="1">
  <div class="side">
    <div class="cap">Speed limit <b id="limitValue"></b></div>
    <div class="track v" id="m1Limit"></div>
  </div>
  <div class="side">
    <div class="cap">Drive</div>
    <div class="stick" id="m1Stick"></div>
  </div>
</section>

<section class="pad mirror" data-mode="2">
  <div class="side">
    <div class="cap">Throttle</div>
    <div class="track v" id="m2Thr"></div>
  </div>
  <div class="side center">
    <div class="cap">Steering</div>
    <div class="track h" id="m2Steer"></div>
  </div>
</section>

<section class="pad" data-mode="3">
  <div class="side">
    <div class="cap">Left track</div>
    <div class="track v" id="m3L"></div>
  </div>
  <div class="side">
    <div class="cap">Right track</div>
    <div class="track v" id="m3R"></div>
  </div>
</section>

<section class="pad mirror" data-mode="4">
  <div class="side">
    <div class="cap">Steering wheel</div>
    <div class="wheel" id="m4Wheel"></div>
  </div>
  <div class="side">
    <div class="cap">Pedals · press higher for more</div>
    <div class="pedals">
      <div class="pedal rev" id="m4Rev"><span>REV</span></div>
      <div class="pedal gas" id="m4Gas"><span>GAS</span></div>
    </div>
  </div>
</section>

<div class="overlay" id="menu" hidden>
  <div class="sheet">
    <div class="sheethead"><h2>Control mode</h2><button class="iconbtn" data-close aria-label="Close">✕</button></div>
    <div class="modes">
      <button data-pick="1"><b>1 · Joystick</b><span>Speed limit slider + joystick</span></button>
      <button data-pick="2"><b>2 · Sliders</b><span>Throttle slider + steering slider</span></button>
      <button data-pick="3"><b>3 · Tank</b><span>Left and right throttle sliders</span></button>
      <button data-pick="4"><b>4 · Wheel &amp; pedals</b><span>Turn the wheel, press GAS or REV</span></button>
      <button class="wide" id="openParams"><b>⚙ Parameters</b><span>Trim and maximum speed and steering</span></button>
      <button class="wide" id="fullscreen" hidden><b>⛶ Full screen</b><span>Hide the browser bars</span></button>
    </div>
  </div>
</div>

<div class="overlay" id="params" hidden>
  <div class="sheet">
    <div class="sheethead"><h2>Parameters</h2><button class="iconbtn" data-close aria-label="Close">✕</button></div>
    <div class="settings">
      <label for="maxSpeed">Maximum speed</label><output id="maxSpeedValue"></output>
      <input id="maxSpeed" type="range" min="0" max="1000" step="10">
      <label for="speedTrim">Speed trim</label><output id="speedTrimValue"></output>
      <input id="speedTrim" type="range" min="-250" max="250" step="5">
      <label for="throttleDeadzone">Throttle deadzone</label><output id="throttleDeadzoneValue"></output>
      <input id="throttleDeadzone" type="range" min="0" max="900" step="10">
      <label for="maxSteering">Maximum steering angle</label><output id="maxSteeringValue"></output>
      <input id="maxSteering" type="range" min="0" max="1000" step="10">
      <label for="angleTrim">Angle trim</label><output id="angleTrimValue"></output>
      <input id="angleTrim" type="range" min="-500" max="500" step="5">
    </div>
    <div class="row">
      <button id="paramsBack">◀ Back</button>
      <button id="defaults">Defaults</button>
      <button id="save" class="primary">Save</button>
    </div>
    <div id="saveStatus" class="hint" role="status"></div>
  </div>
</div>

<script>
  const $ = id => document.getElementById(id);
  const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
  const DEAD = 60;
  function deadzone(v) {
    const a = Math.abs(v);
    return a < DEAD ? 0 : Math.sign(v) * Math.round((Math.min(a, 1000) - DEAD) * 1000 / (1000 - DEAD));
  }
  const controls = [];

  // Tracks one finger per control so several controls work at once (multi-touch).
  function bind(el, onMove, onRelease) {
    let pid = null;
    el.addEventListener('pointerdown', e => {
      if (pid !== null) return;
      e.preventDefault();
      pid = e.pointerId;
      el.setPointerCapture(pid);
      onMove(e, true);
    });
    el.addEventListener('pointermove', e => { if (e.pointerId === pid) onMove(e, false); });
    const end = e => { if (e.pointerId === pid) { pid = null; onRelease(); } };
    for (const t of ['pointerup', 'pointercancel', 'lostpointercapture']) el.addEventListener(t, end);
    return () => {
      if (pid === null) return;
      const id = pid;
      pid = null;
      try { el.releasePointerCapture(id); } catch (_) {}
    };
  }

  // Slider: centered ones go -1000..1000 and spring back to 0; others go 0..1000 and stay put.
  function makeSlider(id, {vertical = true, centered = true, value = 0, onInput} = {}) {
    const el = $(id);
    el.innerHTML = '<div class="rail">' + (centered ? '<div class="mid"></div>' : '') +
      '<div class="fill"></div><div class="knob"></div></div>';
    const rail = el.firstChild, fill = rail.querySelector('.fill'), knob = rail.querySelector('.knob');
    const s = {value};
    function render() {
      const f = centered ? (s.value + 1000) / 2000 : s.value / 1000;
      const lo = centered ? Math.min(f, .5) : 0, hi = centered ? Math.max(f, .5) : f;
      if (vertical) {
        knob.style.top = (1 - f) * 100 + '%';
        fill.style.top = (1 - hi) * 100 + '%';
        fill.style.height = (hi - lo) * 100 + '%';
      } else {
        knob.style.left = f * 100 + '%';
        fill.style.left = lo * 100 + '%';
        fill.style.width = (hi - lo) * 100 + '%';
      }
      knob.classList.toggle('neg', s.value < 0);
      fill.classList.toggle('neg', s.value < 0);
      if (onInput) onInput(s.value);
    }
    const cancel = bind(el, e => {
      const r = rail.getBoundingClientRect();
      const f = clamp(vertical ? 1 - (e.clientY - r.top) / r.height : (e.clientX - r.left) / r.width, 0, 1);
      s.value = centered ? deadzone(f * 2000 - 1000) : Math.round(f * 100) * 10;
      render();
    }, () => { if (centered) { s.value = 0; render(); } });
    s.reset = () => { cancel(); if (centered) s.value = 0; render(); };
    render();
    controls.push(s);
    return s;
  }

  function makeStick(id) {
    const el = $(id);
    el.innerHTML = '<div class="nub"></div>';
    const nub = el.firstChild;
    const s = {x: 0, y: 0};
    let nx = 0, ny = 0;
    const radius = () => Math.max(1, (el.clientWidth - nub.offsetWidth) / 2);
    const render = () => { const r = radius(); nub.style.transform = `translate(${nx * r}px,${ny * r}px)`; };
    const cancel = bind(el, e => {
      const b = el.getBoundingClientRect(), r = radius();
      let dx = (e.clientX - (b.left + b.width / 2)) / r, dy = (e.clientY - (b.top + b.height / 2)) / r;
      const len = Math.hypot(dx, dy);
      if (len > 1) { dx /= len; dy /= len; }
      nx = dx; ny = dy;
      s.x = deadzone(dx * 1000);
      s.y = deadzone(-dy * 1000);
      render();
    }, () => s.reset());
    s.reset = () => { cancel(); nx = ny = 0; s.x = s.y = 0; render(); };
    controls.push(s);
    return s;
  }

  function makeWheel(id) {
    const el = $(id), MAX = 135;
    const s = {value: 0};
    let angle = 0, last = 0;
    const render = () => { el.style.transform = `rotate(${angle}deg)`; s.value = deadzone(angle / MAX * 1000); };
    const fingerAngle = e => {
      const b = el.getBoundingClientRect();
      return Math.atan2(e.clientY - (b.top + b.height / 2), e.clientX - (b.left + b.width / 2)) * 180 / Math.PI;
    };
    const cancel = bind(el, (e, start) => {
      const a = fingerAngle(e);
      if (!start) {
        let d = a - last;
        if (d > 180) d -= 360;
        if (d < -180) d += 360;
        angle = clamp(angle + d, -MAX, MAX);
      }
      last = a;
      render();
    }, () => { angle = 0; render(); });
    s.reset = () => { cancel(); angle = 0; render(); };
    controls.push(s);
    return s;
  }

  function makePedal(id) {
    const el = $(id);
    el.insertAdjacentHTML('afterbegin', '<div class="pfill"></div>');
    const fill = el.firstChild;
    const s = {value: 0};
    const render = () => { fill.style.height = s.value / 10 + '%'; el.classList.toggle('on', s.value > 0); };
    const cancel = bind(el, e => {
      const b = el.getBoundingClientRect();
      s.value = Math.round(300 + 700 * clamp(1 - (e.clientY - b.top) / b.height, 0, 1));
      render();
    }, () => { s.value = 0; render(); });
    s.reset = () => { cancel(); s.value = 0; render(); };
    controls.push(s);
    return s;
  }

  const storedLimit = Number(localStorage.getItem('rcLimit'));
  const limit = makeSlider('m1Limit', {
    centered: false,
    value: localStorage.getItem('rcLimit') !== null && storedLimit >= 0 && storedLimit <= 1000 ? storedLimit : 500,
    onInput: v => { $('limitValue').textContent = v / 10 + '%'; localStorage.setItem('rcLimit', v); }
  });
  const stick = makeStick('m1Stick');
  const thr = makeSlider('m2Thr');
  const steer = makeSlider('m2Steer', {vertical: false});
  const tankL = makeSlider('m3L');
  const tankR = makeSlider('m3R');
  const wheel = makeWheel('m4Wheel');
  const rev = makePedal('m4Rev');
  const gas = makePedal('m4Gas');

  const MODE_NAMES = {1: 'Joystick', 2: 'Sliders', 3: 'Tank', 4: 'Wheel & pedals'};
  let mode = Number(localStorage.getItem('rcMode'));
  if (!MODE_NAMES[mode]) mode = 1;
  const overlays = [...document.querySelectorAll('.overlay')];
  const overlayOpen = () => overlays.some(o => !o.hidden);
  const resetAll = () => { for (const c of controls) c.reset(); };

  function command() {
    if (overlayOpen()) return {t: 0, s: 0};
    switch (mode) {
      case 1: return {t: Math.round(stick.y * limit.value / 1000), s: stick.x};
      case 2: return {t: thr.value, s: steer.value};
      case 3: return {t: Math.round((tankL.value + tankR.value) / 2), s: clamp(tankL.value - tankR.value, -1000, 1000)};
      default: return {t: gas.value - rev.value, s: wheel.value};
    }
  }

  function setMode(m) {
    mode = m;
    localStorage.setItem('rcMode', m);
    resetAll();
    for (const p of document.querySelectorAll('.pad')) p.classList.toggle('shown', Number(p.dataset.mode) === m);
    for (const b of document.querySelectorAll('[data-pick]')) b.classList.toggle('current', Number(b.dataset.pick) === m);
    $('modeName').textContent = MODE_NAMES[m];
  }

  function setLefty(on) {
    document.body.classList.toggle('lefty', on);
    $('hand').setAttribute('aria-pressed', on);
    localStorage.setItem('rcLefty', on ? '1' : '0');
    resetAll();
  }

  function openOverlay(id) {
    resetAll();
    for (const o of overlays) o.hidden = o.id !== id;
  }
  function closeOverlays() { for (const o of overlays) o.hidden = true; }

  $('hand').addEventListener('click', () => setLefty(!document.body.classList.contains('lefty')));
  $('menuBtn').addEventListener('click', () => openOverlay('menu'));
  for (const b of document.querySelectorAll('[data-close]')) b.addEventListener('click', closeOverlays);
  for (const o of overlays) o.addEventListener('click', e => { if (e.target === o) closeOverlays(); });
  for (const b of document.querySelectorAll('[data-pick]')) {
    b.addEventListener('click', () => { setMode(Number(b.dataset.pick)); closeOverlays(); });
  }
  $('openParams').addEventListener('click', () => { openOverlay('params'); loadSettings(); });
  $('paramsBack').addEventListener('click', () => openOverlay('menu'));

  const root = document.documentElement;
  if (root.requestFullscreen) {
    $('fullscreen').hidden = false;
    $('fullscreen').addEventListener('click', () => {
      if (document.fullscreenElement) document.exitFullscreen();
      else root.requestFullscreen().catch(() => {});
      closeOverlays();
    });
  }

  window.addEventListener('blur', resetAll);
  document.addEventListener('visibilitychange', () => { if (document.hidden) resetAll(); });
  document.addEventListener('contextmenu', e => e.preventDefault());

  const connection = $('connection');
  const pct = v => (v > 0 ? '+' : '') + Math.round(v / 10) + '%';
  let lastReadout = '', busy = false;
  async function sendControl() {
    const {t, s} = command();
    const readout = `THR ${pct(t)} · STR ${pct(s)}`;
    if (readout !== lastReadout) { $('readout').textContent = readout; lastReadout = readout; }
    if (busy) return;
    busy = true;
    const abort = new AbortController();
    const timer = setTimeout(() => abort.abort(), 400);
    try {
      const response = await fetch(`/control?t=${t}&s=${s}`, {cache: 'no-store', signal: abort.signal});
      if (!response.ok) throw new Error('HTTP ' + response.status);
      connection.textContent = 'Connected';
      connection.classList.remove('offline');
    } catch (error) {
      connection.textContent = 'Connection lost';
      connection.classList.add('offline');
    } finally {
      clearTimeout(timer);
      busy = false;
    }
  }
  setInterval(sendControl, 80);

  const rangeIds = ['maxSpeed', 'speedTrim', 'throttleDeadzone', 'maxSteering', 'angleTrim'];
  let defaults = null;
  function updateLabels() {
    for (const id of rangeIds) {
      const value = Number($(id).value);
      $(id + 'Value').textContent = id.includes('Trim') ? `${value > 0 ? '+' : ''}${value}` : `${value / 10}%`;
    }
  }
  for (const id of rangeIds) $(id).addEventListener('input', updateLabels);

  async function loadSettings() {
    const status = $('saveStatus');
    try {
      const response = await fetch('/settings', {cache: 'no-store'});
      if (!response.ok) throw new Error('HTTP ' + response.status);
      const values = await response.json();
      defaults = values.defaults;
      for (const id of rangeIds) $(id).value = values[id];
      updateLabels();
      status.textContent = '';
    } catch (error) {
      status.textContent = 'Could not load receiver settings.';
    }
  }

  $('defaults').addEventListener('click', () => {
    if (!defaults) return;
    for (const id of rangeIds) $(id).value = defaults[id];
    updateLabels();
    $('saveStatus').textContent = 'Defaults loaded. Press Save to apply them.';
  });

  $('save').addEventListener('click', async () => {
    const save = $('save'), status = $('saveStatus');
    save.disabled = true;
    status.textContent = 'Saving...';
    const data = new URLSearchParams();
    for (const id of rangeIds) data.set(id, $(id).value);
    try {
      const response = await fetch('/settings', {method: 'POST', headers: {'Content-Type': 'application/x-www-form-urlencoded'}, body: data});
      if (!response.ok) throw new Error('HTTP ' + response.status);
      status.textContent = 'Settings applied and saved.';
    } catch (error) {
      status.textContent = 'Could not save settings. Check the Wi-Fi connection.';
    } finally {
      save.disabled = false;
    }
  });

  setLefty(localStorage.getItem('rcLefty') === '1');
  setMode(mode);
  window.addEventListener('resize', () => stick.reset());
</script>
</body>
</html>
)HTML";

void onReceive(const esp_now_recv_info_t* recvInfo,
               const uint8_t* data,
               int length) {
  (void)recvInfo;
  if (length != sizeof(ControlPacket)) {
    return;
  }

  ControlPacket packet;
  memcpy(&packet, data, sizeof(packet));
  if (packet.magic != PACKET_MAGIC) {
    return;
  }

  currentThrottle = static_cast<int16_t>(
    constrain(packet.trigger, -1000, 1000)
  );
  currentSteering = static_cast<int16_t>(
    constrain(packet.steering, -1000, 1000)
  );
  lastCommandMs = millis();
  lastEspNowPacketMs = lastCommandMs;
  hasActiveCommand = true;
  applyControls();
}

// USB serial only talks when a serial monitor is open on the computer.
// With nothing connected, nothing is written and nothing can block.
void logLine(const char* message) {
  if (Serial) {
    Serial.println(message);
  }
}

void printSerialInfo() {
  Serial.println();
  Serial.println("RC receiver");
  if (fatalError != nullptr) {
    Serial.print("ERROR: ");
    Serial.println(fatalError);
  }
  if (warning != nullptr) {
    Serial.print("Warning: ");
    Serial.println(warning);
  }
  if (wifiReady) {
    Serial.print("Receiver MAC: ");
    Serial.println(WiFi.macAddress());
    Serial.print("Wi-Fi network: ");
    Serial.println(WIFI_AP_SSID);
    Serial.print("Wi-Fi password: ");
    Serial.println(WIFI_AP_PASSWORD);
    Serial.print("Control page: http://");
    Serial.println(WiFi.softAPIP());
  }
  if (receiverReady) {
    Serial.println("Receiver ready");
  }
}

// Prints the receiver info each time a serial monitor connects.
void serviceSerial() {
  const bool connected = static_cast<bool>(Serial);
  if (connected && !serialWasConnected) {
    printSerialInfo();
  }
  serialWasConnected = connected;
}

[[noreturn]] void haltWithError(const char* message) {
  fatalError = message;
  startupError = true;
  logLine(message);
  while (true) {
    updateStatusLed();
    serviceSerial();
    delay(20);
  }
}

void setup() {
  Serial.setTxTimeoutMs(5);  // Never stall the car waiting on USB.
  Serial.begin(115200);

  onboardLed.begin();
  onboardLed.setBrightness(WS2812_BRIGHTNESS);
  setLed(255, 80, 0);

  const bool servoPwmReady = ledcAttachChannel(
    SERVO_PWM_PIN,
    SERVO_PWM_FREQUENCY,
    SERVO_PWM_RESOLUTION,
    SERVO_LEDC_CHANNEL
  );
  const bool motorIn1PwmReady = ledcAttachChannel(
    MOTOR_IN1_PIN,
    MOTOR_PWM_FREQUENCY,
    MOTOR_PWM_RESOLUTION,
    MOTOR_IN1_LEDC_CHANNEL
  );
  const bool motorIn2PwmReady = ledcAttachChannel(
    MOTOR_IN2_PIN,
    MOTOR_PWM_FREQUENCY,
    MOTOR_PWM_RESOLUTION,
    MOTOR_IN2_LEDC_CHANNEL
  );
  if (!servoPwmReady || !motorIn1PwmReady || !motorIn2PwmReady) {
    haltWithError("Could not configure PWM outputs");
  }
  stopCar();

  preferencesReady = preferences.begin("rc-rx", false);
  if (preferencesReady) {
    settings.maxSpeed = constrain(preferences.getInt("maxSpeed", DEFAULT_MAX_SPEED), 0, 1000);
    settings.speedTrim = constrain(preferences.getInt("speedTrim", DEFAULT_SPEED_TRIM), -250, 250);
    settings.throttleDeadzone = constrain(preferences.getInt("throttleDz", DEFAULT_THROTTLE_DEADZONE), 0, 900);
    settings.maxSteering = constrain(preferences.getInt("maxSteering", DEFAULT_MAX_STEERING), 0, 1000);
    settings.angleTrim = constrain(preferences.getInt("angleTrim", DEFAULT_ANGLE_TRIM), -500, 500);
  } else {
    warning = "Could not open settings storage; using defaults";
    logLine(warning);
  }

  WiFi.mode(WIFI_AP_STA);
  if (!WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD, 1)) {
    haltWithError("Could not start the receiver Wi-Fi access point");
  }
  wifiReady = true;

  if (esp_now_init() != ESP_OK) {
    haltWithError("ESP-NOW initialization failed");
  }
  esp_now_register_recv_cb(onReceive);

  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", CONTROL_PAGE);
  });
  server.on("/control", HTTP_GET, handleControl);
  server.on("/settings", HTTP_GET, []() {
    String response = "{\"maxSpeed\":" + String(settings.maxSpeed) +
      ",\"speedTrim\":" + String(settings.speedTrim) +
      ",\"throttleDeadzone\":" + String(settings.throttleDeadzone) +
      ",\"maxSteering\":" + String(settings.maxSteering) +
      ",\"angleTrim\":" + String(settings.angleTrim) +
      ",\"defaults\":{\"maxSpeed\":" + String(DEFAULT_MAX_SPEED) +
      ",\"speedTrim\":" + String(DEFAULT_SPEED_TRIM) +
      ",\"throttleDeadzone\":" + String(DEFAULT_THROTTLE_DEADZONE) +
      ",\"maxSteering\":" + String(DEFAULT_MAX_STEERING) +
      ",\"angleTrim\":" + String(DEFAULT_ANGLE_TRIM) + "}}";
    server.send(200, "application/json", response);
  });
  server.on("/settings", HTTP_POST, handleSettings);
  server.onNotFound(handleNotFound);
  server.begin();
  updateStatusLed();
  receiverReady = true;
  serialWasConnected = false;  // Print the info now if a monitor is already open.
  serviceSerial();
}

void loop() {
  server.handleClient();
  updateStatusLed();
  serviceSerial();
  if (hasActiveCommand &&
      static_cast<uint32_t>(millis() - lastCommandMs) > COMMAND_TIMEOUT_MS) {
    stopCar();
  }
}

void setServo(int16_t steering) {
  const int32_t pulseUs = map(
    steering,
    -1000,
    1000,
    SERVO_PULSE_MIN_US,
    SERVO_PULSE_MAX_US
  );

  constexpr uint32_t SERVO_PERIOD_US = 20000;
  constexpr uint32_t LEDC_SERVO_MAX_DUTY =
    (1UL << SERVO_PWM_RESOLUTION) - 1;
  const uint32_t duty = (
    static_cast<uint64_t>(pulseUs) *
    LEDC_SERVO_MAX_DUTY
  ) / SERVO_PERIOD_US;

  ledcWrite(SERVO_PWM_PIN, duty);
}

void setMotor(int16_t throttle) {
  if (throttle == 0 || settings.maxSpeed == 0) {
    ledcWrite(MOTOR_IN1_PIN, 0);
    ledcWrite(MOTOR_IN2_PIN, 0);
    return;
  }

  // Any non-zero throttle starts at the deadzone (where the motor begins to
  // turn) and rises linearly to the maximum speed at full throttle.
  const int32_t requestedSpeed = abs(static_cast<int>(throttle));
  const int32_t minimumSpeed = min(settings.throttleDeadzone, settings.maxSpeed);
  const int32_t scaledSpeed = minimumSpeed +
    (requestedSpeed * (settings.maxSpeed - minimumSpeed)) / 1000;
  const int32_t speed = constrain(
    scaledSpeed + settings.speedTrim,
    0,
    settings.maxSpeed
  );
  const uint32_t pwm = map(speed, 0, 1000, 0, 255);
  if (throttle > 0) {
    ledcWrite(MOTOR_IN1_PIN, pwm);
    ledcWrite(MOTOR_IN2_PIN, 0);
  } else {
    ledcWrite(MOTOR_IN1_PIN, 0);
    ledcWrite(MOTOR_IN2_PIN, pwm);
  }
}

void applyControls() {
  const int32_t steering = (
    static_cast<int32_t>(currentSteering) * settings.maxSteering / 1000
  ) + settings.angleTrim;
  setServo(static_cast<int16_t>(constrain(steering, -1000, 1000)));
  setMotor(currentThrottle);
}

void stopCar() {
  currentThrottle = 0;
  currentSteering = 0;
  hasActiveCommand = false;
  ledcWrite(MOTOR_IN1_PIN, 0);
  ledcWrite(MOTOR_IN2_PIN, 0);
  setServo(0);
}

void setLed(uint8_t red, uint8_t green, uint8_t blue) {
  const uint32_t color = onboardLed.Color(red, green, blue);
  if (color == lastLedColor) {
    return;
  }
  lastLedColor = color;
  onboardLed.setPixelColor(0, color);
  onboardLed.show();
}

void updateStatusLed() {
  const uint32_t now = millis();
  if (now - lastLedUpdateMs < LED_UPDATE_INTERVAL_MS) {
    return;
  }
  lastLedUpdateMs = now;

  if (startupError) {
    setLed(255, 0, 0);
  } else if (WiFi.softAPgetStationNum() > 0) {
    setLed(0, 255, 0);
  } else if (lastEspNowPacketMs != 0 &&
             now - lastEspNowPacketMs <= ESPNOW_ACTIVITY_TIMEOUT_MS) {
    setLed(0, 0, 255);
  } else {
    const bool ledOn = now % 1000 < 200;
    setLed(0, ledOn ? 120 : 0, ledOn ? 255 : 0);
  }
}

bool parseRequestInt(const char* name, long minimum, long maximum, long& result) {
  if (!server.hasArg(name)) {
    return false;
  }
  const String value = server.arg(name);
  if (value.length() == 0) {
    return false;
  }
  char* end = nullptr;
  const long parsed = strtol(value.c_str(), &end, 10);
  if (end == value.c_str() || *end != '\0' ||
      parsed < minimum || parsed > maximum) {
    return false;
  }
  result = parsed;
  return true;
}

void handleControl() {
  long throttle;
  long steering;
  if (!parseRequestInt("t", -1000, 1000, throttle) ||
      !parseRequestInt("s", -1000, 1000, steering)) {
    server.send(400, "text/plain", "Invalid throttle or steering value");
    return;
  }

  currentThrottle = static_cast<int16_t>(throttle);
  currentSteering = static_cast<int16_t>(steering);
  lastCommandMs = millis();
  hasActiveCommand = true;
  applyControls();
  server.send(200, "text/plain", "OK");
}

void handleSettings() {
  if (!preferencesReady) {
    server.send(500, "text/plain", "Settings storage is unavailable");
    return;
  }

  long maxSpeed;
  long speedTrim;
  long throttleDeadzone;
  long maxSteering;
  long angleTrim;
  if (!parseRequestInt("maxSpeed", 0, 1000, maxSpeed) ||
      !parseRequestInt("speedTrim", -250, 250, speedTrim) ||
      !parseRequestInt("throttleDeadzone", 0, 900, throttleDeadzone) ||
      !parseRequestInt("maxSteering", 0, 1000, maxSteering) ||
      !parseRequestInt("angleTrim", -500, 500, angleTrim)) {
    server.send(400, "text/plain", "Invalid settings values");
    return;
  }

  const bool saved =
    preferences.putInt("maxSpeed", static_cast<int>(maxSpeed)) == sizeof(int) &&
    preferences.putInt("speedTrim", static_cast<int>(speedTrim)) == sizeof(int) &&
    preferences.putInt("throttleDz", static_cast<int>(throttleDeadzone)) == sizeof(int) &&
    preferences.putInt("maxSteering", static_cast<int>(maxSteering)) == sizeof(int) &&
    preferences.putInt("angleTrim", static_cast<int>(angleTrim)) == sizeof(int);
  if (!saved) {
    logLine("Could not save receiver settings");
    server.send(500, "text/plain", "Could not save settings");
    return;
  }

  settings.maxSpeed = static_cast<int>(maxSpeed);
  settings.speedTrim = static_cast<int>(speedTrim);
  settings.throttleDeadzone = static_cast<int>(throttleDeadzone);
  settings.maxSteering = static_cast<int>(maxSteering);
  settings.angleTrim = static_cast<int>(angleTrim);
  if (hasActiveCommand) {
    applyControls();
  }
  server.send(200, "text/plain", "Settings saved");
}

void handleNotFound() {
  server.send(404, "text/plain", "Not found");
}
