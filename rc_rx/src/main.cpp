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
constexpr int DEFAULT_MAX_STEERING = 530;  // 53%
constexpr int DEFAULT_ANGLE_TRIM = -225;

struct ControlSettings {
  int maxSpeed = DEFAULT_MAX_SPEED;
  int speedTrim = DEFAULT_SPEED_TRIM;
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
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>RC RX Control</title>
  <style>
    :root{color-scheme:dark;--bg:#10151d;--panel:#1b2430;--line:#344253;--text:#edf3fa;--muted:#9aabbd;--accent:#56c2ff;--danger:#ff6868}
    *{box-sizing:border-box}
    body{margin:0;background:var(--bg);color:var(--text);font:16px system-ui,sans-serif}
    main{max-width:760px;margin:auto;padding:24px 16px 40px}
    h1{font-size:1.55rem;margin:0 0 4px}
    h2{font-size:1.1rem;margin:0 0 18px}
    .sub,.hint{color:var(--muted);font-size:.9rem}
    .panel{background:var(--panel);border:1px solid var(--line);border-radius:14px;padding:20px;margin-top:18px}
    .status{display:flex;align-items:center;justify-content:space-between;gap:12px}
    #mode{font-size:1.4rem;font-weight:750}
    #connection{color:#8ce6a1}
    #connection.offline{color:var(--danger)}
    .controls{display:grid;grid-template-columns:repeat(3,minmax(72px,1fr));gap:10px;max-width:360px;margin:20px auto 8px;touch-action:none}
    button{font:inherit;color:var(--text);background:#263444;border:1px solid #46596f;border-radius:12px;padding:17px 10px;cursor:pointer;user-select:none;-webkit-user-select:none;touch-action:none}
    button:active,button.active{background:#17628a;border-color:var(--accent)}
    button.stop{background:#512d34;border-color:#80515a}
    .empty{visibility:hidden}
    .settings{display:grid;grid-template-columns:1fr auto;align-items:center;gap:8px 16px}
    .settings label{font-weight:600}
    .settings output{color:var(--accent);font-variant-numeric:tabular-nums}
    input[type=range]{grid-column:1/3;width:100%;margin:0 0 10px;accent-color:var(--accent)}
    #save{width:100%;margin-top:12px;background:#17628a;border-color:var(--accent);touch-action:manipulation}
    #save:disabled{opacity:.55}
    @media(max-width:420px){main{padding:18px 12px}.panel{padding:16px}}
  </style>
</head>
<body>
<main>
  <h1>RC Receiver Test</h1>
  <div class="sub">Connect to the receiver's Wi-Fi, then hold a direction to run.</div>
  <section class="panel status" aria-live="polite">
    <div><div class="sub">CAR MODE</div><div id="mode">STOP</div></div>
    <div id="connection">Connected</div>
  </section>
  <section class="panel">
    <h2>Drive controls</h2>
    <div class="hint">Hold a button or use W/A/S/D or the arrow keys. Release to stop.</div>
    <div class="controls">
      <span class="empty"></span><button data-key="fwd" aria-label="Forward">▲<br>FWD</button><span class="empty"></span>
      <button data-key="left" aria-label="Left">◀<br>LEFT</button><button class="stop" id="stop">STOP</button><button data-key="right" aria-label="Right">▶<br>RIGHT</button>
      <span class="empty"></span><button data-key="bwd" aria-label="Backward">▼<br>BWD</button><span class="empty"></span>
    </div>
  </section>
  <section class="panel">
    <h2>Trim and maximums</h2>
    <div class="settings">
      <label for="maxSpeed">Maximum speed</label><output id="maxSpeedValue"></output>
      <input id="maxSpeed" type="range" min="0" max="1000" step="10">
      <label for="speedTrim">Speed trim</label><output id="speedTrimValue"></output>
      <input id="speedTrim" type="range" min="-250" max="250" step="5">
      <label for="maxSteering">Maximum steering angle</label><output id="maxSteeringValue"></output>
      <input id="maxSteering" type="range" min="0" max="1000" step="10">
      <label for="angleTrim">Angle trim</label><output id="angleTrimValue"></output>
      <input id="angleTrim" type="range" min="-500" max="500" step="5">
    </div>
    <button id="save">Apply and save settings</button>
    <div id="saveStatus" class="hint" role="status"></div>
  </section>
</main>
<script>
  const held = new Set();
  const buttons = [...document.querySelectorAll('[data-key]')];
  const connection = document.getElementById('connection');
  let lastMode = '';

  function command() {
    const throttle = held.has('fwd') === held.has('bwd') ? 0 : (held.has('fwd') ? 1000 : -1000);
    const steering = held.has('left') === held.has('right') ? 0 : (held.has('left') ? -1000 : 1000);
    const mode = [
      throttle > 0 ? 'Forward' : (throttle < 0 ? 'Reverse' : ''),
      steering < 0 ? 'Left' : (steering > 0 ? 'Right' : '')
    ].filter(Boolean).join(' + ') || 'STOP';
    if (mode !== lastMode) {
      document.getElementById('mode').textContent = mode;
      lastMode = mode;
    }
    return {throttle, steering};
  }

  function refreshButtons() {
    for (const button of buttons) button.classList.toggle('active', held.has(button.dataset.key));
    document.getElementById('stop').classList.toggle('active', held.size === 0);
  }

  function clearControls() {
    held.clear();
    refreshButtons();
  }

  for (const button of buttons) {
    button.addEventListener('pointerdown', event => {
      event.preventDefault();
      button.setPointerCapture(event.pointerId);
      held.add(button.dataset.key);
      refreshButtons();
    });
    for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) {
      button.addEventListener(type, () => {
        held.delete(button.dataset.key);
        refreshButtons();
      });
    }
  }

  document.getElementById('stop').addEventListener('pointerdown', event => {
    event.preventDefault();
    clearControls();
  });
  document.getElementById('stop').addEventListener('click', clearControls);
  window.addEventListener('blur', clearControls);
  document.addEventListener('keydown', event => {
    if (event.target.matches('input,button')) return;
    const key = event.key.toLowerCase();
    const map = {w:'fwd', arrowup:'fwd', s:'bwd', arrowdown:'bwd', a:'left', arrowleft:'left', d:'right', arrowright:'right'};
    if (map[key]) {
      event.preventDefault();
      held.add(map[key]);
      refreshButtons();
    } else if (key === ' ') {
      clearControls();
    }
  });
  document.addEventListener('keyup', event => {
    const key = event.key.toLowerCase();
    const map = {w:'fwd', arrowup:'fwd', s:'bwd', arrowdown:'bwd', a:'left', arrowleft:'left', d:'right', arrowright:'right'};
    if (map[key]) {
      held.delete(map[key]);
      refreshButtons();
    }
  });

  async function sendControl() {
    const {throttle, steering} = command();
    try {
      const response = await fetch(`/control?t=${throttle}&s=${steering}`, {cache:'no-store'});
      if (!response.ok) throw new Error('HTTP ' + response.status);
      connection.textContent = 'Connected';
      connection.classList.remove('offline');
    } catch (error) {
      connection.textContent = 'Connection lost';
      connection.classList.add('offline');
    }
  }
  setInterval(sendControl, 80);

  const rangeIds = ['maxSpeed', 'speedTrim', 'maxSteering', 'angleTrim'];
  function updateLabels() {
    for (const id of rangeIds) {
      const value = Number(document.getElementById(id).value);
      const label = id.includes('Trim') ? `${value > 0 ? '+' : ''}${value}` : `${value / 10}%`;
      document.getElementById(id + 'Value').textContent = label;
    }
  }
  for (const id of rangeIds) document.getElementById(id).addEventListener('input', updateLabels);

  async function loadSettings() {
    const response = await fetch('/settings', {cache:'no-store'});
    if (!response.ok) throw new Error('Could not read settings');
    const values = await response.json();
    for (const id of rangeIds) document.getElementById(id).value = values[id];
    updateLabels();
  }
  loadSettings().catch(() => {
    document.getElementById('saveStatus').textContent = 'Could not load receiver settings.';
  });

  document.getElementById('save').addEventListener('click', async () => {
    const save = document.getElementById('save');
    const status = document.getElementById('saveStatus');
    save.disabled = true;
    status.textContent = 'Saving...';
    const data = new URLSearchParams();
    for (const id of rangeIds) data.set(id, document.getElementById(id).value);
    try {
      const response = await fetch('/settings', {method:'POST', headers:{'Content-Type':'application/x-www-form-urlencoded'}, body:data});
      if (!response.ok) throw new Error('HTTP ' + response.status);
      status.textContent = 'Settings applied and saved.';
    } catch (error) {
      status.textContent = 'Could not save settings. Check the Wi-Fi connection.';
    } finally {
      save.disabled = false;
    }
  });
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

void setup() {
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
    Serial.println("Could not configure PWM outputs");
    startupError = true;
    while (true) {
      updateStatusLed();
      delay(20);
    }
  }
  stopCar();

  preferencesReady = preferences.begin("rc-rx", false);
  if (preferencesReady) {
    settings.maxSpeed = constrain(preferences.getInt("maxSpeed", DEFAULT_MAX_SPEED), 0, 1000);
    settings.speedTrim = constrain(preferences.getInt("speedTrim", DEFAULT_SPEED_TRIM), -250, 250);
    settings.maxSteering = constrain(preferences.getInt("maxSteering", DEFAULT_MAX_STEERING), 0, 1000);
    settings.angleTrim = constrain(preferences.getInt("angleTrim", DEFAULT_ANGLE_TRIM), -500, 500);
  } else {
    Serial.println("Could not open settings storage; using defaults");
  }

  WiFi.mode(WIFI_AP_STA);
  if (!WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD, 1)) {
    Serial.println("Could not start the receiver Wi-Fi access point");
    startupError = true;
    while (true) {
      updateStatusLed();
      delay(20);
    }
  }

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW initialization failed");
    startupError = true;
    while (true) {
      updateStatusLed();
      delay(20);
    }
  }
  esp_now_register_recv_cb(onReceive);

  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", CONTROL_PAGE);
  });
  server.on("/control", HTTP_GET, handleControl);
  server.on("/settings", HTTP_GET, []() {
    String response = "{\"maxSpeed\":" + String(settings.maxSpeed) +
      ",\"speedTrim\":" + String(settings.speedTrim) +
      ",\"maxSteering\":" + String(settings.maxSteering) +
      ",\"angleTrim\":" + String(settings.angleTrim) + "}";
    server.send(200, "application/json", response);
  });
  server.on("/settings", HTTP_POST, handleSettings);
  server.onNotFound(handleNotFound);
  server.begin();
  updateStatusLed();

  Serial.print("Receiver MAC: ");
  Serial.println(WiFi.macAddress());
  Serial.print("Wi-Fi network: ");
  Serial.println(WIFI_AP_SSID);
  Serial.print("Wi-Fi password: ");
  Serial.println(WIFI_AP_PASSWORD);
  Serial.print("Control page: http://");
  Serial.println(WiFi.softAPIP());
  Serial.println("Receiver ready");
}

void loop() {
  server.handleClient();
  updateStatusLed();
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

  const int32_t requestedSpeed = abs(static_cast<int>(throttle));
  const int32_t scaledSpeed = (requestedSpeed * settings.maxSpeed) / 1000;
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
  long maxSteering;
  long angleTrim;
  if (!parseRequestInt("maxSpeed", 0, 1000, maxSpeed) ||
      !parseRequestInt("speedTrim", -250, 250, speedTrim) ||
      !parseRequestInt("maxSteering", 0, 1000, maxSteering) ||
      !parseRequestInt("angleTrim", -500, 500, angleTrim)) {
    server.send(400, "text/plain", "Invalid settings values");
    return;
  }

  const bool saved =
    preferences.putInt("maxSpeed", static_cast<int>(maxSpeed)) == sizeof(int) &&
    preferences.putInt("speedTrim", static_cast<int>(speedTrim)) == sizeof(int) &&
    preferences.putInt("maxSteering", static_cast<int>(maxSteering)) == sizeof(int) &&
    preferences.putInt("angleTrim", static_cast<int>(angleTrim)) == sizeof(int);
  if (!saved) {
    Serial.println("Could not save receiver settings");
    server.send(500, "text/plain", "Could not save settings");
    return;
  }

  settings.maxSpeed = static_cast<int>(maxSpeed);
  settings.speedTrim = static_cast<int>(speedTrim);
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
