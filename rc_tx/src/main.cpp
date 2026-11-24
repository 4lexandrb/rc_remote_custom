#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <Adafruit_NeoPixel.h>

// Change these pins if the controls are moved.
constexpr int TRIGGER_ADC_PIN = 1;
constexpr int STEERING_ADC_PIN = 2;
constexpr int WS2812_PIN = 21;
constexpr uint8_t WS2812_BRIGHTNESS = 32;

// Adjust these values to match the transmitter controls. Raw ADC samples are
// converted to the normalized packet values in readTrigger/readSteering.
constexpr int TRIGGER_RAW_MIN = 100;
constexpr int TRIGGER_RAW_MAX = 3995;
constexpr int TRIGGER_DEADZONE = 12;
constexpr int TRIGGER_LIMIT = 1000;

constexpr int STEERING_RAW_MIN = 100;
constexpr int STEERING_RAW_CENTER = 2048;
constexpr int STEERING_RAW_MAX = 3995;
constexpr int STEERING_LEFT_LIMIT = -1000;
constexpr int STEERING_RIGHT_LIMIT = 1000;
constexpr int16_t STEERING_DEADZONE = 25;
constexpr int16_t STEERING_OFFSET = 0;

// ESP-NOW link settings.
constexpr uint32_t SEND_INTERVAL_MS = 20;
constexpr uint16_t PACKET_MAGIC = 0x5243;  // "RC"

// Broadcast is useful while developing. Replace it with the receiver MAC for
// a dedicated link before final use.
constexpr uint8_t PEER_MAC_ADDRESS[] = {
  0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF
};

struct __attribute__((packed)) ControlPacket {
  uint16_t magic;
  uint16_t sequence;
  int16_t trigger;
  int16_t steering;
};

uint16_t packetSequence = 0;
uint32_t lastSendMs = 0;
uint32_t lastSuccessfulSendMs = 0;
bool isForward = false;

Adafruit_NeoPixel onboardLed(1, WS2812_PIN, NEO_GRB + NEO_KHZ800);

int16_t readTrigger();
int16_t readSteering();
void sendControlPacket();
void printNotPaired();
void setLed(uint8_t red, uint8_t green, uint8_t blue);
void updateLed();
int16_t applyTriggerCalibration(int raw);
int16_t applySteeringCalibration(int raw);

void onSendComplete(const uint8_t* macAddress, esp_now_send_status_t status) {
  if (status == ESP_NOW_SEND_SUCCESS) {
    lastSuccessfulSendMs = millis();
  } else {
    static uint32_t lastErrorMs = 0;
    if (millis() - lastErrorMs >= 1000) {
      Serial.println("ESP-NOW send failed");
      lastErrorMs = millis();
    }
  }
}

void setup() {
  Serial.begin(115200);

  onboardLed.begin();
  onboardLed.setBrightness(WS2812_BRIGHTNESS);
  setLed(255, 0, 0);  // Red while establishing the link.

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW initialization failed");
    while (true) {
      delay(1000);
    }
  }

  esp_now_register_send_cb(onSendComplete);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, PEER_MAC_ADDRESS, 6);
  peer.channel = 0;
  peer.encrypt = false;

  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("Could not add ESP-NOW peer");
    while (true) {
      delay(1000);
    }
  }

  Serial.print("Transmitter MAC: ");
  Serial.println(WiFi.macAddress());
  Serial.println("ESP-NOW transmitter ready");
  printNotPaired();
}

void loop() {
  const uint32_t now = millis();
  if (now - lastSendMs >= SEND_INTERVAL_MS) {
    lastSendMs = now;
    sendControlPacket();
  }
  updateLed();
}

int16_t readTrigger() {
  return applyTriggerCalibration(analogRead(TRIGGER_ADC_PIN));
}

int16_t readSteering() {
  return applySteeringCalibration(analogRead(STEERING_ADC_PIN));
}

int16_t applyTriggerCalibration(int raw) {
  raw = constrain(raw, TRIGGER_RAW_MIN, TRIGGER_RAW_MAX);
  int16_t value = static_cast<int16_t>(
    map(raw, TRIGGER_RAW_MIN, TRIGGER_RAW_MAX, 0, TRIGGER_LIMIT)
  );

  if (value <= TRIGGER_DEADZONE) {
    value = 0;
  }
  return constrain(value, 0, TRIGGER_LIMIT);
}

int16_t applySteeringCalibration(int raw) {
  int32_t value;

  if (raw <= STEERING_RAW_CENTER) {
    raw = constrain(raw, STEERING_RAW_MIN, STEERING_RAW_CENTER);
    value = map(
      raw,
      STEERING_RAW_MIN,
      STEERING_RAW_CENTER,
      STEERING_LEFT_LIMIT,
      0
    );
  } else {
    raw = constrain(raw, STEERING_RAW_CENTER, STEERING_RAW_MAX);
    value = map(
      raw,
      STEERING_RAW_CENTER,
      STEERING_RAW_MAX,
      0,
      STEERING_RIGHT_LIMIT
    );
  }

  value += STEERING_OFFSET;

  if (value > -STEERING_DEADZONE && value < STEERING_DEADZONE) {
    value = 0;
  }
  return static_cast<int16_t>(constrain(
    value,
    STEERING_LEFT_LIMIT,
    STEERING_RIGHT_LIMIT
  ));
}

void sendControlPacket() {
  ControlPacket packet = {};
  packet.magic = PACKET_MAGIC;
  packet.sequence = packetSequence++;
  packet.trigger = readTrigger();
  packet.steering = readSteering();
  isForward = packet.trigger > 100;

  esp_now_send(
    PEER_MAC_ADDRESS,
    reinterpret_cast<const uint8_t*>(&packet),
    sizeof(packet)
  );
}

void setLed(uint8_t red, uint8_t green, uint8_t blue) {
  onboardLed.setPixelColor(0, onboardLed.Color(red, green, blue));
  onboardLed.show();
}

void updateLed() {
  constexpr uint32_t CONNECTION_TIMEOUT_MS = 1000;
  const bool connected =
    lastSuccessfulSendMs != 0 &&
    millis() - lastSuccessfulSendMs <= CONNECTION_TIMEOUT_MS;

  if (!connected) {
    setLed(255, 0, 0);
  } else if (isForward) {
    setLed(0, 0, 255);
  } else {
    setLed(0, 255, 0);
  }
}

void printNotPaired() {
  const bool isBroadcast =
    memcmp(PEER_MAC_ADDRESS,
           "\xFF\xFF\xFF\xFF\xFF\xFF",
           6) == 0;
  if (isBroadcast) {
    Serial.println("Using broadcast. Set PEER_MAC_ADDRESS to the receiver MAC.");
  }
}