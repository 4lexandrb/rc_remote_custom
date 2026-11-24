#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>

constexpr uint16_t PACKET_MAGIC = 0x5243;

// Change these pins to match the receiver wiring.
constexpr int SERVO_PWM_PIN = 4;
constexpr int MOTOR_PWM_PIN = 5;
constexpr int MOTOR_DIRECTION_PIN = 6;

constexpr uint8_t SERVO_LEDC_CHANNEL = 0;
constexpr uint8_t MOTOR_LEDC_CHANNEL = 1;
constexpr uint32_t SERVO_PWM_FREQUENCY = 50;
constexpr uint32_t MOTOR_PWM_FREQUENCY = 20000;
constexpr uint8_t MOTOR_PWM_RESOLUTION = 8;

// constexpr uint32_t RX_TIMEOUT_MS = 500;
constexpr uint32_t WATCHDOG_GRACE_MS = 100;

// 1 ms to 2 ms servo pulse range. Adjust these if the servo is mechanical
// travel-limited or reversed.
constexpr uint32_t SERVO_PULSE_MIN_US = 1000;
constexpr uint32_t SERVO_PULSE_MAX_US = 2000;

struct __attribute__((packed)) ControlPacket {
  uint16_t magic;
  uint16_t sequence;
  int16_t trigger;
  int16_t steering;
};

uint32_t lastPacketMs = 0;
uint16_t lastSequence = 0;
bool hasReceivedPacket = false;

void setServo(int16_t steering);
void setMotor(int16_t trigger);
void stopCar();

void onReceive(const uint8_t* macAddress,
               const uint8_t* data,
               int length) {
  if (length != sizeof(ControlPacket)) {
    return;
  }

  ControlPacket packet;
  memcpy(&packet, data, sizeof(packet));

  if (packet.magic != PACKET_MAGIC) {
    return;
  }

  packet.trigger = static_cast<int16_t>(
    constrain(packet.trigger, 0, 1000)
  );
  packet.steering = static_cast<int16_t>(
    constrain(packet.steering, -1000, 1000)
  );

  lastPacketMs = millis();
  lastSequence = packet.sequence;
  hasReceivedPacket = true;

  setServo(packet.steering);
  setMotor(packet.trigger);

  Serial.printf(
    "Sequence=%u trigger=%d steering=%d\n",
    packet.sequence,
    packet.trigger,
    packet.steering
  );
}

void setup() {
  Serial.begin(115200);

  pinMode(MOTOR_DIRECTION_PIN, OUTPUT);
  digitalWrite(MOTOR_DIRECTION_PIN, LOW);

  ledcSetup(SERVO_LEDC_CHANNEL, SERVO_PWM_FREQUENCY, 16);
  ledcAttachPin(SERVO_PWM_PIN, SERVO_LEDC_CHANNEL);

  ledcSetup(
    MOTOR_LEDC_CHANNEL,
    MOTOR_PWM_FREQUENCY,
    MOTOR_PWM_RESOLUTION
  );
  ledcAttachPin(MOTOR_PWM_PIN, MOTOR_LEDC_CHANNEL);

  stopCar();

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW initialization failed");
    while (true) {
      delay(100);
    }
  }

  esp_now_register_recv_cb(onReceive);

  Serial.print("Receiver MAC: ");
  Serial.println(WiFi.macAddress());
  Serial.println("Receiver ready");
}

void loop() {
  if (hasReceivedPacket &&
      static_cast<uint32_t>(millis() - lastPacketMs) >
        WATCHDOG_GRACE_MS) {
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
  constexpr uint32_t LEDC_SERVO_MAX_DUTY = 65535;
  const uint32_t duty = (
    static_cast<uint64_t>(pulseUs) *
    LEDC_SERVO_MAX_DUTY
  ) / SERVO_PERIOD_US;

  ledcWrite(SERVO_LEDC_CHANNEL, duty);
}

void setMotor(int16_t trigger) {
  if (trigger == 0) {
    ledcWrite(MOTOR_LEDC_CHANNEL, 0);
    digitalWrite(MOTOR_DIRECTION_PIN, LOW);
    return;
  }

  // This transmitter currently sends only 0..1000 forward throttle.
  digitalWrite(MOTOR_DIRECTION_PIN, LOW);
  const uint32_t pwm = map(trigger, 0, 1000, 0, 255);
  ledcWrite(MOTOR_LEDC_CHANNEL, pwm);
}

void stopCar() {
  ledcWrite(MOTOR_LEDC_CHANNEL, 0);
  digitalWrite(MOTOR_DIRECTION_PIN, LOW);
  setServo(0);
  hasReceivedPacket = false;
}