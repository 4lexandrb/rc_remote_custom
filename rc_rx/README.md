# RC receiver test controls

The receiver keeps its ESP-NOW input and also hosts a Wi-Fi access point with a
browser interface for bench testing. The browser controls drive the motor and
steering servo directly through the receiver firmware.

## Connect and control

1. Power the RX board.
2. Connect the PC to the `RC-RX-Control` Wi-Fi network. The password is
   `rc-control`.
3. Open `http://192.168.4.1`.
4. Hold the on-screen direction buttons, or use W/A/S/D or the arrow keys.
   The controls combine, so forward and left can be held together. Releasing
   the controls stops the motor and centers the steering.
5. If browser commands stop arriving for 500 ms, the receiver stops the motor
   and centers the servo.

The status panel shows the requested car mode. Settings are stored in the RX
board's non-volatile preferences and remain after reboot.

## RX status LED

The WS2812 on GPIO 21 shows the receiver's wireless status:

- **Amber:** starting the access point and control services.
- **Slow cyan pulse:** access point is ready; no PC is connected yet.
- **Solid green:** a PC is connected to the receiver's Wi-Fi.
- **Blue:** an ESP-NOW control packet was received in the last 500 ms and no PC
  is connected.
- **Solid red:** access point or ESP-NOW startup failed.

The receiver hosts its own Wi-Fi access point rather than searching for an
external network. Confirm the RX board's WS2812 is connected to GPIO 21 if the
LED does not show these patterns.

## Trims and maximums

- **Maximum speed** scales the full forward/reverse command to a PWM value from
  0 to 1000.
- **Speed trim** adds a signed PWM offset to nonzero throttle, limited by the
  maximum speed.
- **Maximum steering angle** scales full left/right input from 0 to 1000.
- **Angle trim** offsets the steering command. The firmware maps the resulting
  range to the servo's 1000-2000 microsecond pulse range.

The limits in the interface are normalized values, not degrees or motor
voltage. Adjust the servo pulse constants and wiring pin constants in
`src/main.cpp` to match the hardware. Test with the drive wheels raised and
verify that the motor direction and servo travel are safe before putting the
car on the ground.

## Build and upload

From this directory, build or upload with PlatformIO:

```text
pio run
pio run --target upload
```

The serial monitor prints the receiver MAC address and Wi-Fi connection
details. The transmitter can continue to send ESP-NOW packets while the RX
access point is active.
