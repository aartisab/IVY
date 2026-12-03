# Ivy motion firmware handoff

## Start here

This package preserves the latest integrated sketch and the previously working drive/LiDAR baseline. The integrated sketch has not been verified on hardware. This is the original ESP32-WROOM-32E prototype, not the ESP32-S3 PCB firmware. Use Arduino IDE with Bluepad32 support for the original ESP32; open only one sketch at a time. Serial Monitor: 115200 baud.

- `firmware/IvyDriveTurretIntegrated/`: main development sketch; set `ENABLE_TURRET = false` for initial tests (feedback remains active).
- `firmware/IvyMotorWheelsLidar/`: previously working drive/LiDAR baseline; no turret feedback.
- `firmware/IvyDriveTurretDebug/`: intermediate diagnostic snapshot, optional; feedback is disabled by default.
- `lidar/`: recovered Pi sender source, build/run/test scripts, UART configuration and standalone ESP receiver. See `lidar/README.md`.
- `docs/DRIVE_LIDAR_SETUP.md`: original drive wiring, controller setup and Pi boot instructions. This predates turret integration; its instructions to leave PG disconnected apply to the old baseline only. Its old library links are historical; use the local files instead.

## Controls (integrated firmware)

- Centre both sticks to arm. Left stick Y = speed, right stick X = steering.
- Heading hold (on at start): the turret turns at the robot's turn rate in the opposite direction (`TURRET_SPEED_MODE = true`), measured from wheel PG on GPIO21/22 (internal pull-ups on). The turret encoder on GPIO34/35 is used to match the turret's speed. No angle target and no travel limit.
- Hold L / R or ZL / ZR = turn the turret by hand at `TURRET_MANUAL_PWM` (200/255). Works even if heading hold is off or faulted.
- Plus = heading hold on/off. Minus = clear a turret fault (wheels are never stopped by a turret fault).
- D-pad up / down = turret gain +/- 0.05 (0 to 1, starts at `TURRET_GAIN_START`). 1.0 = turret turns as fast as the robot. Also `+` / `-` in Serial Monitor.
- Serial Monitor: type `l` or `r` + Enter to run the turret for 1 s (bench test without the controller).
- Nintendo X = LiDAR override (bench only).

## Connections for integrated firmware

| Signal | ESP32 GPIO |
|---|---|
| Left SV / EN / FR / PG | 25 / 27 / 32 / 21 |
| Right SV / EN / FR / PG | 26 / 33 / 23 / 22 |
| Turret ENA / IN1 / IN2 | 17 / 18 / 19 |
| Turret encoder A / B | 34 / 35 |
| Pi TX to ESP RX | 16 |
| Unconnected ESP UART TX | 13 |

Pi physical pin 8 (GPIO14 TX) to ESP GPIO16, common ground. The old baseline assigns unused UART TX to GPIO17; disconnect turret hardware when running it. Verify signal voltage, polarity, level shifting and PG output type before connecting. ESP GPIOs are not 5 V tolerant; GPIO34/35 have no internal pullups. The L298N is a bench-only driver and is undersized for the turret motor stall current; use suitable current-limited hardware.

## Pi

Existing Pi command (confirm USB device and stop any existing service first):

```sh
cd ~/rplidar_sdk
sudo ./output/Linux/Release/ivy_lidar_bins --lidar /dev/ttyUSB0 --baud 460800 --id 0 --out /dev/ttyAMA0 --out-baud 115200
```

For fresh builds use `lidar/pi/build.sh` and `lidar/pi/run.sh` as described in the LiDAR README. The included service references the original Pi paths; adjust for a fresh installation. Capture the actual SDK revision and compare the recovered sender with the working Pi source before replacing it. The protocol is `IVY,<sequence>,<id>,<36 distances>` followed by newline, millimeters, -1 for invalid. Current receiver uses ID 0 only.

## Test order and outstanding work

1. With motor power disconnected, verify Pi scan frames and controller connection. Center sticks to arm. Left stick Y controls speed; right stick X controls steering. Nintendo X overrides LiDAR in this bench firmware; do not use around patients.
2. With wheels lifted and turret motor power disconnected, test baseline drive and LiDAR. Front bins 35 and 0 by default; calibrate mounting. Stop 400 mm, resume 500 mm, slow zone 1000 mm. This is not complete collision protection.
3. Flash integrated sketch with `ENABLE_TURRET=false`. Check wheel PG counts, turret encoder count, A/B and estimated robot angular velocity (deg/s) every 250 ms. Check signs and counts physically.
4. Only after verifying feedback and safe motor hardware, enable turret for restrained bench testing. Nominal constants: 150 PG pulses/wheel revolution, 2096 quadrature counts/turret motor output revolution, 5:1 gearing, 3.95-inch wheels, 20-inch track. There is no turret travel limit. These are not validated calibration values. PG direction is inferred from drive commands, not measured. The turret fault stops turret actuation but does not stop the wheels; this is a bench behavior, not a validated clinical safety design.
5. Record actual test results, board/library versions, wiring and calibration in the repo. Future work includes reliable turret compensation, multi-LiDAR support, and integration with localization and the final PCB.

No source changes were made to the recovered sketches or Pi sender. No compilation, hardware test or repository push was performed for this package. UWB/localization and final PCB firmware are not included.
