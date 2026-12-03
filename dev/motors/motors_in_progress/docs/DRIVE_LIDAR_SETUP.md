# Ivy drive and LiDAR demo setup

This guide sets up the joystick-controlled Ivy base with the **ESP32-WROOM-32E**, the **Raspberry Pi 5**, and **one Slamtec RPLIDAR C1**. The Pi sends scans to the ESP32 over UART. The ESP32 reads the Switch Pro Controller, commands the two wheels, and slows or stops forward drive based on the front LiDAR readings.

## 1. Gather the hardware and files

- Raspberry Pi 5 with its microSD card and a suitable USB-C supply. Use the team's tested demo supply or the official 27 W supply for bring-up.
- RPLIDAR C1 with its USB adapter and data cable.
- ESP32-WROOM-32E dev board, USB data cable, and Nintendo Switch Pro Controller.
- Two BLD-305S drivers, two 24 V M52B60-24P-30S/G52-25S1 geared BLDC motors, and the team's tested 24 V motor supply and disconnect.
- Four NPN switches, four 1 kΩ resistors, and four 10 kΩ resistors for the breadboard controls. Use suitable wire and terminals for motor power.
- A Windows laptop with Arduino IDE. A monitor, micro-HDMI cable, and USB keyboard are useful for initial Pi access.

| Project file | Use |
| --- | --- |
| [IvyMotorWheelsLidar.ino](https://chatgpt.com/library?file_id=libfile_41f3fbae53a08191b559a2b458dabba3&account_id=personal) | Combined joystick, wheel, and LiDAR firmware. Keep it inside a folder named `IvyMotorWheelsLidar`. |
| [ivy_lidar_handoff.zip](https://chatgpt.com/library?file_id=libfile_01e84a558c908191beeef8ecb7536096&account_id=personal) | Pi sender source and build tools. Extract the `lidar/` folder for a fresh installation. |
| [ivy-lidar.service](https://chatgpt.com/library?file_id=libfile_2814bf9918ac8191aeb91226178ba7ee&account_id=personal) | Boot service for the original Pi layout. Section 6 builds a service with the paths used for your test. |
| [IVY_LIDAR_HANDOFF.md](https://chatgpt.com/library?file_id=libfile_bde0ec0a17e081918e2e1565909df0d3&account_id=personal) | Pi UART setup details and diagnostic tests. |

When passing this README to another team member, share the sketch and Pi source package alongside it.

## 2. Wire the system

Disconnect the motor supply and unplug the Pi and ESP32 before wiring. Keep the motor supply disconnected through the first scan and boot tests.

### Pi, LiDAR, and ESP32

| From | To |
| --- | --- |
| RPLIDAR C1 USB adapter | Pi USB |
| Pi physical **pin 8** on the 40-pin header (`GPIO14/TX`) | ESP32 **GPIO16** (`RX2`) |
| Pi physical **pin 6** (`GND`) | ESP32 `GND` |
| Pi USB-C | Pi power supply |
| ESP32 USB | Laptop for flashing and Serial Monitor, or the tested USB supply for untethered operation |

The UART link uses TX and ground. Leave Pi physical pin 10, ESP32 GPIO17, and the Pi power header pins open. The C1 talks to the Pi over USB at **460800 baud**. The Pi sends scans to the ESP32 at **115200 baud, 8N1**.

### Each motor and BLD-305S driver

| From | To on its driver |
| --- | --- |
| 24 V supply positive and negative | `DC+` and `DC−`, respectively |
| Thick motor wires yellow, green, blue | `MA`, `MB`, `MC`, respectively |
| Thin Hall wires yellow, green, blue | `HA`, `HB`, `HC`, respectively |
| Thin Hall wire red | Hall connector `+5V` |
| Thin Hall wire black | Hall connector `GND` |

Run motor supply and phase current through the driver terminals and suitable wire. Use the breadboard for the control wiring. The driver has a separate **control `+5V` output**. Leave it open in this setup, along with `PG`, `BK`, and `ALM`.

### ESP32 to motor driver controls

| Driver control terminal | Physical left driver | Physical right driver |
| --- | --- | --- |
| `SV` speed | GPIO25 directly | GPIO26 directly |
| `EN` enable | GPIO27 through NPN switch | GPIO33 through NPN switch |
| `F/R` direction | GPIO32 through NPN switch | GPIO23 through NPN switch |
| Control `GND` | ESP32 common ground | ESP32 common ground |

For each of the four NPN switches, wire **GPIO → 1 kΩ → base**, **10 kΩ from base to ground**, **emitter to shared ground**, and **collector to the driver terminal**. Check the actual component pinout. A TO-220 TIP31A has Base–Collector–Emitter from left to right with the printed face toward you and legs down. Its metal tab is the collector. Remove any permanent `EN`–`GND` jumper so the ESP32 can disable drive.

## 3. Flash the ESP32

1. Connect the ESP32 to the laptop by USB. Open Arduino IDE.
2. Add these URLs in **Preferences → Additional Boards Manager URLs**.

   ```text
   https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json
   https://raw.githubusercontent.com/ricardoquesada/esp32-arduino-lib-builder/master/bluepad32_files/package_esp32_bluepad32_index.json
   ```

3. In **Boards Manager**, install `esp32` and `esp32_bluepad32`. Select **ESP32 Dev Module** under the **ESP32 + Bluepad32** package.
4. Open `IvyMotorWheelsLidar.ino`, select the ESP32's COM port, and click **Upload**.
5. Open **Serial Monitor at 115200 baud**. With motor power disconnected, you can test the LiDAR using this same sketch without pairing a controller.

## 4. Prepare the Pi

Use the Pi's existing SD card if it boots. Connect a monitor to **HDMI0** and a keyboard to log in locally. On a working network, Windows PowerShell can also use `ssh ivy@PI_IP`. Run `hostname -I` on the Pi for its current addresses. The sender and demo can run offline after setup.

### Check the device paths

In the **Pi terminal**, run:

```bash
ls -l /dev/ttyAMA0
pinctrl get 14
ls -l /dev/ttyUSB*
ls -l /dev/serial/by-id/
```

You want `/dev/ttyAMA0` and GPIO14 set to `TXD0`. The C1 usually appears as `/dev/ttyUSB0`. If there are multiple USB serial devices, compare the list before and after unplugging the C1 adapter with its sender stopped. Use its `/dev/serial/by-id/...` path if it has a unique one.

### Enable the Pi 5 header UART if needed

If `/dev/ttyAMA0` is missing or GPIO14 is assigned to something else, back up and edit the Pi's config.

```bash
sudo cp -n /boot/firmware/config.txt /boot/firmware/config.txt.before-ivy
sudo nano /boot/firmware/config.txt
```

Add `dtoverlay=uart0-pi5` under the applicable `[all]` section, save, then run `sudo reboot`. Check the device paths again. Keep any login console off `ttyAMA0`. The LiDAR handoff covers checking the serial getty and `cmdline.txt` if needed.

### Build the sender if needed

The existing Pi demo image uses:

```text
~/rplidar_sdk/output/Linux/Release/ivy_lidar_bins
```

For a fresh Pi, write Raspberry Pi OS to a spare microSD card with Raspberry Pi Imager. Create your Pi user during setup, then transfer the extracted `lidar/` folder from the handoff ZIP to `~/lidar` on the Pi. Install the build tools while the Pi has internet access.

```bash
sudo apt update
sudo apt install -y git build-essential python3
```

If `~/rplidar_sdk` is missing, get Slamtec's SDK:

```bash
git clone https://github.com/Slamtec/rplidar_sdk.git ~/rplidar_sdk
```

Then build from the extracted source directory:

```bash
cd "$HOME/lidar"
bash pi/build.sh "$HOME/rplidar_sdk"
```

This builds the Ivy sender at `~/lidar/build/ivy_lidar_bins`. If reproducing the original Pi's build, use the team's recorded SDK revision if available.

## 5. Test LiDAR before powering the motors

If the boot service is already running, stop it first with `sudo systemctl stop ivy-lidar.service`. Use a single sender process for the scanner and the output UART.

Set the following paths in the **Pi terminal**. Use `$HOME/lidar/build/ivy_lidar_bins` for a fresh build. Set `LIDAR_DEVICE` to the C1 path you identified.

```bash
SENDER="$HOME/rplidar_sdk/output/Linux/Release/ivy_lidar_bins"
LIDAR_DEVICE=/dev/ttyUSB0

sudo "$SENDER" --lidar "$LIDAR_DEVICE" --baud 460800 --id 0 \
  --out /dev/ttyAMA0 --out-baud 115200
```

1. The Pi should print `Sending 36-bin frames`.
2. The ESP32 Serial Monitor should print `bins 0..35:` with distances in millimeters. Move a box around and watch the numbers change. The bin lines confirm receipt even if the status says `missing front bins`.
3. Put a box straight ahead to identify the forward direction in the scan. With `FRONT_CENTER_DEG = 0`, the sketch checks bins **35 and 0**. If the mounted scanner needs a different center, set `FRONT_CENTER_DEG` to the angular boundary between the two bins that straddle straight ahead, in 10° steps. For example, **180°** selects bins **17 and 18**. Reflash after changing it.
4. Put the box within **400 mm** in the selected sector and look for `front obstacle`. Move it beyond **500 mm** and make sure both front bins have valid readings before expecting `front clear`.
5. Press **Ctrl+C** on the Pi to stop the manual sender. The ESP32 should report `scan timeout`.

## 6. Start LiDAR at boot and verify it

Run this in the same Pi shell after step 5. If you opened a new shell, set `SENDER` and `LIDAR_DEVICE` again. The file uses the current Pi username and the paths from your test.

```bash
if [ -x "$SENDER" ] && [ -e "$LIDAR_DEVICE" ]; then
  echo "Sender and LiDAR device found"
else
  echo "Check SENDER and LIDAR_DEVICE before continuing"
fi
```

If that check fails, fix the paths before installing the service.

```bash
sudo tee /etc/systemd/system/ivy-lidar.service >/dev/null <<EOF
[Unit]
Description=Ivy LiDAR scan sender
StartLimitIntervalSec=0

[Service]
Type=exec
User=$(id -un)
SupplementaryGroups=dialout
ExecStart=$SENDER --lidar $LIDAR_DEVICE --baud 460800 --id 0 --out /dev/ttyAMA0 --out-baud 115200
Restart=always
RestartSec=3s
KillSignal=SIGINT

[Install]
WantedBy=multi-user.target
EOF

sudo systemctl daemon-reload
sudo systemctl enable --now ivy-lidar.service
sudo journalctl -u ivy-lidar.service -b -n 25 --no-pager
```

**To prove it works at boot**, leave the C1 and UART wires connected, keep motor power off, and leave ESP32 Serial Monitor open. Run `sudo reboot` on the Pi. The test passes when fresh `bins 0..35:` lines appear without manually starting the sender. If they don't appear, log into the Pi and run the same `journalctl` command to inspect that boot.

## 7. Run the demo and shut down

1. Power the Pi, C1, and ESP32. For the first wheel test, secure the base with the wheels clear of the floor, then turn on motor power.
2. Hold **SYNC** on the Switch Pro Controller to pair. Center both sticks to arm. The **left stick up/down** controls forward and reverse. The **right stick left/right** steers.
3. Check both wheel directions with a brief, low-throttle command. A direction change has a **two-second coast delay** plus a short settling delay. If one wheel runs backward during a forward command, check its wiring group and `LEFT_FORWARD_FR_HIGH` or `RIGHT_FORWARD_FR_HIGH` before testing on the floor.
4. For the obstacle demo, start at low speed. Proportional slowdown starts at **1 m** and reduces the forward command to zero at **40 cm**. After a stop, clear the sector to **at least 50 cm** and center both sticks to re-arm forward. The driver can coast after its enable signal drops, so verify actual stopping distance before the demo.
5. Hold the controller's **physical X** while commanding motion to bypass the LiDAR check. Releasing X restores the check. Reverse can back away from a front obstacle. The LiDAR check covers only the two selected forward bins, so keep the test area clear, including behind the base.
6. To shut down, center the sticks, disconnect motor power, and run `sudo poweroff` on the Pi. Wait for it to shut down before unplugging its power.

| Tuning constant | Effect |
| --- | --- |
| `kSlowDistanceMm = 1000` | Where proportional slowdown begins |
| `kStopDistanceMm = 400` | Where forward drive cuts off |
| `kResumeDistanceMm = 500` | Clearance needed after a stop |
| `FRONT_CENTER_DEG = 0` | Center of the monitored region in the sensor's coordinates |
| `kFrontBinCount = 2` | Two 10° bins covering the front 20° |
| `MAX_DAC` | Maximum wheel speed command from the ESP32 |

## Troubleshooting

| Symptom | Check next |
| --- | --- |
| Pi sender can't open the C1 | Confirm `LIDAR_DEVICE`. Stop any other sender using it and check the USB cable and Pi supply. |
| Pi sends frames and ESP32 says `waiting for LiDAR` | Verify physical Pi pin 8 → ESP32 GPIO16, pin 6 → GND, `/dev/ttyAMA0`, and `--out-baud 115200`. |
| ESP32 says `missing front bins` | The selected sector has at least one unknown distance. Watch the bin lines while placing a box ahead and verify the mount angle and front-bin selection. |
| ESP32 says `front clear, center sticks for forward` | Release both sticks to neutral to re-arm forward. |
| ESP32 shows `scan timeout` | The newest usable scan is at least 500 ms old. Check the Pi sender, USB scanner, and Pi-to-ESP32 UART. |
| Upload fails with `Bluepad32.h: No such file or directory` | Select ESP32 Dev Module from the ESP32 + Bluepad32 package and retry. |
| One wheel twitches or fails to start | Compare driver `SV` and `EN` with the working side. At idle, `SV` should be near 0 V and `EN` released. Under straight throttle, each `SV` should rise and each `EN` should pull near 0 V. If the signals match, check the phase wires, Hall connector, and voltage at the driver. |
| Service starts and no scans appear | Check `sudo journalctl -u ivy-lidar.service -b -n 30 --no-pager`. Verify the executable and C1 paths, then reload and restart the service after edits. |

## Hardware and software references

- [StepperOnline motor wiring](https://www.stepperonline.ca/24v-60w-120rpm-geared-brushless-dc-motor-3-80nm-538-12oz-in-25-1-planetary-gearbox-m52b60-24p-30s-g52-25s1.html) and [BLD-305S manual](https://manualzz.com/doc/90213944/stepperonline-bld-305s-brushless-dc-motor-owner-s-manual)
- [onsemi TIP31A datasheet](https://www.onsemi.com/download/data-sheet/pdf/tip31a-d.pdf) and [Espressif ESP32-DevKitC guide](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32/esp32-devkitc/user_guide.html)
- [Raspberry Pi hardware and power](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html), [UART configuration](https://www.raspberrypi.com/documentation/computers/configuration.html#configure-uarts), and [Raspberry Pi Imager](https://www.raspberrypi.com/software/)
- [Bluepad32 Arduino setup](https://retro.moe/bluepad32/plat_arduino/) and [Slamtec RPLIDAR SDK](https://github.com/Slamtec/rplidar_sdk)
