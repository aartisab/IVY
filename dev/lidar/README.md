# Ivy LiDAR handoff

Prepared December 1, 2026. This documents the working November GPIO-UART setup and the saved stop-only ESP bench sketch. It does not claim that the current Pi filesystem or later motor firmware has been inspected.

## 1. What this system does

The RPLIDAR C1 connects to the Raspberry Pi 5 through its USB adapter. A C++ program on the Pi reads scans with Slamtec's SDK and reduces each scan to 36 distances. The Pi sends these distances over a GPIO UART to the ESP32. The ESP decides whether a simulated forward request is allowed and prints the decision to the laptop.

**This ESP sketch does not drive motors, read a physical joystick, read UWB, or steer around obstacles.** It is a standalone LiDAR test. Uploading it replaces the sketch already on that ESP; keep any motor/joystick firmware separately.

The last confirmed live data path used a classic ESP32 with Arduino's **ESP32 Dev Module** selection. The newer ESP32-S3 PCB is a different integration target: do not assume the GPIO16/17 assignments or this board selection apply to it.

| Connection | Interface and speed | Where it appears |
| --- | --- | --- |
| C1 USB adapter → Pi USB | LiDAR serial at **460800 baud** | Usually `/dev/ttyUSB0`; verify every setup |
| Pi GPIO14 → ESP GPIO16 | UART, **115200 baud, 8N1** | Pi `/dev/ttyAMA0`; ESP `PiSerial` / UART2 |
| ESP USB → Windows laptop | Upload and debug serial, **115200 baud** for Serial Monitor | Select its current COM port in Arduino IDE |
| Nordic UWB → ESP, separate subsystem | SPI in the team's UWB work | Not used or configured by this sketch |

Pi-to-ESP is **UART, not SPI**. USB enumeration numbers, COM ports, and IP addresses can change. The source sends all 36 bins; older logs showing only bin 0 were printing just one of them.

## 2. Equipment and wiring

Use the existing Pi microSD installation, the Pi's working power supply, one C1 with its supplied USB adapter/data cable, the classic ESP32 and its USB data cable, and two jumper wires. For first access, also have a monitor, micro-HDMI cable, and USB keyboard. A mouse alone cannot enter terminal commands.

With power disconnected while changing jumpers:

| From Pi 40-pin header | To classic ESP32 | Purpose |
| --- | --- | --- |
| **Physical pin 8**, GPIO14 / TXD0 | **GPIO16**, often labeled RX2 | Pi sends; ESP receives |
| **Physical pin 6**, GND | GND | Shared signal reference |

Use the board's pin labels/pinout to identify the header orientation. Physical pin numbers and GPIO numbers are different numbering systems. Pin 8 is GPIO14, not GPIO8.

Leave Pi physical pin 10 and ESP GPIO17 disconnected for normal one-way operation. Do not use ESP RX0/TX0; the USB serial bridge uses that port. Do not connect a 5 V power pin to a UART signal pin. Power the Pi normally and the ESP through the laptop USB cable; no Pi-to-ESP power jumper is required. Keep the C1 on its supplied USB adapter for this handoff.

## 3. Access the Pi for the first time

### Local monitor access: works without SSH

1. Leave the existing microSD installed; do not reimage the team's card.
2. Connect the monitor to **HDMI0**, the micro-HDMI port closest to USB-C power, and connect a USB keyboard. HDMI0 worked during the earlier display troubleshooting; this does not mean HDMI1 is inherently unusable.
3. Power the Pi. Use the desktop terminal, or try **Ctrl+Alt+F2** for a text login if the desktop stays black. Check the monitor input/cable if it reports no signal. A steady LED alone does not prove Linux booted successfully.
4. The account used in the working session was **`ivy`**, hostname **`ivy-pi`**. Obtain its password from the teammate who set it up. Password typing in a Linux terminal or SSH prompt shows no characters; that is normal.
5. At the Pi prompt, check:

```bash
whoami
hostname
cat /etc/os-release
```

The earlier installation was Raspberry Pi OS / Debian 12 Bookworm. `~` means the logged-in user's home directory, normally `/home/ivy`. `cd` changes directories; `ls` lists files. `sudo` runs one command with administrator privileges. **Commands marked Pi below run here or in an SSH session, not in Windows PowerShell.**

### SSH from Windows: optional alternative to the monitor

SSH gives the laptop a terminal on the Pi. It is not needed for LiDAR itself. Both machines need a network path that permits direct communication. A hotspot is one option, not a requirement. Campus Wi-Fi may isolate clients; IPv6 link-local does not bypass that isolation.

On the **Pi**:

```bash
sudo systemctl enable --now ssh
systemctl is-active ssh
ip -4 addr show wlan0
ip -6 addr show wlan0 scope link
```

If using Ethernet, inspect `eth0` instead of `wlan0`. If Wi-Fi is disconnected, use the desktop network menu or `sudo nmtui` to activate an already configured connection. Ask the team for the proper network credentials; do not put credentials in the repo.

For IPv4, read the Pi's current `inet` address and run this in **Windows PowerShell**, replacing the example:

```powershell
ssh ivy@192.168.1.123
```

That address is an example. Do not reuse the old hotspot address `192.168.137.43` without checking it.

For IPv6 link-local, use the Pi's `fe80::...` address from the preceding Pi command. On **Windows PowerShell**, find the index of the Windows adapter connected to the same network:

```powershell
Get-NetIPInterface -AddressFamily IPv6 | Format-Table ifIndex,InterfaceAlias,ConnectionState
```

If the correct Windows adapter index is 12, an illustrative SSH command is:

```powershell
ssh -6 -l ivy "fe80::f1aa:fdb5:86cd:3e50%12"
```

Replace both the address and `12` with current values. The `%12` is the **Windows adapter index**, not the Pi's interface index. The address above was seen previously, not verified today. IPv6 uses colons, and an address cannot contain multiple `::` compressions. This SSH form does not need square brackets.

On first connection, verify that you are connecting to the intended Pi, accept its host key, then enter the account password. The prompt should become something like `ivy@ivy-pi:~ $`. `exit` leaves SSH. A timeout is a network/address/service problem; it does not demonstrate a LiDAR problem. Fall back to the local terminal instead of guessing addresses from an unrelated neighbor-cache entry.

## 4. Quick start on the existing, previously working Pi

Use this path if the existing executable is still present. Rebuilding is not required just to run it.

On the **Pi**:

```bash
ls -l /dev/serial/by-id/
ls -l /dev/ttyUSB*
ls -l /dev/ttyAMA*
pinctrl get 14
pinctrl get 15
ls -l ~/rplidar_sdk/output/Linux/Release/ivy_lidar_bins
```

The UART setup previously showed GPIO14 = TXD0, GPIO15 = RXD0 and `/dev/ttyAMA0`. `/dev/serial0` pointed to **`ttyAMA10`**, the Pi 5 debug UART; writing there did not reach the header wiring. Use `/dev/ttyAMA0` for this tested arrangement.

Identify the LiDAR USB port by comparing the device list with its USB adapter unplugged and plugged back in, with the sender stopped. Prefer its `/dev/serial/by-id/...` path when uniquely available; otherwise use the confirmed `/dev/ttyUSBN`. Do not assume ttyUSB0 if other adapters are connected.

Upload the ESP sketch as described in section 6. Then on the **Pi**, replacing `/dev/ttyUSB0` if needed:

```bash
cd ~/rplidar_sdk
sudo ./output/Linux/Release/ivy_lidar_bins \
  --lidar /dev/ttyUSB0 --baud 460800 --id 0 \
  --out /dev/ttyAMA0 --out-baud 115200
```

Expected Pi messages include `Scanning`, `First LiDAR scan received; opening output port`, and `Sending 36-bin frames`. Frames go to the ESP, not to the Pi terminal in this mode. Keep this terminal open. **Ctrl+C** stops the sender and invokes its LiDAR scan/motor cleanup.

The sender's default output baud in the recovered C++ source is 460800, so **always supply `--out-baud 115200` for this ESP sketch**. Input baud and output baud are different settings.

## 5. Rebuild or set up another Pi

### Preserve the working installation first

The package includes the saved C++ source. Someone may have edited the copy on the Pi since it was saved. Before replacing anything, compare the two files and retain any intentional Pi changes:

```bash
# Run from this package's lidar directory on the Pi.
diff -u pi/ivy_lidar_bins.cpp ~/rplidar_sdk/ivy_lidar_bins.cpp
git -C ~/rplidar_sdk rev-parse HEAD
git -C ~/rplidar_sdk status --short
```

Differences are not automatically errors. Record the SDK commit from the working Pi before upgrading it. The original SDK commit is not available in this handoff. If the SDK is not a Git checkout, obtain its release/archive version from whoever installed it.

### Put the code on the Pi

Copy this package's `lidar/` directory into the team's repository. On the Pi, clone that repository if it is not already present, or use its existing checkout. Obtain the actual repo URL from the team; it is not known here. This guide uses `~/ivy/lidar` as an example directory, not as a claim about your existing checkout.

Alternatively, copy the extracted folder with a USB drive and the Pi file manager. For a reachable IPv4 Pi, Windows PowerShell can also copy it with `scp -r .\lidar ivy@CURRENT_PI_IP:~/` after replacing `CURRENT_PI_IP`. That creates `~/lidar`; run subsequent commands from there instead.

### Install build tools and obtain the SDK if missing

On the **Pi**:

```bash
sudo apt update
sudo apt install -y git build-essential python3
```

Only if `~/rplidar_sdk` does not already exist:

```bash
git clone https://github.com/Slamtec/rplidar_sdk.git ~/rplidar_sdk
```

For reproducibility, check out the commit recorded from the working Pi. A fresh upstream checkout is not automatically the same version. Build from this package's `lidar/` directory:

```bash
bash pi/build.sh "$HOME/rplidar_sdk"
```

The script builds Slamtec's SDK, then compiles `pi/ivy_lidar_bins.cpp` against `output/Linux/Release/librplidar_sdk.a`. The Ivy executable is placed at **`lidar/build/ivy_lidar_bins`**. This differs from the older existing-Pi executable path in section 4.

If `cannot find -lrplidar_sdk` appeared in earlier attempts, the SDK had to be built first and the archive path had to match. The provided script checks the archive explicitly.

### Configure the Pi 5 header UART only if necessary

If the checks in section 4 already show the correct UART, skip configuration changes. Otherwise back up and edit the Pi's config:

```bash
sudo cp -n /boot/firmware/config.txt /boot/firmware/config.txt.before-ivy
sudo nano /boot/firmware/config.txt
```

Add this under an applicable `[all]` section if missing, preserving all other settings:

```ini
[all]
dtoverlay=uart0-pi5
```

In nano: Ctrl+O, Enter saves; Ctrl+X exits. Run `sudo reboot`, reconnect, and repeat the UART checks. `config/pi5-uart.txt` is a reference snippet, **not** a replacement for the entire config file.

Keep login/debug output off the UART carrying frames. If a serial login service is using `ttyAMA0`, disable that service with `sudo systemctl disable --now serial-getty@ttyAMA0.service`. If `/boot/firmware/cmdline.txt` explicitly assigns a kernel console to this same port, remove only that console assignment after backing up the file; preserve its single-line format. Do not change unrelated boot options. Raspberry Pi firmware can change device aliases, so verify the actual GPIO mapping instead of relying on `/dev/serial0`.

### Run the newly built copy

From the package's `lidar/` directory on the **Pi**:

```bash
sudo bash pi/run.sh /dev/ttyUSB0
```

The script supplies the two different baud rates and outputs to `/dev/ttyAMA0`. To inspect scans on the Pi without the ESP, use `-` as the second argument:

```bash
sudo bash pi/run.sh /dev/ttyUSB0 -
```

Never run two senders, or a synthetic test and the real sender, on the same UART at once. Do not read the LiDAR from two processes simultaneously.

## 6. Upload and use the ESP sketch

On the **Windows laptop**:

1. Open `esp32/ivy_lidar_stop/ivy_lidar_stop.ino` in Arduino IDE. Keep the sketch inside its same-named `ivy_lidar_stop` folder. If downloading just the `.ino`, let Arduino create that folder when prompted.
2. Use the existing Espressif ESP32 board package and choose **ESP32 Dev Module** for the classic ESP used in this setup. If setting up Arduino anew, install Espressif's `esp32` board package through Boards Manager.
3. Select the ESP's current COM port. If unsure, compare the port list before and after unplugging its USB cable. COM15 was seen earlier; it is not guaranteed.
4. Upload the sketch. Open Serial Monitor at **115200 baud**. Press the board's reset/EN button if you missed the startup messages. This sketch does not depend on `LED_BUILTIN`.
5. Start the Pi sender. In Serial Monitor, type **`w`** and press Send/Enter. This latches a simulated forward request. Type **`s`** to cancel it. Newline or no-line-ending settings both work for these single-character commands.

This sketch starts with no forward request. `w` remains active until `s` or reset; it is not a real joystick with release/disconnect handling.

| Condition | Result |
| --- | --- |
| No forward request | `allowed=STOP`, `no forward request` |
| Any valid bin is at or below 400 mm | STOP: obstacle within stop distance |
| Any bin is -1 or 0 | STOP: missing LiDAR bins, unless a nearer obstacle reason takes priority |
| No new accepted scan for 500 ms | STOP: LiDAR timeout |
| Malformed/overlong frame | STOP until a subsequent acceptable new frame |
| Recovering from a blocked state | All 36 bins must be valid and at least 500 mm away |
| Already allowed, nearest distance between 400 and 500 mm | Remains allowed until it reaches 400 mm or another blocking condition occurs |

Example output:

```text
requested=FORWARD allowed=STOP | obstacle within stop distance | nearest=300 mm (bin 20), unknown=0/36
```

All directions are checked, including sides and rear. A nearby laptop, table edge, cable, or part of the mounting rig may stop this test. Missing returns can keep it stopped in an otherwise apparently open area. Inspect the printed reason; do not assume `-1` means open space.

Thresholds are measured from the LiDAR, not the robot's outer edge. Change `kStopDistanceMm` and `kResumeDistanceMm` in the sketch for deliberate bench experiments; keep resume greater than stop. These values have not been validated as stopping distances for a moving base.

## 7. Test the stages separately

### A. Pi-to-ESP UART, without needing a spinning LiDAR

Stop the real sender with Ctrl+C. Keep the ESP connected to the laptop and the UART/GND wiring in place. From the package's `lidar/` directory on the Pi:

```bash
sudo bash pi/test_uart.sh clear
```

Send `w` in the ESP Serial Monitor. The test streams 36 distances of 1000 mm at 10 Hz, with an increasing scan number. Expect `allowed=FORWARD`. Stop it with Ctrl+C; expect `LiDAR timeout` within about 0.5 seconds, plus any UART buffering/printing delay.

Then run these **one at a time**, stopping each with Ctrl+C:

```bash
sudo bash pi/test_uart.sh blocked
sudo bash pi/test_uart.sh unknown
```

`blocked` puts 300 mm in bin 20 and should cause an obstacle STOP. `unknown` puts -1 in bin 20 and should cause a missing-bins STOP. This specifically demonstrates that a bin other than bin 0 is checked. Restart `clear` to test recovery; send `s` to test cancelling the request.

A single manually written frame will expire after 500 ms. Repeating one identical scan number also will not keep the data fresh. Use this streaming test for sustained output.

### B. LiDAR-to-Pi alone

Run the stdout command in section 5 (or the existing executable with `--out -`). Confirm `IVY,...` lines appear and distances change when you move a box around the scanner. Ctrl+C ends the test. This isolates scanner/USB/SDK problems from ESP wiring problems.

### C. Full path

Start the normal sender to `/dev/ttyAMA0`, send `w`, and bring a box within 400 mm of the sensor in several directions. Expect STOP. Move it beyond 500 mm; FORWARD is possible only if every other bin also has valid clearance. Stop the Pi sender to verify the timeout, then send `s`.

No moving-base or braking performance has been validated by these bench checks.

## 8. Troubleshooting

| Symptom | What to check |
| --- | --- |
| ESP shows startup but no incoming scan data | Pi pin 8 → ESP GPIO16, common GND, sender on `/dev/ttyAMA0`, output baud 115200, not RX0/TX0 |
| Garbled bytes or malformed frames | Baud mismatch, crossed/wrong pins, missing ground, another UART writer or serial console; stop other writers and run the synthetic test |
| Pi says `Could not connect` | Correct LiDAR USB device, USB data cable, adapter power, 460800 input baud, permissions, no other scanner process |
| Repeated `grabScanDataHq failed` | Diagnose C1 power/cable/port/baud and standalone Pi scan first; do not assume ESP parsing is responsible |
| Only bin 0 in an old acceptance log | That old log printed one element; the frame already contained all 36 |
| `waiting for LiDAR` | No accepted frame for LiDAR ID 0 yet; verify sender `--id 0` |
| `LiDAR timeout` | Sender stopped, cable disconnected, no scans, or repeated scan number; last printed distances may be old |
| Always `no forward request` | Send `w` to the ESP's USB Serial Monitor |
| Always `missing LiDAR bins` | At least one sector lacks a usable return; full-coverage checking is deliberately conservative |
| `Permission denied` on a Pi serial device | Use the documented `sudo` invocation; don't make device files world-writable |
| SSH timeout | Verify current Pi address, SSH service and network reachability from a local terminal |
| Shell script contains `\r` errors after copying from Windows | Preserve LF line endings; this package supplies `.gitattributes` |

If Pi UART output itself is still uncertain, a loopback test worked in the earlier session: disconnect the ESP jumper from Pi TX, and connect **Pi physical pin 8 directly to Pi physical pin 10**. This joins that UART's TX to RX, not power to ground. Configure `/dev/ttyAMA0` with `sudo stty -F /dev/ttyAMA0 115200 raw -echo cs8 -parenb -cstopb -crtscts clocal`; run `sudo cat /dev/ttyAMA0` in one Pi terminal, and `printf 'UART_TEST\n' | sudo tee /dev/ttyAMA0 >/dev/null` in another. The first terminal should show UART_TEST. Stop the reader, remove the loopback jumper, and restore pin 8 → ESP GPIO16 before normal operation. Change wiring with power off.

## 9. Source files and protocol

| File | Responsibility |
| --- | --- |
| `pi/ivy_lidar_bins.cpp` | Read C1 scans, bin points, encode frames and write serial output |
| `esp32/ivy_lidar_stop/ivy_lidar_stop.ino` | Parse frames, track freshness, decide STOP/FORWARD, print diagnostics |
| `pi/build.sh` | Build the SDK and the Pi sender |
| `pi/run.sh` | Launch sender with the working baud rates and default UART |
| `pi/test_uart.sh` | Stream controlled synthetic frames to test the UART and decision logic |
| `config/pi5-uart.txt` | Minimal reference snippet for the Pi 5 UART overlay |
| `README.md` | This handoff and setup/run/test instructions |
| `.gitignore`, `.gitattributes` | Exclude build outputs; preserve text line endings |

Wire format is **newline-terminated ASCII CSV, not binary**:

```text
IVY,<sequence>,<lidar_id>,<bin0_mm>,...,<bin35_mm>\n
```

There are exactly 39 comma-separated fields. `\n` above means an actual line-feed byte. A sequence number is sent for each produced scan; it restarts when the sender restarts. The stop sketch accepts only ID 0, ignores consecutive duplicate scan numbers for freshness, and accepts new numbers including a sender restart. There is no checksum or strong replay detection.

Each bin covers 10 degrees in the **sensor's local coordinate frame**: bin 0 is 0–10°, bin 35 is 350–360°. The sender keeps the smallest valid distance in each sector. It filters quality below 1 and distances outside 50–12000 mm. Empty sectors become -1. Body-forward direction, mounting offsets, encoder rotation, and angle sign have not been calibrated by this code. Filtering can discard an object closer than 50 mm; do not treat this bench pipeline as a complete collision detector.

There are two C1 units in the project's inventory, but this handoff's live path and stop sketch use **one scanner, ID 0**. Supporting two requires deliberate frame aggregation/multiplexing and receiver state per sensor. Do not launch two processes writing interleaved CSV to the same UART.

## 10. Exactly what to push to the repo

Copy the entire **`lidar/` directory in the companion ZIP** into the project repo and commit the nine files listed in section 9 (counting `.gitignore` and `.gitattributes` separately). Keep the `.ino` inside its same-named folder. No separate old receiver sketch is needed to run this version.

Before committing, compare the included C++ source against the working Pi copy as described above. Also capture the working SDK revision from the Pi, from this package's `lidar/` directory:

```bash
git -C ~/rplidar_sdk rev-parse HEAD > config/SDK_REVISION.txt
git -C ~/rplidar_sdk diff > /tmp/ivy-sdk-local-changes.patch
```

Review any SDK changes. If intentional SDK modifications are needed, keep a reviewed patch in the repo and document how to apply it. `git diff` does not include untracked files; inspect `git status --short` too. The separate Ivy sender source is already tracked under `pi/`. Do not silently drop a modified SDK when recording only its upstream commit.

From the **team repo root**, after copying the folder:

```bash
git add lidar
git diff --cached --stat
git diff --cached
git commit -m "Add LiDAR UART bench test and setup handoff"
```

Then push the intended team branch using your normal repo workflow. No commit or push has been performed by preparing this handoff.

Do **not** commit compiled executables, `build/`, Arduino board packages/toolchains, the whole Pi home directory, Wi-Fi credentials, SSH private keys, SD-card images, raw logs, or the delivery ZIP as a substitute for the source files. Keep upstream Slamtec SDK as an external dependency with a recorded revision (or use a team-approved Git submodule); don't accidentally add its nested `.git` directory.

The old `ivy_lidar_protocol.zip` contained an earlier USB-oriented receiver/README. Use this handoff for the GPIO-UART setup; keep older versions only as clearly labeled historical material if needed.

## 11. Status, later integration, and shutdown

Confirmed in the earlier working session: real C1 scans reached the Pi; Pi header UART loopback worked after correcting the wiring; full 36-bin frames reached the ESP. The saved stop-only sketch was compiled for `esp32:esp32:esp32` with Arduino-ESP32 **2.0.17**, and host logic tests passed for thresholds, all 36 obstacle bins, missing values, malformed frames, partial input, and timeouts. A successful real-hardware test of this newer stop-only sketch has not been reported in this chat.

This package restores the saved `.ino` and `.cpp` without changing them. The packaging/build/run/test scripts are new conveniences. They have been syntax-checked, but there is no connected Pi or scanner in this workspace to run the full hardware procedure.

For motor integration later: merge the LiDAR state into the actual motor firmware, replace the latched `w` command with live joystick/UWB intent and command-loss handling, and make STOP actually reach the driver outputs. Establish sensor placement and base footprint before choosing directional sectors or speed-dependent stopping distances. The recent S3/motor pin map needs a separate review; this sketch does not configure it.

Before unplugging the Pi, stop the sender with Ctrl+C, then run:

```bash
sudo shutdown -h now
```

Wait for shutdown to finish before removing power. Do not remove the microSD while powered.

## References

- Project evidence: saved `ivy_lidar_protocol.zip`, saved `ivy_lidar_stop.ino`, and the November Pi/ESP terminal results. Device paths and account names above are the last observed values, not a current remote inspection.
- [Raspberry Pi remote-access documentation](https://www.raspberrypi.com/documentation/computers/remote-access.html)
- [Raspberry Pi UART/configuration documentation](https://www.raspberrypi.com/documentation/computers/configuration.html)
- [Official Slamtec RPLIDAR SDK and build instructions](https://github.com/Slamtec/rplidar_sdk)
- [Arduino-ESP32 UART API](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/serial.html)
