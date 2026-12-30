# Astra hardware integration and field testing

The first milestone is to replay footage from a real camera through Astra’s existing YOLO26s model and demonstrate, on the Nucleo’s onboard LED, that the controller detects a lost Pi connection. Start with a stationary bench. Keep steering, throttle, brakes, gear selection, and the vehicle CAN/OBD port physically disconnected from Astra throughout this guide.

| Equipment | Job |
| --- | --- |
| Windows PC with RTX 5050 | Replay camera footage and run the existing Astra model |
| Raspberry Pi 4 | Record camera footage locally and send a USB serial heartbeat |
| STM32 NUCLEO-G491RE | Check the heartbeat and indicate link status on LD2 |
| Existing webcam or phone | Record the first clip. Borrow a USB UVC webcam when testing Pi capture. |

## 1. Power and connect the boards

1. Use Raspberry Pi Imager to write **Raspberry Pi OS Lite (64-bit)** for the Pi 4. Back up the selected microSD card first because imaging erases it. Set the hostname to `astra-pi`, create a user, configure your local Wi-Fi or use Ethernet, and enable SSH. Use the Pi’s 5.1 V / 3 A USB-C wall supply. [Raspberry Pi setup](https://www.raspberrypi.com/documentation/computers/getting-started.html) · [Pi 4 power supply](https://www.raspberrypi.com/products/type-c-power-supply/)
2. From Windows PowerShell, run `ssh YOUR_PI_USER@astra-pi.local`. Replace `YOUR_PI_USER` with the user you created. If the hostname does not resolve, use the Pi IP address shown by your router. [Raspberry Pi SSH instructions](https://www.raspberrypi.com/documentation/computers/remote-access.html)
3. Plug the Nucleo’s ST-LINK Micro-B connector **CN1** into the Windows PC with a USB data cable. Keep the board’s factory USB power jumper setting. Check that LD3 lights and that Windows Device Manager shows an ST-LINK virtual COM port. [ST board manual](https://www.st.com/resource/en/user_manual/um2505-stm32g4-nucleo64-boards-mb1367-stmicroelectronics.pdf#page=7)

Leave both LiPo packs disconnected. Their mAh ratings specify capacity. Before choosing a charger or portable supply, identify each pack’s nominal voltage, series cell count and connectors from its label and manufacturer documentation. [LiPo manufacturer safety guidance](https://my.spektrumrc.com/ProdInfo/Files/SMART%20Batteries%20Safety%20Sheet%20Update%20Manual-MULTI.pdf)

## 2. Program the Nucleo for an LED-only heartbeat test

Use [STM32CubeMX](https://www.st.com/en/development-tools/stm32cubemx.html) to create a project for **NUCLEO-G491RE**, then build and flash it over ST-LINK using [STM32CubeIDE](https://www.st.com/en/development-tools/stm32cubeide.html). Generate only the peripherals you need. Set `LPUART1` asynchronous on `PA2` TX and `PA3` RX at `115200`, 8 data bits, no parity, 1 stop bit and no hardware flow control. Configure `PA5` as a push-pull GPIO output for active-high `LD2`, with initial output high. Keep the default ST-LINK virtual COM pin routing. [ST board pin and LED documentation](https://www.st.com/resource/en/user_manual/um2505-stm32g4-nucleo64-boards-mb1367-stmicroelectronics.pdf#page=23)

In the generated `Core/Src/main.c`, add `#include <string.h>` in `USER CODE BEGIN Includes`. After the initialisation calls, put these declarations in `USER CODE BEGIN 2`:

```c
const uint8_t heartbeat[] = {'P', 'I', 'N', 'G', '\n'};
uint8_t line[sizeof heartbeat];
size_t line_length = 0;
uint8_t byte = 0;
uint32_t last_heartbeat_ms = 0;
bool line_overflow = false;
bool link_seen = false;
```

Also add `#include <stdbool.h>` in the includes block. Put this code inside the generated `while (1)` loop, in the `USER CODE BEGIN 3` block:

```c
if (HAL_UART_Receive(&hlpuart1, &byte, 1, 5) == HAL_OK) {
    if (line_length < sizeof line) {
        line[line_length++] = byte;
    } else {
        line_overflow = true;
    }

    if (byte == '\n') {
        if (!line_overflow && line_length == sizeof heartbeat &&
            memcmp(line, heartbeat, sizeof heartbeat) == 0) {
            last_heartbeat_ms = HAL_GetTick();
            link_seen = true;
        }
        line_length = 0;
        line_overflow = false;
    }
}

const bool link_ok = link_seen && HAL_GetTick() - last_heartbeat_ms < 500U;
if (!link_ok) {
    link_seen = false;
}
HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, link_ok ? GPIO_PIN_RESET : GPIO_PIN_SET);
```

Build and flash the project, then let the target run. **LD2 on** means no recent valid heartbeat. **LD2 off** means a heartbeat arrived within the last 500 ms. This timeout tests the Pi process and serial path with the STM32 running. It is a bench target for a status LED.

## 3. Send the heartbeat from the Pi

1. Move the Nucleo’s Micro-USB data cable from the PC to a USB-A port on the powered Pi. Over SSH, run `ls -l /dev/serial/by-id/` and copy the ST-LINK device path. If the directory has no ST-LINK entry, check `ls /dev/ttyACM*` before and after reconnecting. If neither device appears, check the cable and `dmesg` via `sudo dmesg | tail -30`.
2. On the Pi, install packaged PySerial with `sudo apt update` and `sudo apt install python3-serial`. Check the serial port permissions with `ls -l /dev/ttyACM*`. If the device belongs to `dialout` and your user is missing that group, use `sudo usermod -aG dialout "$USER"` and reconnect your SSH session.
3. Save this on the Pi as `~/astra_heartbeat.py`:

```python
import sys
import time

import serial

with serial.Serial(sys.argv[1], 115200, write_timeout=0.2) as port:
    try:
        while True:
            port.write(b"PING\n")
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
```

Run `python3 ~/astra_heartbeat.py /dev/serial/by-id/YOUR_STLINK_DEVICE`, replacing the path with the one you found. LD2 should turn off. Press Ctrl+C and watch LD2 turn on while the Nucleo remains powered. Repeat ten times. For an initial bench pass, every interruption should light LD2 within 1 second of stopping the sender, and every restart should clear it. Use a phone video with both the terminal and the LED in view if you need to review timing. Reset the Nucleo with the sender stopped and check that LD2 starts on.

## 4. Capture and replay a real camera clip

Start with a 10–20 second MP4 from a phone or PC webcam. Record a stationary outdoor view on a private site with permission, using objects you can label and people who agree to be recorded. Save the video as `recordings/hardware/camera-smoke.mp4` in the repo. You can run this step before any boards are set up.

To test capture on the Pi, plug in a USB UVC webcam and run the following over SSH. Use `v4l2-ctl` to check the camera path and supported formats. The capture example assumes the camera offers MJPEG at 640×480 and 15 FPS. Substitute a supported mode if needed.

```bash
sudo apt install ffmpeg v4l-utils
v4l2-ctl --list-devices
v4l2-ctl -d /dev/video0 --list-formats-ext
ffmpeg -f v4l2 -input_format mjpeg -video_size 640x480 -framerate 15 \
  -i /dev/video0 -t 15 -c:v libx264 -preset ultrafast -pix_fmt yuv420p \
  "$HOME/astra-camera-smoke.mp4"
```

From Windows PowerShell at the repo root, copy the Pi clip locally. Then run the model. `device=cpu` is the baseline. Run the second prediction in a fresh PowerShell window if you prefer to keep its environment separate. Use GPU results only if the startup banner explicitly reports the RTX 5050 and CUDA. [Ultralytics prediction options](https://docs.ultralytics.com/modes/predict/)

```powershell
New-Item -ItemType Directory -Force recordings/hardware | Out-Null
scp YOUR_PI_USER@astra-pi.local:astra-camera-smoke.mp4 recordings/hardware/camera-smoke.mp4
$env:YOLO_CONFIG_DIR = (Resolve-Path '.venv').Path
.\.venv\Scripts\yolo.exe predict model=models/yolo26s_coco.pt source=recordings/hardware/camera-smoke.mp4 device=cpu project=recordings/hardware name=yolo-cpu

# Enable Astra's existing, locally verified CUDA overlay for a second run.
if (Test-Path .venv\perception-cu128\.verified) {
    $priorPythonPath = $env:PYTHONPATH
    $overlay = (Resolve-Path '.venv\perception-cu128').Path
    $env:PYTHONPATH = if ($priorPythonPath) { "$overlay;$priorPythonPath" } else { $overlay }
    try {
        .\.venv\Scripts\yolo.exe predict model=models/yolo26s_coco.pt source=recordings/hardware/camera-smoke.mp4 device=0 project=recordings/hardware name=yolo-gpu
    } finally {
        $env:PYTHONPATH = $priorPythonPath
    }
}
```

Review the annotated video and record misses, false positives, model/device, clip duration and inference time. Offline prediction times measure processing only. For a later live feed, use frame IDs, log capture and result times, and measure latency with a common clock or measured clock alignment before reporting p50/p95 or maximum frame age. Log dropped frames as well as inference FPS.

Astra’s `/ws/three` driving endpoint expects 720 simulated range samples, pose, and map context. Keep real camera footage on the perception path. An unobserved lane or rear area must be treated as unknown. Assess camera detection with these clips and keep AEB, reverse recovery, passing and routing validation in the simulator. [Astra backend workflow](BACKEND_WORKFLOW.md)

## 5. Run a sensor-only field session

Use a private, controlled area with permission. Start with the camera on a tripod. If you need camera motion, use a hand-carried setup or a walking-speed cart with a spotter. Log camera output only and keep the display out of the operator’s attention. For vehicle-control testing, the next step beyond this guide is a separate engineering and safety review with a qualified team and controlled proving-ground access. [NHTSA automated-driving safety guidance](https://www.nhtsa.gov/vehicle-manufacturers/automated-driving-systems)

| Test | What to record or check |
| --- | --- |
| Clear view in daylight and dusk | Record two labelled clips and compare false positives and missed objects. |
| Parked vehicle and stationary kerb | Review detections and occlusion. Treat kerb footage as visual evidence only. |
| A consenting person crosses the stationary camera’s view | Record visible intervals and compare missed detections in each direction. Keep moving vehicles out of the test area. |
| Exposure change, glare or partial blockage | Mark the affected frames and retain model confidence and miss counts. |
| Unplug camera during Pi capture | Record how the capture process exits or reports failure. The independent serial heartbeat may still be healthy. |
| Stop the Pi heartbeat with Ctrl+C | LD2 lights while the board stays powered. Record the response time and restart result. |
| Simulated AEB and blocked reverse recovery | Run the regression checks below. Record those results independently from field footage. |

From the Windows repo root, run the focused regressions. The unique temporary path keeps pytest inside the local environment directory.

```powershell
$testTemp = Join-Path (Resolve-Path '.venv') ('hardware-test-' + [guid]::NewGuid().ToString('N'))
.\.venv\Scripts\python.exe -m pytest -q -p no:cacheprovider --basetemp "$testTemp" tests/test_aeb_fixes.py tests/test_recovery_junction.py
npx.cmd --prefix web tsx tests/three_braking.ts
```

The TypeScript command may need npm access to resolve `tsx` on the first run.

Finish the first session with at least two saved clips, their annotated replay outputs, a list of missed detections, and the ten heartbeat results. Keep everything in the local `recordings/hardware/` directory. The first demonstrated capability is real camera capture, offline detection and loss-of-link indication.
