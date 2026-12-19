# Camera NanoTank

A palm-sized robot tank that streams live video and sound over WiFi and is driven from any browser. It runs on a Seeed Studio XIAO ESP32S3 Sense, and this repository holds everything needed to build one: parts list, print files, wiring, firmware and a step-by-step guide.

<a href="docs/media/demo.mp4"><img src="docs/media/demo-preview.gif" width="640" alt="Screen recording of the tank's control page: the live camera view while driving around a room, with the drive pad and camera settings beside it"></a>

*Driving the tank from a laptop browser, shown here at double speed. [Watch the full 51-second video](docs/media/demo.mp4).*

Last updated: 2026-12-18. Firmware version: 1.0.2. This guide is also a single offline page with the photos and video built in: [docs/build-guide.html](docs/build-guide.html).

| | |
| --- | --- |
| <img src="docs/images/tank-front-camera.jpg" width="320" alt="The tank from the front, camera lens facing forward, T-type antenna behind it"> | <img src="docs/images/tank-side-antenna.jpg" width="320" alt="The tank from the side, showing the printed side plate and the T-type antenna"> |
| Front: the camera board on its printed stand | Side: modified side plate and the T-type antenna |
| <img src="docs/images/tank-rear.jpg" width="320" alt="The tank from the rear, showing the USB-C port, battery wiring and charging lead"> | <img src="docs/images/tank-side-wiring.jpg" width="320" alt="The tank from the other side, showing the red battery wires and the charging lead"> |
| Rear: USB-C port, battery wiring and charging lead | Other side: battery wires and the 51005 charging plug |

The coin is a US quarter (24 mm) for scale.

## Quick start

1. Print the parts in [`cad/files/`](cad/files/) and buy the parts in [Parts and tools](#parts-and-tools).
2. Solder everything as in [Wiring](#wiring) and [Assembly](#assembly).
3. Open [`nanotank/nanotank.ino`](nanotank/nanotank.ino) and change `AP_PASSWORD` and `OTA_PASSWORD`. Both default to `nanotank`.
4. Flash it from Arduino IDE with Board XIAO_ESP32S3 and PSRAM set to OPI PSRAM ([Firmware](#firmware)).
5. Join the `NanoTank` WiFi network and open `http://192.168.4.1/` ([Driving the tank](#driving-the-tank)).

## Overview

The Camera NanoTank is a palm-sized tracked robot built on a Seeed Studio XIAO ESP32S3 Sense. It streams video from the XIAO’s camera over WiFi and is driven from a web page served by the board itself. The design comes from [陳亮 (moononournation)](https://www.instructables.com/member/%E9%99%B3%E4%BA%AE) and was published on [Instructables](https://www.instructables.com/Camera-NanoTank/) on April 27, 2023 under CC BY-NC-SA 4.0.

The NanoTank idea is from [@ushineko3n](https://twitter.com/ushineko3n/status/1490627407963095041) ([design notes](https://itoi.jp/M5Stack.html#NanoTank)). Each drive motor’s case serves as the axle of its rear wheel, so the tank is not much bigger than the motors and the battery.

The build has five parts:

1. Print 11 parts: body, sides, wheels and gears.
2. Install Arduino IDE and the ESP32 board package.
3. Flash the [`nanotank`](nanotank/) firmware from this repo.
4. Solder the XIAO to a DRV8833 motor driver, two coreless motors and a LiPo cell.
5. Assemble the tank, fix the antenna, and drive it from a browser.

The firmware is this repo’s own `nanotank` sketch, version 1.0.2. It is a rewrite of the author’s FSBrowserPlus firmware that streams without freezing, never delays drive commands, and adds optional sound and video recording. Changes are listed in [CHANGELOG.md](CHANGELOG.md).

## Parts and tools

All the electronics fit around one XIAO board, one small driver board and one LiPo cell. The list is from the [Instructables supplies](https://www.instructables.com/Camera-NanoTank/), plus three additions in this build: a charging connector, a power switch and a T-type antenna.

| Part | Qty | Notes |
| --- | --- | --- |
| [Seeed Studio XIAO ESP32S3 Sense](https://www.seeedstudio.com/XIAO-ESP32S3-Sense-p-5639.html) | 1 | ESP32-S3 with 8 MB PSRAM, plug-in camera board, microSD slot and microphone |
| 751626 LiPo battery | 1 | 3.7 V single cell, about 7.5 × 16 × 26 mm (the size is read from the code name, not stated in the source) |
| DRV8833 motor driver board | 1 | Dual H-bridge; drives both motors |
| Mini 3.7 V 6 mm coreless motor, 47 RPM | 2 | Geared; the motor case is the rear axle |
| 1 inch rubber band | 2 | Used as the tracks |
| M2 × 12 mm flat head screw | 4 | Holds the sides to the body |
| [2.4 GHz T-type antenna, IPX1 (U.FL)](https://www.aliexpress.us/item/3256806939421609.html) | 1 | Plugs into the XIAO's antenna socket in place of the stock antenna, for better range. Sold in 40 mm and 90 mm lengths. |
| [51005 2-pin LiPo charging connector](https://www.aliexpress.us/item/3256803878494967.html), male | 1 | Soldered to the battery as a charging lead. Sold as male/female pairs with wire. |
| [Mini power switch](https://www.amazon.com/dp/B0DFQ894JF) | 1 | Soldered into the battery's + (red) wire to turn the tank on and off |

Tools: a 3D printer, a soldering iron with thin wire, a hot glue gun, and a computer with Arduino IDE.

## 3D printed parts

The tank needs 11 printed parts, all from [XIAO NanoTank on Thingiverse](https://www.thingiverse.com/thing:5994079) (CC BY-NC-SA). The project repo keeps a copy in [`cad/files/`](cad/files/), along with the full plate as [`cad/nanotank.3mf`](cad/nanotank.3mf).

| Part | File | Qty |
| --- | --- | --- |
| Body | `nanotank_v2_body.stl` | 1 |
| Side | `nanotank_v2_side.stl` | 2 |
| Motor wheel (drive sprocket on the motor) | `nanotank_v1_motor_wheel.stl` | 2 |
| Motor gear | `nanotank_v1_motor_gear.stl` | 2 |
| Lower wheel (road wheel) | `nanotank_v1_lower_wheel.stl` | 4 |

The repo also holds three files that are not part of the original design:

- `nanotank_v2_side_tau.stl` and `nanotank_v2_right_side_tau.stl` are modified left and right sides.
- `FPV Camera prop-up stand.stl` is a camera stand.

The source gives no print settings. The parts are small, so a 0.4 mm nozzle at 0.12 to 0.16 mm layers in PLA or PETG is a reasonable start. Test-fit the wheels on the motor cases before printing the full set.

## Wiring

Four XIAO pins drive the DRV8833 inputs. The DRV8833 runs from the XIAO’s 3V3 output, and the LiPo connects to the XIAO’s BAT pads, with the power switch in its + (red) wire. This is the author’s final pin map from step 5 plus the switch; the [soldering video](https://www.bilibili.com/video/BV1x24y1H79h) shows the work.

| XIAO ESP32S3 pin | DRV8833 board | Other part | Firmware name |
| --- | --- | --- | --- |
| D0 (GPIO1) | IN1 |  | `MOTOR_R_A_PIN` |
| D1 (GPIO2) | IN2 |  | `MOTOR_R_B_PIN` |
| D3 (GPIO4) | IN3 |  | `MOTOR_L_A_PIN` |
| D4 (GPIO5) | IN4 |  | `MOTOR_L_B_PIN` |
| D5 (GPIO6) | EEP/SLEEP (optional) |  | `MOTOR_EN_PIN` |
| 3V3 | VCC |  |  |
| BAT− | GND | LiPo − |  |
| BAT+ |  | Power switch, then LiPo + |  |
|  | OUT1, OUT2 | Right motor |  |
|  | OUT3, OUT4 | Left motor |  |

The firmware names are defined in [`nanotank/pins.h`](nanotank/pins.h). IN1/IN2 drive the right motor and IN3/IN4 the left. The Sense board’s microphone uses GPIO42 and GPIO41 on the camera board, so it needs no wiring.

Notes:

- The firmware drives D5 HIGH at boot. The author’s wiring leaves it unconnected. If your DRV8833 board has an EEP or SLEEP pin that is not pulled up on the board, connect it to D5.
- A track that runs the wrong way is fixed in software (`LEFT_REVERSED` / `RIGHT_REVERSED` in the sketch) or by swapping that motor’s two wires on the OUT pads.
- The motors draw from the XIAO’s 3V3 regulator, which Seeed rates at 700 mA.
- The power switch in the LiPo’s + (red) wire turns the whole tank on and off. With the switch on, the XIAO also charges the LiPo over USB-C.
- A short lead with the male 51005 connector is soldered to the battery for charging, and hangs out of the rear of the body (see the photos).
- The T-type antenna plugs into the XIAO’s U.FL antenna socket.

## Assembly

The author documents assembly only in video: [part 1](https://www.bilibili.com/video/BV1TX4y197d7/) and [part 2](https://www.bilibili.com/video/BV1724y1F7YV/). The order below follows the part roles and the guide’s steps. Check the videos for how each part seats.

1. Flash the firmware first (see Firmware). Once the board is wired into the body, the USB port is harder to reach; later updates can go over WiFi.
2. Solder the XIAO, DRV8833, motors and LiPo as in the Wiring table, with the power switch in the LiPo’s + wire. Solder the male 51005 charging lead to the battery. Keep the leads short, because every wire has to fit inside the body.
3. Press a motor gear onto each motor shaft, then fit a motor wheel over each motor case. The motor case is the rear axle of the track.
4. Seat the motors, the DRV8833 and the LiPo in the body, with the XIAO and its camera facing forward.
5. Fit the four lower wheels between the body and the sides.
6. Fix each side to the body with two M2 × 12 mm flat head screws (four in total).
7. Stretch a 1 inch rubber band around the wheels on each side as a track.
8. Fit the antenna. This build uses the 2.4 GHz T-type antenna on the XIAO’s U.FL socket, standing up behind the camera, for better video range. With the stock antenna instead, which floats in the air, hold it in the middle with a dab of hot glue ([video](https://www.bilibili.com/video/BV1V24y1F72p/)).

More build footage is in the author’s bilibili clips, linked under Sources.

## Firmware

The tank runs `nanotank`, this repo’s firmware, version 1.0.2. It streams the camera, drives the motors and serves the control page, which is built into the firmware: there is no filesystem upload and no library to install. The version is set in [`nanotank/version.h`](nanotank/version.h), and [CHANGELOG.md](CHANGELOG.md) lists what each version changed.

Compared with the author’s FSBrowserPlus firmware, it keeps the camera clock and the motor PWM on separate LEDC timers driven by the same clock source, never scans for an unreachable home network, and never queues drive commands. Those three issues caused the original’s stream freezes and command lag.

### Tools

| Item | Notes |
| --- | --- |
| [Arduino IDE](https://www.arduino.cc/en/software) | 1.8.19 or 2.x. No plugin is needed. |
| [Arduino-ESP32 core](https://docs.espressif.com/projects/arduino-esp32/en/latest/installing.html) 3.0 or newer | Boards Manager URL `https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json`. Compiles with 4.0.0. |

Everything else the sketch uses (I2S, DNS, mDNS, OTA, Preferences) ships with the core.

### Settings

All settings are `#define`s at the top of [`nanotank/nanotank.ino`](nanotank/nanotank.ino):

| Setting | Default | Meaning |
| --- | --- | --- |
| `AP_SSID`, `AP_PASSWORD` | `NanoTank`, `nanotank` | The tank’s own WiFi. Change the password: 8 or more characters (WPA2), or `""` for an open network. |
| `AP_CHANNEL` | 6 | WiFi channel 1-13. Try another if the video stutters. |
| `HOSTNAME` | `xiaonanotank` | mDNS and OTA name |
| `HOME_SSID`, `HOME_PASSWORD` | `""` | Optional: also join your home WiFi. Turned off at boot if that network is not found. |
| `MOTOR_MIN_DUTY` | 70 | Lowest PWM (0-255) that still moves the tank |
| `LEFT_REVERSED`, `RIGHT_REVERSED` | `false` | Flip a track’s direction |
| `FAILSAFE_MS` | 500 | Stop the motors when no command arrives for this long |
| `STREAM_MAX_FPS` | 20 | Video frame cap, leaving WiFi airtime for drive commands |
| `ENABLE_MIC`, `MIC_GAIN` | 1, 4 | Build in sound from the microphone, and its digital boost |
| `ENABLE_OTA`, `OTA_PASSWORD` | 1, `nanotank` | Firmware updates over WiFi, protected by this password. Change it. |

### Flash

1. Open `nanotank/nanotank.ino`.
2. Select Tools > Board > XIAO_ESP32S3 and set Tools > PSRAM to OPI PSRAM, which the camera needs. Any partition scheme works.
3. Press Upload. If the port does not show up, hold BOOT while you plug in USB, then release.
4. Later updates can go over WiFi: join the tank’s network and pick the `xiaonanotank` network port under Tools > Port. Arduino IDE asks for `OTA_PASSWORD`.

At boot the Serial Monitor (115200 baud) prints the firmware version and the tank’s address.

## Driving the tank

Join the tank’s WiFi network, `NanoTank` (password `nanotank` unless you changed `AP_PASSWORD`), and open `http://192.168.4.1/`. Phones usually open the page by themselves as a captive portal. For sound and recording, open it in Safari or Chrome instead of that pop-up window. If `HOME_SSID` is set and the tank joined your router, `http://xiaonanotank.local/` works from your home network too.

The page has five parts:

- **Video:** starts by itself. The chips on the video show the drive link (green when connected), the camera sensor and the frame rate. Tap the video to reconnect it; it also reconnects by itself after 4 seconds without frames. If the browser cannot read the stream, the page switches to basic video: the picture still shows, but recording is off.
- **Drive pad:** drag up to drive forward and down to reverse, and lean left or right to steer. Dragging sideways near the middle spins the tank in place. W A S D and the arrow keys work on a computer. The Speed slider caps the top speed. Releasing the pad stops the tank, and the tank stops by itself 0.5 s after commands stop arriving.
- **Sound:** off by default. The Sound button starts the microphone and the volume slider sets playback level. The microphone only runs while someone is listening. On iPhone, the mute switch silences the page.
- **Record:** saves a video file on the phone or computer showing the page: MP4 in Safari and recent Chrome, WebM elsewhere. It includes sound while Sound is on. The tank itself does no extra work while recording.
- **Camera settings:** resolution from 160 × 120 to 800 × 600, quality, brightness, contrast, saturation, exposure, gain, white balance, effects, mirror and flip. Settings are saved on the tank and survive a restart. The firmware version is shown at the bottom.

The defaults are 320 × 240 at quality 14, capped at 20 fps, which streams smoothly over the tank’s WiFi. Higher resolutions or lower quality numbers make bigger frames and fewer of them per second.

| Address | What it does |
| --- | --- |
| `/` | Control page |
| `:81/stream` | MJPEG video, viewable directly in a browser. One viewer at a time; the newest one takes over. |
| `:81/raw` | The same frames as a plain byte stream, read by the page so it can record |
| `/ws` | Drive WebSocket. Text `left,right`, each -255 to 255. |
| `:82/pcm` | Sound: raw 16 kHz, 16-bit mono PCM. One listener at a time; the newest one takes over. |
| `/status` | Camera settings, firmware version and microphone rate, as JSON |
| `/mictest`, `/mic.wav` | Records one second from the microphone and reports its raw numbers; `/mic.wav` plays that clip |
| `/control?var=<setting>&val=<n>` | Changes one camera setting. `var=reset` clears them all and restarts. |

## Control with an LLM (LM Studio)

A language model can drive the tank and look through its camera. [`mcp/nanotank_mcp.py`](mcp/nanotank_mcp.py) is an MCP server: a small program that gives a model tools. It runs on your computer next to LM Studio, needs only Python 3 and no extra packages, and uses the tank's existing firmware, so nothing on the tank changes.

| Tool | What the model can do |
| --- | --- |
| `look` | Take a photo with the tank's camera and get a text description of what is ahead. Can also answer a question about the photo, such as "is the path clear?" |
| `move` | Go forward or backward, curve left or right, or spin in place, at a speed and for a time |
| `drive` | Set each track's speed directly |
| `stop` | Stop both tracks |
| `get_status` | Read the firmware version and camera settings |
| `set_camera` | Change resolution, quality, brightness, flip and the other camera settings |

Every movement lasts at most 5 seconds and ends with a stop, and the tank's own failsafe stops it if the computer goes quiet.

LM Studio shows images that MCP tools return in the chat, but [does not pass them to the model](https://github.com/lmstudio-ai/lmstudio-bug-tracker/issues/1596), so on its own the model would see nothing and might call the photo black. To get around this, `look` sends the photo to LM Studio's local server and asks the loaded vision model to describe it. That text does reach the model in your chat.

To set it up:

1. Install [LM Studio](https://lmstudio.ai/) and load a model that supports both tool use and vision.
2. In LM Studio, open the **Program** tab in the right sidebar, then **Install > Edit mcp.json**, and paste the contents of [`mcp/lmstudio-mcp.json`](mcp/lmstudio-mcp.json). Replace `/ABSOLUTE/PATH/TO/nano-robot` with where you cloned this repository. If LM Studio cannot find `python3`, use its full path (run `which python3` in a terminal).
3. Start LM Studio's local server: open the **Developer** tab and switch the server on (it listens on port 1234, which the config expects). `look` uses it to describe photos.
4. Join the tank's `NanoTank` WiFi network on that computer, or set `NANOTANK_HOST` in the config to the tank's address on your home network.
5. Turn on the `nanotank` server in the chat and ask, for example: "Look around, then drive to the open door and stop in front of it."

The model works best in small steps: look, move for under a second, look again.

If `look` returns no description, its reply says why, most often that LM Studio's local server is off. To choose the vision model yourself, set `NANOTANK_VISION_MODEL` in the config to its name; otherwise the loaded vision model is used. Each `look` also saves its photo, and the reply says where. To test the camera without LM Studio, run this on the computer that is on the tank's WiFi:

```bash
python3 mcp/nanotank_mcp.py --snapshot photo.jpg
```

The same `mcp.json` works in other MCP clients, such as Claude Desktop. Clients that pass tool images to the model can leave out `NANOTANK_VISION_URL`.

## Troubleshooting

| Symptom | Fix |
| --- | --- |
| No video, or the camera chip says “camera failed” | The chip shows the camera’s error code, and the Serial Monitor prints it at boot. First unplug both USB and the LiPo for a few seconds: the sensor has no reset pin, so only a power cut resets it. Set Tools > PSRAM to OPI PSRAM, check that the camera board is pressed fully onto its connector, and flash again. |
| Camera chip shows the sensor name but the video stays black | Open Camera settings, then Diagnostics, and read the diagnostics line. “Failed grabs” rising means the camera is not producing frames; “Video viewer: none” means the stream never connected. Open `http://192.168.4.1:81/stream` directly to see the camera without the page. |
| Video stutters or drops | Lower the resolution or raise the quality number. Try another `AP_CHANNEL`. Check that the T-type antenna is clicked fully onto its U.FL socket (or, with the stock antenna, glue it in the middle). |
| Drive feels delayed | Keep `HOME_SSID` empty unless that network is in range, and stay close to the tank. |
| Tank does not move at low speed | Raise `MOTOR_MIN_DUTY`. |
| A track runs backwards | Set `LEFT_REVERSED` or `RIGHT_REVERSED`, or swap that motor’s wires on the DRV8833. |
| Port missing or upload fails | Hold BOOT while plugging in USB, then upload again. |
| `xiaonanotank.local` does not open | Use `http://192.168.4.1/` on the tank’s network, or the address the Serial Monitor prints. |
| No sound | Turn Sound on, flip off the iPhone mute switch, and open the page in Safari or Chrome rather than the captive-portal window. The meter beside the Sound button moves when sound arrives. The diagnostics line (Camera settings > Diagnostics) shows whether the microphone runs and how many packets were sent and received. **Test microphone** under Camera settings > Diagnostics records one second straight from the microphone: a flat raw range (min equals max) means no signal reaches the chip. |
| Sound clips or is too quiet | Lower or raise `MIC_GAIN`, or use the volume slider. |
| “This browser cannot record video” | Use Chrome, or Safari 15 or newer. |
| Tank drains while stored | Turn the power switch off. |

The author’s list of next ideas included a power switch and sound streaming from the built-in microphone, which this build now has. The rest: photos to the microSD card, speed, terrain handling, autofocus, and visual or speech AI.

## Repository layout

| Path | Contents |
| --- | --- |
| [`nanotank/`](nanotank/) | Firmware for the tank (Arduino sketch) |
| [`mcp/`](mcp/) | MCP server and LM Studio config, so an LLM can drive the tank |
| [`cad/`](cad/) | 3D print files |
| [`docs/images/`](docs/images/), [`docs/media/`](docs/media/) | Photos and the demo video |
| [`docs/build-guide.html`](docs/build-guide.html) | This guide as one offline page. After editing this README, rebuild it with `python3 docs/build_html.py`. |
| [`CHANGELOG.md`](CHANGELOG.md) | What each firmware version changed |

## Credits

- The NanoTank build and print files are by [陳亮 (moononournation)](https://www.instructables.com/member/%E9%99%B3%E4%BA%AE): [Camera NanoTank on Instructables](https://www.instructables.com/Camera-NanoTank/) and [XIAO NanoTank on Thingiverse](https://www.thingiverse.com/thing:5994079).
- The NanoTank idea is from [@ushineko3n](https://twitter.com/ushineko3n/status/1490627407963095041).
- The `nanotank` firmware is a rewrite inspired by the author's [FSBrowserPlus](https://github.com/moononournation/FSBrowserPlus).
- Photos and the demo video are by Anatolii Hlushko.

## License

This repository mixes code and adapted creative work, so its parts have different licenses:

| Part | License |
| --- | --- |
| Firmware (`nanotank/`), MCP server (`mcp/`) and `docs/build_html.py` | [MIT](LICENSE) |
| This guide (README and `docs/build-guide.html`), photos and video | CC BY-NC-SA 4.0, see [docs/LICENSE.md](docs/LICENSE.md) |
| Print files (`cad/`) | CC BY-NC-SA, see [cad/LICENSE.txt](cad/LICENSE.txt) and [cad/MODIFICATIONS.md](cad/MODIFICATIONS.md) |

The guide and print files are non-commercial and share-alike: you may share and adapt them for non-commercial use, with credit, under the same license.

## Sources

- [Camera NanoTank](https://www.instructables.com/Camera-NanoTank/), Instructables, 陳亮, April 27, 2023: parts, printing, wiring and assembly
- [XIAO NanoTank](https://www.thingiverse.com/thing:5994079), Thingiverse, moononournation: print files, copied to `cad/`
- `nanotank/` firmware and `CHANGELOG.md` in this repo: firmware, settings and the control page
- [FSBrowserPlus](https://github.com/moononournation/FSBrowserPlus), GitHub: the author’s original firmware, which `nanotank` replaces
- [Getting Started with XIAO ESP32S3](https://wiki.seeedstudio.com/xiao_esp32s3_getting_started/), Seeed Studio Wiki: board options, power and battery notes
- [Strider Camera Robot](https://www.instructables.com/Strider-Camera-Robot/), Instructables: the original connect-and-play steps
- [Strider Camera Robot V2](https://www.instructables.com/Strider-Camera-Robot-V2/) and [V6](https://www.instructables.com/Strider-Camera-Robot-V6/), Instructables: earlier robots on the same firmware
- NanoTank origin: [@ushineko3n](https://twitter.com/ushineko3n/status/1490627407963095041) and [itoi.jp](https://itoi.jp/M5Stack.html#NanoTank)
- Build videos (bilibili): [soldering](https://www.bilibili.com/video/BV1x24y1H79h), [assembly 1](https://www.bilibili.com/video/BV1TX4y197d7/), [assembly 2](https://www.bilibili.com/video/BV1724y1F7YV/), [antenna](https://www.bilibili.com/video/BV1V24y1F72p/), and making-of clips [1](https://www.bilibili.com/video/BV1Ns4y1h7wp/), [2](https://www.bilibili.com/video/BV1884y1H7TS/), [3](https://www.bilibili.com/video/BV1pb411d7pi/), [4](https://www.bilibili.com/video/BV1Lb411d7xm/), [5](https://www.bilibili.com/video/BV13A411173W/), [6](https://www.bilibili.com/video/BV1Sa4y1P7z1/), [7](https://www.bilibili.com/video/BV1Ls4y1R76M/)

The videos and the Twitter post were linked but not watched or read.
