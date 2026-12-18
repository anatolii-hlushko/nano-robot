# Changelog

All notable changes to the NanoTank firmware (`nanotank/`) are listed here.
Versions follow [semantic versioning](https://semver.org/). The firmware
version lives in `nanotank/version.h`.

## 1.0.2 - 2026-12-18

- The tank's WiFi network and over-the-WiFi firmware updates now have a
  default password, `nanotank` (`AP_PASSWORD`, `OTA_PASSWORD`), so the
  tank is no longer open to anyone nearby. Change both before building.

## 1.0.1 - 2026-12-17

- Fix: the camera failed to start, so there was no video. The motor PWM
  used the XTAL clock while the camera clock needs APB, and the ESP32-S3
  cannot run LEDC timers on two different clocks. The motors now use APB,
  and the camera starts before the motors.
- If the camera does fail, the page shows its error code instead of a
  black video.
- Fix: no video in browsers that do not hand multipart responses to
  scripts (such as Safari). The page now reads a plain `/raw` stream, and
  falls back to the browser's own MJPEG display (`/stream`, without
  recording) if that still yields no frames.
- Diagnostics (Camera settings > Diagnostics, closed by default): frames
  sent, failed grabs, whether a video viewer is connected, PSRAM size and
  free memory, and for sound:
  microphone state, packets sent and received, failed sends and the
  loudest recent sample.
- Fix: no live sound. The microphone worked, but the sound WebSocket never
  started it. Sound now streams over plain HTTP on port 82 (`/pcm`), the
  same way as the video, and the `/audio` WebSocket is gone.
- Sound: a level meter beside the Sound button; the microphone is pinned to
  I2S port 0 (the only one that reads PDM on the ESP32-S3); the first
  100 ms after it starts (a settling spike) are dropped; the playback
  buffer is 150 ms to ride out WiFi jitter; the web server has 8
  connection slots (was 6).
- Microphone test under Diagnostics (`/mictest`, `/mic.wav`): records
  one second straight from the microphone, shows the raw sample range and
  lets you play the clip. Diagnostics also show whether a sound listener
  is connected, failed microphone reads and the last I2S driver error.
- Phones that open the page as a captive portal are sent to the tank's IP
  address, so video and controls never depend on DNS.
- Up to 4 devices can join the tank's WiFi (was 2).

## 1.0.0 - 2026-12-17

First versioned release of the lean firmware for the XIAO ESP32S3 Sense tank.

- Camera stream (MJPEG on port 81) and tank drive over a WebSocket, with a
  failsafe that stops the motors when commands stop arriving.
- Fixes from the original FSBrowserPlus firmware: camera clock no longer
  shares an LEDC timer with the motors, no endless home-WiFi scanning,
  smaller default frames, and drive commands are never queued or logged.
- Control page built into the firmware: touch pad, keyboard driving, speed
  limit and camera settings saved on the tank.
- Optional sound from the Sense microphone, off by default.
- Recording of video and sound to a file on the viewing phone or computer.
