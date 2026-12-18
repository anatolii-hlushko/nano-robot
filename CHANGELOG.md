# Changelog

All notable changes to the NanoTank firmware (`nanotank/`) are listed here.
Versions follow [semantic versioning](https://semver.org/). The firmware
version lives in `nanotank/version.h`.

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
