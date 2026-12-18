#pragma once
#include <Arduino.h>
#include <Preferences.h>
#include <esp_camera.h>
#include "pins.h"

// Frame sizes offered in the UI. Buffers are allocated for the largest one,
// and the driver cannot switch above the size it was started with.
struct FrameSizeOption {
  framesize_t size;
  const char *label;
};
static const FrameSizeOption FRAME_SIZES[] = {
  { FRAMESIZE_QQVGA, "160x120" },
  { FRAMESIZE_HQVGA, "240x176" },
  { FRAMESIZE_240X240, "240x240" },
  { FRAMESIZE_QVGA, "320x240" },
  { FRAMESIZE_CIF, "400x296" },
  { FRAMESIZE_HVGA, "480x320" },
  { FRAMESIZE_VGA, "640x480" },
  { FRAMESIZE_SVGA, "800x600" },
};
static const framesize_t MAX_FRAME_SIZE = FRAMESIZE_SVGA;

// Every image setting the UI can change. Changes are saved to flash and
// re-applied at boot.
typedef int (*CamSetter)(sensor_t *, int);
struct CamSetting {
  const char *key;
  CamSetter set;
};
static const CamSetting CAM_SETTINGS[] = {
  { "framesize", [](sensor_t *s, int v) { return s->set_framesize(s, (framesize_t)v); } },
  { "quality", [](sensor_t *s, int v) { return s->set_quality(s, v); } },
  { "brightness", [](sensor_t *s, int v) { return s->set_brightness(s, v); } },
  { "contrast", [](sensor_t *s, int v) { return s->set_contrast(s, v); } },
  { "saturation", [](sensor_t *s, int v) { return s->set_saturation(s, v); } },
  { "special_effect", [](sensor_t *s, int v) { return s->set_special_effect(s, v); } },
  { "awb", [](sensor_t *s, int v) { return s->set_whitebal(s, v); } },
  { "wb_mode", [](sensor_t *s, int v) { return s->set_wb_mode(s, v); } },
  { "aec", [](sensor_t *s, int v) { return s->set_exposure_ctrl(s, v); } },
  { "ae_level", [](sensor_t *s, int v) { return s->set_ae_level(s, v); } },
  { "agc", [](sensor_t *s, int v) { return s->set_gain_ctrl(s, v); } },
  { "gainceiling", [](sensor_t *s, int v) { return s->set_gainceiling(s, (gainceiling_t)v); } },
  { "hmirror", [](sensor_t *s, int v) { return s->set_hmirror(s, v); } },
  { "vflip", [](sensor_t *s, int v) { return s->set_vflip(s, v); } },
};

static Preferences camPrefs;
static bool cameraReady = false;
static esp_err_t cameraError = ESP_OK;  // reported on the page when the camera fails

static bool cameraApply(const char *key, int value, bool save) {
  sensor_t *s = esp_camera_sensor_get();
  if (!s) return false;
  if (!strcmp(key, "framesize") && (value < 0 || value > MAX_FRAME_SIZE)) return false;
  for (const CamSetting &c : CAM_SETTINGS) {
    if (strcmp(key, c.key)) continue;
    if (c.set(s, value) != 0) return false;
    if (save) camPrefs.putInt(key, value);
    return true;
  }
  return false;
}

static void cameraResetSettings() {
  camPrefs.clear();
}

static bool cameraSetup() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_7;  // keep clear of the motor PWM (motors.h)
  c.ledc_timer = LEDC_TIMER_3;
  c.pin_pwdn = CAM_PIN_PWDN;
  c.pin_reset = CAM_PIN_RESET;
  c.pin_xclk = CAM_PIN_XCLK;
  c.pin_sccb_sda = CAM_PIN_SIOD;
  c.pin_sccb_scl = CAM_PIN_SIOC;
  c.pin_d7 = CAM_PIN_D7;
  c.pin_d6 = CAM_PIN_D6;
  c.pin_d5 = CAM_PIN_D5;
  c.pin_d4 = CAM_PIN_D4;
  c.pin_d3 = CAM_PIN_D3;
  c.pin_d2 = CAM_PIN_D2;
  c.pin_d1 = CAM_PIN_D1;
  c.pin_d0 = CAM_PIN_D0;
  c.pin_vsync = CAM_PIN_VSYNC;
  c.pin_href = CAM_PIN_HREF;
  c.pin_pclk = CAM_PIN_PCLK;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = MAX_FRAME_SIZE;
  c.jpeg_quality = 12;
  c.fb_count = 2;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;  // always hand out the newest frame
  if (!psramFound()) {
    Serial.println("No PSRAM: set Tools > PSRAM > OPI PSRAM. Falling back to small frames.");
    c.fb_location = CAMERA_FB_IN_DRAM;
    c.frame_size = FRAMESIZE_QVGA;
    c.fb_count = 1;
    c.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  }

  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) {
    cameraError = err;
    Serial.printf("Camera init failed: 0x%x (%s)\n", err, esp_err_to_name(err));
    return false;
  }

  sensor_t *s = esp_camera_sensor_get();
  if (s->id.PID == OV3660_PID) s->set_vflip(s, 1);  // this sensor mounts upside down
  // Defaults that stream well over the tank's WiFi.
  s->set_framesize(s, FRAMESIZE_QVGA);
  s->set_quality(s, 14);

  camPrefs.begin("camera", false);
  for (const CamSetting &cs : CAM_SETTINGS) {
    if (camPrefs.isKey(cs.key)) cameraApply(cs.key, camPrefs.getInt(cs.key), false);
  }
  cameraReady = true;
  return true;
}

// Current settings plus the frame size list, as JSON for the UI.
static size_t cameraStatusJson(char *out, size_t len) {
  sensor_t *s = esp_camera_sensor_get();
  if (!s || !cameraReady) return snprintf(out, len, "{\"ready\":false,\"error\":\"0x%x %s\"}", cameraError, esp_err_to_name(cameraError));
  const camera_status_t &st = s->status;
  int n = snprintf(out, len,
                   "{\"ready\":true,\"pid\":%u,\"framesize\":%u,\"quality\":%u,\"brightness\":%d,"
                   "\"contrast\":%d,\"saturation\":%d,\"special_effect\":%u,\"awb\":%u,\"wb_mode\":%u,"
                   "\"aec\":%u,\"ae_level\":%d,\"agc\":%u,\"gainceiling\":%u,\"hmirror\":%u,\"vflip\":%u,"
                   "\"sizes\":[",
                   s->id.PID, st.framesize, st.quality, st.brightness, st.contrast, st.saturation,
                   st.special_effect, st.awb, st.wb_mode, st.aec, st.ae_level, st.agc, st.gainceiling,
                   st.hmirror, st.vflip);
  size_t count = sizeof(FRAME_SIZES) / sizeof(FRAME_SIZES[0]);
  for (size_t i = 0; i < count && n < (int)len; i++) {
    n += snprintf(out + n, len - n, "%s[%u,\"%s\"]", i ? "," : "", FRAME_SIZES[i].size, FRAME_SIZES[i].label);
  }
  if (n < (int)len) n += snprintf(out + n, len - n, "]}");
  return n;
}
