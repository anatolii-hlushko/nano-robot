#pragma once
#include <Arduino.h>
#include <esp_http_server.h>

// Sound from the XIAO ESP32S3 Sense's PDM microphone, sent to the page over
// the /audio WebSocket as raw 16-bit mono PCM.
//
// The microphone only runs while a listener is connected: with Sound off in
// the page (the default), it costs no CPU, power or WiFi airtime.

#define MIC_PIN_CLK 42
#define MIC_PIN_DATA 41
#define MIC_CHUNK_SAMPLES 512  // 32 ms of sound per packet at 16 kHz

#if ENABLE_MIC
#include <ESP_I2S.h>

static I2SClass mic;
static httpd_handle_t audioServer = nullptr;
static volatile int audioFd = -1;  // the one listener; the newest one wins

// Called by the web server when a page opens the /audio WebSocket.
static void micListen(httpd_handle_t server, int fd) {
  audioServer = server;
  audioFd = fd;
}

static void micTask(void *) {
  static int16_t buf[MIC_CHUNK_SAMPLES];
  bool running = false;
  int32_t dc = 0;  // running average (x256), removed so the signal sits on zero

  for (;;) {
    int fd = audioFd;
    httpd_ws_client_info_t info = fd < 0 ? HTTPD_WS_CLIENT_INVALID : httpd_ws_get_fd_info(audioServer, fd);
    if (info != HTTPD_WS_CLIENT_WEBSOCKET) {
      if (info == HTTPD_WS_CLIENT_INVALID && fd >= 0 && audioFd == fd) audioFd = -1;  // listener left
      if (running && audioFd < 0) {
        mic.end();
        running = false;
      }
      delay(50);
      continue;
    }

    if (!running) {
      mic.setPinsPdmRx(MIC_PIN_CLK, MIC_PIN_DATA);
      if (!mic.begin(I2S_MODE_PDM_RX, MIC_SAMPLE_RATE, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO)) {
        Serial.println("Microphone failed to start");
        if (audioFd == fd) audioFd = -1;
        delay(1000);
        continue;
      }
      running = true;
      dc = 0;
    }

    size_t n = mic.readBytes((char *)buf, sizeof(buf)) / sizeof(int16_t);  // blocks ~32 ms
    if (!n) continue;
    for (size_t i = 0; i < n; i++) {
      int32_t x = buf[i];
      dc += ((x << 8) - dc) >> 9;
      int32_t y = (x - (dc >> 8)) * MIC_GAIN;
      buf[i] = (int16_t)constrain(y, -32768, 32767);
    }

    httpd_ws_frame_t frame = {};
    frame.type = HTTPD_WS_TYPE_BINARY;
    frame.final = true;
    frame.payload = (uint8_t *)buf;
    frame.len = n * sizeof(int16_t);
    if (httpd_ws_send_frame_async(audioServer, fd, &frame) != ESP_OK && audioFd == fd) audioFd = -1;
  }
}

static void micSetup() {
  // Core 1, priority 3: above the video (2), below the drive server (5).
  xTaskCreatePinnedToCore(micTask, "mic", 4096, nullptr, 3, nullptr, 1);
}
#endif
