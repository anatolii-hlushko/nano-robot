#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include <esp_http_server.h>

// Sound from the XIAO ESP32S3 Sense's PDM microphone, streamed over plain
// HTTP on port 82 (GET /pcm) as raw 16-bit mono PCM at MIC_SAMPLE_RATE.
// This is the same kind of stream as the video on port 81, read by the page
// the same way. One listener at a time; the newest one wins.
//
// The microphone only runs while a listener is connected: with Sound off in
// the page (the default), it costs no CPU, power or WiFi airtime.
//
// /mictest records one second straight from the microphone and reports its
// raw numbers; /mic.wav plays that recording.

#define MIC_PIN_CLK 42
#define MIC_PIN_DATA 41
#define MIC_CHUNK_SAMPLES 512  // 32 ms of sound per write at 16 kHz
#define MIC_SETTLE_MS 100      // the PDM filter's start-up spike is dropped

// Diagnostics, reported in /status.
static volatile bool micRunning = false, micListener = false;
static volatile uint32_t micChunks = 0, micSendFails = 0, micStartFails = 0, micReadFails = 0;
static volatile uint16_t micPeak = 0;  // loudest sample of the last packet, 0-32767
static volatile int micLastErr = 0;    // last I2S driver error (esp_err_t)

#if ENABLE_MIC
#include <ESP_I2S.h>

static I2SClass mic(I2S_NUM_0);  // only I2S0 can read a PDM microphone on the ESP32-S3
static NetworkServer micServer(82);
static volatile bool micTestBusy = false;

static const char MIC_HEADER[] =
  "HTTP/1.1 200 OK\r\n"
  "Content-Type: application/octet-stream\r\n"
  "X-Content-Type-Options: nosniff\r\n"
  "Cache-Control: no-store\r\n"
  "Access-Control-Allow-Origin: *\r\n"
  "Connection: close\r\n\r\n";

static bool micStart() {
  mic.setPinsPdmRx(MIC_PIN_CLK, MIC_PIN_DATA);
  if (!mic.begin(I2S_MODE_PDM_RX, MIC_SAMPLE_RATE, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO)) {
    micLastErr = mic.lastError();
    micStartFails++;
    Serial.printf("Microphone failed to start: %s\n", esp_err_to_name(micLastErr));
    return false;
  }
  // Read and drop the start-up spike.
  static int16_t settle[MIC_SAMPLE_RATE * MIC_SETTLE_MS / 1000];
  mic.readBytes((char *)settle, sizeof(settle));
  return true;
}

static void micTask(void *) {
  static int16_t buf[MIC_CHUNK_SAMPLES];
  NetworkClient client;
  bool running = false;
  int32_t dc = 0;  // running average (x256), removed so the signal sits on zero

  for (;;) {
    NetworkClient incoming = micServer.accept();
    if (incoming) {
      if (client) client.stop();
      client = incoming;
      client.setNoDelay(true);
      uint32_t t0 = millis();
      while (!client.available() && client.connected() && millis() - t0 < 500) delay(2);
      while (client.available()) client.read();  // the request itself does not matter
      if (client.write((const uint8_t *)MIC_HEADER, sizeof(MIC_HEADER) - 1) != sizeof(MIC_HEADER) - 1) client.stop();
    }

    micListener = client.connected();
    if (!micListener || micTestBusy) {
      if (running) {
        mic.end();
        running = false;
        micRunning = false;
      }
      delay(20);
      continue;
    }

    if (!running) {
      if (!micStart()) {
        client.stop();
        delay(1000);
        continue;
      }
      running = true;
      micRunning = true;
      dc = 0;
    }

    size_t n = mic.readBytes((char *)buf, sizeof(buf)) / sizeof(int16_t);  // blocks ~32 ms
    if (!n) {  // read error or timeout: never spin at this priority
      micReadFails++;
      micLastErr = mic.lastError();
      delay(5);
      continue;
    }
    int32_t peak = 0;
    for (size_t i = 0; i < n; i++) {
      int32_t x = buf[i];
      dc += ((x << 8) - dc) >> 9;
      int32_t y = constrain((x - (dc >> 8)) * MIC_GAIN, -32767, 32767);
      buf[i] = (int16_t)y;
      if (abs(y) > peak) peak = abs(y);
    }
    micPeak = (uint16_t)peak;

    size_t len = n * sizeof(int16_t);
    if (client.write((const uint8_t *)buf, len) == len) {
      micChunks++;
    } else {
      micSendFails++;
      client.stop();
    }
  }
}

// ---- One-second microphone test ----

static uint8_t *micWav = nullptr;  // 44-byte WAV header + 1 s of 16-bit samples
static size_t micWavLen = 0;

static void putLE(uint8_t *p, uint32_t v, int bytes) {
  for (int i = 0; i < bytes; i++) p[i] = (v >> (8 * i)) & 0xff;
}

// GET /mictest: records 1 s and answers with JSON numbers. Raw min/max/mean
// show whether the microphone delivers anything at all: a flat value means
// no signal reaches the chip.
static esp_err_t handleMicTest(httpd_req_t *req) {
  char json[256];
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  if (micTestBusy) return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"a test is already running\"}");
  micTestBusy = true;  // the sound task releases the microphone and waits
  uint32_t t0 = millis();
  while (micRunning && millis() - t0 < 1000) delay(10);
  if (micRunning) {
    micTestBusy = false;
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"microphone busy, try again\"}");
  }

  const size_t samples = MIC_SAMPLE_RATE, dataLen = samples * sizeof(int16_t);
  if (!micWav) micWav = (uint8_t *)heap_caps_malloc(44 + dataLen, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!micWav) micWav = (uint8_t *)malloc(44 + dataLen);
  if (!micWav) {
    micTestBusy = false;
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"out of memory\"}");
  }
  if (!micStart()) {
    micTestBusy = false;
    snprintf(json, sizeof(json), "{\"ok\":false,\"error\":\"start failed: %s\"}", esp_err_to_name(micLastErr));
    return httpd_resp_sendstr(req, json);
  }
  int16_t *pcm = (int16_t *)(micWav + 44);
  size_t got = mic.readBytes((char *)pcm, dataLen) / sizeof(int16_t);
  if (!got) micLastErr = mic.lastError();
  mic.end();
  micTestBusy = false;

  int32_t lo = 32767, hi = -32768;
  int64_t sum = 0;
  for (size_t i = 0; i < got; i++) {
    lo = min(lo, (int32_t)pcm[i]);
    hi = max(hi, (int32_t)pcm[i]);
    sum += pcm[i];
  }
  int32_t mean = got ? (int32_t)(sum / (int64_t)got) : 0;
  int32_t peak = 0;
  for (size_t i = 0; i < got; i++) {  // same processing as the live sound
    int32_t y = constrain((pcm[i] - mean) * MIC_GAIN, -32767, 32767);
    pcm[i] = (int16_t)y;
    peak = max(peak, abs(y));
  }

  uint8_t *h = micWav;
  memcpy(h, "RIFF", 4);
  putLE(h + 4, 36 + got * 2, 4);
  memcpy(h + 8, "WAVEfmt ", 8);
  putLE(h + 16, 16, 4);
  putLE(h + 20, 1, 2);  // PCM
  putLE(h + 22, 1, 2);  // mono
  putLE(h + 24, MIC_SAMPLE_RATE, 4);
  putLE(h + 28, MIC_SAMPLE_RATE * 2, 4);
  putLE(h + 32, 2, 2);
  putLE(h + 34, 16, 2);
  memcpy(h + 36, "data", 4);
  putLE(h + 40, got * 2, 4);
  micWavLen = 44 + got * 2;

  snprintf(json, sizeof(json),
           "{\"ok\":%s,\"samples\":%u,\"rawMin\":%ld,\"rawMax\":%ld,\"rawMean\":%ld,\"peak\":%ld,\"error\":\"%s\"}",
           got ? "true" : "false", (unsigned)got, (long)lo, (long)hi, (long)mean, (long)peak,
           got ? "" : esp_err_to_name(micLastErr));
  return httpd_resp_sendstr(req, json);
}

// GET /mic.wav: the last /mictest recording.
static esp_err_t handleMicWav(httpd_req_t *req) {
  if (!micWavLen) return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Run /mictest first");
  httpd_resp_set_type(req, "audio/wav");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, (const char *)micWav, micWavLen);
}

static void micSetup() {
  micServer.begin();
  micServer.setNoDelay(true);
  // Core 1, priority 3: above the video (2), below the drive server (5).
  xTaskCreatePinnedToCore(micTask, "mic", 4096, nullptr, 3, nullptr, 1);
}
#endif
