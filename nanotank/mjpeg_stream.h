#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include <esp_camera.h>
#include <esp_timer.h>

// MJPEG stream on port 81, served by its own task.
//
// Only one viewer is served at a time and the newest one wins. A page reload,
// a second tab or a half-dead old connection can never hold the stream, which
// is what made the old single-threaded stream server get stuck.
// The task runs below the control server's priority, so drive commands are
// handled first even while a frame is being sent.

// Two ways to ask for the same frames:
//   /stream  multipart/x-mixed-replace, which browsers show natively in <img>
//   /raw     the same bytes labelled application/octet-stream, for the page's
//            fetch() reader: some browsers (Safari) treat multipart responses
//            specially and never hand the parts to a script.

static NetworkServer streamServer(81);

// Diagnostics, reported in /status.
static volatile uint32_t camGrabs = 0, camGrabFails = 0;
static volatile bool streamViewer = false;

static const char STREAM_HEADER_MULTIPART[] =
  "HTTP/1.1 200 OK\r\n"
  "Content-Type: multipart/x-mixed-replace;boundary=frame\r\n"
  "Cache-Control: no-store\r\n"
  "Access-Control-Allow-Origin: *\r\n"
  "Connection: close\r\n\r\n";
static const char STREAM_HEADER_RAW[] =
  "HTTP/1.1 200 OK\r\n"
  "Content-Type: application/octet-stream\r\n"
  "X-Content-Type-Options: nosniff\r\n"
  "Cache-Control: no-store\r\n"
  "Access-Control-Allow-Origin: *\r\n"
  "Connection: close\r\n\r\n";

static bool writeAll(NetworkClient &c, const uint8_t *data, size_t len) {
  return c.write(data, len) == len;
}

static void streamTask(void *) {
  NetworkClient client;
  const int64_t frameIntervalUs = 1000000LL / STREAM_MAX_FPS;
  int64_t lastFrameUs = 0;

  for (;;) {
    NetworkClient incoming = streamServer.accept();
    if (incoming) {
      if (client) client.stop();
      client = incoming;
      client.setNoDelay(true);
      // Read the request line to pick the format; the rest is discarded.
      char req[128] = "";
      size_t got = 0;
      uint32_t t0 = millis();
      while (!client.available() && client.connected() && millis() - t0 < 500) delay(2);
      while (client.available()) {
        int ch = client.read();
        if (got < sizeof(req) - 1) req[got++] = (char)ch;
      }
      req[got] = 0;
      bool raw = strstr(req, " /raw") != nullptr;
      const char *header = raw ? STREAM_HEADER_RAW : STREAM_HEADER_MULTIPART;
      if (!writeAll(client, (const uint8_t *)header, strlen(header))) client.stop();
    }

    streamViewer = client.connected();
    if (!streamViewer || !cameraReady) {
      delay(20);
      continue;
    }

    int64_t wait = frameIntervalUs - (esp_timer_get_time() - lastFrameUs);
    if (wait > 1000) {
      delay(wait / 1000);
      continue;  // check for a new viewer while waiting
    }

    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      camGrabFails++;
      delay(5);
      continue;
    }
    camGrabs++;
    lastFrameUs = esp_timer_get_time();

    char part[96];
    int n = snprintf(part, sizeof(part), "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", (unsigned)fb->len);
    bool ok = writeAll(client, (const uint8_t *)part, n)
              && writeAll(client, fb->buf, fb->len)
              && writeAll(client, (const uint8_t *)"\r\n", 2);
    esp_camera_fb_return(fb);
    if (!ok) client.stop();
  }
}

static void streamSetup() {
  streamServer.begin();
  streamServer.setNoDelay(true);
  // Core 1, priority 2: below the HTTP/WebSocket server (5), above loop() (1).
  xTaskCreatePinnedToCore(streamTask, "stream", 6144, nullptr, 2, nullptr, 1);
}
