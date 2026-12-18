#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include <esp_http_server.h>
#include "index_html.h"

// Port 80: the control page, camera settings and the drive WebSocket.
//
// Drive commands arrive over the WebSocket as text "left,right"
// (each -255..255). Nothing is sent back and nothing is logged per command:
// the old firmware replied to and printed every command, which added delay
// to each one.

static httpd_handle_t webServer = nullptr;

static esp_err_t handleIndex(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t handleDrive(httpd_req_t *req) {
  if (req->method == HTTP_GET) return ESP_OK;  // WebSocket handshake
  uint8_t buf[32];
  httpd_ws_frame_t frame = {};
  frame.payload = buf;
  esp_err_t err = httpd_ws_recv_frame(req, &frame, sizeof(buf) - 1);
  if (err != ESP_OK) return err;
  if (frame.type == HTTPD_WS_TYPE_TEXT) {
    buf[frame.len] = 0;
    int left, right;
    if (sscanf((const char *)buf, "%d,%d", &left, &right) == 2) {
      motorsDrive(constrain(left, -255, 255), constrain(right, -255, 255));
    }
  }
  return ESP_OK;
}

static esp_err_t handleStatus(httpd_req_t *req) {
  char json[1024];
  const size_t extra = 320;
  size_t n = cameraStatusJson(json, sizeof(json) - extra);
  // Add the firmware version, whether sound is built in (its sample rate),
  // and diagnostics for when video or sound does not come through.
  if (n > 0 && n < sizeof(json) - extra && json[n - 1] == '}') {
    snprintf(json + n - 1, extra,
             ",\"mic\":%d,\"version\":\"%s\",\"grabs\":%lu,\"grabFails\":%lu,\"viewer\":%d,\"psram\":%u,\"heap\":%u,"
             "\"micRunning\":%d,\"micListener\":%d,\"micChunks\":%lu,\"micSendFails\":%lu,\"micStartFails\":%lu,\"micReadFails\":%lu,"
             "\"micPeak\":%u,\"micErr\":\"%s\"}",
             ENABLE_MIC ? MIC_SAMPLE_RATE : 0, FIRMWARE_VERSION, (unsigned long)camGrabs, (unsigned long)camGrabFails,
             streamViewer ? 1 : 0, (unsigned)ESP.getPsramSize(), (unsigned)ESP.getFreeHeap(),
             micRunning ? 1 : 0, micListener ? 1 : 0, (unsigned long)micChunks, (unsigned long)micSendFails, (unsigned long)micStartFails,
             (unsigned long)micReadFails, (unsigned)micPeak, micLastErr ? esp_err_to_name(micLastErr) : "none");
  }
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_sendstr(req, json);
}

// /control?var=<setting>&val=<int>   or   /control?var=reset
static esp_err_t handleControl(httpd_req_t *req) {
  char query[64], var[24], val[12] = "0";
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK
      || httpd_query_key_value(query, "var", var, sizeof(var)) != ESP_OK) {
    return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "var missing");
  }
  if (!strcmp(var, "reset")) {
    cameraResetSettings();
    httpd_resp_sendstr(req, "OK, restarting");
    delay(200);
    ESP.restart();
  }
  httpd_query_key_value(query, "val", val, sizeof(val));
  if (!cameraApply(var, atoi(val), true)) {
    return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "setting rejected");
  }
  return handleStatus(req);
}

static esp_err_t handleNoContent(httpd_req_t *req) {
  httpd_resp_set_status(req, "204 No Content");
  return httpd_resp_send(req, nullptr, 0);
}

static char portalUrl[32] = "/";  // http://<tank AP address>/, set in webSetup()

// Any unknown URL goes to the page. Requests that arrived under some other
// name (phone captive-portal checks such as captive.apple.com) are sent to
// the tank's IP address, so the page, the video and the WebSockets never
// depend on that name resolving to the tank.
static esp_err_t handleNotFound(httpd_req_t *req, httpd_err_code_t) {
  char host[64] = "";
  httpd_req_get_hdr_value_str(req, "Host", host, sizeof(host));
  bool ownName = (host[0] >= '0' && host[0] <= '9') || strstr(host, ".local");
  httpd_resp_set_status(req, "302 Found");
  httpd_resp_set_hdr(req, "Location", ownName ? "/" : portalUrl);
  return httpd_resp_send(req, nullptr, 0);
}

static void webSetup() {
  snprintf(portalUrl, sizeof(portalUrl), "http://%s/", WiFi.softAPIP().toString().c_str());
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 80;
  // Page loads, /status polls and the drive WebSocket. When full, the least
  // recently used connection is dropped instead of refusing new ones.
  config.max_open_sockets = 8;
  config.max_uri_handlers = 12;  // the default of 8 would be full
  config.lru_purge_enable = true;
  config.stack_size = 8192;  // /mictest starts the I2S driver from this task
  if (httpd_start(&webServer, &config) != ESP_OK) {
    Serial.println("Web server failed to start");
    return;
  }

  const httpd_uri_t routes[] = {
    { .uri = "/", .method = HTTP_GET, .handler = handleIndex, .user_ctx = nullptr },
    { .uri = "/ws", .method = HTTP_GET, .handler = handleDrive, .user_ctx = nullptr, .is_websocket = true },
    { .uri = "/status", .method = HTTP_GET, .handler = handleStatus, .user_ctx = nullptr },
    { .uri = "/control", .method = HTTP_GET, .handler = handleControl, .user_ctx = nullptr },
    { .uri = "/favicon.ico", .method = HTTP_GET, .handler = handleNoContent, .user_ctx = nullptr },
  };
  for (const httpd_uri_t &r : routes) httpd_register_uri_handler(webServer, &r);
#if ENABLE_MIC
  const httpd_uri_t micRoutes[] = {
    { .uri = "/mictest", .method = HTTP_GET, .handler = handleMicTest, .user_ctx = nullptr },
    { .uri = "/mic.wav", .method = HTTP_GET, .handler = handleMicWav, .user_ctx = nullptr },
  };
  for (const httpd_uri_t &r : micRoutes) httpd_register_uri_handler(webServer, &r);
#endif
  httpd_register_err_handler(webServer, HTTPD_404_NOT_FOUND, handleNotFound);
}
