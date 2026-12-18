#pragma once
#include <Arduino.h>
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

// Sound WebSocket: the handshake registers the listener; mic.h does the sending.
static esp_err_t handleAudio(httpd_req_t *req) {
#if ENABLE_MIC
  if (req->method == HTTP_GET) {
    micListen(req->handle, httpd_req_to_sockfd(req));
    return ESP_OK;
  }
#endif
  if (req->method == HTTP_GET) return ESP_OK;
  uint8_t buf[16];  // nothing is expected from the page; read and drop
  httpd_ws_frame_t frame = {};
  frame.payload = buf;
  return httpd_ws_recv_frame(req, &frame, sizeof(buf));
}

static esp_err_t handleStatus(httpd_req_t *req) {
  char json[704];
  size_t n = cameraStatusJson(json, sizeof(json) - 64);
  // Add the firmware version, and whether sound is built in (its sample rate).
  if (n > 0 && n < sizeof(json) - 64 && json[n - 1] == '}') {
    snprintf(json + n - 1, 64, ",\"mic\":%d,\"version\":\"%s\"}", ENABLE_MIC ? MIC_SAMPLE_RATE : 0, FIRMWARE_VERSION);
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

// Any unknown URL (phone captive-portal checks included) goes to the page.
static esp_err_t handleNotFound(httpd_req_t *req, httpd_err_code_t) {
  httpd_resp_set_status(req, "302 Found");
  httpd_resp_set_hdr(req, "Location", "/");
  return httpd_resp_send(req, nullptr, 0);
}

static void webSetup() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 80;
  config.max_open_sockets = 6;
  config.lru_purge_enable = true;  // drop stale phone connections instead of refusing new ones
  config.stack_size = 6144;
  if (httpd_start(&webServer, &config) != ESP_OK) {
    Serial.println("Web server failed to start");
    return;
  }

  const httpd_uri_t routes[] = {
    { .uri = "/", .method = HTTP_GET, .handler = handleIndex, .user_ctx = nullptr },
    { .uri = "/ws", .method = HTTP_GET, .handler = handleDrive, .user_ctx = nullptr, .is_websocket = true },
    { .uri = "/audio", .method = HTTP_GET, .handler = handleAudio, .user_ctx = nullptr, .is_websocket = true },
    { .uri = "/status", .method = HTTP_GET, .handler = handleStatus, .user_ctx = nullptr },
    { .uri = "/control", .method = HTTP_GET, .handler = handleControl, .user_ctx = nullptr },
    { .uri = "/favicon.ico", .method = HTTP_GET, .handler = handleNoContent, .user_ctx = nullptr },
  };
  for (const httpd_uri_t &r : routes) httpd_register_uri_handler(webServer, &r);
  httpd_register_err_handler(webServer, HTTPD_404_NOT_FOUND, handleNotFound);
}
