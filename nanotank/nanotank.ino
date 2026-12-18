/*
  Camera NanoTank: lean firmware for the XIAO ESP32S3 Sense tank.
  Version: see version.h (shown on the page under Camera settings).

  Only two jobs: stream the camera and drive the motors.
    Control page:  http://192.168.4.1/          (or http://<HOSTNAME>.local/)
    Video stream:  http://192.168.4.1:81/stream
    Drive:         WebSocket ws://192.168.4.1/ws, text "left,right", -255..255
    Sound:         http://192.168.4.1:82/pcm, raw 16-bit mono PCM (optional)

  Arduino IDE settings (Tools menu):
    Board: XIAO_ESP32S3    PSRAM: OPI PSRAM    Partition scheme: any
  Needs Arduino-ESP32 core 3.0 or newer. No extra libraries and no
  filesystem upload: the page is built into the firmware.
*/

// ---------- Settings ----------

// The tank's own WiFi network.
#define AP_SSID "NanoTank"
#define AP_PASSWORD "nanotank"  // change it: 8+ characters = WPA2; "" = open network
#define AP_CHANNEL 6    // 1-13; pick a quiet channel if the video stutters
#define HOSTNAME "xiaonanotank"

// Optional: also join your home WiFi. Leave "" to run the tank's network only.
// If this network cannot be reached at boot, the tank switches it off, so it
// never keeps scanning (scanning stalls the tank's own network).
#define HOME_SSID ""
#define HOME_PASSWORD ""

// Motors.
#define MOTOR_PWM_FREQ 5000
#define MOTOR_MIN_DUTY 70     // 0-255: lowest PWM that still moves the tank
#define LEFT_REVERSED false   // set true if that track runs the wrong way
#define RIGHT_REVERSED false
#define FAILSAFE_MS 500       // stop if no command arrives for this long

// Video.
#define STREAM_MAX_FPS 20     // leaves WiFi airtime for drive commands

// Sound from the Sense board's microphone. The page's Sound toggle starts
// off, and the microphone only runs while someone is listening.
// Set ENABLE_MIC to 0 to leave sound out of the firmware entirely.
#define ENABLE_MIC 1
#define MIC_SAMPLE_RATE 16000
#define MIC_GAIN 4            // digital boost; lower it if the sound clips

// Firmware updates over WiFi from Arduino IDE (Tools > Port > network port).
#define ENABLE_OTA 1
#define OTA_PASSWORD "nanotank"  // change it: needed to flash new firmware over WiFi

// ---------- End of settings ----------

#if ESP_ARDUINO_VERSION_MAJOR < 3
#error "This sketch needs Arduino-ESP32 core 3.0 or newer"
#endif

#include <WiFi.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#if ENABLE_OTA
#include <ArduinoOTA.h>
#endif
#include "version.h"
#include "motors.h"
#include "camera.h"
#include "mjpeg_stream.h"
#include "mic.h"
#include "web.h"

static DNSServer dnsServer;

static void wifiSetup() {
  WiFi.persistent(false);
  bool useHome = strlen(HOME_SSID) > 0;
  WiFi.mode(useHome ? WIFI_AP_STA : WIFI_AP);
  WiFi.softAP(AP_SSID, strlen(AP_PASSWORD) >= 8 ? AP_PASSWORD : nullptr, AP_CHANNEL, 0, 4);

  if (useHome) {
    WiFi.begin(HOME_SSID, HOME_PASSWORD);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) delay(100);
    if (WiFi.status() == WL_CONNECTED) {
      Serial.printf("Home WiFi IP: %s\n", WiFi.localIP().toString().c_str());
    } else {
      Serial.println("Home WiFi not found, running the tank network only");
      WiFi.disconnect(true);
      WiFi.mode(WIFI_AP);
    }
  }
  WiFi.setSleep(false);  // no power-save naps: they add latency to every packet

  // Answer every DNS name with the tank's address, so phones open the page
  // as a captive portal when they join.
  dnsServer.setErrorReplyCode(DNSReplyCode::NoError);
  dnsServer.start(53, "*", WiFi.softAPIP());
  Serial.printf("Tank WiFi \"%s\": http://%s/\n", AP_SSID, WiFi.softAPIP().toString().c_str());
}

void setup() {
  Serial.begin(115200);
  Serial.println("NanoTank firmware " FIRMWARE_VERSION);
  // Camera first, so its clock is set up before anything else touches LEDC.
  // The DRV8833's inputs have pull-downs, so the motors stay off meanwhile.
  if (!cameraSetup()) Serial.println("Running without camera");
  motorsSetup();
  wifiSetup();

#if ENABLE_OTA
  ArduinoOTA.setHostname(HOSTNAME);  // also starts mDNS: http://HOSTNAME.local
  if (strlen(OTA_PASSWORD)) ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.onStart([]() { motorsDrive(0, 0); });
  ArduinoOTA.begin();
#else
  MDNS.begin(HOSTNAME);
#endif
  MDNS.addService("http", "tcp", 80);

  webSetup();
  streamSetup();
#if ENABLE_MIC
  micSetup();
#endif
}

void loop() {
  dnsServer.processNextRequest();
#if ENABLE_OTA
  ArduinoOTA.handle();
#endif
  motorsFailsafe();
  delay(5);
}
