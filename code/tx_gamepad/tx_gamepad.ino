// ============================================================================
//  tx_gamepad.ino  --  TRANSMITTER (ESP32-S3, two USB ports)
//  Logitech F310 (USB host) -> ESP-NOW -> robot (Waveshare Nano).
//
//  BOARD: "ESP32S3 Dev Module", USB CDC On Boot = DISABLED.
//    F310 (switch on 'D') -> native USB port.
//    Power + upload + Serial -> the UART/COM port.
//
//  Sends a small ControlPacket at 50 Hz. Broadcast, so no MAC setup needed;
//  both boards just have to be on the same WIFI_CHANNEL.
//
//  Controls:
//    Left stick : Y = drive (fwd/back), X = steer
//    RB (hold)  : turbo      LB (hold): precision/slow
//    LT press   : robot -> MANUAL mode   RT press: robot -> AUTO mode
// ============================================================================

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "EspUsbHost.h"

#define WIFI_CHANNEL    1
#define SEND_PERIOD_MS  20     // 50 Hz

// ---- F310 DirectInput report bytes ----
#define IDX_LX 0
#define IDX_LY 1
#define IDX_BTN 5
#define BTN_LB 0x01
#define BTN_RB 0x02
#define BTN_LT 0x04
#define BTN_RT 0x08

const int STICK_CENTER = 127;
const int STICK_DEADZONE = 14;

// ---- shared packet (must match the robot sketch exactly) ----
typedef struct __attribute__((packed)) {
  int16_t drive;   // -255..255  (+ = forward)
  int16_t turn;    // -255..255  (+ = right)
  uint8_t mode;    // 0 = manual, 1 = avoid
} ControlPacket;

ControlPacket pkt = {0, 0, 0};
uint8_t peer[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

EspUsbHost usb;
volatile uint8_t rep[8] = {127, 127, 127, 127, 8, 0, 8, 255};
volatile bool gpPresent = false;
uint8_t lastBtn = 0;
uint8_t mode = 0;                 // start in manual
uint32_t lastSend = 0, lastDbg = 0;

// Stick byte (0..255, center 127) -> -255..255 with deadzone.
int stickToSpeed(uint8_t v, bool invert) {
  int d = (int)v - STICK_CENTER;
  if (abs(d) < STICK_DEADZONE) return 0;
  int out = d * 255 / STICK_CENTER;
  if (invert) out = -out;
  return constrain(out, -255, 255);
}

void setup() {
  Serial.begin(115200);
  delay(400);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) { Serial.println("espnow init failed"); while (true) delay(1000); }
  esp_now_peer_info_t p = {};
  memcpy(p.peer_addr, peer, 6);
  p.channel = WIFI_CHANNEL; p.encrypt = false;
  esp_now_add_peer(&p);

  usb.onHIDInput([](const EspUsbHostHIDInput &in) {
    for (size_t i = 0; i < in.length && i < 8; i++) rep[i] = in.data[i];
  });
  usb.onDeviceConnected([](const EspUsbHostDeviceInfo &d) { gpPresent = true;  Serial.println("[GP] F310 connected"); });
  usb.onDeviceDisconnected([](const EspUsbHostDeviceInfo &d) { gpPresent = false; Serial.println("[GP] F310 GONE"); });
  usb.begin();
  esp_wifi_set_ps(WIFI_PS_NONE);   // keep radio awake so USB reports aren't starved

  Serial.println("[TX] Ready. LT=avoid, RT=manual. Left stick drives.");
}

void loop() {
  uint32_t now = millis();

  // ---- mode switch on trigger press edges ----
  uint8_t btn = rep[IDX_BTN];
  if ((btn & BTN_LT) && !(lastBtn & BTN_LT)) mode = 0;  // LT -> manual
  if ((btn & BTN_RT) && !(lastBtn & BTN_RT)) mode = 1;  // RT -> auto
  lastBtn = btn;

  // ---- sticks -> drive/turn ----
  int drive = stickToSpeed(rep[IDX_LY], true);   // up = forward
  int turn  = stickToSpeed(rep[IDX_LX], false);  // right = +

  float scale = 0.65;
  if (btn & BTN_RB) scale = 1.0;
  else if (btn & BTN_LB) scale = 0.35;

  // If the controller is unplugged, force a stop command.
  if (!gpPresent) { drive = 0; turn = 0; }

  pkt.drive = (int16_t)(drive * scale);
  pkt.turn  = (int16_t)(turn * scale);
  pkt.mode  = mode;

  if (now - lastSend >= SEND_PERIOD_MS) {
    lastSend = now;
    esp_now_send(peer, (uint8_t*)&pkt, sizeof(pkt));
  }

  if (now - lastDbg >= 200) {
    lastDbg = now;
    Serial.printf("%s mode=%s drive=%4d turn=%4d raw[%3u %3u b=%3u]\n",
                  gpPresent ? "GP" : "--", mode ? "AVOID" : "MANUAL",
                  pkt.drive, pkt.turn, rep[IDX_LX], rep[IDX_LY], btn);
  }
  delay(1);
}
