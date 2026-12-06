// ==============================================================
//  LineFollower ESP8266 Tuner Bridge (Arduino IDE)
//  App: MrMech ESP Car Remote
//  Mode: Phone Wi-Fi -> ESP Hotspot (SoftAP) <-> STM32F411 USART1
//  Target SSID: ESP-CAR-01
//  TCP Port: 5000 | SoftAP IP: 192.168.4.1
//
//  Wiring (3.3 V logic):
//    ESP8266 TX (GPIO1) -> STM32 PA10 (USART1_RX)
//    ESP8266 RX (GPIO3) <- STM32 PA9  (USART1_TX)
//    ESP8266 GND        -- STM32 GND
// ==============================================================
#include <ESP8266WiFi.h>
#include <string.h>

// Wi-Fi hotspot
const char* AP_SSID = "LineFollower";
const char* AP_PASS = "12345678"; // Leave blank for open network, or use 8+ characters

// TCP Server on Port 5000
const uint16_t SERVER_PORT = 5000;
WiFiServer server(SERVER_PORT);
WiFiClient currentClient;

// Status LED (Active LOW on ESP8266)
const int LED_PIN = LED_BUILTIN;

// Watchdog: flag timeout to STM32 if no TCP packet arrives within 400 ms
unsigned long lastPacketTime = 0;
unsigned long lastFailsafeTime = 0;
const unsigned long TIMEOUT_MS = 400;
const unsigned long FAILSAFE_HEARTBEAT_MS = 200;

// UART bridge framing constants (must match App/Inc/esp_protocol.hpp)
const uint8_t FRAME_SOF0 = 0xAA;
const uint8_t FRAME_SOF1 = 0x55;
const uint8_t FLAG_CLIENT_CONNECTED = 0x01;
const uint8_t FLAG_WATCHDOG_TIMEOUT = 0x02;

// Telemetry line buffer (STM32 -> ESP8266 -> App screen)
char telemBuf[160];
size_t telemLen = 0;

uint8_t calcCrc8(const uint8_t* data, size_t len) {
  uint8_t crc = 0x00;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; ++b) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

void sendFrameToStm32(uint8_t flags, const uint8_t payload18[18]) {
  uint8_t frame[22];
  frame[0] = FRAME_SOF0;
  frame[1] = FRAME_SOF1;
  frame[2] = flags;
  memcpy(&frame[3], payload18, 18);
  frame[21] = calcCrc8(&frame[2], 19);
  Serial.write(frame, sizeof(frame));
}

void sendEmptyFailsafeFrame(bool connected, bool timedOut) {
  uint8_t zeroPayload[18];
  memset(zeroPayload, 0, sizeof(zeroPayload));
  uint8_t flags = 0;
  if (connected) flags |= FLAG_CLIENT_CONNECTED;
  if (timedOut)  flags |= FLAG_WATCHDOG_TIMEOUT;
  sendFrameToStm32(flags, zeroPayload);
}

void forwardStm32TelemetryToApp() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      telemBuf[telemLen] = '\0';
      if (telemLen > 0 && currentClient && currentClient.connected()) {
        currentClient.println(telemBuf);
      }
      telemLen = 0;
    } else if (telemLen < sizeof(telemBuf) - 1) {
      telemBuf[telemLen++] = c;
    }
  }
}

void setup() {
  // Serial is dedicated to the STM32 USART1 link (PA9/PA10) at 115200 8N1
  Serial.begin(115200);
  delay(200);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH); // Off (Active LOW)

  WiFi.mode(WIFI_AP);
  if (strlen(AP_PASS) >= 8) {
    WiFi.softAP(AP_SSID, AP_PASS);
  } else {
    WiFi.softAP(AP_SSID);
  }

  server.begin();
  server.setNoDelay(true);
}

void loop() {
  // 1. Accept incoming phone app TCP client
  if (server.hasClient()) {
    if (!currentClient || !currentClient.connected()) {
      if (currentClient) currentClient.stop();
      currentClient = server.available();
      currentClient.setNoDelay(true);
      currentClient.println("ESP READY -> STM32 USART1");
      digitalWrite(LED_PIN, LOW); // Solid ON when connected
      lastPacketTime = millis();
    } else {
      WiFiClient rejectClient = server.available();
      rejectClient.stop();
    }
  }

  // 2. Forward 18-byte app packets to STM32 inside 22-byte CRC frame
  const bool clientUp = (currentClient && currentClient.connected());
  if (clientUp) {
    while (currentClient.available() >= 18) {
      uint8_t buf[18];
      currentClient.read(buf, 18);
      lastPacketTime = millis();
      sendFrameToStm32(FLAG_CLIENT_CONNECTED, buf);
    }
  }

  // 3. Watchdog / disconnect heartbeat to STM32
  const unsigned long now = millis();
  if (!clientUp || (now - lastPacketTime > TIMEOUT_MS)) {
    if (now - lastFailsafeTime >= FAILSAFE_HEARTBEAT_MS) {
      lastFailsafeTime = now;
      sendEmptyFailsafeFrame(clientUp, clientUp);
    }
    if (!clientUp) {
      digitalWrite(LED_PIN, (now / 500) % 2);
    }
  }

  // 4. Forward ASCII status/PID telemetry lines from STM32 back to app screen
  forwardStm32TelemetryToApp();
}
