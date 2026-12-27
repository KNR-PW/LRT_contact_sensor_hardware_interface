#include <WiFi.h>
#include <WiFiUdp.h>
#include <driver/adc.h>
#include <esp_err.h>

#include "config.h"

constexpr uint16_t ROS_PORT = 5005;
constexpr uint16_t DIAG_PORT = 5006;

constexpr int CONTACT_MIN_ADC = 125;
constexpr int SAMPLE_INTERVAL = 50;

WiFiUDP udp;

uint32_t lastSample = 0;
uint32_t lastAck = 0;
uint32_t lastRetry = 0;
uint32_t seq = 0;

bool gotAck = false;
bool udpStarted = false;

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("Start czujnika");

  pinMode(D3, INPUT);

  esp_err_t status = adc2_config_channel_atten(
    ADC2_CHANNEL_0,
    ADC_ATTEN_DB_12
  );

  if (status != ESP_OK) {
    while (true) {
      Serial.printf(
        "Blad konfiguracji ADC: %s\n",
        esp_err_to_name(status)
      );
      delay(1000);
    }
  }

  Serial.println("ADC skonfigurowany");

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(SSID, PASSWORD);

  Serial.println("Laczenie z WiFi...");
}

void loop() {

  delay(2);

  uint32_t now = millis();

  bool wifiConnected =
    WiFi.status() == WL_CONNECTED;

  if (!wifiConnected) {

    if (udpStarted) {
      udp.stop();
      udpStarted = false;
      gotAck = false;
    }

    if (now - lastRetry >= 15000) {
      lastRetry = now;
      WiFi.reconnect();
    }

  } else if (!udpStarted) {

    udpStarted = udp.begin(6000 + SENSOR_ID);

    if (udpStarted) {
      WiFi.setSleep(false);

      Serial.println("Polaczono z WiFi!");

      Serial.print("IP ESP32: ");
      Serial.println(WiFi.localIP());

      Serial.print("IP komputera: ");
      Serial.println(PC_IP);
    }
  }

  if (udpStarted) {

    int packetSize = udp.parsePacket();

    if (packetSize > 0) {

      uint8_t ack[2];

      if (packetSize == 2 &&
          udp.remoteIP() == PC_IP &&
          udp.remotePort() == ROS_PORT &&
          udp.read(ack, 2) == 2) {

        uint16_t ackID =
          ack[0] | (ack[1] << 8);

        if (ackID == SENSOR_ID) {
          gotAck = true;
          lastAck = now;
        }
      }

      udp.clear();
    }
  }

  if (now - lastSample < SAMPLE_INTERVAL) {
    return;
  }

  lastSample = now;
  seq++;

  int adc = -1;

  esp_err_t result = adc2_get_raw(
    ADC2_CHANNEL_0,
    ADC_WIDTH_BIT_12,
    &adc
  );

  if (result != ESP_OK || adc < 0 || adc > 4095) {

    Serial.printf(
      "BLAD ADC: %s\n",
      esp_err_to_name(result)
    );

    return;
  }

  uint8_t contact =
    (adc >= CONTACT_MIN_ADC) ? 1 : 0;

  bool ackRecent =
    gotAck && (now - lastAck < 1000);

  if (udpStarted) {

    uint8_t packet[3];

    packet[0] = SENSOR_ID & 0xFF;
    packet[1] = (SENSOR_ID >> 8) & 0xFF;
    packet[2] = contact;

    if (udp.beginPacket(PC_IP, ROS_PORT)) {
      udp.write(packet, sizeof(packet));
      udp.endPacket();
    }

    if (udp.beginPacket(PC_IP, DIAG_PORT)) {

      udp.printf(
        "LRT1,%u,%lu,%lu,%d,%u,%u",
        (unsigned)SENSOR_ID,
        (unsigned long)seq,
        (unsigned long)now,
        adc,
        (unsigned)contact,
        (unsigned)ackRecent
      );

      udp.endPacket();
    }
  }

  if (seq % 5 == 0) {

    Serial.printf(
      "ID=%u ADC=%d CONTACT=%u WiFi=%s ACK=%s\n",
      (unsigned)SENSOR_ID,
      adc,
      (unsigned)contact,
      wifiConnected ? "OK" : "BRAK",
      ackRecent ? "OK" : "BRAK"
    );
  }
}