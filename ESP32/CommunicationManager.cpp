#include "CommunicationManager.h"
#include "credenciales/Credentials.h"
#include <string.h>

#define WIFI_TIMEOUT 15000UL // Timeout de conexion WiFi (15 s)

CommunicationManager::CommunicationManager()
  : mqtt(&wifiClient, MQTT_SERVER, MQTT_PORT),
    publisher(&mqtt, MQTT_TOPIC) {
  rxIndex = 0;
  rxOverflow = false;
}

void CommunicationManager::beginSerial(unsigned long baudRate) {
  Serial.begin(baudRate); // Consola de depuracion USB

  // Buffer amplio (1024 B) para no perder mensajes seguidos mientras se publica por MQTT
  Serial2.setRxBufferSize(1024);
  Serial2.begin(baudRate, SERIAL_8N1, RXD2, TXD2); // UART hacia Arduino UNO

  rxIndex = 0;
  rxOverflow = false;
}

bool CommunicationManager::connectToWifi(ConnectionType type) {
  if (WiFi.status() == WL_CONNECTED) {
    return true;
  }

  WiFi.disconnect(true);
  delay(100);
  WiFi.mode(WIFI_STA);

  switch (type) {
    case PERSONAL:
      Serial.print(F("[WiFi] Conectando a red personal: "));
      Serial.println(WIFI_SSID);
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
      break;

    case EDUROAM:
      Serial.print(F("[WiFi] Conectando a: "));
      Serial.println(EDUROAM_SSID);
      WiFi.begin(
        EDUROAM_SSID,
        WPA2_AUTH_PEAP,
        EAP_IDENTITY,
        EAP_USERNAME,
        EAP_PASSWORD
      );
      break;
  }

  unsigned long startTime = millis();
  while (WiFi.status() != WL_CONNECTED) {
    if (millis() - startTime >= WIFI_TIMEOUT) {
      Serial.println(F("\n[WiFi] Timeout: no se pudo conectar"));
      return false;
    }
    Serial.print(F("."));
    delay(500);
  }

  Serial.println();
  Serial.print(F("[WiFi] Conectado! IP: "));
  Serial.println(WiFi.localIP());
  Serial.print(F("[WiFi] RSSI: "));
  Serial.println(WiFi.RSSI());
  return true;
}

bool CommunicationManager::connectToMQTT() {
  if (WiFi.status() != WL_CONNECTED) {
    return false;
  }

  if (mqtt.connected()) {
    return true;
  }

  Serial.print(F("[MQTT] Conectando a "));
  Serial.print(MQTT_SERVER);
  Serial.print(F(":"));
  Serial.println(MQTT_PORT);

  int8_t result = mqtt.connect();
  if (result != 0) {
    Serial.print(F("[MQTT] Error: "));
    Serial.println(mqtt.connectErrorString(result));
    mqtt.disconnect();
    return false;
  }

  Serial.println(F("[MQTT] Conectado correctamente"));
  return true;
}

bool CommunicationManager::ensureConnections(ConnectionType type) {
  if (WiFi.status() != WL_CONNECTED) {
    if (!connectToWifi(type)) {
      return false;
    }
  }
  if (!mqtt.connected()) {
    if (!connectToMQTT()) {
      return false;
    }
  }
  return true;
}

void CommunicationManager::sendReady() {
  Serial2.println(F("READY"));
  Serial.println(F("[UART->UNO] Enviado: READY"));
}

bool CommunicationManager::publishEvent(const char* message) {
  if (!mqtt.connected()) {
    return false;
  }
  return publisher.publish(message);
}

void CommunicationManager::keepAlive() {
  if (mqtt.connected()) {
    if (!mqtt.ping()) {
      Serial.println(F("[MQTT] Ping fallido, reconectando..."));
      mqtt.disconnect();
    }
  }
}

bool CommunicationManager::receiveEvent(char* message, size_t messageSize) {
  while (Serial2.available() > 0) {
    char c = (char)Serial2.read();

    if (c == '\r') {
      continue;
    }

    if (c == '\n') {
      if (rxOverflow) {
        rxIndex = 0;
        rxOverflow = false;
        return false;
      }

      if (rxIndex == 0) {
        continue;
      }

      if (rxIndex >= messageSize) {
        rxIndex = 0;
        return false;
      }

      memcpy(message, rxBuffer, rxIndex);
      message[rxIndex] = '\0';
      rxIndex = 0;
      return true;
    }

    if (rxOverflow) {
      continue;
    }

    if (rxIndex >= sizeof(rxBuffer) - 1) {
      rxOverflow = true;
      continue;
    }

    rxBuffer[rxIndex++] = c;
  }
  return false;
}