#include "CommunicationManager.h"
#include "Credentials.h"
#include <WiFi.h>
#include <ArduinoJson.h>

#define WIFI_TIMEOUT 15000 // Timeout de la conexion

CommunicationManager::CommunicationManager() 
  : mqtt(&wifiClient, MQTT_SERVER, MQTT_PORT), publisher(&mqtt, MQTT_TOPIC) {
  
  rxIndex = 0;
  rxOverflow = false;
}
void CommunicationManager::beginSerial(unsigned long baudRate) {
  Serial.begin(baudRate); // Comunicacion por terminal y debug
  Serial2.begin(baudRate, SERIAL_8N1); // Comunicacion en serie con Arduino
  rxIndex = 0;
  rxOverflow = false;
}

bool CommunicationManager::connectToWifi(ConnectionType type) {
  switch(type) {
    case PERSONAL:
      Serial.print(F("Connecting to network: "));
      Serial.println(WIFI_SSID);

      WiFi.mode(WIFI_STA);
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
      break;
    case EDUROAM:

      Serial.print(F("Connecting to network: "));
      Serial.println(EDUROAM_SSID);

      WiFi.disconnect(true);
      WiFi.mode(WIFI_STA);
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
  while(WiFi.status() != WL_CONNECTED) {
    unsigned long currentTime = millis();
    if (currentTime - startTime >= WIFI_TIMEOUT) {
      Serial.println(F("WiFi Timeout: Couldn't connect to WiFi"));
      return false;
    }
    Serial.print(F("."));
    delay(1000);
  }

  Serial.println(F(""));
  Serial.println(F("Connected"));
  Serial.print(F("IP Address: "));
  Serial.println(WiFi.localIP());
  Serial.print(F("RSSI: "));
  Serial.println(WiFi.RSSI());

  return true;
}

bool CommunicationManager::connectToMQTT() {
  // Comprobar conexion WiFi
  if (WiFi.status() != WL_CONNECTED) {
    return false;
  }
  // Si ya estaba conectado no volver a conectar
  if (mqtt.connected()) {
    return true;
  }
  // Conectar 
  int8_t result = mqtt.connect();

  if (result != 0) {
    Serial.print("MQTT Error: ");
    Serial.println(mqtt.connectErrorString(result));

    mqtt.disconnect();
    return false;
  }

  Serial.println("MQTT Connected successfully");
  return true;
}

bool CommunicationManager::publishEvent(const char* message) {
  // Comprobar conexion MQTT
  if (!mqtt.connected()) {
    return false;
  }
  // Publicar mensaje JSON
  return publisher.publish(message);
}

bool CommunicationManager::receiveEvent(char* message, size_t messageSize) {
  while (Serial2.available() > 0) {
    char c = Serial2.read();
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
