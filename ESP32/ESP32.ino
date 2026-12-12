// PRACTICA 4 SETR - Pasarela Wifi + MQTT (AI Thinker ESP32-CAM)
// Equipo: ErNano | ID: 15 | Topic: /SETR/2026/15/

#include "CommunicationManager.h"
#include <string.h>

// Cambiar entre EDUROAM (laboratorio) y PERSONAL (Hotspot/casa)
#define ACTIVE_NETWORK EDUROAM

#define READY_RETRY_MS 500UL
#define KEEPALIVE_MS   15000UL

CommunicationManager comm;
char msgBuffer[256];

bool lapStarted = false;
unsigned long lastReadyMs = 0;
unsigned long lastKeepAliveMs = 0;

void setup() {
  comm.beginSerial(9600);
  delay(500);

  // Bloqueo hasta asegurar WiFi + MQTT conectados (requisito del guion)
  while (!comm.ensureConnections(ACTIVE_NETWORK)) {
    Serial.println(F("[SYS] Reintentando conexion WiFi/MQTT en 2 s..."));
    delay(2000);
  }

  // Confirmar al Arduino UNO que ya puede iniciar la vuelta
  comm.sendReady();
  lastReadyMs = millis();
  lastKeepAliveMs = millis();
}

void loop() {
  // 1. Mantener vivas las conexiones WiFi y MQTT
  if (!comm.ensureConnections(ACTIVE_NETWORK)) {
    delay(500);
    return;
  }

  // 2. Reenviar READY periodicamente hasta recibir START_LAP del Arduino
  if (!lapStarted && (millis() - lastReadyMs >= READY_RETRY_MS)) {
    comm.sendReady();
    lastReadyMs = millis();
  }

  // 3. Procesar todas las lineas recibidas desde Arduino UNO por Serial2
  while (comm.receiveEvent(msgBuffer, sizeof(msgBuffer))) {
    Serial.print(F("[UNO->ESP] "));
    Serial.println(msgBuffer);

    // Si el Arduino pregunta HELLO, confirmar READY inmediatamente
    if (strcmp(msgBuffer, "HELLO") == 0) {
      comm.sendReady();
      continue;
    }

    // Publicar unicamente tramas JSON validas (empiezan por '{')
    if (msgBuffer[0] == '{') {
      if (strstr(msgBuffer, "START_LAP") != NULL) {
        lapStarted = true;
      }

      if (!comm.publishEvent(msgBuffer)) {
        Serial.println(F("[MQTT] Error publicando, reconectando y reintentando..."));
        if (comm.ensureConnections(ACTIVE_NETWORK)) {
          comm.publishEvent(msgBuffer);
        }
      } else {
        Serial.println(F("[MQTT] Publicado OK"));
      }
    }
  }

  // 4. Keep-alive periodico con el broker MQTT cada 15 s
  if (millis() - lastKeepAliveMs >= KEEPALIVE_MS) {
    comm.keepAlive();
    lastKeepAliveMs = millis();
  }
}