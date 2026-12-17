// PRACTICA 4 SETR - Pasarela Wifi + MQTT (AI Thinker ESP32-CAM)
// Equipo: ErNano | ID: 15 | Topic: /SETR/2026/15/
#include "CommunicationManager.h"
#include <string.h>

#define READY_RETRY_MS 500UL
// Cambiar entre EDUROAM (laboratorio) y PERSONAL (Hotspot/casa)

CommunicationManager comm;
char msgBuffer[256];

bool lapStarted = false;
unsigned long lastReadyMs = 0;

void setup() {
  comm.beginSerial(9600);
  delay(500);

  // Bloqueo hasta asegurar WiFi + MQTT conectados (requisito del guion)
  while(!comm.connectToWifi(EDUROAM)) {
    Serial.println("WIFI ERROR");
    delay(1000);
  }
  while(!comm.connectToMQTT()) {
    Serial.println("MQTT ERROR");
    delay(1000);
  }
  // Confirmar al Arduino UNO que ya puede iniciar la vuelta
  comm.sendReady();
  lastReadyMs = millis();
}

void loop() {

  // 2. Reenviar READY periodicamente hasta recibir START_LAP del Arduino
  if (!lapStarted && (millis() - lastReadyMs >= READY_RETRY_MS)) {
    comm.sendReady();
    lastReadyMs = millis();
  }

  // 3. Procesar todas las lineas recibidas desde Arduino UNO por Serial2
  while (comm.receiveEvent(msgBuffer, sizeof(msgBuffer))) {
    Serial.print("[UART] Recibido: ");
    Serial.println(msgBuffer);

    // Detectar inicio de vuelta
    if (strstr(msgBuffer, "\"action\":\"START_LAP\"") != NULL) {
        lapStarted = true;
    }

    if (strcmp(msgBuffer, "HELLO") == 0){
      continue;
    }

    // Publicar evento MQTT
    if (comm.publishEvent(msgBuffer)) {
        Serial.println("[MQTT] Evento publicado correctamente");
    } else {
        Serial.println("[MQTT] Error publicando evento");
    }
  }

}