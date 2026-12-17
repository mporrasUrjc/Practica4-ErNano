#include "CommunicationManager.h"
#include <string.h>

#define READY_RETRY_MS 500UL      // Intervalo de reenvio de READY hasta recibir START_LAP (ms)
#define BAUD_RATE 9600            // Velocidad UART compartida con Serial2 y Arduino UNO
#define ACTIVE_NETWORK EDUROAM    // Cambiar entre EDUROAM (laboratorio) y PERSONAL (Hotspot/casa)

// Instancia del gestor UART/WiFi/MQTT y buffer de entrada para cada linea recibida
CommunicationManager comm;
char msgBuffer[256];

bool lapStarted = false;        // Pasa a true al recibir la trama START_LAP desde el UNO
unsigned long lastReadyMs = 0;  // Marca millis() del ultimo envio de READY

void setup() {
  // Se inicializa la consola USB y UART2 hacia el Arduino UNO a BAUD_RATE baudios
  comm.beginSerial(BAUD_RATE);
  delay(500);

  // Bloqueo hasta asegurar WiFi + MQTT conectados (EDUROAM o PERSONAL)
  while (!comm.connectToWifi(ACTIVE_NETWORK) || !comm.connectToMQTT()) {
    Serial.println("WIFI/MQTT ERROR");
    delay(1000);
  }

  // Se confirma al Arduino UNO que ya puede iniciar la vuelta
  comm.sendReady();
  lastReadyMs = millis();
}

void loop() {
  // Se reenvia READY periodicamente hasta recibir START_LAP del Arduino
  if (!lapStarted && (millis() - lastReadyMs >= READY_RETRY_MS)) {
    comm.sendReady();
    lastReadyMs = millis();
  }

  // Se procesan todas las lineas recibidas desde Arduino UNO por Serial2
  while (comm.receiveEvent(msgBuffer, sizeof(msgBuffer))) {
    Serial.print("[UART] Recibido: ");
    Serial.println(msgBuffer);

    // Si el Arduino UNO envia HELLO, se reinicia el estado de vuelta y se responde READY
    if (strcmp(msgBuffer, "HELLO") == 0) {
      lapStarted = false;
      comm.sendReady();
      lastReadyMs = millis();
      continue;
    }

    // Se descarta cualquier linea que no empiece por '{' para evitar publicar ruido UART en MQTT
    if (msgBuffer[0] != '{') {
      continue;
    }

    // Se detecta el inicio de vuelta para detener el reenvio periodico de READY
    if (strstr(msgBuffer, "\"action\":\"START_LAP\"") != NULL) {
      lapStarted = true;
    }

    // Se publica el evento MQTT en el topic configurado
    if (comm.publishEvent(msgBuffer)) {
      Serial.println("[MQTT] Evento publicado correctamente");
    } else {
      Serial.println("[MQTT] Error publicando evento");
    }
  }
}