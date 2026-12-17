#include "CommunicationManager.h"
#include "Credentials.h"
#include <string.h>

#define WIFI_TIMEOUT 15000UL    // Timeout de conexion WiFi (15 s)

// Constructor: enlaza el cliente MQTT con wifiClient y define el topic de publicacion
CommunicationManager::CommunicationManager()
  : mqtt(&wifiClient, MQTT_SERVER, MQTT_PORT),
    publisher(&mqtt, MQTT_TOPIC) {
  rxIndex = 0;
  rxOverflow = false;
}

// Se inicializa la consola USB (Serial) y la UART hacia el Arduino UNO (Serial2)
void CommunicationManager::beginSerial(unsigned long baudRate) {
  Serial.begin(baudRate);   // Consola de depuracion USB

  // Se configura UART2 en formato 8N1 usando los GPIO definidos en CommunicationManager.h
  Serial2.begin(baudRate, SERIAL_8N1, RXD2, TXD2);  // UART hacia Arduino UNO
  // Se solicita un buffer RX amplio (1024 B)
  Serial2.setRxBufferSize(1024);

  rxIndex = 0;
  rxOverflow = false;
}

// Conexion a la red WiFi seleccionada (PERSONAL o EDUROAM) con limite de tiempo WIFI_TIMEOUT
bool CommunicationManager::connectToWifi(ConnectionType type) {
  if (WiFi.status() == WL_CONNECTED) {
    return true;
  }

  // Se limpia cualquier sesion previa y se activa el modo estacion (cliente WiFi)
  WiFi.disconnect(true);
  delay(100);
  WiFi.mode(WIFI_STA);

  // Se selecciona el metodo de autenticacion segun el tipo de red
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

  // Espera activa hasta conectar o agotar WIFI_TIMEOUT (protegida contra desbordamiento de millis)
  unsigned long startTime = millis();
  while (WiFi.status() != WL_CONNECTED) {
    if (millis() - startTime >= WIFI_TIMEOUT) {
      Serial.println(F("\n[WiFi] Timeout: no se pudo conectar"));
      return false;
    }
    Serial.print(F("."));
    delay(500);
  }

  // Se muestran los datos de diagnostico de la conexion obtenida
  Serial.println();
  Serial.print(F("[WiFi] Conectado! IP: "));
  Serial.println(WiFi.localIP());
  Serial.print(F("[WiFi] RSSI: "));
  Serial.println(WiFi.RSSI());
  return true;
}

// Se establece la sesion con el broker MQTT configurado en Credentials.h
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

  // mqtt.connect() devuelve 0 cuando la conexion tiene exito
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

// Se envia la señal READY al Arduino UNO por Serial2 y se deja traza por USB
void CommunicationManager::sendReady() {
  Serial2.println(F("READY"));
  Serial.println(F("[UART->UNO] Enviado: READY"));
}

// Se publica la cadena recibida en el topic MQTT si la sesion sigue activa
bool CommunicationManager::publishEvent(const char* message) {
  if (!mqtt.connected()) {
    return false;
  }
  return publisher.publish(message);
}

// Se lee de forma no bloqueante los bytes de Serial2 hasta completar una linea terminada en '\n'
// Se devuelve true y se copia la linea en 'message' (terminada en '\0') cuando es valida
bool CommunicationManager::receiveEvent(char* message, size_t messageSize) {
  while (Serial2.available() > 0) {
    char c = (char)Serial2.read();

    // Se ignoran los retornos de carro ('\r')
    if (c == '\r') {
      continue;
    }

    // Fin de linea -> Se valida el estado acumulado en rxBuffer
    if (c == '\n') {
      // Se descarta toda la linea si se excedio el buffer interno
      if (rxOverflow) {
        rxIndex = 0;
        rxOverflow = false;
        return false;
      }

      // Se ignoran las lineas vacias
      if (rxIndex == 0) {
        continue;
      }

      // Se evita escribir fuera del buffer de salida proporcionado por el llamador
      if (rxIndex >= messageSize) {
        rxIndex = 0;
        return false;
      }

      // Se copia la cadena util, se añade el terminador nulo y se reinicia el indice
      memcpy(message, rxBuffer, rxIndex);
      message[rxIndex] = '\0';
      rxIndex = 0;
      return true;
    }

    // Si la linea actual ya desbordo, se consumen caracteres hasta el proximo '\n'
    if (rxOverflow) {
      continue;
    }

    // Se reserva el ultimo byte de rxBuffer para el terminador '\0'
    if (rxIndex >= sizeof(rxBuffer) - 1) {
      rxOverflow = true;
      continue;
    }

    rxBuffer[rxIndex++] = c;
  }
  return false;
}