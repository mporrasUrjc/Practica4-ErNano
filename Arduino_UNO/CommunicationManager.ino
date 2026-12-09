#include <ArduinoJson.h>
#include "UARTMessage.h"
#include "Credentials.h"
#include "CommunicationManager.h"

void sendEvent(UARTMessage message) {
  // Documento JSON para construir el mensaje
  JsonDocument doc;
  // Parametros configurados en credentials
  doc["team_name"] = TEAM_NAME;
  doc["id"] = TEAM_ID;
  // Resto del mensaje en relacion al evento
  switch (message.action) {
    case START_LAP:
      doc["action"] = "START_LAP";
      break;

    case END_LAP:
      doc["action"] = "END_LAP";
      doc["time"] = event.time;
      break;
    
    case OBSTACLE_DETECTED:
      doc["action"] = "OBSTACLE_DETECTED";
      doc["distance"] = event.distance;
      break;

    case LINE_LOST:
      doc["action"] = "LINE_LOST";
      break;

    case PING:
      doc["action"] = "PING";
      doc["time"] = event.time;
      break;

    case INIT_LINE_SEARCH:
      doc["action"] = "INIT_LINE_SEARCH";
      break;

    case STOP_LINE_SEARCH:
      doc["STOP_LINE_SEARCH"] = "STOP_LINE_SEARCH";
      break;

    case LINE_FOUND:
      doc["action"] = "LINE_FOUND";
      break;
    
    case VISIBLE_LINE:
      doc["action"] = "VISIBLE_LINE";
      doc["value"] = event.value;
      break;
  }

  serializeJson(doc, Serial);
  Seria.println();
}