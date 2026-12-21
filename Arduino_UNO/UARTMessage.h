// Guardas de inclusion: evitan que este archivo se incluya mas de una vez al compilar
#ifndef UART_MESSAGE_H
#define UART_MESSAGE_H

// Tipos de eventos soportados por el protocolo MQTT de la practica (campo "action" del JSON)
enum Action {
  START_LAP,
  END_LAP,
  OBSTACLE_DETECTED,
  PING,
  INIT_LINE_SEARCH,
  STOP_LINE_SEARCH,
  LINE_LOST,
  LINE_FOUND,
  VISIBLE_LINE
};

// Estructura que encapsula un evento para enviarlo por eventQueue hasta CommunicationTask, donde CommunicationManager la serializa a JSON por el puerto serie
struct UARTMessage {
  Action action;          // Tipo de evento a publicar
  unsigned long time;     // Tiempo en ms (usado en END_LAP y PING)
  int distance;           // Distancia al obstaculo en cm (usado en OBSTACLE_DETECTED)
  float value;            // Porcentaje de linea visible (usado en VISIBLE_LINE)
};

#endif