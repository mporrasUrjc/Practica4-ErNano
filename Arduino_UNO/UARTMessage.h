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

// Estructura que encapsula un evento para pasarlo por la cola de FreeRTOS (colaEventos) hasta TareaComunicaciones, donde CommunicationManager la serializa a JSON por UART
struct UARTMessage {
  Action action;
  unsigned long time;
  int distance;
  float value;
};

#endif