#ifndef SHARED_STATE_H
#define SHARED_STATE_H

#include <Arduino_FreeRTOS.h>
#include <queue.h>
#include "Configuration.h"
#include "UARTMessage.h"

// Estados del robot
// Controlan la maquina de estados compartida entre todas las tareas
enum RobotState : uint8_t {
  WAITING_FOR_COMM = 0,             // Esperando READY del ESP32 (WiFi + MQTT conectados)
  FOLLOW_LINE,                      // Siguiendo la linea con PD
  LINE_SEARCH,                      // Buscando la linea tras perderla
  STOPPING_OBSTACLE,                // Frenado: esperando asentamiento para medir distancia real en parado
  FINISHED_LAP                      // Obstaculo medido en parado: vuelta terminada
};

struct SharedState {
  RobotState robotState = WAITING_FOR_COMM;   // Estado actual de la maquina de estados del robot

  bool lineDetected = false;                  // True si algun sensor IR supera el umbral
  bool obstacleStopRequested = false;         // True cuando el ultrasonido confirma obstaculo <= STOP_DISTANCE_CM
  bool finalDistanceReady = false;            // True cuando UltrasonicTask termina de medir con el coche parado
  uint16_t obstacleDistance = 999;            // Ultima distancia confirmada al obstaculo en centimetros
  uint32_t startLapMs = 0;                    // Valor de millis() en el instante en que empezo START_LAP
  // Las variables booleanas y uint8_t se actualizan como atomicas, pero hay 2 que debemos proteger
  uint16_t getObstacleDistance() {
    uint16_t distance;
    taskENTER_CRITICAL(); // Entrada zona critica
    distance = obstacleDistance;
    taskEXIT_CRITICAL(); // Salida zona critica

    return distance;
  }

  void setObstacleDistance(uint16_t distance) {
    taskENTER_CRITICAL();
    obstacleDistance = distance;
    taskEXIT_CRITICAL();
  }

  uint32_t getStartLapMs() {
    uint32_t time;
    taskENTER_CRITICAL();
    time = startLapMs;
    taskEXIT_CRITICAL();

    return time;
  }

  void setStartLapMs(uint32_t time) {
    taskENTER_CRITICAL();
    startLapMs = time;
    taskEXIT_CRITICAL();
  }

  // Cola FIFO de FreeRTOS para pasar eventos a TareaComunicaciones (se crea en setup() de Arduino_UNO.ino)
  // Permite desacoplar el control rapido de linea del envio mas lento por UART
  QueueHandle_t eventQueue = NULL;
  void enqueueEvent(Action action, unsigned long time = 0, int distance = 0, float value = 0.0f) {
    if (eventQueue != NULL) {
      UARTMessage message;
      message.action = action;
      message.time = time;
      message.distance = distance;
      message.value = value;
      // Timeout corto (30 ms) para que el control de linea nunca quede bloqueado si la cola se llena
      xQueueSend(eventQueue, &message, 0);
    }
  }
};

#endif