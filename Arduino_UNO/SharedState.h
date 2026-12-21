// Guardas de inclusion: evitan que el compilador incluya este archivo mas de una vez
#ifndef SHARED_STATE_H
#define SHARED_STATE_H

#include <Arduino_FreeRTOS.h>
#include <queue.h>
#include "Configuration.h"
#include "UARTMessage.h"

// Maquina de estados compartida entre todas las tareas del robot
enum RobotState : uint8_t {
  WAITING_FOR_COMM = 0,   // Esperando READY del ESP32 (WiFi + MQTT conectados)
  FOLLOW_LINE,            // Siguiendo la linea mediante el controlador PD
  LINE_SEARCH,            // Buscando la linea tras perderla
  STOPPING_OBSTACLE,      // Frenado: esperando asentamiento para medir la distancia real en reposo
  FINISHED_LAP            // Obstaculo medido en parado: vuelta terminada
};

// Estructura con el estado global y la cola de eventos compartidos entre las tareas
struct SharedState {
  RobotState robotState = WAITING_FOR_COMM;   // Estado actual de la maquina de estados
  bool lineDetected = false;                  // True si algun sensor IR supera el umbral
  bool obstacleStopRequested = false;         // True cuando UltrasonicTask confirma obstaculo <= STOP_DISTANCE_CM
  bool finalDistanceReady = false;            // True cuando UltrasonicTask completa la medicion en reposo
  uint16_t obstacleDistance = US_NO_ECHO_CM;  // Ultima distancia confirmada al obstaculo en cm
  uint32_t startLapMs = 0;                    // Marca millis() del inicio de la vuelta (START_LAP)

  // Accesores protegidos con seccion critica para lecturas/escrituras atomicas de tipos multibyte en AVR
  uint16_t getObstacleDistance() {
    uint16_t distance;
    taskENTER_CRITICAL();
    distance = obstacleDistance;
    taskEXIT_CRITICAL();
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

  // Cola FIFO de FreeRTOS para desacoplar la generacion de eventos del envio por UART en CommunicationTask
  QueueHandle_t eventQueue = NULL;

  // Se encola un evento UARTMessage sin bloquear (timeout 0) para no frenar la tarea de control
  void enqueueEvent(Action action, unsigned long time = 0, int distance = 0, float value = 0.0f) {
    if (eventQueue != NULL) {
      UARTMessage message;
      message.action = action;
      message.time = time;
      message.distance = distance;
      message.value = value;
      xQueueSend(eventQueue, &message, 0);
    }
  }
};

#endif