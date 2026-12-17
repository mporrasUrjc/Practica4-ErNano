// Guardas de inclusion: evitan que el compilador incluya este archivo mas de una vez
#ifndef COMMUNICATION_TASK_H
#define COMMUNICATION_TASK_H

#include <Arduino_FreeRTOS.h>
#include <string.h>
#include <task.h>
#include "Configuration.h"
#include "SharedState.h"
#include "CommunicationManager.h"

// Se reutiliza la instancia global de CommunicationManager declarada en Arduino_UNO.ino
extern CommunicationManager comm;

// Tarea 4: Comunicaciones UART y ping cada 4s (PRIORIDAD 2 - MEDIA)
// Al tener prioridad menor que Control, el seguimiento de linea siempre prevalece sobre la telemetria
static void CommunicationTask(void* parameters) {
  SharedState* state = (SharedState*) parameters;   // Recupera el puntero al estado compartido
  TickType_t lastWakeTime = xTaskGetTickCount();
  uint32_t lastHelloMs = 0;                         // Marca temporal del ultimo HELLO enviado
  uint32_t nextPingMs = PING_INTERVAL_MS;           // Proximo instante de envio de PING (4000, 8000, ...)
  char message[UART_BUFFER_SIZE];                   // Buffer local para recibir comandos desde el ESP32

  while (1) {
    RobotState robotState = state->robotState;

    // FASE A -> Se espera la señal READY del ESP32 antes de iniciar la vuelta
    if (robotState == WAITING_FOR_COMM) {
      // Se envia HELLO periodicamente por si el ESP32 ya estaba listo al arrancar el Arduino
      if (millis() - lastHelloMs >= HELLO_INTERVAL_MS) {
        comm.sendHello();
        lastHelloMs = millis();
      }

      // Al confirmar READY, se inicializa el cronometro y se habilita el estado de seguimiento
      if (comm.receiveMessage(message, sizeof(message))) {
        if (strcmp(message, "READY") == 0) {
          state->setStartLapMs(millis());
          state->obstacleStopRequested = false;

          state->robotState = FOLLOW_LINE;

          // Se emite START_LAP y el primer PING inicial al comenzar la vuelta
          UARTMessage startMessage = { START_LAP, 0, 0, 0.0f };
          comm.sendEvent(startMessage);

          UARTMessage pingMessage = { PING, (millis() - state->getStartLapMs()), 0, 0.0f };
          comm.sendEvent(pingMessage);

          nextPingMs = PING_INTERVAL_MS;
        }
      }
    }
    // FASE B -> Se vacia eventos de la cola FIFO y se emite el PING cada 4000 ms
    else {
      // Se extraen hasta 3 eventos pendientes de la cola sin bloquear (timeout 0)
      UARTMessage queuedMessage;
      for (uint8_t i = 0; i < 3; i++) {
        if (xQueueReceive(state->eventQueue, &queuedMessage, 0) != pdTRUE) {
          break;
        }
        comm.sendEvent(queuedMessage);
      }

      // Se relee el estado actual y se envia el PING cada 4 s solo mientras la vuelta siga en marcha
      robotState = state->robotState;
      if (robotState == FOLLOW_LINE || robotState == LINE_SEARCH) {
        unsigned long elapsedTime = millis() - state->getStartLapMs();
        if (elapsedTime >= nextPingMs) {
          UARTMessage pingMessage = { PING, elapsedTime, 0, 0.0f };
          comm.sendEvent(pingMessage);
          // Se suma sobre el hito teorico para evitar deriva temporal acumulada
          nextPingMs += PING_INTERVAL_MS;
        }
      }
    }

    // Se bloquea la tarea hasta el siguiente periodo exacto (~32 ms)
    xTaskDelayUntil(&lastWakeTime, COMMUNICATION_PERIOD_TICKS);
  }
}

#endif