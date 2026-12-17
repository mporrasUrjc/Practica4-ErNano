#ifndef COMMUNICATION_TASK_H
#define COMMUNICATION_TASK_H

#include <Arduino_FreeRTOS.h>
#include <string.h>
#include "Configuration.h"
#include "SharedState.h"
#include "CommunicationManager.h"

// Utilizamos extern para reutilizar la instancia de communication manager declarada en
// Arduino_UNO
extern CommunicationManager comm;

// Tarea 4: Comunicaciones UART y ping cada 4s (PRIORIDAD 2 - MEDIA)
// Al tener prioridad menor que Control, el seguimiento de linea siempre prevalece sobre los PING
static void CommunicationTask(void* parameters) {
  SharedState* state = (SharedState*) parameters; // Casteo de Void* a SharedState*
  TickType_t lastWakeTime = xTaskGetTickCount();
  uint32_t lastHelloMs = 0;                      // Marca temporal del ultimo HELLO enviado
  uint32_t nextPingMs = PING_INTERVAL_MS;     // Proximo hito de PING (4000, 8000, ...)

  while (1) {
    Serial.println("CommunicationTask ejecutandose");
    Serial.print("Estado: ");
    Serial.println(state->robotState);
    static bool test = false;
    // PRUEBA FORZADO DE CAMBIO DE ESTADO
    if (millis() > 5000 && !test) {
      state->robotState = FOLLOW_LINE;
      test = true;
    }

    RobotState robotState = state->robotState;
    
    // FASE A: Esperar READY del ESP32 antes de arrancar
    if (robotState == WAITING_FOR_COMM) {
      // Pregunta periodicamente por si el ESP32 ya estaba listo antes de arrancar el UNO
      if (millis() - lastHelloMs >= HELLO_INTERVAL_MS) {
        comm.sendHello();
        lastHelloMs = millis();
      }

      // Al confirmar READY, inicializa variables de vuelta y libera el estado de carrera
      char message[UART_BUFFER_SIZE];
      if (comm.receiveMessage(message, sizeof(message))) {
        if (strcmp(message, "READY") == 0) {
          // Actualizar las variables y estado compartidos
          state->setStartLapMs(millis());
          state->obstacleStopRequested = false;
          state->brakingZone = false;

          state->robotState = FOLLOW_LINE;
          // START_LAP y primer PING en t=0 inmediatamente
          UARTMessage startMessage = { START_LAP, 0, 0, 0.0f };
          comm.sendEvent(startMessage);

          UARTMessage pingMessage = { PING, 0, 0, 0.0f };
          comm.sendEvent(pingMessage);

          nextPingMs = PING_INTERVAL_MS;
        }

        
      }
    }
    // FASE B: Vaciar eventos de la cola y enviar PING cada 4000 ms
    else {
      // Vacia todos los eventos pendientes sin bloquear (timeout 0)
      UARTMessage message;
      while (xQueueReceive(state->eventQueue, &message, 0) == pdTRUE) {
        comm.sendEvent(message);
      }
      robotState = state->robotState;
      // Envia PING cada 4 s solo mientras la vuelta siga activa
      if (robotState == FOLLOW_LINE || robotState == LINE_SEARCH) {
        unsigned long elapsedTime = millis() - state->getStartLapMs();
        if (elapsedTime >= nextPingMs) {
          UARTMessage pingMessage = { PING, elapsedTime, 0, 0.0f };
          comm.sendEvent(pingMessage);
          // Incrementa sobre el hito teorico para evitar deriva acumulada
          nextPingMs += PING_INTERVAL_MS;
        }
      }
    }

    // Espera exactamente PERIODO_COMUNICACIONES_MS (30 ms) antes del siguiente ciclo
    xTaskDelayUntil(&lastWakeTime, COMMUNICATION_PERIOD_TICKS);
  }
}

#endif