#ifndef LINE_CONTROL_TASK_H
#define LINE_CONTROL_TASK_H

#include <Arduino_FreeRTOS.h>
#include <math.h>
#include <task.h>

#include "Configuration.h"
#include "SharedState.h"
#include "Motors.h"
#include "IRSensors.h"

// Tarea 1: Controlador PD y busqueda (PRIORIDAD ALTA)
// Periodo de ~32 ms: controla motores, estadisticas de linea y parada final
static void LineControlTask(void* parameters) {
  SharedState* state = (SharedState*) parameters;
  TickType_t lastWakeTime = xTaskGetTickCount();

  // Variables locales persistentes del PD, estadisticas y busqueda de linea
  float lastError = 0.0f;               // Error del ciclo previo para calcular la derivada
  int8_t lastDirection = 1;             // -1 izquierda, +1 derecha
  uint8_t lineLostCounter = 0;          // Lecturas seguidas sin linea (filtro anti-ruido)
  bool lostLineSent = false;            // Garantiza LINE_FOUND solo tras LINE_LOST
  uint32_t searchStartTimeMs = 0;       // Instante millis() en que comenzo la busqueda
  uint32_t totalSamples = 0;            // Total de lecturas IR realizadas durante la vuelta
  uint32_t visibleSamples = 0;          // Lecturas IR con linea detectada (para VISIBLE_LINE)
  unsigned long stopElapsedTimeMs = 0;  // Tiempo de vuelta congelado al frenar

  while (1) {
    // Lee siempre los 3 sensores IR para mantener actualizado el LED en todo momento
    IRReading irReading = readIRSensors();
    state->lineDetected = irReading.onLine;

    RobotState robotState = state->robotState;

    // Reinicia contadores en espera y acumula estadisticas solo durante la vuelta activa
    if (robotState == WAITING_FOR_COMM) {
      totalSamples = 0;
      visibleSamples = 0;
      lastError = 0.0f;
      state->finalDistanceReady = false;
    } else if (robotState == FOLLOW_LINE || robotState == LINE_SEARCH) {
      totalSamples++;
      if (irReading.onLine) {
        visibleSamples++;
      }
    }

    // Fase 1 de parada: frena y congela el tiempo antes de medir la distancia real en reposo
    if (state->obstacleStopRequested && (robotState == FOLLOW_LINE || robotState == LINE_SEARCH)) {
      stopMotorsImmediately();
      stopElapsedTimeMs = millis() - state->getStartLapMs();

      // Cambia a STOPPING_OBSTACLE: detiene los PING y habilita la medicion final en UltrasonicTask
      state->finalDistanceReady = false;
      state->robotState = STOPPING_OBSTACLE;
      lastWakeTime = xTaskGetTickCount();
    } else {
      switch (robotState) {
        case WAITING_FOR_COMM:
        case FINISHED_LAP:
          stopMotors();
          break;

        case STOPPING_OBSTACLE:
          // Mantiene los motores apagados hasta recibir la distancia medida en reposo
          stopMotors();
          if (state->finalDistanceReady) {
            float visiblePercentage = 0.0f;
            if (totalSamples > 0) {
              visiblePercentage = ((float)visibleSamples * 100.0f) / (float)totalSamples;
            }

            state->robotState = FINISHED_LAP;
            state->enqueueEvent(OBSTACLE_DETECTED, 0, (int)state->getObstacleDistance(), 0.0f);
            state->enqueueEvent(END_LAP, stopElapsedTimeMs, 0, 0.0f);
            state->enqueueEvent(VISIBLE_LINE, 0, 0, visiblePercentage);
          }
          break;

        case FOLLOW_LINE:
          if (irReading.onLine) {
            lineLostCounter = 0;

            // Recuerda hacia que lado estaba la linea por si se sale en la curva
            if (irReading.error < -0.15f)      lastDirection = -1;
            else if (irReading.error > 0.15f)  lastDirection = 1;

            // PD discreto directo sobre periodo constante
            float error = irReading.error;
            float correction = (PD_KP * error) + (PD_KD * (error - lastError));
            lastError = error;

            // Velocidad base adaptativa: lenta cerca del obstaculo, maxima en recta, reducida en curva
            int baseSpeed = (int)(MAX_STRAIGHT_SPEED - (CURVE_BRAKING_GAIN * fabs(error)));
            baseSpeed = constrain(baseSpeed, MIN_CURVE_SPEED, MAX_STRAIGHT_SPEED);

            // Direccion diferencial: si error > 0 (linea a la derecha), acelera izq y frena der
            enableMotors();
            setMotorsSpeed(baseSpeed + (int)correction, baseSpeed - (int)correction);
          } else {
            lineLostCounter++;
            if (lineLostCounter >= LINE_LOST_SAMPLES) {
              lineLostCounter = 0;
              searchStartTimeMs = millis();
              lostLineSent = true;

              state->robotState = LINE_SEARCH;
              state->enqueueEvent(LINE_LOST);
              state->enqueueEvent(INIT_LINE_SEARCH);
            }
          }
          break;

        case LINE_SEARCH:
          if (irReading.onLine) {
            // Linea recuperada: iguala lastError para evitar golpe derivativo al reenganchar
            lastError = irReading.error;
            lineLostCounter = 0;

            state->robotState = FOLLOW_LINE;
            state->enqueueEvent(STOP_LINE_SEARCH);

            if (lostLineSent) {
              state->enqueueEvent(LINE_FOUND);
              lostLineSent = false;
            }
          } else {
            uint32_t searchTimeMs = millis() - searchStartTimeMs;
            if (searchTimeMs >= MAX_SEARCH_TIME_MS) {
              stopMotors();
            } else {
              int8_t direction = (searchTimeMs < DIRECTION_CHANGE_TIME_MS) ? lastDirection : -lastDirection;
              enableMotors();
              if (direction < 0) {
                setMotorsSpeed(SEARCH_REVERSE_SPEED, SEARCH_FAST_SPEED);
              } else {
                setMotorsSpeed(SEARCH_FAST_SPEED, SEARCH_REVERSE_SPEED);
              }
            }
          }
          break;
      }
    }

    // Bloquea la tarea hasta el siguiente periodo exacto, cediendo CPU al planificador
    xTaskDelayUntil(&lastWakeTime, CONTROL_PERIOD_TICKS);
  }
}

#endif