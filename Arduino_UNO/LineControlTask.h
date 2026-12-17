// Guardas de inclusion: evitan que el compilador incluya este archivo mas de una vez
#ifndef LINE_CONTROL_TASK_H
#define LINE_CONTROL_TASK_H

#include <Arduino_FreeRTOS.h>
#include <math.h>
#include <task.h>

#include "Configuration.h"
#include "SharedState.h"
#include "Motors.h"
#include "IRSensors.h"

// Tarea 1: Controlador PD y busqueda de línea y gestion de parada (PRIORIDAD 4 - ALTA)
// Periodo de ~32 ms: actualiza motores, estadisticas de linea visible y secuencia de fin de vuelta
static void LineControlTask(void* parameters) {
  SharedState* state = (SharedState*) parameters;
  TickType_t lastWakeTime = xTaskGetTickCount();

  // Variables locales persistentes del controlador PD, estadisticas y busqueda de linea
  float lastError = 0.0f;               // Error del ciclo previo para calcular la derivada
  int8_t lastDirection = 1;             // Ultimo lado donde se vio la linea (-1 izq, +1 der)
  uint8_t lineLostCounter = 0;          // Lecturas seguidas sin linea (filtro anti-ruido)
  bool lostLineSent = false;            // Garantiza enviar LINE_FOUND solo tras LINE_LOST
  uint32_t searchStartTimeMs = 0;       // Instante millis() de inicio de la busqueda
  uint32_t totalSamples = 0;            // Total de lecturas IR realizadas durante la vuelta
  uint32_t visibleSamples = 0;          // Lecturas IR con la linea detectada (para VISIBLE_LINE)
  unsigned long stopElapsedTimeMs = 0;  // Tiempo de vuelta congelado al frenar

  while (1) {
    // Lee los 3 sensores IR en cada ciclo para mantener actualizado el indicador LED
    IRReading irReading = readIRSensors();
    state->lineDetected = irReading.onLine;

    RobotState robotState = state->robotState;

    // Reinicia estadisticas en espera y acumula lecturas solo durante la vuelta activa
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

    // Fase 1 de parada -> se frena y se congela el tiempo antes de medir la distancia real en reposo
    if (state->obstacleStopRequested && (robotState == FOLLOW_LINE || robotState == LINE_SEARCH)) {
      stopMotorsImmediately();
      stopElapsedTimeMs = millis() - state->getStartLapMs();

      // Cambia a STOPPING_OBSTACLE para detener los PING y habilitar la medicion final en UltrasonicTask
      state->finalDistanceReady = false;
      state->robotState = STOPPING_OBSTACLE;
      lastWakeTime = xTaskGetTickCount();
    } else {
      // Maquina de estados de control de movimiento
      switch (robotState) {
        case WAITING_FOR_COMM:
        case FINISHED_LAP:
          // Se mantienen los motores deshabilitados antes de empezar la vuelta y al concluirla 
          stopMotors();
          break;

        case STOPPING_OBSTACLE:
          // Se espera con los motores apagados hasta recibir la distancia medida en reposo
          stopMotors();
          if (state->finalDistanceReady) {
            float visiblePercentage = 0.0f;
            if (totalSamples > 0) {
              visiblePercentage = ((float)visibleSamples * 100.0f) / (float)totalSamples;
            }

            // Se finaliza la vuelta y se encolan los 3 eventos de cierre para CommunicationTask
            state->robotState = FINISHED_LAP;
            state->enqueueEvent(OBSTACLE_DETECTED, 0, (int)state->getObstacleDistance(), 0.0f);
            state->enqueueEvent(END_LAP, stopElapsedTimeMs, 0, 0.0f);
            state->enqueueEvent(VISIBLE_LINE, 0, 0, visiblePercentage);
          }
          break;

        case FOLLOW_LINE:
          if (irReading.onLine) {
            lineLostCounter = 0;

            // Se guarda hacia que lado se desplaza la linea por si se pierde en una curva cerrada
            if (irReading.error < -0.15f)      lastDirection = -1;
            else if (irReading.error > 0.15f)  lastDirection = 1;

            // Controlador PD discreto sobre periodo constante (dt absorbido en PD_KD)
            float error = irReading.error;
            float correction = (PD_KP * error) + (PD_KD * (error - lastError));
            lastError = error;

            // Velocidad base adaptativa -> maxima en recta y reducida proporcionalmente en curva
            int baseSpeed = (int)(MAX_STRAIGHT_SPEED - (CURVE_BRAKING_GAIN * fabs(error)));
            baseSpeed = constrain(baseSpeed, MIN_CURVE_SPEED, MAX_STRAIGHT_SPEED);

            // Direccion diferencial -> si error > 0 (linea a la derecha), acelera izq y frena der
            enableMotors();
            setMotorsSpeed(baseSpeed + (int)correction, baseSpeed - (int)correction);
          } else {
            // Se exigen varias muestras seguidas sin linea antes de entrar en busqueda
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
            // Linea recuperada: iguala lastError para evitar un salto derivativo al reenganchar
            lastError = irReading.error;
            lineLostCounter = 0;

            state->robotState = FOLLOW_LINE;
            state->enqueueEvent(STOP_LINE_SEARCH);

            // Se notifica LINE_FOUND unicamente si previamente se emitio LINE_LOST
            if (lostLineSent) {
              state->enqueueEvent(LINE_FOUND);
              lostLineSent = false;
            }
          } else {
            uint32_t searchTimeMs = millis() - searchStartTimeMs;
            if (searchTimeMs >= MAX_SEARCH_TIME_MS) {
              // Se detiene el robot si se agota el tiempo maximo de busqueda
              stopMotors();
            } else {
              // Se barre primero hacia el ultimo lado visto y tras DIRECTION_CHANGE_TIME_MS se invierte el giro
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

    // Bloquea la tarea hasta el siguiente periodo exacto (~32 ms), cediendo CPU al planificador
    xTaskDelayUntil(&lastWakeTime, CONTROL_PERIOD_TICKS);
  }
}

#endif