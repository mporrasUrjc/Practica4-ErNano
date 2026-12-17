#ifndef LINE_CONTROL_TASK_H
#define LINE_CONTROL_TASK_H

#include <Arduino_FreeRTOS.h>
#include <math.h>
#include <task.h>

#include "Configuration.h"
#include "SharedState.h"
#include "Motors.h"
#include "IRSensors.h"

// Tarea 1: Controlador PID y busqueda (PRIORIDAD 4 - ALTA)
// Periodo de 30 ms: controla motores, estadisticas de linea y recuperacion
static void LineControlTask(void* parameters) {
  // Marca temporal inicial para temporizacion determinista con xTaskDelayUntil
  // xTaskDelayUntil actualiza esta variable internamente en cada ciclo para evitar deriva
  SharedState* state = (SharedState*) parameters;
  TickType_t lastWakeTime = xTaskGetTickCount();

  // Variables locales persistentes del PID, estadisticas y busqueda de linea
  float lastError = 0.0f;         // Error del ciclo previo para calcular la derivative
  float integral = 0.0f;              // Acumulador del termino integral
  int8_t lastDirection = 1;         // -1 izquierda, +1 derecha
  uint8_t lineLostCounter = 0;        // Lecturas seguidas sin linea (filtro anti-ruido)
  bool lostLineSent = false;   // Garantiza LINE_FOUND solo tras LINE_LOST
  uint32_t searchStartTimeMs = 0;      // Instante millis() en que comenzo la busqueda
  uint32_t totalSamples = 0;         // Total de lecturas IR realizadas durante la vuelta
  uint32_t visibleSamples = 0;      // Lecturas IR en las que se detecto la linea (para VISIBLE_LINE)

  // Bucle infinito obligatorio de una tarea periodica en FreeRTOS
  while (1) {
    // Lee siempre los 3 sensores IR para mantener actualizado el LED en todo momento
    IRReading irReading = readIRSensors();
    state->lineDetected = irReading.onLine;

    RobotState robotState = state->robotState;

    // Reinicia los contadores mientras espera el inicio de vuelta y los acumula durante la vuelta
    if (robotState == WAITING_FOR_COMM) {
      totalSamples = 0;
      visibleSamples = 0;
    } else if (robotState == FOLLOW_LINE || robotState == LINE_SEARCH) {
      totalSamples++;
      if (irReading.onLine) {
        visibleSamples++;
      }
    }

    // Parada final por obstaculo confirmado desde TareaUltrasonido
    if (state->obstacleStopRequested && (robotState == FOLLOW_LINE || robotState == LINE_SEARCH)) {
      stopMotorsImmediately();
      unsigned long elapsedTimeMs = millis() - state->getStartLapMs();

      // Calcula el porcentaje de muestras en que la linea fue visible
      float visiblePercentage = 0.0f;
      if (totalSamples > 0) {
        visiblePercentage = ((float)visibleSamples * 100.0f) / (float)totalSamples;
      }

      // Cambia primero a FINALIZADO para que TareaComunicaciones deje de emitir PINGs
      state->robotState = FINISHED_LAP;
      uint16_t obstacleDistance = state->getObstacleDistance();
      // Encola los 3 eventos finales para que TareaComunicaciones los envie por UART
      state->enqueueEvent(OBSTACLE_DETECTED, 0, (int)obstacleDistance, 0.0f);
      state->enqueueEvent(END_LAP, elapsedTimeMs, 0, 0.0f);
      state->enqueueEvent(VISIBLE_LINE, 0, 0, visiblePercentage);
    } else {
      // Maquina de estados de control de movimiento
      switch (robotState) {
        // Deja que ocurra el fallthrough para mantener los motores apagados
        case WAITING_FOR_COMM:
        case FINISHED_LAP:
          // Motores siempre apagados antes de recibir READY y al acabar la vuelta
          stopMotors();
          break;

        case FOLLOW_LINE:
          if (irReading.onLine) {
            lineLostCounter = 0;

            // Recuerda hacia que lado estaba la linea por si se sale en la curva
            if (irReading.error < -0.15f)      lastDirection = -1;
            else if (irReading.error > 0.15f)  lastDirection = 1;

            // PID discreto sobre periodo constante (el paso temporal dt queda absorbido en Ki y Kd)
            float error = irReading.error;
            integral = constrain(integral + error, -PID_INTEGRAL_LIMIT, PID_INTEGRAL_LIMIT);
            float derivative = error - lastError;
            lastError = error;

            float correction = (PID_KP * error) + (PID_KI * integral) + (PID_KD * derivative);

            // Velocidad base adaptativa: lenta cerca del obstaculo, maxima en recta, reducida en curva
            int baseSpeed;
            if (state->brakingZone) {
              baseSpeed = APPROACH_SPEED;
              correction *= 0.65f; // Suaviza la correction al aproximarse al obstaculo
            } else {
              baseSpeed = (int)(MAX_STRAIGHT_SPEED - (CURVE_BRAKING_GAIN * fabs(error)));
              baseSpeed = constrain(baseSpeed, MIN_CURVE_SPEED, MAX_STRAIGHT_SPEED);
            }

            // direction diferencial: si error > 0 (linea a la derecha), acelera izq y frena der
            int leftSpeed = baseSpeed + (int)correction;
            int rightSpeed = baseSpeed - (int)correction;

            enableMotors();
            setMotorsSpeed(leftSpeed, rightSpeed);
          } else {
            // Exige varias lecturas seguidas sin linea para evitar falsos positivos por ruido
            lineLostCounter++;
            if (lineLostCounter >= LINE_LOST_SAMPLES) {
              lineLostCounter = 0;
              integral = 0.0f; // Reinicia la integral para no arrastrar error al volver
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
            // Linea recuperada: iguala lastError para evitar un golpe derivativo al reenganchar
            lastError = irReading.error;
            integral = 0.0f;
            lineLostCounter = 0;

            state->robotState = FOLLOW_LINE;
            state->enqueueEvent(STOP_LINE_SEARCH);

            // Solo notifica LINE_FOUND si previamente se envio LINE_LOST
            if (lostLineSent) {
              state->enqueueEvent(LINE_FOUND);
              lostLineSent = false;
            }
          } else {
            uint32_t searchTimeMs = millis() - searchStartTimeMs;
            if (searchTimeMs >= MAX_SEARCH_TIME_MS) {
              // Detiene el coche si se agota el margen de seguridad (< 5 s del guion)
              stopMotors();
            } else {
              // Primero gira hacia el ultimo lado visto; tras TIEMPO_CAMBIO_GIRO_MS barre el lado contrario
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