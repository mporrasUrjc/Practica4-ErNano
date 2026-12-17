#ifndef ULTRASONIC_TASK_H
#define ULTRASONIC_TASK_H

#include <Arduino_FreeRTOS.h>
#include <task.h>

#include "Configuration.h"
#include "SharedState.h"

// Configura los pines del HC-SR04 dejando el pin de disparo en estado bajo
void initUltrasonic() {
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);
}

// Emite un pulso ultrasonico de 10 us y devuelve la distancia en cm (999 si supera el rango)
uint16_t measureDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG_PIN, LOW);

  // Timeout corto para que pulseIn() no bloquee la CPU ni genere jitter en FreeRTOS
  unsigned long duration = pulseIn(ECHO_PIN, HIGH, US_MAX_TIME_US);
  if (duration == 0) {
    return 999; // Sin eco dentro del alcance maximo (~60 cm)
  }
  // Velocidad del sonido ida y vuelta (~58 us por centimetro)
  return (uint16_t)(duration / 58UL);
}

// Tarea 2: Deteccion de obstaculos (PRIORIDAD 3 - MEDIA-ALTA)
// Periodo de 60 ms para evitar interferencias por ecos de disparos anteriores
static void UltrasonicTask(void* parameters) {
  SharedState* state = (SharedState*) parameters;
  TickType_t lastWakeTime = xTaskGetTickCount();
  uint8_t confirmationCounter = 0; // Lecturas consecutivas dentro de la distancia de parada

  while (1) {
    RobotState robotState = state->robotState;

    // Solo vigila obstaculos mientras la vuelta esta en curso
    if (robotState == FOLLOW_LINE || robotState == LINE_SEARCH) {
      uint16_t distance = measureDistance();
      state->brakingZone = (distance <= BRAKING_DISTANCE_CM);

      // Exige US_LECTURAS_CONFIRMACION seguidas <= STOP_DISTANCE_CM para filtrar lecturas falsas
      if (distance <= STOP_DISTANCE_CM) {
        confirmationCounter++;
      } else {
        confirmationCounter = 0;
      }

      // Guarda primero la distancia y despues levanta la bandera de parada para TareaControlLinea
      // Asi TareaControlLinea siempre lee el valor definitivo de distanciaObstaculoCm
      if (confirmationCounter >= US_CONFIRMATION_READINGS && !state->obstacleStopRequested) {
        state->setObstacleDistance(distance);
        state->obstacleStopRequested = true;
      }
    } else {
      confirmationCounter = 0;
    }

    // Espera exactamente PERIODO_ULTRASONIDO_MS (60 ms) hasta el siguiente disparo
    xTaskDelayUntil(&lastWakeTime, ULTRASONIC_PERIOD_TICKS);
  }
}

#endif