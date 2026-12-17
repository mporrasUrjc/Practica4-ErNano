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

// Emite un pulso ultrasonico de 10 us y devuelve la distancia redondeada en cm (999 si supera el rango)
uint16_t measureDistance() {
  uint16_t distance = 999; // Sin eco dentro del alcance maximo (~100 cm)

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // Timeout corto para que pulseIn() no bloquee la CPU ni genere jitter en FreeRTOS
  unsigned long duration = pulseIn(ECHO_PIN, HIGH, US_MAX_TIME_US);
  if (duration > 0UL) {
    // Velocidad del sonido ida y vuelta (~58 us/cm) redondeando al centimetro mas cercano
    distance = (uint16_t)((duration + 29UL) / 58UL);
  }

  return distance;
}

// Tarea 2: Deteccion de obstaculos y medicion final en reposo
static void UltrasonicTask(void* parameters) {
  SharedState* state = (SharedState*) parameters;
  TickType_t lastWakeTime = xTaskGetTickCount();
  uint8_t confirmationCounter = 0; // Lecturas consecutivas dentro de la distancia de parada

  while (1) {
    RobotState robotState = state->robotState;

    // Fase 1: Vigila obstaculos mientras la vuelta esta en curso
    if (robotState == FOLLOW_LINE || robotState == LINE_SEARCH) {
      uint16_t distance = measureDistance();

      // Exige US_CONFIRMATION_READINGS seguidas <= STOP_DISTANCE_CM para filtrar lecturas falsas
      if (distance <= STOP_DISTANCE_CM) {
        confirmationCounter++;
      } else {
        confirmationCounter = 0;
      }

      // Guarda la distancia preliminar y levanta la bandera de frenado para LineControlTask
      if (confirmationCounter >= US_CONFIRMATION_READINGS && !state->obstacleStopRequested) {
        state->setObstacleDistance(distance);
        state->obstacleStopRequested = true;
      }
    }
    // Fase 2: Coche ya detenido; espera asentamiento y mide la distancia real final
    else if (robotState == STOPPING_OBSTACLE && !state->finalDistanceReady) {
      vTaskDelay(STOP_SETTLE_TICKS);

      uint32_t distanceSum = 0;
      uint8_t validReadings = 0;
      for (uint8_t i = 0; i < FINAL_US_SAMPLES; i++) {
        uint16_t sample = measureDistance();
        if (sample < 999) {
          distanceSum += sample;
          validReadings++;
        }
        if (i + 1 < FINAL_US_SAMPLES) {
          vTaskDelay(ULTRASONIC_PERIOD_TICKS);
        }
      }

      // Si hubo ecos validos guarda la media redondeada; si falla (< 2 cm), conserva la ultima valida
      if (validReadings > 0) {
        uint16_t realDistance = (uint16_t)((distanceSum + (validReadings / 2U)) / validReadings);
        state->setObstacleDistance(realDistance);
      }

      state->finalDistanceReady = true;
      // Resincroniza la referencia periodica tras usar vTaskDelay
      lastWakeTime = xTaskGetTickCount();
    } else {
      confirmationCounter = 0;
    }

    // Espera exactamente ULTRASONIC_PERIOD_TICKS hasta el siguiente ciclo
    xTaskDelayUntil(&lastWakeTime, ULTRASONIC_PERIOD_TICKS);
  }
}

#endif