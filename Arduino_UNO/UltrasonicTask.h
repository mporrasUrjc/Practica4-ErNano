// Guardas de inclusion: evitan que el compilador incluya este archivo mas de una vez
#ifndef ULTRASONIC_TASK_H
#define ULTRASONIC_TASK_H

#include <Arduino_FreeRTOS.h>
#include <task.h>
#include "Configuration.h"
#include "SharedState.h"

// Se configuran los pines del HC-SR04 dejando el pin de disparo en estado bajo
void initUltrasonic() {
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);
}

// Se emite un pulso ultrasonico de 10 us y se devuelve la distancia redondeada en cm (US_NO_ECHO_CM si supera el rango)
uint16_t measureDistance() {
  uint16_t distance = US_NO_ECHO_CM; // Sin eco dentro del alcance maximo (~100 cm)

  // Pulso de disparo limpio -> 2 us en LOW seguidos de 10 us en HIGH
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

// Tarea 2: Deteccion de obstaculos y medicion final en reposo (PRIORIDAD 3 - MEDIA-ALTA)
static void UltrasonicTask(void* parameters) {
  SharedState* state = (SharedState*) parameters;   // Recupera el puntero al estado compartido
  TickType_t lastWakeTime = xTaskGetTickCount();    // Marca temporal base para xTaskDelayUntil
  uint8_t confirmationCounter = 0;                  // Lecturas consecutivas dentro de la distancia de parada

  while (1) {
    RobotState robotState = state->robotState;

    // Fase 1 -> Se vigilan los obstaculos mientras la vuelta esta en curso
    if (robotState == FOLLOW_LINE || robotState == LINE_SEARCH) {
      uint16_t distance = measureDistance();

      // Se exige US_CONFIRMATION_READINGS seguidas <= STOP_DISTANCE_CM para filtrar lecturas falsas
      if (distance <= STOP_DISTANCE_CM) {
        confirmationCounter++;
      } else {
        confirmationCounter = 0;
      }

      // Se guarda la distancia preliminar y se levanta la bandera de frenado para LineControlTask
      if (confirmationCounter >= US_CONFIRMATION_READINGS && !state->obstacleStopRequested) {
        state->setObstacleDistance(distance);
        state->obstacleStopRequested = true;
      }
    }
    // Fase 2 -> Coche ya detenido y se espera asentamiento y se mide la distancia real final
    else if (robotState == STOPPING_OBSTACLE && !state->finalDistanceReady) {
      confirmationCounter = 0;
    
      // Espera cooperativa para absorber inercia y cabeceo tras la frenada
      vTaskDelay(STOP_SETTLE_TICKS);

      uint32_t distanceSum = 0;   // Acumulador de muestras validas
      uint8_t validReadings = 0;  // Contador de ecos dentro de alcance
      for (uint8_t i = 0; i < FINAL_US_SAMPLES; i++) {
        uint16_t sample = measureDistance();
        if (sample < US_NO_ECHO_CM) {
          distanceSum += sample;
          validReadings++;
        }
        // Se espera entre muestras consecutivas para evitar ecos residuales (no tras la ultima)
        if (i + 1 < FINAL_US_SAMPLES) {
          vTaskDelay(ULTRASONIC_PERIOD_TICKS);
        }
      }

      // Si hubo ecos validos se guarda la media redondeada y si falla (< 2 cm), se conserva la ultima valida
      if (validReadings > 0) {
        uint16_t realDistance = (uint16_t)((distanceSum + (validReadings / 2U)) / validReadings);
        state->setObstacleDistance(realDistance);
      }

      // Se habilita a LineControlTask para cerrar la vuelta y publicar los eventos finales
      state->finalDistanceReady = true;
      // Se resincroniza la referencia periodica tras usar vTaskDelay
      lastWakeTime = xTaskGetTickCount();
    } else {
      // Fuera de vuelta activa o esperando medicion, se reinicia el filtro de confirmacion
      confirmationCounter = 0;
    }

    // Se espera exactamente ULTRASONIC_PERIOD_TICKS hasta el siguiente ciclo
    xTaskDelayUntil(&lastWakeTime, ULTRASONIC_PERIOD_TICKS);
  }
}

#endif