#ifndef TAREA_ULTRASONIDO_H
#define TAREA_ULTRASONIDO_H

#include <Arduino_FreeRTOS.h>
#include "Configuracion.h"
#include "EstadoCompartido.h"

// Configura los pines del HC-SR04 dejando el pin de disparo en estado bajo
void iniciarUltrasonido() {
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);
}

// Emite un pulso ultrasonico de 10 us y devuelve la distancia en cm (999 si supera el rango)
uint16_t medirDistanciaCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // Timeout corto para que pulseIn() no bloquee la CPU ni genere jitter en FreeRTOS
  unsigned long duracion = pulseIn(ECHO_PIN, HIGH, US_TIEMPO_MAX_US);
  if (duracion == 0) {
    return 999; // Sin eco dentro del alcance maximo (~60 cm)
  }
  // Velocidad del sonido ida y vuelta (~58 us por centimetro)
  return (uint16_t)(duracion / 58UL);
}

// Tarea 2: Deteccion de obstaculos (PRIORIDAD 3 - MEDIA-ALTA)
// Periodo de 60 ms para evitar interferencias por ecos de disparos anteriores
static void TareaUltrasonido(void* parametros) {
  TickType_t ultimoDespertar = xTaskGetTickCount();
  uint8_t contadorConfirmacion = 0; // Lecturas consecutivas dentro de la distancia de parada

  while (1) {
    EstadoRobot estadoActual = estadoRobot;

    // Solo vigila obstaculos mientras la vuelta esta en curso
    if (estadoActual == ESTADO_SIGUE_LINEA || estadoActual == ESTADO_BUSCA_LINEA) {
      uint16_t distancia = medirDistanciaCm();
      zonaFrenado = (distancia <= DIST_FRENADO_CM);

      // Exige US_LECTURAS_CONFIRMACION seguidas <= DIST_PARADA_CM para filtrar lecturas falsas
      if (distancia <= DIST_PARADA_CM) {
        contadorConfirmacion++;
      } else {
        contadorConfirmacion = 0;
      }

      // Guarda primero la distancia y despues levanta la bandera de parada para TareaControlLinea
      // Asi TareaControlLinea siempre lee el valor definitivo de distanciaObstaculoCm
      if (contadorConfirmacion >= US_LECTURAS_CONFIRMACION && !paradaObstaculoSolicitada) {
        distanciaObstaculoCm = distancia;
        paradaObstaculoSolicitada = true;
      }
    }

    // Espera exactamente PERIODO_ULTRASONIDO_MS (60 ms) hasta el siguiente disparo
    xTaskDelayUntil(&ultimoDespertar, (PERIODO_ULTRASONIDO_MS / portTICK_PERIOD_MS));
  }
}

#endif