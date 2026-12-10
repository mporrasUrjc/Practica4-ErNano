#ifndef ESTADO_COMPARTIDO_H
#define ESTADO_COMPARTIDO_H

#include <Arduino_FreeRTOS.h>
#include <queue.h>
#include "Configuracion.h"
#include "UARTMessage.h"

// Variables globales compartidas entre las 4 tareas de FreeRTOS
// Se declaran 'volatile' para que el compilador las lea siempre desde RAM y no use copias en registros
// Las banderas de 1 byte (EstadoRobot y bool) se leen y escriben de forma atomica en el ATmega328P
volatile EstadoRobot estadoRobot = ESTADO_ESPERA_COMUNICACION; // Estado actual de la maquina de estados del robot
volatile bool lineaDetectada = false;                          // True si algun sensor IR supera el umbral (usado por TareaEstadoLed)
volatile bool zonaFrenado = false;                             // True si el ultrasonido detecta obstaculo <= DIST_FRENADO_CM
volatile bool paradaObstaculoSolicitada = false;               // True cuando el ultrasonido confirma obstaculo <= DIST_PARADA_CM
volatile uint16_t distanciaObstaculoCm = 999;                  // Ultima distancia confirmada al obstaculo en centimetros
volatile uint32_t inicioVueltaMs = 0;                          // Valor de millis() en el instante en que empezo START_LAP

// Cola FIFO de FreeRTOS para pasar eventos a TareaComunicaciones (se crea en setup() de Arduino_UNO.ino)
// Permite desacoplar el control rapido de linea del envio mas lento por UART
QueueHandle_t colaEventos = NULL;

// Encola un evento UARTMessage sin bloquear la tarea de control
inline void encolarEvento(Action accion, unsigned long tiempo = 0, int distancia = 0, float valor = 0.0f) {
  if (colaEventos != NULL) {
    UARTMessage mensaje;
    mensaje.action = accion;
    mensaje.time = tiempo;
    mensaje.distance = distancia;
    mensaje.value = valor;
    // Timeout corto (30 ms) para que el control de linea nunca quede bloqueado si la cola se llena
    xQueueSend(colaEventos, &mensaje, (30 / portTICK_PERIOD_MS));
  }
}

#endif