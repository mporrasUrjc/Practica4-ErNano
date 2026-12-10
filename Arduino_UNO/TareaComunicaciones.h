#ifndef TAREA_COMUNICACIONES_H
#define TAREA_COMUNICACIONES_H

#include <Arduino_FreeRTOS.h>
#include "Configuracion.h"
#include "EstadoCompartido.h"
#include "CommunicationManager.h"

// Instancia global encargada de serializar JSON y leer respuestas por UART
CommunicationManager gestorComunicaciones;

// Tarea 4: Comunicaciones UART y ping cada 4s (PRIORIDAD 2 - MEDIA)
// Al tener prioridad menor que Control, el seguimiento de linea siempre prevalece sobre los PING
static void TareaComunicaciones(void* parametros) {
  TickType_t ultimoDespertar = xTaskGetTickCount();
  uint32_t ultimoSaludoMs = 0;                      // Marca temporal del ultimo HELLO enviado
  uint32_t siguientePingMs = INTERVALO_PING_MS;     // Proximo hito de PING (4000, 8000, ...)

  while (1) {
    EstadoRobot estadoActual = estadoRobot;

    // FASE A: Esperar READY del ESP32 antes de arrancar
    if (estadoActual == ESTADO_ESPERA_COMUNICACION) {
      // Pregunta periodicamente por si el ESP32 ya estaba listo antes de arrancar el UNO
      if (millis() - ultimoSaludoMs >= INTERVALO_SALUDO_MS) {
        gestorComunicaciones.sendHello();
        ultimoSaludoMs = millis();
      }

      // Al confirmar READY, inicializa variables de vuelta y libera el estado de carrera
      if (gestorComunicaciones.checkReady()) {
        inicioVueltaMs = millis();
        paradaObstaculoSolicitada = false;
        zonaFrenado = false;
        // El cambio de estado va al final para que inicioVueltaMs ya este listo al arrancar
        estadoRobot = ESTADO_SIGUE_LINEA;

        // START_LAP y primer PING en t=0 inmediatamente
        UARTMessage mensajeInicio = { START_LAP, 0, 0, 0.0f };
        gestorComunicaciones.sendEvent(mensajeInicio);

        UARTMessage mensajePingCero = { PING, 0, 0, 0.0f };
        gestorComunicaciones.sendEvent(mensajePingCero);

        siguientePingMs = INTERVALO_PING_MS;
      }
    }
    // FASE B: Vaciar eventos de la cola y enviar PING cada 4000 ms
    else {
      // Vacia todos los eventos pendientes sin bloquear (timeout 0)
      UARTMessage mensaje;
      while (xQueueReceive(colaEventos, &mensaje, 0) == pdTRUE) {
        gestorComunicaciones.sendEvent(mensaje);
      }

      // Envia PING cada 4 s solo mientras la vuelta siga activa
      if (estadoActual == ESTADO_SIGUE_LINEA || estadoActual == ESTADO_BUSCA_LINEA) {
        unsigned long tiempoTranscurrido = millis() - inicioVueltaMs;
        if (tiempoTranscurrido >= siguientePingMs) {
          UARTMessage mensajePing = { PING, tiempoTranscurrido, 0, 0.0f };
          gestorComunicaciones.sendEvent(mensajePing);
          // Incrementa sobre el hito teorico para evitar deriva acumulada
          siguientePingMs += INTERVALO_PING_MS;
        }
      }
    }

    // Espera exactamente PERIODO_COMUNICACIONES_MS (30 ms) antes del siguiente ciclo
    xTaskDelayUntil(&ultimoDespertar, (PERIODO_COMUNICACIONES_MS / portTICK_PERIOD_MS));
  }
}

#endif