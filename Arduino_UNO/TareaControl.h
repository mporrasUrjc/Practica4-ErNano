#ifndef TAREA_CONTROL_H
#define TAREA_CONTROL_H

#include <Arduino_FreeRTOS.h>
#include "Configuracion.h"
#include "EstadoCompartido.h"
#include "Motores.h"
#include "SensoresIR.h"

// Tarea 1: Controlador PID y busqueda (PRIORIDAD 4 - ALTA)
// Periodo de 30 ms: controla motores, estadisticas de linea y recuperacion
static void TareaControlLinea(void* parametros) {
  // Marca temporal inicial para temporizacion determinista con xTaskDelayUntil
  // xTaskDelayUntil actualiza esta variable internamente en cada ciclo para evitar deriva
  TickType_t ultimoDespertar = xTaskGetTickCount();

  // Variables locales persistentes del PID, estadisticas y busqueda de linea
  float errorAnterior = 0.0f;         // Error del ciclo previo para calcular la derivada
  float integral = 0.0f;              // Acumulador del termino integral
  int8_t ultimaDireccion = 1;         // -1 izquierda, +1 derecha
  uint8_t contadorPerdida = 0;        // Lecturas seguidas sin linea (filtro anti-ruido)
  bool lineaPerdidaEnviada = false;   // Garantiza LINE_FOUND solo tras LINE_LOST
  uint32_t inicioBusquedaMs = 0;      // Instante millis() en que comenzo la busqueda
  uint32_t totalMuestras = 0;         // Total de lecturas IR realizadas durante la vuelta
  uint32_t muestrasVisibles = 0;      // Lecturas IR en las que se detecto la linea (para VISIBLE_LINE)

  // Bucle infinito obligatorio de una tarea periodica en FreeRTOS
  while (1) {
    // Lee siempre los 3 sensores IR para mantener actualizado el LED en todo momento
    LecturaIR lecturaIR = leerSensoresIR();
    lineaDetectada = lecturaIR.enLinea;

    EstadoRobot estadoActual = estadoRobot;

    // Reinicia los contadores mientras espera el inicio de vuelta y los acumula durante la vuelta
    if (estadoActual == ESTADO_ESPERA_COMUNICACION) {
      totalMuestras = 0;
      muestrasVisibles = 0;
    } else if (estadoActual == ESTADO_SIGUE_LINEA || estadoActual == ESTADO_BUSCA_LINEA) {
      totalMuestras++;
      if (lecturaIR.enLinea) {
        muestrasVisibles++;
      }
    }

    // Parada final por obstaculo confirmado desde TareaUltrasonido
    if (paradaObstaculoSolicitada && (estadoActual == ESTADO_SIGUE_LINEA || estadoActual == ESTADO_BUSCA_LINEA)) {
      frenadoActivoMotores();
      unsigned long tiempoTranscurridoMs = millis() - inicioVueltaMs;

      // Calcula el porcentaje de muestras en que la linea fue visible
      float porcentajeVisible = 0.0f;
      if (totalMuestras > 0) {
        porcentajeVisible = ((float)muestrasVisibles * 100.0f) / (float)totalMuestras;
      }

      // Cambia primero a FINALIZADO para que TareaComunicaciones deje de emitir PINGs
      estadoRobot = ESTADO_FINALIZADO;

      // Encola los 3 eventos finales para que TareaComunicaciones los envie por UART
      encolarEvento(OBSTACLE_DETECTED, 0, (int)distanciaObstaculoCm, 0.0f);
      encolarEvento(END_LAP, tiempoTranscurridoMs, 0, 0.0f);
      encolarEvento(VISIBLE_LINE, 0, 0, porcentajeVisible);
    } else {
      // Maquina de estados de control de movimiento
      switch (estadoActual) {
        case ESTADO_ESPERA_COMUNICACION:
        case ESTADO_FINALIZADO:
          // Motores siempre apagados antes de recibir READY y al acabar la vuelta
          detenerMotores();
          break;

        case ESTADO_SIGUE_LINEA:
          if (lecturaIR.enLinea) {
            contadorPerdida = 0;

            // Recuerda hacia que lado estaba la linea por si se sale en la curva
            if (lecturaIR.error < -0.15f)      ultimaDireccion = -1;
            else if (lecturaIR.error > 0.15f)  ultimaDireccion = 1;

            // PID discreto sobre periodo constante (el paso temporal dt queda absorbido en Ki y Kd)
            float error = lecturaIR.error;
            integral = constrain(integral + error, -PID_LIMITE_INTEGRAL, PID_LIMITE_INTEGRAL);
            float derivada = error - errorAnterior;
            errorAnterior = error;

            float correccion = (PID_KP * error) + (PID_KI * integral) + (PID_KD * derivada);

            // Velocidad base adaptativa: lenta cerca del obstaculo, maxima en recta, reducida en curva
            int velocidadBase;
            if (zonaFrenado) {
              velocidadBase = VEL_APROXIMACION;
              correccion *= 0.65f; // Suaviza la correccion al aproximarse al obstaculo
            } else {
              velocidadBase = (int)(VEL_MAX_RECTA - (GANANCIA_FRENO_CURVA * fabs(error)));
              velocidadBase = constrain(velocidadBase, VEL_MIN_CURVA, VEL_MAX_RECTA);
            }

            // Direccion diferencial: si error > 0 (linea a la derecha), acelera izq y frena der
            int velIzquierda = velocidadBase + (int)correccion;
            int velDerecha = velocidadBase - (int)correccion;

            habilitarMotores();
            establecerVelocidadMotores(velIzquierda, velDerecha);
          } else {
            // Exige varias lecturas seguidas sin linea para evitar falsos positivos por ruido
            contadorPerdida++;
            if (contadorPerdida >= MUESTRAS_LINEA_PERDIDA) {
              contadorPerdida = 0;
              integral = 0.0f; // Reinicia la integral para no arrastrar error al volver
              inicioBusquedaMs = millis();
              lineaPerdidaEnviada = true;

              estadoRobot = ESTADO_BUSCA_LINEA;
              encolarEvento(LINE_LOST);
              encolarEvento(INIT_LINE_SEARCH);
            }
          }
          break;

        case ESTADO_BUSCA_LINEA:
          if (lecturaIR.enLinea) {
            // Linea recuperada: iguala errorAnterior para evitar un golpe derivativo al reenganchar
            errorAnterior = lecturaIR.error;
            integral = 0.0f;
            contadorPerdida = 0;

            estadoRobot = ESTADO_SIGUE_LINEA;
            encolarEvento(STOP_LINE_SEARCH);

            // Solo notifica LINE_FOUND si previamente se envio LINE_LOST
            if (lineaPerdidaEnviada) {
              encolarEvento(LINE_FOUND);
              lineaPerdidaEnviada = false;
            }
          } else {
            uint32_t tiempoBusqueda = millis() - inicioBusquedaMs;
            if (tiempoBusqueda >= TIEMPO_MAX_BUSQUEDA_MS) {
              // Detiene el coche si se agota el margen de seguridad (< 5 s del guion)
              detenerMotores();
            } else {
              // Primero gira hacia el ultimo lado visto; tras TIEMPO_CAMBIO_GIRO_MS barre el lado contrario
              int8_t direccion = (tiempoBusqueda < TIEMPO_CAMBIO_GIRO_MS) ? ultimaDireccion : -ultimaDireccion;
              habilitarMotores();
              if (direccion < 0) {
                establecerVelocidadMotores(VEL_BUSQUEDA_REVERSA, VEL_BUSQUEDA_RAPIDA);
              } else {
                establecerVelocidadMotores(VEL_BUSQUEDA_RAPIDA, VEL_BUSQUEDA_REVERSA);
              }
            }
          }
          break;
      }
    }

    // Bloquea la tarea hasta el siguiente periodo exacto, cediendo CPU al planificador
    xTaskDelayUntil(&ultimoDespertar, (PERIODO_CONTROL_MS / portTICK_PERIOD_MS));
  }
}

#endif