#ifndef TAREA_LED_H
#define TAREA_LED_H

#include <Arduino_FreeRTOS.h>
#include <FastLED.h>
#include "Configuracion.h"
#include "EstadoCompartido.h"

// Buffer de color interno requerido por la libreria FastLED
CRGB leds[NUM_LEDS];

// Estados visuales posibles del LED RGB
enum ModoColorLed : uint8_t {
  LED_NINGUNO = 0,    // Valor inicial para forzar el primer refresco
  LED_AZUL_ESPERA,    // Esperando confirmacion READY del ESP32
  LED_VERDE_LINEA,    // Linea detectada por al menos un sensor IR
  LED_ROJO_SIN_LINEA  // Ningun sensor IR detecta la linea
};

// Inicializa el LED NeoPixel y muestra azul mientras espera conexion WiFi + MQTT
void iniciarLed() {
  FastLED.addLeds<NEOPIXEL, PIN_RBGLED>(leds, NUM_LEDS);
  FastLED.setBrightness(BRILLO_LED);
  FastLED.showColor(CRGB(0, 0, 255)); // Azul: esperando WiFi + MQTT
}

// Tarea 3: Control LED RGB (PRIORIDAD 1 - BAJA)
// Verde si cualquiera de los 3 IR detecta linea y rojo si no la detecta
static void TareaEstadoLed(void* parametros) {
  TickType_t ultimoDespertar = xTaskGetTickCount();
  ModoColorLed ultimoModo = LED_NINGUNO;

  while (1) {
    // Lee directamente las variables globales volatile (1 byte = lectura atomica en AVR)
    EstadoRobot estadoActual = estadoRobot;
    bool hayLinea = lineaDetectada;

    // Determina el color que debe mostrarse segun el estado del robot
    ModoColorLed modoDeseado;
    if (estadoActual == ESTADO_ESPERA_COMUNICACION) {
      modoDeseado = LED_AZUL_ESPERA;
    } else if (hayLinea) {
      modoDeseado = LED_VERDE_LINEA;
    } else {
      modoDeseado = LED_ROJO_SIN_LINEA;
    }

    // Solo llama a FastLED.showColor() cuando cambia el color (reduce cortes breves de interrupciones)
    if (modoDeseado != ultimoModo) {
      switch (modoDeseado) {
        case LED_AZUL_ESPERA:
          FastLED.showColor(CRGB(0, 0, 255));
          break;
        case LED_VERDE_LINEA:
          FastLED.showColor(CRGB(0, 255, 0));
          break;
        case LED_ROJO_SIN_LINEA:
          FastLED.showColor(CRGB(255, 0, 0));
          break;
        default:
          break;
      }
      ultimoModo = modoDeseado;
    }

    // Espera exactamente PERIODO_LED_MS (60 ms) hasta la siguiente comprobacion
    xTaskDelayUntil(&ultimoDespertar, (PERIODO_LED_MS / portTICK_PERIOD_MS));
  }
}

#endif