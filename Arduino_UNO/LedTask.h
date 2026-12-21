// Guardas de inclusion: evitan que el compilador incluya este archivo mas de una vez
#ifndef LED_TASK_H
#define LED_TASK_H

#include <Arduino_FreeRTOS.h>
#include <FastLED.h>
#include <task.h>
#include "Configuration.h"
#include "SharedState.h"

// Buffer de color interno requerido por la libreria FastLED
CRGB leds[NUM_LEDS];

// Estados visuales posibles del LED RGB
enum LedMode : uint8_t {
  LED_NONE = 0,     // Valor inicial para forzar el primer refresco
  LED_BLUE_WAITING, // Robot en espera de READY o vuelta finalizada
  LED_GREEN_LINE,   // Linea detectada por al menos un sensor IR
  LED_RED_NO_LINE   // Ningun sensor IR detecta la linea
};

// Se inicializa el LED NeoPixel y se muestra azul mientras se espera conexion WiFi + MQTT
void initLed() {
  FastLED.addLeds<NEOPIXEL, RGB_LED_PIN>(leds, NUM_LEDS);
  FastLED.setBrightness(LED_BRIGHTNESS);
  FastLED.showColor(CRGB(0, 0, 255));   // Azul -> esperando inicio de comunicacion
}

// Tarea 3: Control LED RGB (PRIORIDAD 1 - BAJA)
// Muestra azul en espera/fin, verde si se detecta linea y rojo si no se detecta
static void LedTask(void* parameters) {
  SharedState* state = (SharedState*) parameters;
  TickType_t lastWakeTime = xTaskGetTickCount();
  LedMode lastMode = LED_NONE;

  while (1) {
    // Lectura del estado global y deteccion de linea
    RobotState robotState = state->robotState;
    bool lineDetected = state->lineDetected;

    // Determina el color que debe mostrarse segun el estado actual del robot
    LedMode desiredMode;
    if (robotState == WAITING_FOR_COMM ||
      robotState == FINISHED_LAP) {
      desiredMode = LED_BLUE_WAITING;
    } else if (lineDetected) {
      desiredMode = LED_GREEN_LINE;
    } else {
      desiredMode = LED_RED_NO_LINE;
    }

    // Solo se llama a FastLED.showColor() cuando cambia el color
    if (desiredMode != lastMode) {
      switch (desiredMode) {
        case LED_BLUE_WAITING:
          FastLED.showColor(CRGB(0, 0, 255));
          break;

        case LED_GREEN_LINE:
          FastLED.showColor(CRGB(0, 255, 0));
          break;

        case LED_RED_NO_LINE:
          FastLED.showColor(CRGB(255, 0, 0));
          break;

        default:
          break;
      }

      lastMode = desiredMode;
    }

    // Espera exactamente LED_PERIOD_TICKS (~64 ms) hasta la siguiente comprobacion
    xTaskDelayUntil(&lastWakeTime, LED_PERIOD_TICKS);
  }
}
#endif