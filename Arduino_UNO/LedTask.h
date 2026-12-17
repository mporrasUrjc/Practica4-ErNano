#ifndef LED_TASK_H
#define LED_TASK_H

#include <Arduino_FreeRTOS.h>
#include <FastLED.h>
#include "Configuration.h"
#include "SharedState.h"

// Buffer de color interno requerido por la libreria FastLED
CRGB leds[NUM_LEDS];

// Estados visuales posibles del LED RGB
enum LedMode : uint8_t {
  LED_NONE= 0,    // Valor inicial para forzar el primer refresco
  LED_BLUE_WAITING,    // Esperando confirmacion READY del ESP32
  LED_GREEN_LINE,    // Linea detectada por al menos un sensor IR
  LED_RED_NO_LINE  // Ningun sensor IR detecta la linea
};

// Inicializa el LED NeoPixel y muestra azul mientras espera conexion WiFi + MQTT
void initLed() {
  FastLED.addLeds<NEOPIXEL, RGB_LED_PIN>(leds, NUM_LEDS);
  FastLED.setBrightness(LED_BRIGHTNESS);
  FastLED.showColor(CRGB(0, 0, 255)); // Azul: esperando WiFi + MQTT
}

// Tarea 3: Control LED RGB (PRIORIDAD 1 - BAJA)
// Verde si cualquiera de los 3 IR detecta linea y rojo si no la detecta
static void LedTask(void* parameters) {
  SharedState* state = (SharedState*) parameters;
  TickType_t lastWakeTime = xTaskGetTickCount();
  LedMode lastMode = LED_NONE;

  while (1) {
    // PRUEBA CAMBIO COLOR
    static bool test = false;

    if (millis() > 5000 && !test) {
        FastLED.showColor(CRGB(255, 0, 0));
        test = true;
    }
    // Lectura de variables compartidas
    RobotState robotState = state->robotState;
    bool lineDetected = state->lineDetected;

    // Determina el color que debe mostrarse segun el estado del robot
    LedMode desiredMode;
    if (robotState == WAITING_FOR_COMM) {
      desiredMode = LED_BLUE_WAITING;
    } else if (lineDetected) {
      desiredMode = LED_GREEN_LINE;
    } else {
      desiredMode = LED_RED_NO_LINE;
    }

    // Solo llama a FastLED.showColor() cuando cambia el color (reduce cortes breves de interrupciones)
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

    // Espera exactamente PERIODO_LED_MS (60 ms) hasta la siguiente comprobacion
    xTaskDelayUntil(&lastWakeTime, LED_PERIOD_TICKS);
  }
}

#endif