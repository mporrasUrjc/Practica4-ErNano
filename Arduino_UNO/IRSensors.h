#ifndef IR_SENSORS_H
#define IR_SENSORS_H

#include <Arduino.h>
#include "Configuration.h"

// Estructura con las readings crudas, la deteccion booleana y el error continuo
struct IRReading {
  int leftRaw;      // Valor analogico crudo [0-1023] del sensor izquierdo
  int centerRaw;   // Valor analogico crudo [0-1023] del sensor central
  int rightRaw;      // Valor analogico crudo [0-1023] del sensor derecho
  bool onLine;      // True si al menos uno de los 3 IR supera IR_DETECTION_THRESHOLD
  float error;       // Error analogico continuo en [-1.0 (izq), +1.0 (der)]
};

// Configura los pines de los 3 sensores infrarrojos como entradas
void initIRSensors() {
  pinMode(IR_PIN_LEFT, INPUT);
  pinMode(IR_PIN_MIDDLE, INPUT);
  pinMode(IR_PIN_RIGHT, INPUT);
}

// Convierte una reading analogica cruda al rango normalizado [0.0 (fondo), 1.0 (negro)]
// Evita hacer divisiones en coma flotante cuando el sensor ya esta saturado en fondo o en negro
inline float normalizeIR(int rawValue) {
  float resultado;

  if (rawValue <= IR_BACKGROUND_VALUE) {
    resultado = 0.0f;
  } else if (rawValue >= IR_BLACK_VALUE) {
    resultado = 1.0f;
  } else {
    resultado = (float)(rawValue - IR_BACKGROUND_VALUE) / (float)(IR_BLACK_VALUE - IR_BACKGROUND_VALUE);
  }

  return resultado;
}

// reading analogica continua y calculo de posicion por centro de masas
IRReading readIRSensors() {
  IRReading reading;
  reading.leftRaw = analogRead(IR_PIN_LEFT);
  reading.centerRaw = analogRead(IR_PIN_MIDDLE);
  reading.rightRaw = analogRead(IR_PIN_RIGHT);

  // Cumple la regla del guion: se detecta linea si cualquiera de los 3 sensores la ve
  reading.onLine = (reading.leftRaw >= IR_DETECTION_THRESHOLD) || (reading.centerRaw >= IR_DETECTION_THRESHOLD) || (reading.rightRaw >= IR_DETECTION_THRESHOLD);

  // Aprovecha el rango analogico completo normalizando cada sensor a [0.0, 1.0]
  float normalizedLeft = normalizeIR(reading.leftRaw);
  float normalizedCenter = normalizeIR(reading.centerRaw);
  float normalizedRight = normalizeIR(reading.rightRaw);
  float normalizedSum = normalizedLeft + normalizedCenter + normalizedRight;

  // Centro de masas ponderado (pesos: izq = -1, centro = 0, der = +1)
  // Solo centro en linea -> error = 0.0; al entrar un lateral crece progresivamente hacia -1 o +1
  // Se exige normalizedSum > 0.05f para evitar divisiones por cero sobre el suelo de fondo
  if (normalizedSum > 0.05f) {
    reading.error = (-1.0f * normalizedLeft + 1.0f * normalizedRight) / normalizedSum;
  } else {
    reading.error = 0.0f;
  }

  return reading;
}

#endif