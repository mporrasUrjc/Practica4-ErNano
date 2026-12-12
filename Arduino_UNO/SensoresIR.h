#ifndef SENSORES_IR_H
#define SENSORES_IR_H

#include <Arduino.h>
#include "Configuracion.h"

// Estructura con las lecturas crudas, la deteccion booleana y el error continuo
struct LecturaIR {
  int izqBruto;      // Valor analogico crudo [0-1023] del sensor izquierdo
  int centroBruto;   // Valor analogico crudo [0-1023] del sensor central
  int derBruto;      // Valor analogico crudo [0-1023] del sensor derecho
  bool enLinea;      // True si al menos uno de los 3 IR supera IR_UMBRAL_DETECCION
  float error;       // Error analogico continuo en [-1.0 (izq), +1.0 (der)]
};

// Configura los pines de los 3 sensores infrarrojos como entradas
void iniciarSensoresIR() {
  pinMode(PIN_ITR20001_LEFT, INPUT);
  pinMode(PIN_ITR20001_MIDDLE, INPUT);
  pinMode(PIN_ITR20001_RIGHT, INPUT);
}

// Convierte una lectura analogica cruda al rango normalizado [0.0 (fondo), 1.0 (negro)]
// Evita hacer divisiones en coma flotante cuando el sensor ya esta saturado en fondo o en negro
inline float normalizarIR(int valorBruto) {
  float resultado;

  if (valorBruto <= IR_VALOR_FONDO) {
    resultado = 0.0f;
  } else if (valorBruto >= IR_VALOR_NEGRO) {
    resultado = 1.0f;
  } else {
    resultado = (float)(valorBruto - IR_VALOR_FONDO) / (float)(IR_VALOR_NEGRO - IR_VALOR_FONDO);
  }

  return resultado;
}

// Lectura analogica continua y calculo de posicion por centro de masas
LecturaIR leerSensoresIR() {
  LecturaIR lectura;
  lectura.izqBruto = analogRead(PIN_ITR20001_LEFT);
  lectura.centroBruto = analogRead(PIN_ITR20001_MIDDLE);
  lectura.derBruto = analogRead(PIN_ITR20001_RIGHT);

  // Cumple la regla del guion: se detecta linea si cualquiera de los 3 sensores la ve
  lectura.enLinea = (lectura.izqBruto >= IR_UMBRAL_DETECCION) || (lectura.centroBruto >= IR_UMBRAL_DETECCION) || (lectura.derBruto >= IR_UMBRAL_DETECCION);

  // Aprovecha el rango analogico completo normalizando cada sensor a [0.0, 1.0]
  float normIzq = normalizarIR(lectura.izqBruto);
  float normCentro = normalizarIR(lectura.centroBruto);
  float normDer = normalizarIR(lectura.derBruto);
  float suma = normIzq + normCentro + normDer;

  // Centro de masas ponderado (pesos: izq = -1, centro = 0, der = +1)
  // Solo centro en linea -> error = 0.0; al entrar un lateral crece progresivamente hacia -1 o +1
  // Se exige suma > 0.05f para evitar divisiones por cero sobre el suelo de fondo
  if (suma > 0.05f) {
    lectura.error = (-1.0f * normIzq + 1.0f * normDer) / suma;
  } else {
    lectura.error = 0.0f;
  }

  return lectura;
}

#endif