#ifndef MOTORES_H
#define MOTORES_H

#include <Arduino.h>
#include <Arduino_FreeRTOS.h>
#include <task.h>
#include "Configuracion.h"

// Configura los pines del controlador de motores como salida y deja el robot detenido
void iniciarMotores() {
  pinMode(PIN_Motor_STBY, OUTPUT);
  pinMode(PIN_Motor_AIN_1, OUTPUT);
  pinMode(PIN_Motor_PWMA, OUTPUT);
  pinMode(PIN_Motor_BIN_1, OUTPUT);
  pinMode(PIN_Motor_PWMB, OUTPUT);

  digitalWrite(PIN_Motor_STBY, LOW);  // Puente H deshabilitado en standby por seguridad
  analogWrite(PIN_Motor_PWMA, 0);
  analogWrite(PIN_Motor_PWMB, 0);
}

// Activa el puente H para permitir el movimiento de los motores
void habilitarMotores() {
  digitalWrite(PIN_Motor_STBY, HIGH);
}

// Corta el PWM y deshabilita el puente H para detener ambos lados por completo
void detenerMotores() {
  analogWrite(PIN_Motor_PWMA, 0);
  analogWrite(PIN_Motor_PWMB, 0);
  digitalWrite(PIN_Motor_STBY, LOW);
}

// Velocidades con signo [-255, +255] (negativo = marcha atras)
void establecerVelocidadMotores(int velIzquierda, int velDerecha) {
  // Satura los valores al rango valido de 8 bits para evitar desbordamientos en analogWrite
  velIzquierda = constrain(velIzquierda, -255, 255);
  velDerecha = constrain(velDerecha, -255, 255);

  // Grupo B: Motores Izquierdos
  if (velIzquierda >= 0) {
    digitalWrite(PIN_Motor_BIN_1, HIGH);        // Sentido adelante
    analogWrite(PIN_Motor_PWMB, velIzquierda);  // Potencia PWM positiva
  } else {
    digitalWrite(PIN_Motor_BIN_1, LOW);         // Sentido marcha atras
    analogWrite(PIN_Motor_PWMB, -velIzquierda); // Invierte el signo porque analogWrite solo acepta [0-255]
  }

  // Grupo A: Motores Derechos
  if (velDerecha >= 0) {
    digitalWrite(PIN_Motor_AIN_1, HIGH);        // Sentido adelante
    analogWrite(PIN_Motor_PWMA, velDerecha);    // Potencia PWM positiva
  } else {
    digitalWrite(PIN_Motor_AIN_1, LOW);         // Sentido marcha atras
    analogWrite(PIN_Motor_PWMA, -velDerecha);   // Magnitud positiva para el PWM
  }
}

// Frenado activo breve por contramarcha para clavar la parada en [5-8] cm
void frenadoActivoMotores() {
  establecerVelocidadMotores(-140, -140); // Pulso corto en sentido contrario para cancelar inercia
  vTaskDelay(30 / portTICK_PERIOD_MS);    // Espera ~30 ms cediendo CPU a FreeRTOS
  detenerMotores();
}

#endif