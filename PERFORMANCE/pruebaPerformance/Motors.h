#ifndef MOTORS_H
#define MOTORS_H

#include <Arduino.h>
#include <Arduino_FreeRTOS.h>
#include <task.h>
#include "Configuration.h"

// Configura los pines del controlador de motores como salida y deja el robot detenido
void initMotors() {
  pinMode(MOTOR_STBY_PIN, OUTPUT);
  pinMode(MOTOR_AIN1_PIN, OUTPUT);
  pinMode(MOTOR_PWMA_PIN, OUTPUT);
  pinMode(MOTOR_BIN1_PIN, OUTPUT);
  pinMode(MOTOR_PWMB_PIN, OUTPUT);

  digitalWrite(MOTOR_STBY_PIN, LOW);  // Puente H deshabilitado en standby por seguridad
  analogWrite(MOTOR_PWMA_PIN, 0);
  analogWrite(MOTOR_PWMB_PIN, 0);
}

// Activa el puente H para permitir el movimiento de los motores
void enableMotors() {
  digitalWrite(MOTOR_STBY_PIN, HIGH);
}

// Corta el PWM y deshabilita el puente H para detener ambos lados por completo
void stopMotors() {
  analogWrite(MOTOR_PWMA_PIN, 0);
  analogWrite(MOTOR_PWMB_PIN, 0);
  digitalWrite(MOTOR_STBY_PIN, LOW);
}

// Velocidades con signo [-255, +255] (negativo = marcha atras)
void setMotorsSpeed(int leftSpeed, int rightSpeed) {
  // Satura los valores al rango valido de 8 bits para evitar desbordamientos en analogWrite
  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  // Grupo B: Motores Izquierdos
  if (leftSpeed >= 0) {
    digitalWrite(MOTOR_BIN1_PIN, HIGH);        // Sentido adelante
    analogWrite(MOTOR_PWMB_PIN, leftSpeed);  // Potencia PWM positiva
  } else {
    digitalWrite(MOTOR_BIN1_PIN, LOW);         // Sentido marcha atras
    analogWrite(MOTOR_PWMB_PIN, -leftSpeed); // Invierte el signo porque analogWrite solo acepta [0-255]
  }

  // Grupo A: Motores Derechos
  if (rightSpeed >= 0) {
    digitalWrite(MOTOR_AIN1_PIN, HIGH);        // Sentido adelante
    analogWrite(MOTOR_PWMA_PIN, rightSpeed);    // Potencia PWM positiva
  } else {
    digitalWrite(MOTOR_AIN1_PIN, LOW);         // Sentido marcha atras
    analogWrite(MOTOR_PWMA_PIN, -rightSpeed);   // Magnitud positiva para el PWM
  }
}

// Frenado activo breve por contramarcha para clavar la parada en [5-8] cm
void stopMotorsImmediately() {
  setMotorsSpeed(-140, -140); // Pulso corto en sentido contrario para cancelar inercia
  vTaskDelay(30 / portTICK_PERIOD_MS);    // Espera ~30 ms cediendo CPU a FreeRTOS
  stopMotors();
}

#endif