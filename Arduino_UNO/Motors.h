// Guardas de inclusion: evitan que el compilador incluya este archivo mas de una vez
#ifndef MOTORS_H
#define MOTORS_H

#include <Arduino.h>
#include <Arduino_FreeRTOS.h>
#include <task.h>
#include "Configuration.h"

// Se configuran los pines del puente H como salidas y se deja el robot detenido 
void initMotors() {
  pinMode(MOTOR_STBY_PIN, OUTPUT);
  pinMode(MOTOR_AIN1_PIN, OUTPUT);
  pinMode(MOTOR_PWMA_PIN, OUTPUT);
  pinMode(MOTOR_BIN1_PIN, OUTPUT);
  pinMode(MOTOR_PWMB_PIN, OUTPUT);

  digitalWrite(MOTOR_STBY_PIN, LOW);  // Puente H deshabilitado en standby
  analogWrite(MOTOR_PWMA_PIN, 0);
  analogWrite(MOTOR_PWMB_PIN, 0);
}

// Se activa el puente H para permitir el movimiento de los motores
void enableMotors() {
  digitalWrite(MOTOR_STBY_PIN, HIGH);
}

// Se corta el PWM y se deshabilita el puente H para detener ambos lados por completo
void stopMotors() {
  analogWrite(MOTOR_PWMA_PIN, 0);
  analogWrite(MOTOR_PWMB_PIN, 0);
  digitalWrite(MOTOR_STBY_PIN, LOW);
}

// Se aplican velocidades con signo [-255, +255] a cada lado (negativo = marcha atras)
void setMotorsSpeed(int leftSpeed, int rightSpeed) {
  // Se saturan los valores al rango valido de 8 bits para evitar desbordamientos en analogWrite
  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  // Grupo A: Motores Derechos
  if (rightSpeed >= 0) {
    digitalWrite(MOTOR_AIN1_PIN, HIGH);         // Sentido marcha adelante
    analogWrite(MOTOR_PWMA_PIN, rightSpeed);    // Potencia PWM positiva
  } else {
    digitalWrite(MOTOR_AIN1_PIN, LOW);          // Sentido marcha atras
    analogWrite(MOTOR_PWMA_PIN, -rightSpeed);   // Magnitud positiva para el PWM requerida por analogWrite
  }

  // Grupo B: Motores Izquierdos
  if (leftSpeed >= 0) {
    digitalWrite(MOTOR_BIN1_PIN, HIGH);         // Sentido marcha adelante
    analogWrite(MOTOR_PWMB_PIN, leftSpeed);     // Potencia PWM positiva
  } else {
    digitalWrite(MOTOR_BIN1_PIN, LOW);          // Sentido marcha atras
    analogWrite(MOTOR_PWMB_PIN, -leftSpeed);    // Magnitud positiva para el PWM requerida por analogWrite
  }
}

// Frenado activo breve por contramarcha para cancelar la inercia y detenerse en [5-8] cm
void stopMotorsImmediately() {
  setMotorsSpeed(BRAKE_REVERSE_SPEED, BRAKE_REVERSE_SPEED);   // Pulso en sentido contrario para frenar en seco
  vTaskDelay(BRAKE_PULSE_TICKS);                              // Espera 3 ticks AVR (~48 ms) cediendo CPU a FreeRTOS
  stopMotors();
}

#endif