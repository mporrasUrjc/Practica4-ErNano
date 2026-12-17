// PRACTICA 4 SETR - Robot Siguelineas con FreeRTOS y PID (ARDUINO UNO)
// Equipo: ErNano | ID: 15

// Librerias externas necesarias
#include <Arduino_FreeRTOS.h>
#include <queue.h>
#include <FastLED.h>

// Inclusion ordenada de modulos propios (evita declarar variables 'extern')
#include "Configuration.h"          // Pines, calibracion PID, constantes y estados
#include "UARTMessage.h"            // Enum Action y estructura UARTMessage
#include "CommunicationManager.h"   // Serializacion JSON (ArduinoJson v7) y handshake UART
#include "SharedState.h"       // Variables globales volatile y cola de eventos
#include "Motors.h"                // Control de bajo nivel de los motores DC
#include "IRSensors.h"             // Lectura analogica y centro de masas de los 3 IR
#include "LineControlTask.h"           // Tarea 1 (Prioridad 4): PID, busqueda y fin de vuelta
#include "UltrasonicTask.h"       // Tarea 2 (Prioridad 3): deteccion de obstaculos
#include "LedTask.h"               // Tarea 3 (Prioridad 1): LED RGB obligatorio
#include "CommunicationTask.h"    // Tarea 4 (Prioridad 2): UART, cola JSON y PING cada 4 s

TaskHandle_t controlTaskHandle = NULL;
TaskHandle_t ultrasonicTaskHandle = NULL;
TaskHandle_t communicationTaskHandle = NULL;
TaskHandle_t ledTaskHandle = NULL;

SharedState state;
CommunicationManager comm;
void setup() {
  Serial.begin(BAUD_RATE);
  delay(500);
  Serial.println("INICIO SETUP");
  

  Serial.println("ANTES INIT MOTORS");
  initMotors();
  Serial.println("DESPUES INIT MOTORS");

  initIRSensors();
  Serial.println("DESPUES INIT IR");

  initUltrasonic();
  Serial.println("DESPUES INIT ULTRASONIC");

  initLed();
  Serial.println("DESPUES INIT LED");

  Serial.println("SETUP FINALIZADO");
}

void loop() {
  // Tarea Idle de FreeRTOS (prioridad 0)
  // Se ejecuta solo cuando las 4 tareas estan bloqueadas esperando su siguiente periodo
}