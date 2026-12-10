// PRACTICA 4 SETR - Robot Siguelineas con FreeRTOS y PID (ARDUINO UNO)
// Equipo: ErNano | ID: 15

// Librerias externas necesarias
#include <Arduino_FreeRTOS.h>
#include <queue.h>
#include <FastLED.h>

// Inclusion ordenada de modulos propios (evita declarar variables 'extern')
#include "Configuracion.h"          // Pines, calibracion PID, constantes y estados
#include "UARTMessage.h"            // Enum Action y estructura UARTMessage
#include "CommunicationManager.h"   // Serializacion JSON (ArduinoJson v7) y handshake UART
#include "EstadoCompartido.h"       // Variables globales volatile y cola de eventos
#include "Motores.h"                // Control de bajo nivel de los motores DC
#include "SensoresIR.h"             // Lectura analogica y centro de masas de los 3 IR
#include "TareaControl.h"           // Tarea 1 (Prioridad 4): PID, busqueda y fin de vuelta
#include "TareaUltrasonido.h"       // Tarea 2 (Prioridad 3): deteccion de obstaculos
#include "TareaLed.h"               // Tarea 3 (Prioridad 1): LED RGB obligatorio
#include "TareaComunicaciones.h"    // Tarea 4 (Prioridad 2): UART, cola JSON y PING cada 4 s

void setup() {
  // Se inicializa el puerto serie hacia el ESP32 y todos los perifericos del robot
  gestorComunicaciones.begin(VELOCIDAD_SERIE);

  iniciarMotores();
  iniciarSensoresIR();
  iniciarUltrasonido();
  iniciarLed();

  // Se crea la cola FIFO de eventos para FreeRTOS
  // 4 huecos bastan para la rafaga final (3 mensajes) y se reserva SRAM para ArduinoJson
  colaEventos = xQueueCreate(4, sizeof(UARTMessage));

  // Crea las 4 tareas solo si la cola se reservo correctamente en RAM
  if (colaEventos != NULL) {
    // Pila de 256 B en Comms para ejecutar serializeJson() con margen suficiente en RAM
    // Parametros xTaskCreate: (funcion, nombre, pila_en_bytes, parametro, prioridad, handle)
    xTaskCreate(TareaControlLinea, "Control", 180, NULL, PRIO_CONTROL, NULL);
    xTaskCreate(TareaUltrasonido, "Ultra", 120, NULL, PRIO_ULTRASONIDO, NULL);
    xTaskCreate(TareaComunicaciones, "Comms", 260, NULL, PRIO_COMUNICACIONES, NULL);
    xTaskCreate(TareaEstadoLed, "LedRGB", 120, NULL, PRIO_LED, NULL);
  }

  // En Arduino_FreeRTOS el planificador arranca automaticamente al terminar setup()
}

void loop() {
  // Tarea Idle de FreeRTOS (prioridad 0)
  // Se ejecuta solo cuando las 4 tareas estan bloqueadas esperando su siguiente periodo
}