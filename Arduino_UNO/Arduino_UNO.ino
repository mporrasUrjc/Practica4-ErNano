// Librerias externas necesarias
#include <Arduino_FreeRTOS.h>
#include <queue.h>
// Modulos propios del sistema
#include "Configuration.h"          // Pines, constantes de control, prioridades y periodos
#include "UARTMessage.h"            // Tipos de eventos y estructura de mensajes UART
#include "CommunicationManager.h"   // Serializacion JSON y lectura UART no bloqueante
#include "SharedState.h"            // Maquina de estados, estado compartido y cola FIFO
#include "Motors.h"                 // Control de bajo nivel de los motores DC
#include "IRSensors.h"              // Lectura analogica y centro de masas de los 3 sensores IR
#include "LineControlTask.h"        // Tarea de control PD, busqueda de linea y parada final
#include "UltrasonicTask.h"         // Tarea de deteccion de obstaculos y medicion en reposo
#include "LedTask.h"                // Tarea de indicacion visual mediante LED RGB
#include "CommunicationTask.h"      // Tarea de handshake UART, cola de eventos y PING

// Variables para comprobar la creacion de las tareas
TaskHandle_t controlTaskHandle = NULL;
TaskHandle_t ultrasonicTaskHandle = NULL;
TaskHandle_t communicationTaskHandle = NULL;
TaskHandle_t ledTaskHandle = NULL;

// Estado global compartido entre tareas y gestor de comunicaciones UART
SharedState state;
CommunicationManager comm;

// Funcion para detener los motores y bloquear la ejecucion ante un fallo critico de inicializacion
void stopSystem() {
    stopMotors();       // Se paran los motores para evitar accidentes
    while (1) {
    }
}
void setup() {
    // Se inicializa el puerto serie hardware para la comunicacion con el ESP32
    Serial.begin(BAUD_RATE);
    // Inicializacion de los perifericos del robot 
    initMotors();
    initIRSensors();
    initUltrasonic();
    initLed();

    comm.begin();
    
    // Se crea la cola FIFO con capacidad para 3 mensajes simultaneos hacia CommunicationTask
    state.eventQueue = xQueueCreate(3, sizeof(UARTMessage));

    if (state.eventQueue == NULL) {
        Serial.println(F("ERROR CREANDO COLA"));
        stopSystem();
    }
    
    // Creacion de las 4 tareas periodicas pasando la referencia al estado compartido
    // Parametros: (funcion, nombre, pila_en_bytes, parametro, prioridad, handle)
    BaseType_t resultControl = xTaskCreate( 
        LineControlTask,
        "Control",
        80,
        &state,
        CONTROL_PRIORITY,
        &controlTaskHandle
    );
    
    BaseType_t resultUltrasonic = xTaskCreate(
        UltrasonicTask,
        "Ultrasonic",
        60,
        &state,
        ULTRASONIC_PRIORITY,
        &ultrasonicTaskHandle
    );
    
    BaseType_t resultCommunication = xTaskCreate(
        CommunicationTask,
        "Communication",
        190,
        &state,
        COMMUNICATION_PRIORITY,
        &communicationTaskHandle
    );

    BaseType_t resultLed = xTaskCreate(
        LedTask,
        "LED",
        60,
        &state,
        LED_PRIORITY,
        &ledTaskHandle
    );

    // Se comprueba que todas las tareas se hayan reservado correctamente en RAM
    bool taskCreationStatus = (
        (resultLed == pdPASS) && 
        (resultCommunication == pdPASS) &&
        (resultUltrasonic == pdPASS) &&
        (resultControl == pdPASS)
    );

    if (!taskCreationStatus) {
        Serial.println(F("ERROR EN LA CREACION DE TAREAS"));
        stopSystem();
    }
    // En Arduino_FreeRTOS el planificador arranca automaticamente al terminar setup()
}

void loop() {
    // Tarea Idle de FreeRTOS: se ejecuta cuando todas las tareas estan bloqueadas
}