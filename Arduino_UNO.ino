
#include <Arduino_FreeRTOS.h>
#include <queue.h>
#include <FastLED.h>

#include "Configuration.h"
#include "UARTMessage.h"
#include "CommunicationManager.h"
#include "SharedState.h"
#include "Motors.h"
#include "IRSensors.h"
#include "LineControlTask.h"
#include "UltrasonicTask.h"
#include "LedTask.h"
#include "CommunicationTask.h"

// Variables para comprobar la creacion de las tareas
TaskHandle_t controlTaskHandle = NULL;
TaskHandle_t ultrasonicTaskHandle = NULL;
TaskHandle_t communicationTaskHandle = NULL;
TaskHandle_t ledTaskHandle = NULL;

SharedState state;
CommunicationManager comm;

// Funcion auxiliar para paralizar el sistema ante un error critico
void stopSystem() {
    stopMotors(); // Parar los motores para evitar accidentes

    while (1) {
    }
}
void setup() {

    Serial.begin(9600);
    // Inicializacion de los componentes 
    initMotors();
    initIRSensors();
    initUltrasonic();
    initLed();

    comm.begin();
    
    // Cola de eventos para CommunicationTask
    state.eventQueue = xQueueCreate(3, sizeof(UARTMessage));

    if (state.eventQueue == NULL) {
        Serial.println("ERROR CREANDO COLA");
        stopSystem();
    }
    // Usaremos los result para comprobar que se creen correctamente las tareas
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

    bool taskCreationStatus = (
        (resultLed == pdPASS) && 
        (resultCommunication == pdPASS) &&
        (resultUltrasonic == pdPASS) &&
        (resultControl == pdPASS)
    );

    if (!taskCreationStatus) {
        Serial.println(F("ERROR EN LA CREACION DE TAREAS"));
    }
}

void loop() {
}