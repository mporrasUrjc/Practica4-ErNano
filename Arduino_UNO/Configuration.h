// Guardas de inclusion: evitan que el compilador incluya este archivo mas de una vez
#ifndef CONFIGURATION_H
#define CONFIGURATION_H

#include <Arduino.h>

// Identificadores de equipo ("team_name" e "id" de cada JSON enviado por MQTT)
#define TEAM_NAME "ErNano"
#define TEAM_ID "15"

// Sensor de ultrasonidos HC-SR04 para detectar el obstaculo de fin de vuelta
#define TRIG_PIN 13                     // Pin de disparo del pulso ultrasonico
#define ECHO_PIN 12                     // Pin de recepcion del eco de vuelta

// Sensores infrarrojos analogicos ITR20001 (lectura continua de 0 a 1023)
#define IR_PIN_LEFT A2                  // Sensor IR izquierdo
#define IR_PIN_MIDDLE A1                // Sensor IR central
#define IR_PIN_RIGHT A0                 // Sensor IR derecho

// Controladora de motores DC (puente H integrado y los pines 5 y 6 usan PWM del Timer0)
#define MOTOR_STBY_PIN 3                // Habilitacion del puente H: HIGH activos, LOW apagados
#define MOTOR_AIN1_PIN 7                // Grupo A (Derecha): HIGH adelante, LOW atras
#define MOTOR_PWMA_PIN 5                // Velocidad Derecha [0-255]
#define MOTOR_BIN1_PIN 8                // Grupo B (Izquierda): HIGH adelante, LOW atras
#define MOTOR_PWMB_PIN 6                // Velocidad Izquierda [0-255]

// LED RGB integrado en la placa de expansion
#define RGB_LED_PIN 4                   // Pin de datos del LED RGB
#define NUM_LEDS 1                      // Cantidad de LEDs direccionables en la placa
#define LED_BRIGHTNESS 25               // Brillo reducido [0-255] para limitar consumo

// Calibracion sensores IR (en el ITR20001 las lecturas son bajas en fondo y altas en negro)
#define IR_BACKGROUND_VALUE 450         // Lectura maxima medida sobre el suelo de fondo (sin linea)
#define IR_BLACK_VALUE 800              // Lectura media sobre linea negra
#define IR_DETECTION_THRESHOLD 600      // Umbral analogico para considerar "linea vista"

// Controlador PD y velocidad adaptativa en escala PWM [0-255]
#define MAX_STRAIGHT_SPEED 160          // Velocidad base maxima en recta 
#define MIN_CURVE_SPEED 80              // Velocidad base minima en curva cerrada
#define CURVE_BRAKING_GAIN 80.0f        // Frenado de velocidad base proporcional a |error|

// Ganancias PD sobre error analogico continuo en [-1.0, +1.0] 
#define PD_KP 65.0f                     // Respuesta proporcional suave para evitar sobreimpulso
#define PD_KD 105.0f                    // Amortiguamiento derivativo alto (KD > KP) para cortar oscilaciones

// Velocidades en modo busqueda de linea
#define SEARCH_FAST_SPEED 90            // Rueda exterior en busqueda
#define SEARCH_REVERSE_SPEED -70        // Rueda interior en giro de busqueda

// Parametros de deteccion de obstaculo y medicion final en reposo
#define STOP_DISTANCE_CM 15             // Umbral de disparo de frenada para detenerse en [5-8] cm
#define US_MAX_TIME_US 5800UL           // Timeout de echo (~100 cm) para no bloquear la CPU
#define US_CONFIRMATION_READINGS 2      // Lecturas consecutivas requeridas para confirmar obstaculo
#define STOP_SETTLE_TICKS 16            // Espera (~256 ms) tras frenar para absorber inercia y cabeceo
#define FINAL_US_SAMPLES 3              // Lecturas promediadas en reposo para la distancia final real
#define US_NO_ECHO_CM 999               // Valor en cm cuando no se recibe eco dentro del alcance maximo
#define BRAKE_REVERSE_SPEED -180        // Velocidad PWM en contramarcha [-255, 0] para frenar en seco
#define BRAKE_PULSE_TICKS 3             // Duracion del pulso de contramarcha en ticks AVR (3 ticks ~ 48 ms)

// Parametros de perdida y recuperacion de linea
#define LINE_LOST_SAMPLES 3             // Muestras seguidas sin linea antes de iniciar busqueda
#define MAX_SEARCH_TIME_MS 4800UL       // Tope de seguridad (< 5000 ms del guion)
#define DIRECTION_CHANGE_TIME_MS 900UL  // Invierte el sentido de barrido tras 900 ms

// Prioridades FreeRTOS (mayor numero = mayor prioridad donde nivel 0 reservado para la tarea Idle)
#define CONTROL_PRIORITY 4              // Prioridad alta: seguimiento de linea
#define ULTRASONIC_PRIORITY 3           // Prioridad media-alta: deteccion de obstaculos
#define COMMUNICATION_PRIORITY 2        // Prioridad media: UART y PING
#define LED_PRIORITY 1                  // Prioridad baja: LED RGB

// Periodo de cada tarea expresado en ticks de FreeRTOS (1 tick AVR ~ 16 ms)
#define CONTROL_PERIOD_TICKS 2          // ~32 ms
#define ULTRASONIC_PERIOD_TICKS 3       // ~48 ms
#define COMMUNICATION_PERIOD_TICKS 2    // ~32 ms
#define LED_PERIOD_TICKS 4              // ~64 ms

// Temporizacion y configuracion de comunicaciones serie
#define PING_INTERVAL_MS 4000UL         // Envio de PING cada 4 segundos exactos
#define HELLO_INTERVAL_MS 1000UL        // Envio periodico de HELLO mientras espera READY
#define BAUD_RATE 9600                  // Velocidad UART esperada (coincide con Serial2 del ESP32)
#define UART_BUFFER_SIZE 8              // Tamaño del buffer de recepcion de comandos cortos

#endif