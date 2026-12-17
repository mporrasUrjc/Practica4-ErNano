// Guardas de inclusion: evitan que el compilador incluya este archivo mas de una vez
#ifndef CONFIGURATION_H
#define CONFIGURATION_H

#include <Arduino.h>

// Identificadores de equipo
// Se incrustan en los campos "team_name" e "id" de cada JSON enviado por MQTT
#define TEAM_NAME "ErNano"
#define TEAM_ID "15"

// Definicion de pines
// Sensor de ultrasonidos HC-SR04 para detectar el obstaculo de fin de vuelta
#define TRIG_PIN 13                     // Pin de disparo del pulso ultrasonico
#define ECHO_PIN 12                     // Pin de recepcion del eco de vuelta

// Sensores infrarrojos analogicos ITR20001 (lectura continua de 0 a 1023)
#define IR_PIN_LEFT A2            // Sensor IR izquierdo
#define IR_PIN_MIDDLE A1          // Sensor IR central
#define IR_PIN_RIGHT A0           // Sensor IR derecho

// Controladora de motores DC (puente H integrado; los pines 5 y 6 usan PWM del Timer0)
#define MOTOR_STBY_PIN 3                // Habilitacion del puente H: HIGH activos, LOW apagados
#define MOTOR_AIN1_PIN 7               // Grupo A (Derecha): HIGH adelante, LOW atras
#define MOTOR_PWMA_PIN 5                // Velocidad Derecha [0-255]
#define MOTOR_BIN1_PIN 8               // Grupo B (Izquierda): HIGH adelante, LOW atras
#define MOTOR_PWMB_PIN 6                // Velocidad Izquierda [0-255]

// LED RGB integrado en la placa de expansion
#define RGB_LED_PIN 4                    // Pin de datos del LED RGB
#define NUM_LEDS 1                      // Cantidad de LEDs direccionables en la placa
#define LED_BRIGHTNESS 25                   // Brillo reducido [0-255] para limitar consumo

// Calibracion sensores IR (ajustar en pista)
// En el ITR20001 las lecturas son bajas sobre el suelo de fondo y altas sobre la cinta negra
#define IR_BACKGROUND_VALUE 450              // Lectura maxima medida sobre el suelo de fondo (sin linea)
#define IR_BLACK_VALUE 800                   // Lectura media sobre linea negra
#define IR_DETECTION_THRESHOLD 600           // Umbral analogico para considerar "linea vista"

// Controlador PD y velocidad adaptativa (ajustar en pista)
#define MAX_STRAIGHT_SPEED 160          // Velocidad base maxima en recta [0-255]
#define MIN_CURVE_SPEED 80              // Velocidad base minima en curva cerrada
#define CURVE_BRAKING_GAIN 80.0f        // Frenado de velocidad base proporcional a |error|

// Ganancias PD sobre error analogico continuo en [-1.0, +1.0] (ajustar en pista)
#define PD_KP 65.0f                     // Respuesta proporcional suave para evitar sobreimpulso
#define PD_KD 105.0f                    // Amortiguamiento derivativo alto (KD > KP) para cortar oscilaciones
// Velocidades en modo busqueda de linea (ajustar en pista)
#define SEARCH_FAST_SPEED 90         // Rueda exterior en busqueda
#define SEARCH_REVERSE_SPEED -70       // Rueda interior en giro de busqueda

// Parametros de obstaculo y parada real en reposo
#define STOP_DISTANCE_CM 15             // Disparo de frenada en seco desde velocidad normal para quedar en [5-6] cm
#define US_MAX_TIME_US 5800UL           // Timeout ~100 cm (evita bloquear la CPU)
#define US_CONFIRMATION_READINGS 2      // Lecturas consecutivas para confirmar obstaculo
#define STOP_SETTLE_TICKS 16            // Espera (~256 ms) tras frenar para absorber inercia y cabeceo
#define FINAL_US_SAMPLES 3              // Lecturas promediadas en reposo para la distancia final real

#define LINE_LOST_SAMPLES 3        // Muestras seguidas sin linea antes de iniciar busqueda
#define MAX_SEARCH_TIME_MS 4800UL   // Tope de seguridad (< 5000 ms del guion)
#define DIRECTION_CHANGE_TIME_MS 900UL     // Invierte sentido de barrido tras 900 ms

// Prioridades FreeRTOS (mayor numero = mayor prioridad; nivel 0 reservado para la tarea Idle)
#define CONTROL_PRIORITY 3                  // Prioridad alta: seguir linea
#define ULTRASONIC_PRIORITY 2              // Prioridad media-alta: obstaculos
#define COMMUNICATION_PRIORITY 1           // Prioridad media: UART y PING
#define LED_PRIORITY 0                      // Prioridad baja: LED RGB (0 libre para Idle)

// Periodo de cada tarea expresado en ticks de FreeRTOS
#define CONTROL_PERIOD_TICKS       2  // ~32 ms
#define ULTRASONIC_PERIOD_TICKS    3  // ~48 ms
#define COMMUNICATION_PERIOD_TICKS 2  // ~32 ms
#define LED_PERIOD_TICKS           4  // ~64 ms

#define PING_INTERVAL_MS 4000UL        // PING cada 4 segundos exactos
#define HELLO_INTERVAL_MS 1000UL      // Consulta de estado al ESP32 antes de salir
#define BAUD_RATE 9600                  // Baudios UART (debe coincidir con Serial2 del ESP32)
#define UART_BUFFER_SIZE 8

#endif