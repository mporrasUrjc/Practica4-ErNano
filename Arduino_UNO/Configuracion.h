// Guardas de inclusion: evitan que el compilador incluya este archivo mas de una vez
#ifndef CONFIGURACION_H
#define CONFIGURACION_H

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
#define PIN_ITR20001_LEFT A2            // Sensor IR izquierdo
#define PIN_ITR20001_MIDDLE A1          // Sensor IR central
#define PIN_ITR20001_RIGHT A0           // Sensor IR derecho

// Controladora de motores DC (puente H integrado; los pines 5 y 6 usan PWM del Timer0)
#define PIN_Motor_STBY 3                // Habilitacion del puente H: HIGH activos, LOW apagados
#define PIN_Motor_AIN_1 7               // Grupo A (Derecha): HIGH adelante, LOW atras
#define PIN_Motor_PWMA 5                // Velocidad Derecha [0-255]
#define PIN_Motor_BIN_1 8               // Grupo B (Izquierda): HIGH adelante, LOW atras
#define PIN_Motor_PWMB 6                // Velocidad Izquierda [0-255]

// LED RGB integrado en la placa de expansion
#define PIN_RBGLED 4                    // Pin de datos del LED RGB
#define NUM_LEDS 1                      // Cantidad de LEDs direccionables en la placa
#define BRILLO_LED 25                   // Brillo reducido [0-255] para limitar consumo

// Calibracion sensores IR (ajustar en pista)
// En el ITR20001 las lecturas son bajas sobre el suelo de fondo y altas sobre la cinta negra
#define IR_VALOR_FONDO 120              // Lectura maxima medida sobre el suelo de fondo (sin linea)
#define IR_VALOR_NEGRO 750              // Lectura media sobre linea negra
#define IR_UMBRAL_DETECCION 350         // Umbral analogico para considerar "linea vista"

// Controlador PID y velocidad adaptativa (ajustar en pista)
#define VEL_MAX_RECTA 205               // Velocidad base maxima en recta [0-255]
#define VEL_MIN_CURVA 110               // Velocidad base minima en curva cerrada
#define VEL_APROXIMACION 85             // Velocidad reducida al aproximarse al obstaculo
#define GANANCIA_FRENO_CURVA 95.0f      // Frenado de velocidad base proporcional a |error|

// Ganancias PID sobre error analogico continuo en [-1.0, +1.0] (ajustar en pista)
#define PID_KP 155.0f                   // Respuesta proporcional
#define PID_KI 0.5f                     // Correccion integral suave
#define PID_KD 85.0f                    // Amortiguamiento derivativo
#define PID_LIMITE_INTEGRAL 20.0f       // Tope del acumulador integral (anti-windup)

// Velocidades en modo busqueda de linea (ajustar en pista)
#define VEL_BUSQUEDA_RAPIDA 135         // Rueda exterior en busqueda
#define VEL_BUSQUEDA_REVERSA -115       // Rueda interior en giro de busqueda

// Parametros de obstaculo y busqueda de linea
#define DIST_FRENADO_CM 22              // Empezar a frenar por debajo de 22 cm
#define DIST_PARADA_CM 7                // Objetivo parada (rango obligatorio [5-8] cm)
#define US_TIEMPO_MAX_US 3500UL         // Timeout ~60 cm (evita bloquear la CPU)
#define US_LECTURAS_CONFIRMACION 2      // Lecturas consecutivas para confirmar obstaculo

#define MUESTRAS_LINEA_PERDIDA 3        // Muestras seguidas sin linea antes de iniciar busqueda
#define TIEMPO_MAX_BUSQUEDA_MS 4800UL   // Tope de seguridad (< 5000 ms del guion)
#define TIEMPO_CAMBIO_GIRO_MS 900UL     // Invierte sentido de barrido tras 900 ms

// Periodos de tareas en ms (valores de time slices: 15, 30, 60, 120, 250, 500, 1000, 2000)
// En AVR portTICK_PERIOD_MS vale 16 ms, por lo que 30 ms garantiza al menos 1 tick real de espera
#define PERIODO_CONTROL_MS 30           // Periodo de la tarea de control PID
#define PERIODO_ULTRASONIDO_MS 60       // Periodo de medicion del HC-SR04 (evita ecos residuales)
#define PERIODO_COMUNICACIONES_MS 30    // Periodo de vaciado de cola UART y control de PING
#define PERIODO_LED_MS 60               // Periodo de actualizacion del LED RGB

// Prioridades FreeRTOS (mayor numero = mayor prioridad; nivel 0 reservado para la tarea Idle)
#define PRIO_CONTROL 4                  // Prioridad alta: seguir linea
#define PRIO_ULTRASONIDO 3              // Prioridad media-alta: obstaculos
#define PRIO_COMUNICACIONES 2           // Prioridad media: UART y PING
#define PRIO_LED 1                      // Prioridad baja: LED RGB (0 libre para Idle)

#define INTERVALO_PING_MS 4000UL        // PING cada 4 segundos exactos
#define INTERVALO_SALUDO_MS 1000UL      // Consulta de estado al ESP32 antes de salir
#define VELOCIDAD_SERIE 9600            // Baudios UART (debe coincidir con Serial2 del ESP32)

// Estados del robot
// Controlan la maquina de estados compartida entre todas las tareas
enum EstadoRobot : uint8_t {
  ESTADO_ESPERA_COMUNICACION = 0,       // Esperando READY del ESP32 (WiFi + MQTT conectados)
  ESTADO_SIGUE_LINEA,                   // Siguiendo la linea con PID
  ESTADO_BUSCA_LINEA,                   // Buscando la linea tras perderla
  ESTADO_FINALIZADO                     // Obstaculo detectado: vuelta terminada
};

#endif