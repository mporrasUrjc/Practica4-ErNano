# Práctica 4: Robot sigue-líneas autónomo con FreeRTOS y telemetría MQTT

**Grado:** Ingeniería Robótica Software - Universidad Rey Juan Carlos (URJC)

**Asignatura:** Sistemas Empotrados y de Tiempo Real (SETR)

---

## Equipo y datos del proyecto

- **Equipo:** `ErNano`
- **ID:** `15`
- **Integrantes:** Jorge Merás Ordax · Marcos Porras Casarrubios
- **Topic MQTT:** `/SETR/2026/15/`
- **Broker MQTT:** `193.147.79.117:21883`

---

## Tabla de contenidos

1. [Introducción y objetivos](#1-introducción-y-objetivos)
2. [Arquitectura y estructura del repositorio](#2-arquitectura-y-estructura-del-repositorio)
3. [Hardware y mapa de conexiones](#3-hardware-y-mapa-de-conexiones)
4. [Calibración de sensores IR y procesamiento analógico](#4-calibración-de-sensores-ir-y-procesamiento-analógico)
5. [Planificación en tiempo real con FreeRTOS](#5-planificación-en-tiempo-real-con-freertos)
6. [Control PD, búsqueda de línea y frenado de precisión](#6-control-pd-búsqueda-de-línea-y-frenado-de-precisión)
7. [Comunicación serie (UART), protocolo JSON y telemetría MQTT](#7-comunicación-serie-uart-protocolo-json-y-telemetría-mqtt)
8. [Resumen de decisiones de diseño](#8-resumen-de-decisiones-de-diseño)
9. [Instalación, configuración y despliegue](#9-instalación-configuración-y-despliegue)
10. [Pruebas, telemetría y demostración](#10-pruebas-telemetría-y-demostración)

---

## 1. Introducción y objetivos

En esta práctica se ha diseñado e implementado el software de un robot sigue-líneas autónomo basado en una arquitectura dual **Arduino UNO + AI-Thinker ESP32-CAM**. El objetivo es completar el circuito siguiendo la línea negra a la mayor velocidad estable posible sin salirse, detener el robot dentro del rango de **5 a 8 cm** antes del obstáculo final y enviar en tiempo real toda la telemetría de la vuelta mediante **MQTT**.

Para organizar la ejecución de las tareas y dar prioridad al control del robot, se ha implementado el firmware del Arduino UNO sobre **FreeRTOS**, incluyendo también todas las funcionalidades opcionales del guion:

- Seguimiento continuo aprovechando el rango analógico de los sensores IR con un controlador PD y velocidad adaptativa.
- Detección filtrada de obstáculos con contrafrenado activo y medición final promediada en reposo.
- Recuperación activa de línea (`LINE_LOST`, `INIT_LINE_SEARCH`, `STOP_LINE_SEARCH` y `LINE_FOUND`).
- Cálculo y envío del porcentaje de tiempo que la línea ha sido visible (`VISIBLE_LINE`).
- Comunicación serie bidireccional (UART) entre Arduino UNO y ESP32-CAM, con publicación MQTT a través de WiFi (`eduroam` o red personal).

---

## 2. Arquitectura y estructura del repositorio

El sistema está formado por dos nodos conectados mediante UART a **9600 bps**. El Arduino UNO se encarga del control del robot, mientras que el ESP32-CAM gestiona la conexión WiFi y el envío de los datos al broker MQTT:

1. **Control en tiempo real (Arduino UNO con FreeRTOS):**
   - **Sensado y actuación:** `LineControlTask` (prioridad 4, ~32 ms) lee los 3 sensores IR analógicos (`A0-A2`) y controla los 4 motores DC mediante el puente H (`D3`, `D5-D8`). En paralelo, `UltrasonicTask` (prioridad 3, ~48 ms) muestrea el sensor ultrasónico `HC-SR04` (`D12-D13`) para detectar el obstáculo y tomar la medida final en parado.
   - **Estado compartido:** Todas las tareas acceden a `SharedState`, que protege las variables multibyte con secciones críticas y usa una cola FIFO (`eventQueue` de 3 elementos) para desacoplar la generación de eventos del envío por puerto serie.
   - **LED y comunicaciones:** `LedTask` (prioridad 1, ~64 ms) actualiza el LED RGB (`D4`), mientras `CommunicationTask` (prioridad 2, ~32 ms) gestiona el handshake inicial (`HELLO` / `READY`), vacía `eventQueue` y envía los `PING` cada 4 s serializados en JSON.
2. **Pasarela IoT (AI-Thinker ESP32-CAM):**
   - **Enlace serie (`Serial2`):** Recibe las tramas terminadas en `\n` desde el Arduino por los pines `GPIO 33` (`RXD2`) y `GPIO 4` (`TXD2`) con un buffer RX ampliado a 1024 B, dejando `Serial` (USB) libre para depuración.
   - **WiFi y MQTT:** `CommunicationManager` gestiona la conexión a `eduroam` (WPA2-PEAP) o a una red personal, abre sesión con el broker `193.147.79.117:21883`, avisa al Arduino con `READY` y publica en `/SETR/2026/15/` los mensajes recibidos por serie que comienzan con `{`.

### Flujo de datos entre módulos

| Origen | Destino | Canal / Mecanismo | Datos intercambiados |
| :--- | :--- | :--- | :--- |
| Sensores IR (`A0-A2`) | `LineControlTask` | ADC 10 bits | Lecturas continuas `[0-1023]` -> error en `[-1.0, +1.0]` |
| `LineControlTask` | Puente H (`D3`, `D5-D8`) | PWM + digital | Velocidades diferenciales `[-255, +255]` y contrafrenado |
| `UltrasonicTask` | `LineControlTask` | `SharedState` (sección crítica) | Bandera de parada, distancia en reposo y `finalDistanceReady` |
| `LineControlTask` | `CommunicationTask` | Cola FIFO `eventQueue` (x3) | Estructuras `UARTMessage` sin bloqueo |
| `SharedState` | `LedTask` -> LED RGB (`D4`) | Lectura de estado + `FastLED` | Estado visual (azul, verde o rojo) |
| `CommunicationTask` | ESP32-CAM (`Serial2`) | UART 9600 bps (`8N1`) | `HELLO\n`, `READY\n` y payloads JSON terminados en `\n` |
| ESP32-CAM | Broker MQTT (`193.147.79.117`) | WiFi + `Adafruit_MQTT` | Publicación JSON en `/SETR/2026/15/` |

### Estructura de carpetas

```text
.
├── Arduino_UNO/
│   ├── Arduino_UNO.ino          # Inicializacion, cola FIFO y creacion de las 4 tareas FreeRTOS
│   ├── Configuration.h          # Pines, calibracion IR, ganancias PD, prioridades y periodos
│   ├── UARTMessage.h            # Enum Action (9 eventos MQTT) y struct UARTMessage
│   ├── SharedState.h            # Maquina de estados, accesores atomicos y enqueueEvent()
│   ├── IRSensors.h              # Lectura analogica, normalizacion y centro de masas
│   ├── Motors.h                 # Control PWM con signo [-255, +255] y frenado por contramarcha
│   ├── LineControlTask.h        # Tarea 1 (Prioridad 4): PD adaptativo, busqueda y cierre de vuelta
│   ├── UltrasonicTask.h         # Tarea 2 (Prioridad 3): deteccion en marcha y medicion en reposo
│   ├── CommunicationTask.h      # Tarea 4 (Prioridad 2): handshake HELLO/READY, cola y PING (4 s)
│   ├── CommunicationManager.h   # Serializacion JSON con F() y lectura UART no bloqueante
│   └── LedTask.h                # Tarea 3 (Prioridad 1): LED RGB con actualizacion diferencial
├── ESP32/
│   ├── ESP32.ino                # Bucle principal de pasarela UART <-> MQTT y reintentos READY
│   ├── CommunicationManager.h   # Declaracion de Serial2, WiFi y cliente Adafruit_MQTT
│   ├── CommunicationManager.cpp # Implementacion de conexion EDUROAM/PERSONAL y publicacion
│   └── CredentialsTemplate.h    # Plantilla de credenciales (Credentials.h excluido en .gitignore)
└── README.md
```

Toda la configuración del robot (pines, umbrales IR, ganancias del PD, velocidades, parámetros de frenado, prioridades y periodos) está centralizada en `Arduino_UNO/Configuration.h`. De este modo, es posible ajustar cualquier parámetro desde un único archivo entre pruebas o entre las rondas de examen, sin necesidad de buscar constantes repartidas por distintos ficheros.

---

## 3. Hardware y mapa de conexiones

| Subsistema | Pines en Arduino UNO | Configuración |
| :--- | :--- | :--- |
| **Sensores IR (`ITR20001`)** | `A2` (Izq), `A1` (Centro), `A0` (Der) | Entrada analógica continua `[0-1023]` |
| **Ultrasonido (`HC-SR04`)** | `D13` (`TRIG`), `D12` (`ECHO`) | Disparo de 10 µs y timeout de 5800 µs (~100 cm) |
| **Motores DC (Puente H)** | `STBY: D3`, Der (`AIN1: D7`, `PWMA: D5`), Izq (`BIN1: D8`, `PWMB: D6`) | Control diferencial PWM `[0-255]` sobre `Timer0` con inversión |
| **LED RGB (NeoPixel)** | `D4` (`RGB_LED_PIN`) | 1 LED con `FastLED`, brillo limitado a `25` |
| **Enlace UART (ESP32)** | UNO `D0/D1` <-> ESP32 `Serial2` (`RXD2: 33`, `TXD2: 4`) | Switch `S1` en `CAM` en ejecución (`UPLOAD` al flashear) |

En el ATmega328P los pines PWM de los motores (`D5` y `D6`) utilizan el **`Timer0`** (el mismo que emplea `millis()`), mientras que `Arduino_FreeRTOS` utiliza el Watchdog Timer (WDT) para generar su tick, por lo que no comparte el temporizador utilizado para generar las señales PWM. Asimismo, el brillo del LED RGB se limita a `LED_BRIGHTNESS = 25` (sobre 255) para reducir el consumo en el carril de alimentación compartido y prevenir caídas de tensión durante los picos de corriente del arranque o el contrafrenado.

### Incidencia de hardware y montaje desde cero

Durante el desarrollo se detectó un fallo en la placa Arduino UNO de la unidad inicial que impedía utilizar el robot de forma autónoma sin estar conectado al ordenador. Esta incidencia obligó a sustituir el robot y realizar el montaje completo de una nueva unidad. Aunque supuso tener que repetir parte del trabajo, también permitió conocer mejor el hardware, el cableado entre placas, la distribución de los sensores y motores y el funcionamiento de la placa de expansión.

---

## 4. Calibración de sensores IR y procesamiento analógico

Para aprovechar el rango analógico completo de los sensores `ITR20001` y no tratarlos como entradas binarias, se midieron en el laboratorio las lecturas crudas del ADC (`0-1023`) con el robot parado sobre el suelo real del circuito, comprobando distintas zonas del fondo y de la cinta negra. A partir de esas medidas se fijaron en `Configuration.h`:

| Parámetro | Valor | Significado experimental |
| :--- | :---: | :--- |
| `IR_BACKGROUND_VALUE` | `450` | Lectura máxima medida sobre el suelo de fondo (sin línea) |
| `IR_BLACK_VALUE` | `800` | Lectura media medida sobre la línea negra |
| `IR_DETECTION_THRESHOLD` | `600` | Umbral analógico intermedio para declarar línea detectada |

Con estos límites, `IRSensors.h` ejecuta dos pasos en cada ciclo:

1. **Normalización con saturación (`normalizeIR`):** Convierte cada lectura cruda $r_i$ al rango $n_i \in [0.0, 1.0]$, evitando realizar divisiones en coma flotante cuando el sensor está saturado por debajo de `450` ($n_i = 0$) o por encima de `800` ($n_i = 1$):
   $$n_i = \frac{r_i - 450}{800 - 450}, \quad \text{para } 450 < r_i < 800$$
   Saturar la salida en $[0.0, 1.0]$ evita que lecturas puntuales fuera del rango calibrado generen pesos negativos o mayores que 1 que alterarían el cálculo del centro de masas.
2. **Error continuo por centro de masas ponderado:** Aplicando los pesos $-1$ (izquierda), $0$ (centro) y $+1$ (derecha), se obtiene un error suave en $[-1.0, +1.0]$ siempre que $n_L + n_C + n_R > 0.05$ (evitando divisiones por cero y amplificaciones de ruido sobre el fondo):
   $$e = \frac{-1.0 \cdot n_L + 1.0 \cdot n_R}{n_L + n_C + n_R}$$

La bandera `onLine` se activa si cualquiera de los tres sensores supera `600`, sirviendo tanto para el color obligatorio del LED RGB como para calcular `VISIBLE_LINE`. Para que ese porcentaje refleje únicamente la vuelta real, `LineControlTask` reinicia `totalSamples` y `visibleSamples` en `WAITING_FOR_COMM` y solo acumula lecturas durante `FOLLOW_LINE` y `LINE_SEARCH`, sin contabilizar el tiempo en espera antes de recibir `READY` ni el tiempo de asentamiento tras frenar.

---

## 5. Planificación en tiempo real con FreeRTOS

### Modelo de ejecución y planificador en AVR

En el Arduino UNO se emplea `Arduino_FreeRTOS` con **planificación apropiativa por prioridades fijas**. En el ATmega328P la base de tiempos del kernel procede del *Watchdog Timer* (WDT) configurado con `WDTO_15MS`, que establece un periodo nominal de **1 tick $\approx$ 16 ms**, con una frecuencia nominal de unos **62 Hz** según la configuración de la biblioteca. Los periodos de las tareas se expresan como múltiplos de ese tick (`2`, `3` y `4` ticks), asumiendo la pequeña variación propia del oscilador del WDT.

La prioridad `0` queda reservada para la tarea *Idle* (la función `loop()` vacía). Durante `setup()` se crea la cola FIFO (`eventQueue`) y se inicializan las cuatro tareas mediante `xTaskCreate()`, pasando a cada una el puntero `&state` de la estructura global `SharedState`. A continuación se comprueba que la cola se ha creado correctamente (verificando que el identificador devuelto no sea `NULL`) y que todas las llamadas a `xTaskCreate()` devuelven `pdPASS` y si alguna de estas reservas de memoria falla, `stopSystem()` deshabilita los motores y bloquea la ejecución. Una vez superadas estas comprobaciones, el planificador arranca automáticamente.

### Tabla de tareas, prioridades y pilas

| Tarea | Prioridad | Periodo (ticks / ms aprox.) | Frecuencia aprox. | Pila (`xTaskCreate`) | Responsabilidad |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **`LineControlTask`** | **4** (Alta) | `2` ticks (~32 ms) | ~31 Hz | `80` | Lectura IR, control PD, búsqueda de línea y parada final |
| **`UltrasonicTask`** | **3** (Media-Alta) | `3` ticks (~48 ms) | ~21 Hz | `60` | Detección de obstáculos y medición final en reposo |
| **`CommunicationTask`** | **2** (Media) | `2` ticks (~32 ms) | ~31 Hz | `190` | Handshake UART, vaciado de `eventQueue` y `PING` cada 4 s |
| **`LedTask`** | **1** (Baja) | `4` ticks (~64 ms) | ~16 Hz | `60` | Indicador visual RGB (azul / verde / rojo) |

Aunque `LineControlTask` y `CommunicationTask` comparten periodo (`2` ticks), las prioridades se han asignado por **criticidad física**: control de trayectoria (`4`) y ultrasonido (`3`) pueden expropiar la CPU a las comunicaciones (`2`) y al LED (`1`), dando prioridad al seguimiento de línea frente al envío de `PING`.

Dado que el ATmega328P dispone únicamente de 2048 bytes de SRAM, la pila de cada tarea se ha dimensionado teniendo en cuenta las operaciones que realiza: `CommunicationTask` recibe la mayor reserva (`190`) debido a las llamadas a `Serial.print()`, la variable local `UARTMessage` y el buffer de entrada, `LineControlTask` cuenta con `80` para las variables en coma flotante del PD y los contadores y `UltrasonicTask` y `LedTask`, con una lógica más ligera, operan con `60`.

### Periodicidad con `xTaskDelayUntil()` y resincronización

Las cuatro tareas utilizan **`xTaskDelayUntil(&lastWakeTime, PERIOD_TICKS)`** en lugar de `vTaskDelay()` para evitar la deriva temporal acumulada y mantener estable el periodo de muestreo $T_s$ del PD. Cuando una tarea realiza una espera excepcional con `vTaskDelay()` (el pulso de contramarcha en `LineControlTask` o la espera de asentamiento y muestreo en reposo en `UltrasonicTask`), al terminar se resincroniza `lastWakeTime = xTaskGetTickCount()` para que FreeRTOS no lance varias iteraciones consecutivas al retomar el bucle periódico.

### Máquina de estados (`RobotState`)

El ciclo completo de la vuelta se gestiona mediante 5 estados (`enum RobotState : uint8_t` en `SharedState.h`):

| Estado | Comportamiento y LED | Condición de transición | Estado destino y eventos MQTT |
| :--- | :--- | :--- | :--- |
| **`WAITING_FOR_COMM`** | Motores deshabilitados, estadísticas a cero, envío de `HELLO` cada 1 s. **LED Azul**. | Recepción de `READY` desde el ESP32-CAM. | -> **`FOLLOW_LINE`** (fija `startLapMs`, envía `START_LAP` y primer `PING`). |
| **`FOLLOW_LINE`** | Control PD adaptativo, actualización de `lastDirection` y conteo IR. **LED Verde** (o rojo en pérdidas puntuales). | 3 lecturas IR seguidas sin línea (`LINE_LOST_SAMPLES`).<br><br>2 lecturas US seguidas $\le 15\text{ cm}$ (`obstacleStopRequested`). | -> **`LINE_SEARCH`** (envía `LINE_LOST` e `INIT_LINE_SEARCH`).<br><br>-> **`STOPPING_OBSTACLE`** (contrafrenado activo y congelación de `stopElapsedTimeMs`). |
| **`LINE_SEARCH`** | Giro sobre su propio eje (`90`/`-70` PWM) hacia `lastDirection`, invirtiendo a los `900 ms` (detiene los motores a los `4800 ms`). **LED Rojo**. | Cualquier sensor IR detecta línea (`onLine == true`).<br><br>2 lecturas US seguidas $\le 15\text{ cm}$ (`obstacleStopRequested`). | -> **`FOLLOW_LINE`** (iguala `lastError`, envía `STOP_LINE_SEARCH` y `LINE_FOUND`).<br><br>-> **`STOPPING_OBSTACLE`** (contrafrenado activo y congelación de `stopElapsedTimeMs`). |
| **`STOPPING_OBSTACLE`** | Motores apagados, `PING` pausados y espera `STOP_SETTLE_TICKS` + media de 3 lecturas US en parado. | `UltrasonicTask` termina el promediado y activa `finalDistanceReady`. | -> **`FINISHED_LAP`** (envía `OBSTACLE_DETECTED`, `END_LAP` y `VISIBLE_LINE`). |
| **`FINISHED_LAP`** | Motores deshabilitados (`STBY = LOW`). **LED Azul**. | Reinicio físico del robot para otra ronda. | *(Estado terminal)* |

### Concurrencia y sincronización entre tareas

- **Propiedad exclusiva de los motores:** Aunque `UltrasonicTask` detecta el obstáculo, nunca actúa directamente sobre el puente H, únicamente activa `obstacleStopRequested` para que sea `LineControlTask` quien ejecute el frenado. De esta forma se evitan condiciones de carrera sobre los pines PWM sin necesidad de consumir RAM en mutex.
- **Secciones críticas para variables multibyte:** En un AVR de 8 bits, leer o escribir un `bool` o `uint8_t` es atómico, pero acceder a `uint16_t obstacleDistance` o `uint32_t startLapMs` requiere varias instrucciones. `SharedState.h` protege sus *getters* y *setters* con `taskENTER_CRITICAL()` y `taskEXIT_CRITICAL()` para evitar lecturas corruptas ante un cambio de contexto.
- **Cola FIFO de estructuras binarias (`eventQueue`):** En lugar de encolar cadenas JSON completas, `eventQueue` almacena 3 estructuras `UARTMessage` (~12 bytes cada una, unos 36 bytes en total). `LineControlTask` encola sin bloquear (`xQueueSend(..., 0)`) y `CommunicationTask` extrae como máximo 3 mensajes por ciclo (`for (uint8_t i = 0; i < 3; i++)`), acotando el trabajo por iteración y permitiendo vaciar en un solo ciclo el bloque final de cierre (`OBSTACLE_DETECTED`, `END_LAP` y `VISIBLE_LINE`).
- **Relectura de estado antes del `PING`:** Dado que enviar varios JSON a 9600 bps puede tardar varias decenas de milisegundos, `LineControlTask` puede expropiar la CPU durante la transmisión y llevar el robot a `STOPPING_OBSTACLE` o `FINISHED_LAP`. Por ello `CommunicationTask` vuelve a leer `state->robotState` justo después de vaciar la cola para no emitir un `PING` residual una vez finalizada la vuelta.

---

## 6. Control PD, búsqueda de línea y frenado de precisión

### Elección del controlador PD adaptativo

Se descartó el control binario porque genera correcciones bruscas a alta velocidad, y también el control puramente proporcional (P) porque tiende a oscilar al volver al centro tras cada curva. Tampoco se añadió término integral (I): con 3 sensores tan próximos no existe un error estacionario constante que compensar, y en un circuito con curvas enlazadas acumular error integral durante giros cerrados o pérdidas breves de línea puede desestabilizar al robot al salir de la curva.

Dado que `LineControlTask` se ejecuta a periodo fijo $T_s \approx 32\text{ ms}$, $\Delta t$ se absorbe directamente dentro de $K_d$, evitando una división extra en coma flotante en cada ciclo:

$$u_k = K_p \cdot e_k + K_d \cdot (e_k - e_{k-1})$$

Los valores base configurados en `Configuration.h` para el modo normal son:

| Parámetro | Constante en código | Valor | Función en el control |
| :--- | :--- | :---: | :--- |
| Ganancia proporcional | `PD_KP` | `65.0` | Corrección progresiva proporcional a la desviación lateral |
| Ganancia derivativa | `PD_KD` | `105.0` | Amortiguamiento alto ($K_d > K_p$) para estabilizar rectas y curvas |
| Velocidad máxima en recta | `MAX_STRAIGHT_SPEED` | `160` | Velocidad base PWM cuando $e_k \approx 0$ |
| Velocidad mínima en curva | `MIN_CURVE_SPEED` | `80` | Suelo de velocidad base en curvas cerradas |
| Frenado en curva | `CURVE_BRAKING_GAIN` | `80.0` | Reducción lineal de la velocidad base según $\lvert e_k \rvert$ |

**Experiencia de ajuste en pista (`PD_KD` alto):** Durante las pruebas se comprobó que utilizar un valor de `PD_KD` superior a `PD_KP` (`105.0` frente a `65.0`) ayudaba a reducir el serpenteo en las rectas y las oscilaciones al entrar y salir de las curvas, consiguiendo una trayectoria más estable.

### Velocidad adaptativa y giro diferencial con inversión

La velocidad base no es constante, sino que se adapta al error actual para circular más rápido en recta y mantener el control en curva:

$$v_{\text{base}} = \mathrm{constrain}\left(160 - 80.0 \cdot |e_k|,\, 80,\, 160\right)$$

A partir de $v_{\text{base}}$ y la corrección $u_k$, `Motors.h` aplica control diferencial saturado en `[-255, +255]`:

$$v_{\text{izq}} = \mathrm{constrain}(v_{\text{base}} + u_k,\; -255,\; 255), \qquad v_{\text{der}} = \mathrm{constrain}(v_{\text{base}} - u_k,\; -255,\; 255)$$

`setMotorsSpeed()` admite velocidades negativas: si en una curva cerrada $u_k$ supera a $v_{\text{base}}$, la rueda interior invierte su sentido de giro (`AIN1`/`BIN1` a `LOW`), reduciendo el radio de giro sin perder autoridad de control. La saturación en `[-255, 255]` evita además el desbordamiento de 8 bits en `analogWrite()`.

### Ajuste entre modo normal y modo rápido

Al estar todos los parámetros centralizados en `Configuration.h`, pasar de la configuración conservadora (**modo normal**) al **modo rápido** no requiere modificar la lógica de las tareas, sino recalibrar de forma conjunta tres bloques de constantes:

- **Ganancias del PD (`PD_KP`, `PD_KD`):** Se reajustan para responder con mayor rapidez al aumentar la velocidad de paso manteniendo la estabilidad en recta y en curva.
- **Parámetros de seguimiento, búsqueda y frenado:** Se modifican los parámetros de seguimiento (`MAX_STRAIGHT_SPEED`, `MIN_CURVE_SPEED` y `CURVE_BRAKING_GAIN`), junto con las velocidades de recuperación (`SEARCH_FAST_SPEED`, `SEARCH_REVERSE_SPEED`) y la intensidad del pulso de contramarcha (`BRAKE_REVERSE_SPEED`).
- **Temporización de parada del ultrasonido (`STOP_SETTLE_TICKS` y `BRAKE_PULSE_TICKS`):** Al frenar desde una velocidad mayor, también se ajustan los ticks de espera del ultrasonido para asegurar que el robot quede detenido y asentado antes de tomar las 3 muestras finales y publicar los eventos de cierre por MQTT.

| Parámetro (`Configuration.h`) | Modo normal | Modo rápido |
| :--- | :---: | :---: |
| `PD_KP` / `PD_KD` | `65.0` / `105.0` | `XX.X` / `XX.X` |
| `MAX_STRAIGHT_SPEED` / `MIN_CURVE_SPEED` | `160` / `80` | `XXX` / `XX` |
| `CURVE_BRAKING_GAIN` | `80.0` | `XX.X` |
| `SEARCH_FAST_SPEED` / `SEARCH_REVERSE_SPEED` | `90` / `-70` | `XX` / `-XX` |
| `BRAKE_REVERSE_SPEED` / `BRAKE_PULSE_TICKS` | `-180` / `3` | `-XXX` / `X` |
| `STOP_SETTLE_TICKS` | `16` | `XX` |

### Recuperación de línea (`LINE_SEARCH`) y transición al seguimiento

1. **Filtro anti-ruido:** Se exigen `LINE_LOST_SAMPLES = 3` ciclos consecutivos sin detectar línea (~96 ms) antes de iniciar la búsqueda y emitir `LINE_LOST` + `INIT_LINE_SEARCH`, evitando falsos disparos por reflejos del suelo.
2. **Barrido con memoria de dirección:** En `FOLLOW_LINE` la variable `lastDirection` solo se actualiza cuando $|e_k| > 0.15$ para que el ruido en recta no altere el lado recordado. Al perder la línea, el robot gira sobre su propio eje (`90` / `-70` PWM) hacia ese lado y, si tras `900 ms` (`DIRECTION_CHANGE_TIME_MS`) no la localiza, invierte el sentido de giro.
3. **Tiempo límite y reenganche suave:** Si el robot no consigue recuperar la línea antes de alcanzar `4800 ms` (`MAX_SEARCH_TIME_MS`, por debajo del límite de 5 s), detiene los motores. Si alguno de los sensores detecta la línea antes de alcanzar ese límite, se actualiza `lastError` con el error de la nueva lectura antes de volver a `FOLLOW_LINE`, evitando un cambio brusco en la corrección derivativa. A continuación se encola `STOP_LINE_SEARCH` seguido de `LINE_FOUND` (protegido por `lostLineSent`).

### Detección de obstáculos y parada en dos fases (`[5-8] cm`)

- **Timeout corto y redondeo entero:** `measureDistance()` limita `pulseIn()` a `US_MAX_TIME_US = 5800 µs` (~100 cm) para no bloquear FreeRTOS en ausencia de eco, y convierte a centímetros mediante redondeo entero `(duration + 29UL) / 58UL` sin usar punto flotante.
- **Doble confirmación:** `UltrasonicTask` exige `2` lecturas consecutivas $\le 15\text{ cm}$ (`STOP_DISTANCE_CM`) antes de almacenar la distancia preliminar y activar `obstacleStopRequested`.
- **Contrafrenado cooperativo y congelación del tiempo:** Cuando se activa `obstacleStopRequested`, `LineControlTask` invoca `stopMotorsImmediately()`, aplicando un pulso de contramarcha (`BRAKE_REVERSE_SPEED = -180` PWM durante `3` ticks / ~48 ms) mediante `vTaskDelay()` (cediendo la CPU a FreeRTOS en vez de usar `delay()`) antes de apagar el puente H (`STBY = LOW`). En ese mismo instante se congela `stopElapsedTimeMs` para no sumar el asentamiento posterior al tiempo de vuelta.
- **Medición final en reposo (`STOPPING_OBSTACLE`):** Ya detenido y con los `PING` pausados, `UltrasonicTask` espera `STOP_SETTLE_TICKS` (`16` ticks, ~256 ms en modo normal) para que el robot se asiente y realiza `3` lecturas espaciadas `48 ms` entre sí para reducir la interferencia de ecos residuales. Calcula la media redondeada de las muestras válidas (o conserva la última lectura preliminar si el obstáculo queda en zona ciega $< 2\text{ cm}$) y activa `finalDistanceReady` para que `LineControlTask` pase a `FINISHED_LAP` y encole `OBSTACLE_DETECTED`, `END_LAP` y `VISIBLE_LINE`.

#### Comparativa del contrafrenado frente a otras estrategias

| Estrategia de frenado | Comportamiento en pista | Precisión en `[5-8] cm` | Impacto en el tiempo (`END_LAP`) |
| :--- | :--- | :--- | :--- |
| **Parada pasiva (sin contrafrenado)**<br>*Cortar PWM y bajar `STBY`* | El robot continúa desplazándose varios centímetros por inercia de forma variable según la batería y la velocidad de entrada. | **Baja:** existe alto riesgo de sobrepasar el límite, colisionar o tener que activar la parada con demasiada antelación. | Bajo, pero con alto riesgo de penalización por distancia o colisión. |
| **Reducción gradual de velocidad**<br>*Rampa progresiva al acercarse* | El robot comienza a decelerar con mucha antelación y recorre todo el tramo final cada vez más despacio hasta detenerse. | **Alta:** llegada muy controlada al rango objetivo. | **Negativo:** empeora significativamente el tiempo final al reducir la velocidad en la recta final. |
| **Contrafrenado activo (implementada)**<br>*Pulso `-180` PWM (~48 ms) al llegar a `15 cm`* | Mantiene la velocidad hasta el umbral, invierte brevemente el sentido de giro de los motores para reducir la inercia y desactiva el puente H. | Se espera reducir el desplazamiento del robot por inercia y mejorar la precisión de la parada dentro del intervalo de `[5-8] cm`. | Permite mantener una velocidad elevada durante la mayor parte del recorrido, comenzando el frenado cuando se alcanza el umbral establecido. |

### Señalización con LED RGB (`LedTask`)

El LED muestra **azul** en `WAITING_FOR_COMM` y `FINISHED_LAP` (lo que permite comprobar visualmente el estado del robot sin necesidad de conectarlo al ordenador), **verde** cuando algún IR detecta línea y **rojo** cuando no la detecta. `LedTask` arranca con `lastMode = LED_NONE` para forzar la primera actualización del LED y después solo invoca `FastLED.showColor()` cuando cambia el estado visual, minimizando el tiempo con interrupciones deshabilitadas en AVR para no interferir con la UART ni con FreeRTOS.

---

## 7. Comunicación serie (UART), protocolo JSON y telemetría MQTT

### Enlace UART y buffers asimétricos

La comunicación entre el Arduino UNO (`D0/D1`) y `Serial2` del ESP32-CAM (`RXD2 = 33`, `TXD2 = 4`) trabaja a **9600 bps (`8N1`)** con el switch `S1` en `CAM`, dejando `Serial` (USB) del ESP32 libre para consultar la IP, el `RSSI`, posibles errores de `Adafruit_MQTT` y las tramas recibidas.

Los buffers de recepción se dimensionan de forma asimétrica según el tráfico real de cada microcontrolador:

- **Arduino UNO (`UART_BUFFER_SIZE = 8 B`):** Solo recibe comandos cortos (`READY\n`), por lo que un buffer mínimo ahorra SRAM.
- **ESP32-CAM (`rxBuffer[256]` + `Serial2.setRxBufferSize(1024)`):** Recibe ráfagas de JSON (como los tres mensajes de fin de vuelta) mientras atiende WiFi/TCP. Destacar que ampliar el buffer RX hardware a 1024 B reduce el riesgo de perder datos cuando una publicación MQTT introduce retrasos en el procesamiento de las tramas recibidas.

### Protocolo por líneas, handshake `HELLO`/`READY` y serialización JSON

El enlace utiliza un **protocolo textual delimitado por `\n`** (ignorando `\r`). Tanto `receiveMessage()` en el Arduino como `receiveEvent()` en el ESP32 leen de forma no bloqueante (`while (available() > 0)`), descartan líneas vacías y controlan desbordamientos mediante `rxOverflow` (si una trama corrupta excede el buffer, se ignora hasta el siguiente `\n` y el receptor se resincroniza automáticamente).

Para gestionar la diferencia de tiempos de arranque entre ambas placas (el Arduino arranca en milisegundos mientras el ESP32 requiere varios segundos para autenticar `eduroam` por `WPA2_AUTH_PEAP` y conectar al broker), se implementa el siguiente handshake:

1. **Conexión WiFi seleccionable:** `connectToWifi()` soporta `EDUROAM` y `PERSONAL` modificando únicamente la macro `ACTIVE_NETWORK` en `ESP32.ino`, limpiando sesiones previas (`WiFi.disconnect(true)`) y aplicando un `WIFI_TIMEOUT` de `15 s` para evitar bloqueos indefinidos.
2. **Espera en el Arduino:** En `WAITING_FOR_COMM` (LED azul) envía `HELLO\n` cada `1000 ms`.
3. **Confirmación del ESP32:** Una vez conectados WiFi y MQTT (`mqtt.connect() == 0`), envía `READY\n` cada `500 ms` hasta recibir `START_LAP`.
4. **Inicio y tolerancia a reinicios:** Al recibir `READY`, el Arduino fija `startLapMs`, pasa a `FOLLOW_LINE` y envía `START_LAP` seguido del primer `PING` ($t \approx 0$). El ESP32 detecta `"action":"START_LAP"` con `strstr()` y detiene el reenvío de `READY`. Si se reinicia únicamente el Arduino con el ESP32 ya conectado, al recibir `HELLO` el ESP32 restablece `lapStarted = false` y responde de nuevo con `READY`.

Para reducir el uso de SRAM en el Arduino UNO, se evita construir los mensajes con objetos `String` o mantener estructuras JSON completas en memoria. En su lugar, `CommunicationManager::sendEvent()` escribe los datos directamente por el puerto serie y almacena las cadenas fijas en memoria Flash mediante `F(...)`. En el otro extremo, el ESP32 descarta las líneas que no comienzan por `'{'`, evitando reenviar mensajes de depuración u otros datos que no tengan el formato esperado. Los mensajes válidos se publican directamente en MQTT (`/SETR/2026/15/`) sin necesidad de volver a procesar el JSON. De esta forma, los cambios en el contenido de los mensajes se realizan desde el Arduino.

### Mensajes MQTT y control de deriva en `PING`

Los `PING` se comprueban con `elapsedTime >= nextPingMs` y avanzan con `nextPingMs += 4000` (sobre los múltiplos teóricos `4000, 8000, 12000...`) para evitar acumular retrasos de un envío en los siguientes, deteniéndose automáticamente al salir de `FOLLOW_LINE` y `LINE_SEARCH`.

| Acción (`action`) | Tipo | Campos adicionales | Condición de emisión |
| :--- | :---: | :--- | :--- |
| `START_LAP` | Obligatorio | - | Una única vez al recibir `READY`, justo antes de arrancar |
| `PING` | Obligatorio | `time` (ms) | En $t \approx 0$ y posteriormente con un intervalo programado de `4000 ms`, utilizando `nextPingMs += 4000` para evitar acumular retrasos entre envíos |
| `LINE_LOST` | Obligatorio | - | Tras 3 ciclos consecutivos sin línea en ningún IR |
| `INIT_LINE_SEARCH` | Opcional | - | Al entrar en el estado `LINE_SEARCH` |
| `STOP_LINE_SEARCH` | Opcional | - | Al volver a detectar línea desde `LINE_SEARCH` |
| `LINE_FOUND` | Opcional | - | Tras `STOP_LINE_SEARCH` si previamente se emitió `LINE_LOST` |
| `OBSTACLE_DETECTED` | Obligatorio | `distance` (cm) | Al completar la medición promediada en reposo |
| `END_LAP` | Obligatorio | `time` (ms) | Tiempo congelado en el instante de frenado ante el obstáculo |
| `VISIBLE_LINE` | Opcional | `value` (%) | `visibleSamples * 100.0 / totalSamples` con 2 decimales |

---

## 8. Resumen de decisiones de diseño

En la tabla siguiente se resumen las decisiones principales de diseño frente a las alternativas descartadas:

| Área | Decisión adoptada | Alternativa descartada | Motivo principal |
| :--- | :--- | :--- | :--- |
| **Planificación y concurrencia** | FreeRTOS con prioridades por criticidad, `xTaskDelayUntil()`, secciones críticas AVR y motores controlados solo por `LineControlTask` | Bucle secuencial `loop()` con `delay()`/`millis()` o acceso compartido a motores con mutex | Permite priorizar el control PD y el ultrasonido frente a la telemetría, mantiene $T_s$ estable y evita condiciones de carrera sin sobrecargar la RAM. |
| **Control de trayectoria** | Centro de masas analógico saturado + PD adaptativo con `PD_KD` alto | Control binario o PID con término integral (`I`) | Evita correcciones bruscas y acumulación integral en curvas cerradas, ayudando a reducir las oscilaciones y mejorar la estabilidad en rectas y curvas. |
| **Parada ante obstáculo** | Contrafrenado activo cooperativo (`vTaskDelay`) + medición espaciada en reposo | Parada pasiva sin contrafrenado o rampa de desaceleración gradual | Reduce el desplazamiento por inercia sin penalizar la velocidad con antelación, cede la CPU durante el pulso y reduce la interferencia de ecos residuales en la distancia final. |
| **Memoria y comunicaciones** | Cola de structs `UARTMessage`, JSON en flujo con `F(...)`, buffers asimétricos y reenvío directo en ESP32 con handshake `HELLO`/`READY` | Objetos `String`, estructuras JSON completas en RAM, envío directo desde el lazo de control o señal única de arranque | Reduce el uso de memoria dinámica en los 2 KB de SRAM del Arduino, permite gestionar distintos órdenes de arranque o reinicio y reduce el riesgo de pérdida de tramas en ráfagas. |
| **LED y configuración** | Refresco diferencial de `FastLED` a brillo `25`, parámetros centralizados en `Configuration.h` y credenciales en `Credentials.h` | Refrescar el LED cada ciclo a brillo máximo, constantes dispersas y credenciales en el `.ino` | Reduce las ventanas con interrupciones deshabilitadas y los picos de consumo, agiliza el cambio entre modo normal y rápido y evita publicar credenciales de `eduroam`. |

---

## 9. Instalación, configuración y despliegue

### Requisitos de software y librerías

- **Arduino IDE** con el paquete de placas **ESP32** (`AI Thinker ESP32-CAM`) instalado desde:
  `https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json`
- **Librerías para Arduino UNO:** `Arduino_FreeRTOS`, `FastLED`.
- **Librerías para ESP32-CAM:** `WiFi` (incluida en el core ESP32), `Adafruit MQTT Library`.

### Pasos de despliegue

1. **Configurar credenciales del ESP32:** Duplicar `ESP32/CredentialsTemplate.h` como `ESP32/Credentials.h`, rellenar las credenciales de `eduroam` (o WiFi personal) y elegir `ACTIVE_NETWORK` (`EDUROAM` o `PERSONAL`) en `ESP32/ESP32.ino`.
2. **Flashear el Arduino UNO:** Colocar el switch `S1` de la placa de expansión en **`UPLOAD`** y cargar `Arduino_UNO/Arduino_UNO.ino`.
3. **Flashear el ESP32-CAM:** Seleccionar la placa `AI Thinker ESP32-CAM` y el puerto `/dev/ttyUSB0`, y cargar `ESP32/ESP32.ino`.
4. **Modo de ejecución:** Cambiar el switch `S1` a **`CAM`** para conectar la UART entre ambas placas. El LED RGB permanecerá **azul** hasta recibir `READY` del ESP32, después pasará a **verde** (o **rojo** si no detecta línea) y comenzará la vuelta.

### Monitorización MQTT en tiempo real

```bash
mosquitto_sub -v -h 193.147.79.117 -p 21883 -t /SETR/2026/15/
```

---

## 10. Pruebas, telemetría y demostración

### Registro de pruebas en circuito

| Prueba | Tiempo de vuelta (`END_LAP`) | Distancia final (`OBSTACLE_DETECTED`) | Línea visible (`VISIBLE_LINE`) | Recuperación de línea |
| :--- | :---: | :---: | :---: | :---: |
| Test normal | `11.832 s` | `7 cm` | `96.50 %` | Sí |
| Test rápido | `XX.XXX s` | `X cm` | `XX.XX %` | Sí / No |

### Vídeos y capturas

- **Vídeo 1 - Vuelta completa modo normal:** `[Añadir enlace al vídeo]`
- **Vídeo 2 - Vuelta completa modo rápido:** `[Añadir enlace al vídeo]`
- **Captura de telemetría (`mosquitto_sub`):**

<img width="1920" height="977" alt="Captura desde 2026-12-21 16-17-38" src="https://github.com/user-attachments/assets/d62b017b-bc3c-4cee-a33d-d390242558c7" />

