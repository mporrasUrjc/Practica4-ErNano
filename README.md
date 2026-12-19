# Práctica 4 — Robot Sigue-Líneas Autónomo con FreeRTOS y Telemetría MQTT

## Equipo y Datos del Proyecto

- **Asignatura:** Sistemas Empotrados y de Tiempo Real (SETR) — 3.º Grado en Ingeniería Robótica Software, Universidad Rey Juan Carlos (URJC), 2026
- **Equipo:** `ErNano` (ID `15`)
- **Integrantes:** `Jorge Merás Ordax` · `Marcos Porras Casarrubios`
- **Topic MQTT:** `/SETR/2026/15/`
- **Broker MQTT:** `193.147.79.117:21883`

---

## Tabla de Contenidos

1. [Introducción y Objetivos](#1-introducción-y-objetivos)
2. [Arquitectura y Estructura del Repositorio](#2-arquitectura-y-estructura-del-repositorio)
3. [Hardware y Mapa de Conexiones](#3-hardware-y-mapa-de-conexiones)
4. [Calibración de Sensores IR y Procesamiento Analógico](#4-calibración-de-sensores-ir-y-procesamiento-analógico)
5. [Planificación en Tiempo Real con FreeRTOS](#5-planificación-en-tiempo-real-con-freertos)
6. [Control PD, Búsqueda de Línea y Frenado de Precisión](#6-control-pd-búsqueda-de-línea-y-frenado-de-precisión)
7. [Comunicación Serie (UART), Protocolo JSON y Telemetría MQTT](#7-comunicación-serie-uart-protocolo-json-y-telemetría-mqtt)
8. [Decisiones de Diseño y Ventajas frente a Alternativas](#8-decisiones-de-diseño-y-ventajas-frente-a-alternativas)
9. [Instalación, Configuración y Despliegue](#9-instalación-configuración-y-despliegue)
10. [Pruebas, Telemetría y Demostración](#10-pruebas-telemetría-y-demostración)

---

## 1. Introducción y Objetivos

El objetivo de esta práctica es diseñar e implementar el software empotrado de un robot móvil autónomo basado en una arquitectura dual **Arduino UNO + AI-Thinker ESP32-CAM** capaz de recorrer un circuito siguiendo una línea negra a la máxima velocidad estable posible, detenerse con precisión en el rango de **5 a 8 cm** ante el obstáculo final y publicar en tiempo real toda la telemetría de la vuelta mediante **MQTT**.

Para garantizar el determinismo temporal y optar a la máxima calificación, el firmware de control en el Arduino UNO se ha implementado íntegramente sobre **FreeRTOS**, incorporando además la totalidad de las funcionalidades opcionales del guion:

- Seguimiento continuo con sensores IR en modo analógico y controlador PD con velocidad adaptativa.
- Detección filtrada de obstáculos con frenado activo por contramarcha y medición final promediada en reposo.
- Recuperación activa de línea (`LINE_LOST`, `INIT_LINE_SEARCH`, `STOP_LINE_SEARCH`, `LINE_FOUND`).
- Cálculo y publicación del porcentaje real de visibilidad de línea (`VISIBLE_LINE`).
- Comunicación bidireccional UART entre Arduino UNO y ESP32-CAM, y publicación MQTT sobre WiFi (`eduroam` o red personal).

---

## 2. Arquitectura y Estructura del Repositorio

El sistema divide sus responsabilidades en dos nodos independientes acoplados mediante un enlace serie UART a **9600 bps**, aislando el **control determinista de tiempo real** de las latencias de red:

1. **Nodo de Control en Tiempo Real — Arduino UNO (FreeRTOS):**
   - **Adquisición y actuación:** `LineControlTask` (prioridad 4, ~32 ms) lee los 3 sensores IR analógicos (`A0–A2`) y comanda los 4 motores DC mediante el puente H (`D3`, `D5–D8`). En paralelo, `UltrasonicTask` (prioridad 3, ~48 ms) muestrea el sensor ultrasónico `HC-SR04` (`D12–D13`) para detectar obstáculos y medir la distancia final en reposo.
   - **Coordinación interna:** Todas las tareas comparten el estado global (`SharedState`) protegido con secciones críticas para variables multibyte y una cola FIFO (`eventQueue` de 3 posiciones) para desacoplar la generación de eventos del envío serie.
   - **Interfaz local y enlace serie:** `LedTask` (prioridad 1, ~64 ms) refleja el estado visual en el LED RGB (`D4`), mientras `CommunicationTask` (prioridad 2, ~32 ms) gestiona el handshake inicial (`HELLO` / `READY`), vacía `eventQueue` y genera los `PING` cada 4 s serializados en JSON hacia el puerto serie hardware.
2. **Nodo Pasarela IoT — AI-Thinker ESP32-CAM:**
   - **Enlace UART (`Serial2`):** Recibe las tramas delimitadas por `\n` desde el Arduino UNO por los pines `GPIO 33` (`RXD2`) y `GPIO 4` (`TXD2`) usando un buffer RX ampliado de 1024 B, dejando `Serial` (USB) libre para depuración.
   - **Conectividad WiFi y MQTT:** `CommunicationManager` autentica la conexión (`eduroam` por WPA2-PEAP o red personal), conecta con el broker `193.147.79.117:21883`, habilita al Arduino mediante `READY` y publica cada JSON válido recibido en `/SETR/2026/15/`.

### Flujo de Datos Resumen

| Origen | Destino | Canal / Mecanismo | Datos intercambiados |
| :--- | :--- | :--- | :--- |
| Sensores IR (`A0–A2`) | `LineControlTask` | ADC 10 bits | Lecturas continuas `[0–1023]` → error en `[-1.0, +1.0]` |
| `LineControlTask` | Puente H (`D3`, `D5–D8`) | PWM + digital | Velocidades diferenciales `[-255, +255]` y frenado activo |
| `UltrasonicTask` | `LineControlTask` | `SharedState` (sección crítica) | Bandera de parada, distancia en reposo y `finalDistanceReady` |
| `LineControlTask` | `CommunicationTask` | Cola FIFO `eventQueue` (x3) | Estructuras `UARTMessage` sin bloqueo |
| `SharedState` | `LedTask` → LED RGB (`D4`) | Lectura de estado + `FastLED` | Estado visual (azul, verde o rojo) |
| `CommunicationTask` | ESP32-CAM (`Serial2`) | UART 9600 bps (`8N1`) | `HELLO\n`, `READY\n` y payloads JSON terminados en `\n` |
| ESP32-CAM | Broker MQTT (`193.147.79.117`) | WiFi + `Adafruit_MQTT` | Publicación JSON en `/SETR/2026/15/` |

### Estructura de Carpetas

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

Toda la parametrización del robot (pines, umbrales IR, ganancias PD, velocidades, parámetros de frenado, prioridades y periodos) se centraliza en `Arduino_UNO/Configuration.h`. Esto constituye un único punto de configuración que permite reajustar los parámetros de forma rápida sin necesidad de ir archivo por archivo buscando dichos parámetros y sin la utilización de "números mágicos" (números que aparecen de la nada).

---

## 3. Hardware y Mapa de Conexiones

| Subsistema | Pines en Arduino UNO | Configuración |
| :--- | :--- | :--- |
| **Sensores IR (`ITR20001`)** | `A2` (Izq), `A1` (Centro), `A0` (Der) | Entrada analógica continua `[0–1023]` |
| **Ultrasonido (`HC-SR04`)** | `D13` (`TRIG`), `D12` (`ECHO`) | Disparo de 10 µs y timeout de 5800 µs (~100 cm) |
| **Motores DC (Puente H)** | `STBY: D3`, Der (`AIN1: D7`, `PWMA: D5`), Izq (`BIN1: D8`, `PWMB: D6`) | Control diferencial PWM `[0–255]` sobre `Timer0` con inversión |
| **LED RGB (NeoPixel)** | `D4` (`RGB_LED_PIN`) | 1 LED con `FastLED`, brillo limitado a `25` |
| **Enlace UART (ESP32)** | UNO `D0/D1` ↔ ESP32 `Serial2` (`RXD2: 33`, `TXD2: 4`) | Switch `S1` en `CAM` en ejecución (`UPLOAD` al flashear) |

**Compatibilidad de temporizadores y estabilidad eléctrica en AVR:** Los pines PWM de los motores (`D5` y `D6`) utilizan el **`Timer0`** del ATmega328P (el mismo que emplea Arduino para `millis()`), mientras que `Arduino_FreeRTOS` genera su reloj de sistema mediante el ***Watchdog Timer* (WDT)**, garantizando la ausencia de conflictos hardware entre el planificador y la generación de PWM. Asimismo, el brillo del LED RGB se limita explícitamente a `LED_BRIGHTNESS = 25` (sobre 255) para reducir el consumo sobre el carril de alimentación compartido y prevenir caídas de tensión durante los picos de corriente del arranque o el contrafrenado.

### Incidencia de Hardware y Montaje desde Cero

Durante el desarrollo de la práctica se detectó un fallo en la placa Arduino UNO de la unidad inicial que impedía utilizar el robot de forma autónoma sin estar conectado al ordenador. Esta incidencia obligó a sustituir el robot y realizar el montaje completo de una nueva unidad desde cero, lo que permitió comprender con mayor detalle el hardware del sistema, el cableado entre placas, la disposición de sensores y motores y el funcionamiento de la placa de expansión.

---

## 4. Calibración de Sensores IR y Procesamiento Analógico

Para aprovechar todo el rango continuo de los sensores `ITR20001` y evitar un comportamiento binario, se realizó una **calibración experimental sobre el suelo real del circuito con el robot en parado**. Midiendo las lecturas crudas del ADC (`0–1023`) sobre distintas zonas del suelo sin línea y sobre la cinta negra, se fijaron los valores de `Configuration.h`:

| Parámetro | Valor | Significado experimental |
| :--- | :---: | :--- |
| `IR_BACKGROUND_VALUE` | `450` | Lectura máxima medida sobre el suelo de fondo (sin línea) |
| `IR_BLACK_VALUE` | `800` | Lectura media medida sobre la línea negra |
| `IR_DETECTION_THRESHOLD` | `600` | Umbral analógico intermedio para declarar línea detectada |

Con estos límites, `IRSensors.h` procesa las tres lecturas en cada ciclo de control:

1. **Normalización con saturación (`normalizeIR`)**: Transforma cada lectura cruda $r_i$ al rango $n_i \in [0.0, 1.0]$, evitando divisiones en coma flotante cuando el sensor está saturado por debajo de `450` ($n_i = 0$) o por encima de `800` ($n_i = 1$):
   $$n_i = \frac{r_i - 450}{800 - 450}, \quad \text{para } 450 < r_i < 800$$
   Acotar la salida en $[0.0, 1.0]$ cumple además una función crítica frente a la normalización libre: impide que una lectura puntual por debajo de `450` o por encima de `800` genere pesos negativos o superiores a la unidad que distorsionarían el cálculo del centro de masas.
2. **Error continuo por centro de masas ponderado**: Aplicando los pesos $-1$ (izquierda), $0$ (centro) y $+1$ (derecha), el error evoluciona de forma suave en $[-1.0, +1.0]$ siempre que $n_L + n_C + n_R > 0.05$ (evitando divisiones por cero y amplificaciones espurias de ruido sobre el fondo):
   $$e = \frac{-1.0 \cdot n_L + 1.0 \cdot n_R}{n_L + n_C + n_R}$$

La bandera `onLine` se activa cuando cualquiera de los tres sensores supera `600`, alimentando tanto la lógica obligatoria del LED RGB como el cómputo de `VISIBLE_LINE`. Para que dicha métrica refleje fielmente el recorrido real, `LineControlTask` reinicia `totalSamples` y `visibleSamples` en `WAITING_FOR_COMM` y **únicamente acumula muestras durante los estados activos de vuelta (`FOLLOW_LINE` y `LINE_SEARCH`)**, evitando que el porcentaje se vea adulterado por el tiempo parado antes de recibir `READY` o tras frenar ante el obstáculo.

---

## 5. Planificación en Tiempo Real con FreeRTOS

### Modelo de Ejecución y Planificador en AVR

El firmware del Arduino UNO utiliza `Arduino_FreeRTOS` con **planificación apropiativa por prioridades fijas**. En la arquitectura ATmega328P, la base de tiempos del kernel se genera mediante el *Watchdog Timer* (WDT) con un periodo de **1 tick $\approx$ 16 ms** (~62,5 Hz), quedando el nivel de prioridad `0` reservado para la tarea *Idle* (la función `loop()` vacía). Al finalizar `setup()`, el planificador arranca automáticamente tras verificar que tanto la cola FIFO (`eventQueue`) como las cuatro tareas se han reservado correctamente en SRAM (`pdPASS`); ante cualquier fallo de reserva de memoria, `stopSystem()` deshabilita de inmediato los motores y bloquea la CPU, evitando el arranque inseguro de un sistema parcialmente inicializado.

Todas las tareas reciben un puntero a la instancia global `SharedState` (`&state`) mediante el parámetro de `xTaskCreate()`, evitando dependencias dispersas y centralizando la memoria compartida.

### Tabla de Tareas, Prioridades y Dimensionamiento de Pila

| Tarea | Prioridad | Periodo (ticks / ms aprox.) | Frecuencia aprox. | Pila (`xTaskCreate`) | Responsabilidad |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **`LineControlTask`** | **4** (Alta) | `2` ticks (~32 ms) | ~31,25 Hz | `80` | Lectura IR, control PD, búsqueda de línea y parada final |
| **`UltrasonicTask`** | **3** (Media-Alta) | `3` ticks (~48 ms) | ~20,83 Hz | `60` | Detección de obstáculos y medición final en reposo |
| **`CommunicationTask`** | **2** (Media) | `2` ticks (~32 ms) | ~31,25 Hz | `190` | Handshake UART, vaciado de `eventQueue` y `PING` cada 4 s |
| **`LedTask`** | **1** (Baja) | `4` ticks (~64 ms) | ~15,63 Hz | `60` | Indicador visual RGB (azul / verde / rojo) |

#### Criterios de Asignación de Prioridades y Pilas

- **Priorización por criticidad frente a Rate Monotonic puro:** Aunque `LineControlTask` y `CommunicationTask` comparten el mismo periodo (`2` ticks), se ha asignado prioridad **4** al control de trayectoria, **3** a la detección de obstáculos (`3` ticks) y **2** a las comunicaciones. Esta decisión prioriza la criticidad física del robot: el seguimiento de línea y la seguridad de frenado siempre pueden expropiar la CPU a la serialización UART y al envío de `PING`, cumpliendo estrictamente el requisito del guion.
- **Dimensionamiento ajustado de pila (2 KB de SRAM):** El ATmega328P dispone únicamente de 2048 bytes de SRAM. Por ello se han ajustado los tamaños de pila al consumo real de cada tarea: `CommunicationTask` recibe la pila más amplia (`190`) debido a las llamadas a `Serial.print()`, la estructura local `UARTMessage` y el buffer de recepción; `LineControlTask` cuenta con `80` para las variables en coma flotante del controlador PD y los contadores de estadísticas; y `UltrasonicTask` y `LedTask`, con lógica ligera y sin formateo de texto, operan con `60`.

### Periodicidad Estricta y Resincronización de `xTaskDelayUntil()`

En lugar de emplear `vTaskDelay()` que introduce un retardo relativo al instante en que termina el cuerpo del bucle y acumula deriva temporal (*drift*), las cuatro tareas utilizan **`xTaskDelayUntil(&lastWakeTime, PERIOD_TICKS)`**. Esto asegura instantes de activación periódicos estables, condición indispensable para que el periodo de muestreo $T_s$ del controlador PD sea constante.

Además, el código contempla explícitamente un detalle crítico de FreeRTOS: cuando una tarea ejecuta esperas excepcionales con `vTaskDelay()` (como el pulso de contramarcha en `stopMotorsImmediately()` o el asentamiento y muestreo en reposo de `UltrasonicTask`), `lastWakeTime` quedaría atrasado respecto al reloj actual y provocaría ráfagas inmediatas de recuperación al volver al bucle. Para evitarlo, tanto `LineControlTask.h` como `UltrasonicTask.h` **resincronizan la referencia temporal** mediante `lastWakeTime = xTaskGetTickCount()` justo al terminar dichas fases excepcionales.

### Máquina de Estados (`RobotState`)

El ciclo de vida completo de una vuelta se gobierna mediante 5 estados definidos como `enum RobotState : uint8_t` en `SharedState.h`:

| Estado | Comportamiento y LED | Condición de transición | Estado destino y eventos MQTT |
| :--- | :--- | :--- | :--- |
| **`WAITING_FOR_COMM`** | Motores deshabilitados, estadísticas reiniciadas, envío de `HELLO` cada 1 s. **LED Azul**. | Recepción de `READY` desde el ESP32-CAM. | → **`FOLLOW_LINE`** (fija `startLapMs`, envía `START_LAP` y primer `PING`). |
| **`FOLLOW_LINE`** | Controlador PD con velocidad adaptativa, actualización de `lastDirection` y conteo IR. **LED Verde** (o rojo en fallos puntuales). | 3 lecturas IR consecutivas sin línea (`LINE_LOST_SAMPLES`).<br><br>2 lecturas US consecutivas $\le 15\text{ cm}$ (`obstacleStopRequested`). | → **`LINE_SEARCH`** (envía `LINE_LOST` e `INIT_LINE_SEARCH`).<br><br>→ **`STOPPING_OBSTACLE`** (contrafrenado activo y congelación de `stopElapsedTimeMs`). |
| **`LINE_SEARCH`** | Barrido pivotando (`90`/`-70` PWM) hacia `lastDirection`, invirtiendo a los `900 ms` (para motores a los `4800 ms`). **LED Rojo**. | Cualquier sensor IR detecta línea (`onLine == true`).<br><br>2 lecturas US consecutivas $\le 15\text{ cm}$ (`obstacleStopRequested`). | → **`FOLLOW_LINE`** (iguala `lastError`, envía `STOP_LINE_SEARCH` y `LINE_FOUND`).<br><br>→ **`STOPPING_OBSTACLE`** (contrafrenado activo y congelación de `stopElapsedTimeMs`). |
| **`STOPPING_OBSTACLE`** | Motores apagados, emisión de `PING` pausada; espera de 16 ticks (~256 ms) + media de 3 lecturas US en parado. | `UltrasonicTask` termina el promediado y activa `finalDistanceReady`. | → **`FINISHED_LAP`** (envía `OBSTACLE_DETECTED`, `END_LAP` y `VISIBLE_LINE`). |
| **`FINISHED_LAP`** | Motores deshabilitados de forma permanente (`STBY = LOW`). **LED Azul**. | Reinicio físico del microcontrolador para una nueva ronda. | *(Estado terminal)* |

### Sincronización, Propiedad de Recursos y Seguridad en Concurrencia

- **Propiedad exclusiva de actuadores (*Single-Writer* sobre `Motors.h`):** Aunque el obstáculo es detectado por `UltrasonicTask`, esta tarea **nunca actúa directamente sobre el puente H**; únicamente levanta la bandera `obstacleStopRequested` para que `LineControlTask` ejecute la parada. Restringir la escritura sobre los pines de los motores a una única tarea elimina condiciones de carrera en los actuadores sin necesidad de introducir mutex ni arriesgar inversión de prioridad.
- **Secciones críticas para tipos multibyte (`taskENTER_CRITICAL` / `taskEXIT_CRITICAL`):** En un microcontrolador AVR de 8 bits, las lecturas y escrituras de variables de 1 byte (`bool` y `RobotState : uint8_t`) son atómicas, pero acceder a enteros de 16 bits (`uint16_t obstacleDistance`) o 32 bits (`uint32_t startLapMs`) requiere varias instrucciones de máquina. Si el planificador expropia una tarea a mitad de la operación, se producirían lecturas corruptas (*torn reads*). Por ello, `SharedState.h` protege sus *getters* y *setters* con secciones críticas de mínima duración, garantizando atomicidad sin la sobrecarga en RAM ni el riesgo de inversión de prioridad de un mutex.
- **Patrón Productor-Consumidor con estructuras binarias (`eventQueue`):** En lugar de almacenar cadenas JSON pre-formateadas dentro de la cola (lo que consumiría ~240–300 bytes de SRAM para 3 mensajes y obligaría a formatear texto en la tarea crítica), `eventQueue` transporta **estructuras binarias `UARTMessage` de tamaño fijo** (`xQueueCreate(3, sizeof(UARTMessage))`, ~12 bytes por elemento / ~36 bytes totales en AVR). `LineControlTask` deposita eventos mediante `xQueueSend(..., 0)` (no bloqueante) y `CommunicationTask` extrae un máximo acotado de **3 mensajes por ciclo** (`for (uint8_t i = 0; i < 3; i++)`), garantizando tanto un tiempo de ejecución acotado (WCET) como el vaciado completo en una sola iteración de la ráfaga final de cierre (`OBSTACLE_DETECTED`, `END_LAP` y `VISIBLE_LINE`).
- **Relectura de estado tras vaciar la cola en `CommunicationTask`:** Dado que transmitir varios JSON a 9600 bps puede llevar decenas de milisegundos durante los cuales `LineControlTask` (prioridad 4) puede expropiar la CPU y pasar el robot a `STOPPING_OBSTACLE` o `FINISHED_LAP`, `CommunicationTask` relee explícitamente `robotState = state->robotState` justo antes de evaluar el temporizador del `PING`, evitando la emisión de un `PING` residual una vez detenida la vuelta.

---

## 6. Control PD, Búsqueda de Línea y Frenado de Precisión

### Diseño del Controlador PD Discreto y Justificación frente a un PID

Para el seguimiento de línea se ha optado por un **controlador Proporcional-Derivativo (PD) discreto con velocidad base adaptativa**, descartando tanto el control binario (*bang-bang*) como el término integral (`I`) de un PID completo:

- **¿Por qué no usar solo control P o *bang-bang*?** Un control binario provoca correcciones bruscas y pérdida de adherencia a alta velocidad. Un control puramente proporcional ($K_d = 0$) sufre sobreimpulso (*overshoot*) al volver hacia el centro de la línea, desencadenando oscilaciones sostenidas en recta.
- **¿Por qué se omite el término integral (`I`)?** En un robot sigue-líneas con 3 sensores cercanos no existe un error estacionario constante significativo que requiera acumulación integral. Añadir un término integral en un circuito con curvas enlazadas introduce retardo de fase y riesgo de *integral windup* (acumulación excesiva del error durante curvas cerradas o micro-pérdidas de línea), lanzando al robot fuera de la pista al salir de la curva.

### Formulación Matemática y Sintonización

Al ejecutarse `LineControlTask` con un periodo fijo $T_s \approx 32\text{ ms}$, el paso temporal $\Delta t$ es constante y puede absorberse directamente dentro de la ganancia derivativa $K_d$, evitando una división en coma flotante por ciclo en el AVR:

$$u_k = K_p \cdot e_k + K_d \cdot (e_k - e_{k-1})$$

donde $e_k \in [-1.0, +1.0]$ es el error analógico por centro de masas, $e_{k-1}$ es `lastError` y las ganancias calibradas en `Configuration.h` son:

| Parámetro | Constante en código | Valor | Efecto físico en el robot |
| :--- | :--- | :---: | :--- |
| Ganancia proporcional | `PD_KP` | `65.0` | Reacción suave y progresiva proporcional a la desviación lateral |
| Ganancia derivativa | `PD_KD` | `105.0` | Amortiguamiento dominante ($K_d > K_p$) que frena la velocidad angular de cruce y corta el serpenteo |
| Velocidad máxima en recta | `MAX_STRAIGHT_SPEED` | `160` | Velocidad base en PWM cuando $e_k \approx 0$ |
| Velocidad mínima en curva | `MIN_CURVE_SPEED` | `80` | Suelo de velocidad base en curvas cerradas para mantener tracción |
| Ganancia de frenado en curva | `CURVE_BRAKING_GAIN` | `80.0` | Reducción lineal de la velocidad base en función de $|e_k|$ |

#### Velocidad Base Adaptativa y Dirección Diferencial con Inversión

En lugar de mantener una velocidad de crucero constante, el controlador aplica una **planificación de velocidad (*velocity scheduling*)** en función de la curvatura instantánea estimada por $|e_k|$:

$$v_{\text{base}} = \mathrm{constrain}\left(160 - 80.0 \cdot |e_k|,\, 80,\, 160\right)$$

Con el error y la corrección $u_k$, el módulo `Motors.h` aplica dirección diferencial con signo en el rango `[-255, +255]`:

$$v_{\text{izq}} = \mathrm{constrain}(v_{\text{base}} + u_k,\; -255,\; 255), \qquad v_{\text{der}} = \mathrm{constrain}(v_{\text{base}} - u_k,\; -255,\; 255)$$

Un aspecto clave de `setMotorsSpeed()` es que admite **velocidades negativas** y satura explícitamente con `constrain(..., -255, 255)`: por un lado, cuando la corrección $u_k$ en una curva muy cerrada supera a $v_{\text{base}}$, la rueda interior invierte su sentido de giro (`AIN1` o `BIN1` en `LOW` aplicando `|speed|` al PWM), reduciendo drásticamente el radio de giro sin perder autoridad de control; por otro, la saturación protege frente al desbordamiento de 8 bits de `analogWrite()`, que en caso contrario produciría una inversión abrupta de potencia al pasar de `255` a `0`.

### Recuperación de Línea (`LINE_SEARCH`) y Reenganche *Bumpless*

1. **Histéresis y filtro anti-ruido:** Se exigen `LINE_LOST_SAMPLES = 3` ciclos consecutivos sin detección (`~96 ms`) antes de declarar pérdida de línea y emitir `LINE_LOST` + `INIT_LINE_SEARCH`, evitando falsos positivos ante brillos o irregularidades del suelo.
2. **Memoria direccional con banda muerta (*deadband*):** Durante `FOLLOW_LINE`, la variable `lastDirection` solo se actualiza cuando $|e_k| > 0.15$, impidiendo que el ruido en recta invierta el lado recordado. Al entrar en `LINE_SEARCH`, el robot pivota sobre su eje (`90` PWM en rueda exterior, `-70` PWM en rueda interior) hacia `lastDirection`; si tras `900 ms` (`DIRECTION_CHANGE_TIME_MS`) no localiza la cinta, invierte el sentido del barrido.
3. **Límite temporal y transferencia suave (*bumpless transfer*):** Si se agotan `4800 ms` (`MAX_SEARCH_TIME_MS`, margen de seguridad por debajo de los 5 s de penalización), se detienen los motores. Cuando un sensor recupera la línea, el controlador ejecuta **`lastError = irReading.error`** antes de volver a `FOLLOW_LINE`; esto fuerza $e_k - e_{k-1} = 0$ en el primer instante de reenganche y evita un pico brusco en el término derivativo (*derivative kick*). Acto seguido encola `STOP_LINE_SEARCH` y, protegido por la bandera `lostLineSent`, publica `LINE_FOUND`.

### Detección de Obstáculos y Parada en Dos Fases (`[5–8] cm`)

- **Protección contra jitter de `pulseIn()` y aritmética entera redondeada:** `measureDistance()` fija `US_MAX_TIME_US = 5800 µs` (~100 cm de alcance máximo). Limitar el timeout impide que la ausencia de eco bloquee la CPU durante decenas de milisegundos, protegiendo la planificación en tiempo real. La conversión a centímetros usa redondeo entero `(duration + 29UL) / 58UL` (evitando tanto el truncamiento sesgado hacia abajo de la división entera simple como el coste en ciclos de la aritmética en coma flotante en AVR).
- **Doble confirmación anti-rebotes:** `UltrasonicTask` exige `US_CONFIRMATION_READINGS = 2` lecturas consecutivas $\le 15\text{ cm}$ (`STOP_DISTANCE_CM`) antes de guardar una distancia preliminar y activar `obstacleStopRequested`.
- **Contrafrenado activo cooperativo y congelación del cronómetro:** Al activarse `obstacleStopRequested`, `LineControlTask` llama a `stopMotorsImmediately()` (`Motors.h`), que aplica un pulso breve e intenso de **contramarcha** (`BRAKE_REVERSE_SPEED = -180` PWM durante `BRAKE_PULSE_TICKS = 3` ticks $\approx 48\text{ ms}$) antes de cortar la alimentación del puente H (`STBY = LOW`). Esta espera se realiza con **`vTaskDelay(BRAKE_PULSE_TICKS)`** en lugar de `delay()` para ceder la CPU cooperativamente a FreeRTOS en vez de bloquear el sistema desde la tarea de mayor prioridad. En ese mismo instante se congela `stopElapsedTimeMs = millis() - state->getStartLapMs()` para no sumar el asentamiento posterior al tiempo de vuelta.
- **Medición final en reposo sin ecos residuales (`STOPPING_OBSTACLE`):** Ya con los motores detenidos y los `PING` pausados, `UltrasonicTask` espera `16` ticks (~256 ms, `STOP_SETTLE_TICKS`) para absorber cualquier cabeceo residual y toma `3` muestras (`FINAL_US_SAMPLES`) **espaciadas entre sí por `ULTRASONIC_PERIOD_TICKS` (~48 ms)** para evitar que los ecos acústicos residuales de un disparo contaminen la medición siguiente (omitiendo dicha espera tras la última muestra para no añadir retraso innecesario). El promedio se calcula con redondeo entero `(distanceSum + validReadings / 2) / validReadings` y, como salvaguarda ante fallos en la zona ciega del HC-SR04 ($< 2\text{ cm}$), si no se obtiene ningún eco válido se conserva automáticamente la última distancia preliminar válida en lugar de reportar `999`. Al activar `finalDistanceReady`, `LineControlTask` pasa a `FINISHED_LAP` y encola `OBSTACLE_DETECTED`, `END_LAP` y `VISIBLE_LINE`.

#### Comparativa de la Estrategia de Contrafrenado frente a Alternativas

Detener el robot dentro de la estrecha ventana de **[5–8] cm** (evitando la penalización del 1 % por cada cm fuera de rango) sin sacrificar el tiempo de vuelta exige elegir cuidadosamente cómo disipar la inercia del chasis. La siguiente tabla resume por qué se implementó el **contrafrenado activo** en `stopMotorsImmediately()`:

| Estrategia de frenado | Comportamiento físico | Precisión en `[5–8] cm` | Impacto en el tiempo de vuelta (`END_LAP`) |
| :--- | :--- | :--- | :--- |
| **Parada pasiva (sin contrafrenado)**<br>*Cortar PWM y poner `STBY = LOW`* | El coche sigue avanzando por inercia y se desliza varios centímetros de forma difícil de predecir según carga de batería, velocidad de entrada y rozamiento del suelo. | **Baja:** alto riesgo de quedarse pasado, chocar con el obstáculo o exigir un disparo demasiado temprano que deje el robot lejos. | **Bajo**, pero a costa de penalizaciones por distancia fuera de rango o colisión. |
| **Reducción gradual de velocidad**<br>*Rampa de desaceleración progresiva al acercarse* | El robot comienza a decelerar con mucha antelación (p. ej. desde 40–50 cm) y recorre todo el tramo final cada vez más despacio hasta pararse. | **Alta:** llegada suave y controlada al umbral objetivo. | **Muy alto (negativo):** penaliza significativamente el tiempo final al perder velocidad en los últimos metros de la vuelta. |
| **Contrafrenado activo (implementada)**<br>*Pulso `-180` PWM durante ~48 ms a `15 cm`* | Mantiene velocidad plena hasta el umbral de `15 cm`, invierte brevemente el par motor para clavar el coche en el sitio y corta inmediatamente el puente H. | **Alta y repetible:** cancela la inercia en seco y detiene el chasis de forma consistente dentro de `[5–8] cm`. | **Óptimo:** conserva la máxima velocidad hasta el último instante y congela el cronómetro justo al frenar. |

### Señalización LED RGB (`LedTask`)

Muestra **azul** en `WAITING_FOR_COMM` y `FINISHED_LAP` (proporcionando un diagnóstico visual inmediato en pista del estado del handshake WiFi/MQTT sin necesidad de conectar un ordenador), **verde** siempre que `lineDetected == true` y **rojo** cuando ningún IR detecta línea. Como el protocolo temporal de los LEDs NeoPixel en `FastLED` exige deshabilitar brevemente las interrupciones globales del ATmega328P durante el envío de bits, `LedTask` inicializa `lastMode = LED_NONE` para forzar el primer refresco y **solo llama a `FastLED.showColor()` cuando cambia el estado visual**, evitando pérdidas de bytes en la UART y minimizando el jitter del reloj de FreeRTOS.

---

## 7. Comunicación Serie (UART), Protocolo JSON y Telemetría MQTT

### Capa Física, Enlace UART y Dimensionamiento Asimétrico de Buffers

La comunicación entre el Arduino UNO (`Serial`, pines `D0/D1`) y el ESP32-CAM (`Serial2`, `RXD2 = GPIO 33`, `TXD2 = GPIO 4`) funciona a **9600 bps** en formato **`8N1`** con el switch `S1` en posición `CAM`, dejando el puerto `Serial` USB del ESP32 libre para trazas de diagnóstico en tiempo real (dirección IP asignada, potencia de señal `RSSI`, mensajes de error descriptivos de `Adafruit_MQTT` y eco de tramas UART).

El tamaño de los buffers de recepción se ha dimensionado de forma **asimétrica según el sentido real del tráfico**:

- **En el Arduino UNO (`UART_BUFFER_SIZE = 8 B`):** Solo necesita recibir comandos de control breves (`READY\n`, 5 caracteres + terminador nulo), por lo que reservar un buffer mínimo ahorra SRAM valiosa en el ATmega328P.
- **En el ESP32-CAM (`rxBuffer[256]` + `Serial2.setRxBufferSize(1024)`):** Recibe ráfagas de payloads JSON (como el trío final de cierre de vuelta) mientras atiende la pila WiFi/TCP; ampliar el buffer hardware RX a **1024 bytes** garantiza que no se pierda ninguna trama entrante aunque una publicación MQTT introduzca una latencia puntual en el `loop()`.

### Protocolo de Tramas y Recepción No Bloqueante

Se ha diseñado un **protocolo textual asíncrono orientado a líneas**, donde cada mensaje (comando de control o payload JSON) finaliza con el delimitador **`\n`** (ignorando retornos de carro `\r`). Tanto `CommunicationManager` en el Arduino (`receiveMessage()`) como en el ESP32 (`receiveEvent()`) implementan la misma máquina de recepción no bloqueante:

- Lee únicamente los bytes disponibles en ese instante (`while (Serial.available() > 0)`), sin utilizar `readStringUntil()` ni esperas bloqueantes; además, en `ESP32.ino` el bucle `while (comm.receiveEvent(...))` vacía todas las líneas completas acumuladas en cada iteración.
- Descarta líneas vacías y comprueba el tamaño del buffer de salida del llamador (`rxIndex >= messageSize`) para impedir desbordamientos de memoria.
- **Recuperación automática ante desbordamiento (`rxOverflow`):** Si por ruido eléctrico o corrupción una trama excede el tamaño del buffer interno, activa `rxOverflow = true`, descarta todos los caracteres restantes hasta el siguiente `\n` y resincroniza el receptor para la siguiente trama válida sin corromper memoria.

### Protocolo de Sincronización Inicial (Handshake `HELLO` / `READY`) y Gestión WiFi

Debido a que el Arduino UNO arranca en milisegundos mientras el ESP32 necesita varios segundos para autenticarse en `eduroam` (`WPA2_AUTH_PEAP`) y establecer la sesión MQTT, el arranque combina una conexión WiFi robusta con un handshake bidireccional tolerante a reinicios:

1. **Conexión WiFi dual y tolerante a cuelgues:** `CommunicationManager::connectToWifi()` abstrae en un `enum ConnectionType` los modos `EDUROAM` (WPA2-PEAP) y `PERSONAL` (Hotspot/casa), seleccionables mediante una única macro `ACTIVE_NETWORK` en `ESP32.ino` para alternar entre pruebas en casa y el laboratorio sin modificar la lógica. Antes de conectar limpia sesiones previas (`WiFi.disconnect(true)` + `WiFi.mode(WIFI_STA)`) y aplica un `WIFI_TIMEOUT` de `15 s` con aritmética segura frente a desbordamiento de `millis()`, evitando bloqueos indefinidos ante un punto de acceso saturado.
2. **Espera activa en Arduino UNO:** Permanece inmóvil en `WAITING_FOR_COMM` (LED azul) y emite `HELLO\n` cada `1000 ms` (`HELLO_INTERVAL_MS`).
3. **Confirmación desde ESP32-CAM:** Tras asegurar conexión WiFi y sesión MQTT (`mqtt.connect() == 0`), el ESP32 entra en `loop()` enviando `READY\n` cada `500 ms` (`READY_RETRY_MS`) mientras `lapStarted == false`.
4. **Inicio sincronizado y tolerancia a reinicios:** Al recibir `READY`, el Arduino fija `startLapMs = millis()`, pasa a `FOLLOW_LINE` y envía inmediatamente `START_LAP` seguido del primer `PING` ($t \approx 0$). Al detectar `"action":"START_LAP"` mediante `strstr()`, el ESP32 marca `lapStarted = true` y detiene el reenvío de `READY`. Si el Arduino se reinicia posteriormente con el ESP32 ya conectado, la recepción de un nuevo `HELLO` restablece `lapStarted = false` en el ESP32 y dispara una respuesta inmediata de `READY`.

### Serialización JSON Sin Memoria Dinámica y Reenvío Transparente (*Passthrough*)

En el Arduino UNO, construir cadenas JSON con la clase `String` o con librerías pesadas como `ArduinoJson` consume memoria RAM crítica y fragmenta el *heap*. Por ello, `CommunicationManager::sendEvent()` implementa una **serialización por flujo directo (*streaming*)**:

- Las claves y literales fijos (`"team_name"`, `"id"`, `"action"`, nombres de acciones y campos opcionales) se almacenan en **memoria Flash (PROGMEM)** mediante la macro **`F(...)`**, evitando que ocupen SRAM.
- En función de `message.action`, añade únicamente el campo numérico correspondiente (`time`, `distance` o `value` formateado con 2 decimales) y cierra el objeto con `}\n`.
- En el ESP32-CAM, `ESP32.ino` aplica un **filtro de integridad (`msgBuffer[0] != '{'`)** para descartar ruido de arranque o trazas de error del Arduino y **reenvía la cadena JSON de forma transparente (*passthrough*) sin deserializarla ni volverla a serializar** mediante `Adafruit_MQTT_Publish` al topic `/SETR/2026/15/`. Esto minimiza la latencia en la pasarela y desacopla ambos microcontroladores: añadir o modificar campos de un evento MQTT solo requiere recompilar el Arduino.

### Catálogo de Mensajes MQTT y Control de Deriva en `PING`

Los mensajes `PING` se controlan en `CommunicationTask` comparando `elapsedTime >= nextPingMs` y actualizando el siguiente hito como **`nextPingMs += 4000`** (sumando sobre el múltiplo teórico `4000, 8000, 12000...` y no sobre `elapsedTime`), eliminando cualquier deriva acumulada a lo largo de la vuelta. Su emisión se detiene automáticamente al abandonar los estados `FOLLOW_LINE` y `LINE_SEARCH`.

| Acción (`action`) | Tipo | Campos adicionales | Condición de emisión |
| :--- | :---: | :--- | :--- |
| `START_LAP` | Obligatorio | — | Una única vez al recibir `READY`, justo antes de arrancar |
| `PING` | Obligatorio | `time` (ms) | En $t \approx 0$ y cada `4000 ms` exactos sin deriva (`nextPingMs += 4000`) |
| `LINE_LOST` | Obligatorio | — | Tras 3 ciclos consecutivos sin línea en ningún IR |
| `INIT_LINE_SEARCH` | Opcional | — | Al entrar en el estado `LINE_SEARCH` |
| `STOP_LINE_SEARCH` | Opcional | — | Al volver a detectar línea desde `LINE_SEARCH` |
| `LINE_FOUND` | Opcional | — | Tras `STOP_LINE_SEARCH` si previamente se emitió `LINE_LOST` |
| `OBSTACLE_DETECTED` | Obligatorio | `distance` (cm) | Al completar la medición promediada en reposo |
| `END_LAP` | Obligatorio | `time` (ms) | Tiempo congelado en el instante de frenado ante el obstáculo |
| `VISIBLE_LINE` | Opcional | `value` (%) | `visibleSamples * 100.0 / totalSamples` con 2 decimales |

---

## 8. Decisiones de Diseño y Ventajas frente a Alternativas

| Decisión de diseño | Alternativa descartada | Ventaja técnica obtenida |
| :--- | :--- | :--- |
| **FreeRTOS con prioridades por criticidad y `xTaskDelayUntil`** | Bucle secuencial `loop()` con `delay()` / `millis()` | Garantiza que el control PD (`prioridad 4`) y el ultrasonido (`prioridad 3`) expropien a la telemetría (`prioridad 2`), mantiene $T_s$ constante para la derivada y permite optar al 10 de nota máxima. |
| **Propiedad exclusiva de actuadores (*Single-Writer*)** | Permitir a `UltrasonicTask` frenar motores directamente o usar mutex | Elimina condiciones de carrera sobre el puente H sin sobrecarga en RAM ni riesgo de inversión de prioridad. |
| **Centro de masas analógico saturado + PD adaptativo** | Control digital binario (*bang-bang*) o PID completo | Trayectoria suave sin tirones, mayor velocidad en rectas y reducción en curvas; omitir el término integral (`I`) evita *windup* y retardo de fase en curvas cerradas o al perder la línea. |
| **Cola FIFO de structs `UARTMessage` (~12 B) con vaciado acotado** | Encolar cadenas JSON completas o vaciar sin límite | Ahorra cientos de bytes de SRAM en el AVR, saca el formateo de texto de `LineControlTask` y acota el WCET en `CommunicationTask`. |
| **Serialización JSON en flujo con `F(...)` + *passthrough* en ESP32** | Objetos `String`, `ArduinoJson` y re-serialización en ESP32 | Evita fragmentación del *heap* en los 2 KB de SRAM del Arduino, minimiza la latencia en la pasarela y desacopla cambios del esquema JSON. |
| **Buffers UART asimétricos (`8 B` UNO vs `256 B` + `1024 B` ESP32)** | Buffers genéricos simétricos en ambos microcontroladores | Ajusta el uso de RAM al sentido real del tráfico (comandos cortos hacia UNO, ráfagas JSON hacia ESP32). |
| **Secciones críticas AVR para tipos multibyte** | Acceso sin protección o semáforos/mutex pesados | Garantiza atomicidad de `uint16_t` y `uint32_t` en arquitectura de 8 bits con latencia mínima. |
| **Contrafrenado activo cooperativo (`vTaskDelay`) + medición espaciada en reposo** | Parada pasiva sin contrafrenado, rampa gradual o `delay()` bloqueante | Evita el deslizamiento por inercia y la penalización temporal de desacelerar pronto, cede CPU al frenar y evita ecos acústicos residuales en el promediado final. |
| **Handshake `HELLO`/`READY` con reintentos, `rxOverflow` y `WIFI_TIMEOUT`** | Señal única al final de `setup()` y `readStringUntil()` | Elimina condiciones de carrera ante cualquier orden de arranque/reinicio, resincroniza tramas corruptas y evita bloqueos de red indefinidos. |
| **Actualización diferencial en `LedTask` y brillo limitado (`25`)** | Refrescar `FastLED.showColor()` en cada ciclo a brillo máximo | Minimiza las ventanas con interrupciones deshabilitadas en AVR (protegiendo UART y tick) y reduce picos de consumo eléctrico. |
| **`Configuration.h` centralizado y `Credentials.h` separado de plantilla** | Constantes dispersas y credenciales de `eduroam` en el `.ino` | Permite ajustar parámetros entre rondas de examen en un solo archivo y evita fugas de credenciales en GitHub o en el `.zip`. |

---

## 9. Instalación, Configuración y Despliegue

### Requisitos de Software y Librerías

- **Arduino IDE** con el paquete de placas **ESP32** (`AI Thinker ESP32-CAM`) instalado desde:
  `https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json`
- **Librerías para Arduino UNO:** `Arduino_FreeRTOS`, `FastLED`.
- **Librerías para ESP32-CAM:** `WiFi` (incluida en el core ESP32), `Adafruit MQTT Library`.

### Pasos de Despliegue

1. **Configurar credenciales del ESP32:** Duplicar `ESP32/CredentialsTemplate.h` como `ESP32/Credentials.h`, rellenar las credenciales de `eduroam` (o WiFi personal) y seleccionar `ACTIVE_NETWORK` (`EDUROAM` o `PERSONAL`) en `ESP32/ESP32.ino`.
2. **Flashear el Arduino UNO:** Colocar el switch `S1` de la placa de expansión en **`UPLOAD`** y cargar `Arduino_UNO/Arduino_UNO.ino`.
3. **Flashear el ESP32-CAM:** Seleccionar la placa `AI Thinker ESP32-CAM` y el puerto `/dev/ttyUSB0`, y cargar `ESP32/ESP32.ino`.
4. **Modo de ejecución:** Cambiar el switch `S1` a **`CAM`** para enlazar la UART entre ambas placas. El LED RGB permanecerá **azul** hasta recibir `READY` del ESP32, momento en el que pasará a **verde** (o **rojo** si no ve línea) e iniciará la vuelta.

### Monitorización MQTT en Tiempo Real

```bash
mosquitto_sub -v -h 193.147.79.117 -p 21883 -t /SETR/2026/15/
```

---

## 10. Pruebas, Telemetría y Demostración

### Registro de Pruebas en Circuito

| Prueba | Tiempo de vuelta (`END_LAP`) | Distancia final (`OBSTACLE_DETECTED`) | Línea visible (`VISIBLE_LINE`) | Recuperación de línea |
| :--- | :---: | :---: | :---: | :---: |
| Test normal | `XX.XXX s` | `X cm` | `XX.XX %` | Sí / No |
| Test rápido | `XX.XXX s` | `X cm` | `XX.XX %` | Sí / No |

### Vídeos y Capturas

- **Vídeo 1 — Vuelta completa modo normal:** `[Añadir enlace al vídeo]`
- **Vídeo 2 — Vuelta completa modo rápido:** `[Añadir enlace al vídeo]`
- **Captura de telemetría (`mosquitto_sub`):**

```markdown
![Telemetria MQTT](docs/captura_mqtt.png)
```
