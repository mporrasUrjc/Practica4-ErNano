// Script independiente para calibrar los 3 sensores IR enviando lecturas al ESP32 por UART (MQTT)
// Switch S1 en "UPLOAD" para subir el codigo al Arduino UNO
// Switch S1 en "CAM" para comunicar con el ESP32 y ver los valores en el portatil por MQTT

#include <FastLED.h>
#include <string.h>

// Pines del guion de la practica
#define PIN_ITR20001_LEFT A2
#define PIN_ITR20001_MIDDLE A1
#define PIN_ITR20001_RIGHT A0
#define PIN_Motor_STBY 3
#define PIN_RBGLED 4
#define NUM_LEDS 1

// Valores de calibracion (ajustar sobre el circuito real y copiar luego a Configuracion.h)
#define IR_VALOR_FONDO 120
#define IR_VALOR_NEGRO 750
#define IR_UMBRAL_DETECCION 350

#define BRILLO_LED 25
#define VELOCIDAD_SERIE 9600
#define INTERVALO_SALUDO_MS 1000UL  // Cadencia de HELLO mientras espera WiFi + MQTT del ESP32
#define INTERVALO_ENVIO_MS 500UL    // Envio por MQTT cada 500 ms para no saturar el broker

CRGB leds[NUM_LEDS];

bool espListo = false;
unsigned long ultimoSaludoMs = 0;
unsigned long ultimoEnvioMs = 0;

// Buffer para recibir "READY\n" desde el ESP32
char bufferRx[16];
uint8_t indiceRx = 0;

// Convierte una lectura analogica cruda al rango normalizado [0.0 (fondo), 1.0 (negro)]
float normalizarIR(int valorBruto) {
  float resultado;

  if (valorBruto <= IR_VALOR_FONDO) {
    resultado = 0.0f;
  } else if (valorBruto >= IR_VALOR_NEGRO) {
    resultado = 1.0f;
  } else {
    resultado = (float)(valorBruto - IR_VALOR_FONDO) / (float)(IR_VALOR_NEGRO - IR_VALOR_FONDO);
  }

  return resultado;
}

// Lee caracteres entrantes por UART y devuelve true al recibir "READY\n" del ESP32
bool comprobarReady() {
  bool recibido = false;

  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '\r') {
      continue;
    }

    if (c == '\n') {
      bufferRx[indiceRx] = '\0';
      indiceRx = 0;
      if (strcmp(bufferRx, "READY") == 0) {
        recibido = true;
      }
    } else if (indiceRx < sizeof(bufferRx) - 1) {
      bufferRx[indiceRx++] = c;
    } else {
      indiceRx = 0;
    }
  }

  return recibido;
}

void setup() {
  Serial.begin(VELOCIDAD_SERIE);

  // Deja el puente H deshabilitado para que los motores no se muevan durante la calibracion
  pinMode(PIN_Motor_STBY, OUTPUT);
  digitalWrite(PIN_Motor_STBY, LOW);

  pinMode(PIN_ITR20001_LEFT, INPUT);
  pinMode(PIN_ITR20001_MIDDLE, INPUT);
  pinMode(PIN_ITR20001_RIGHT, INPUT);

  // LED en azul mientras espera confirmacion READY (WiFi + MQTT conectados en el ESP32)
  FastLED.addLeds<NEOPIXEL, PIN_RBGLED>(leds, NUM_LEDS);
  FastLED.setBrightness(BRILLO_LED);
  FastLED.showColor(CRGB(0, 0, 255));
}

void loop() {
  // Fase 1: Esperar a que el ESP32 confirme WiFi + MQTT con "READY"
  if (!espListo) {
    if (millis() - ultimoSaludoMs >= INTERVALO_SALUDO_MS) {
      Serial.println(F("HELLO"));
      ultimoSaludoMs = millis();
    }

    if (comprobarReady()) {
      espListo = true;
      ultimoEnvioMs = 0; // Fuerza el primer envio inmediato
    }
    return;
  }

  // Limpia cualquier "READY" repetido que siga enviando el ESP32 mientras no vea START_LAP
  while (Serial.available() > 0) {
    Serial.read();
  }

  // Fase 2: Lectura continua de los 3 sensores IR
  int izq = analogRead(PIN_ITR20001_LEFT);
  int centro = analogRead(PIN_ITR20001_MIDDLE);
  int der = analogRead(PIN_ITR20001_RIGHT);

  bool enLinea = (izq >= IR_UMBRAL_DETECCION) || (centro >= IR_UMBRAL_DETECCION) || (der >= IR_UMBRAL_DETECCION);

  // Calculo identico al de SensoresIR.h para validar el error continuo sobre la pista real
  float normIzq = normalizarIR(izq);
  float normCentro = normalizarIR(centro);
  float normDer = normalizarIR(der);
  float suma = normIzq + normCentro + normDer;
  float error = 0.0f;

  if (suma > 0.05f) {
    error = (-1.0f * normIzq + 1.0f * normDer) / suma;
  }

  // Actualiza el LED al instante (verde = linea vista, rojo = suelo de fondo)
  if (enLinea) {
    FastLED.showColor(CRGB(0, 255, 0));
  } else {
    FastLED.showColor(CRGB(255, 0, 0));
  }

  // Envia la trama JSON por UART cada 500 ms para que el ESP32 la publique en MQTT
  if (millis() - ultimoEnvioMs >= INTERVALO_ENVIO_MS) {
    ultimoEnvioMs = millis();

    Serial.print(F("{\"test\":\"IR\",\"izq\":"));
    Serial.print(izq);
    Serial.print(F(",\"cen\":"));
    Serial.print(centro);
    Serial.print(F(",\"der\":"));
    Serial.print(der);
    Serial.print(F(",\"linea\":"));
    Serial.print(enLinea ? F("true") : F("false"));
    Serial.print(F(",\"error\":"));
    Serial.print(error, 2);
    Serial.println(F("}"));
  }

  delay(50);
}