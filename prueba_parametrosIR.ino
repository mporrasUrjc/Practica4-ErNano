// Script independiente para calibrar los 3 sensores IR analogicos (ITR20001)
// Switch S1 en "UPLOAD" para subir el codigo y leer el Monitor Serie a 9600 baudios

#include <FastLED.h>

// Pines del guion de la practica
#define PIN_ITR20001_LEFT A2
#define PIN_ITR20001_MIDDLE A1
#define PIN_ITR20001_RIGHT A0
#define PIN_Motor_STBY 3
#define PIN_RBGLED 4
#define NUM_LEDS 1

// Valores de prueba (ajusta estos 3 numeros y copialos luego a Configuracion.h)
#define IR_VALOR_BLANCO 120
#define IR_VALOR_NEGRO 750
#define IR_UMBRAL_DETECCION 350

#define BRILLO_LED 25
#define VELOCIDAD_SERIE 9600

CRGB leds[NUM_LEDS];

// Normaliza una lectura cruda al rango [0.0 (blanco), 1.0 (negro)] con un solo return
float normalizarIR(int valorBruto) {
  float resultado;

  if (valorBruto <= IR_VALOR_BLANCO) {
    resultado = 0.0f;
  } else if (valorBruto >= IR_VALOR_NEGRO) {
    resultado = 1.0f;
  } else {
    resultado = (float)(valorBruto - IR_VALOR_BLANCO) / (float)(IR_VALOR_NEGRO - IR_VALOR_BLANCO);
  }

  return resultado;
}

void setup() {
  Serial.begin(VELOCIDAD_SERIE);

  // Deja los motores deshabilitados por seguridad durante la calibracion
  pinMode(PIN_Motor_STBY, OUTPUT);
  digitalWrite(PIN_Motor_STBY, LOW);

  pinMode(PIN_ITR20001_LEFT, INPUT);
  pinMode(PIN_ITR20001_MIDDLE, INPUT);
  pinMode(PIN_ITR20001_RIGHT, INPUT);

  FastLED.addLeds<NEOPIXEL, PIN_RBGLED>(leds, NUM_LEDS);
  FastLED.setBrightness(BRILLO_LED);

  Serial.println(F("Test de calibracion IR iniciado (manten el robot apoyado en el suelo)"));
}

void loop() {
  int izq = analogRead(PIN_ITR20001_LEFT);
  int centro = analogRead(PIN_ITR20001_MIDDLE);
  int der = analogRead(PIN_ITR20001_RIGHT);

  bool enLinea = (izq >= IR_UMBRAL_DETECCION) || (centro >= IR_UMBRAL_DETECCION) || (der >= IR_UMBRAL_DETECCION);

  float normIzq = normalizarIR(izq);
  float normCentro = normalizarIR(centro);
  float normDer = normalizarIR(der);
  float suma = normIzq + normCentro + normDer;
  float error = 0.0f;

  if (suma > 0.05f) {
    error = (-1.0f * normIzq + 1.0f * normDer) / suma;
  }

  // Refleja visualmente el umbral actual en el LED RGB (verde = linea, rojo = sin linea)
  if (enLinea) {
    FastLED.showColor(CRGB(0, 255, 0));
  } else {
    FastLED.showColor(CRGB(255, 0, 0));
  }

  // Imprime lecturas crudas, deteccion y error continuo para calibrar Configuracion.h
  Serial.print(F("IZQ: "));
  Serial.print(izq);
  Serial.print(F(" | CEN: "));
  Serial.print(centro);
  Serial.print(F(" | DER: "));
  Serial.print(der);
  Serial.print(F(" || Estado: "));
  Serial.print(enLinea ? F("LINEA    ") : F("SIN LINEA"));
  Serial.print(F(" | Error: "));
  Serial.println(error, 2);

  delay(200);
}