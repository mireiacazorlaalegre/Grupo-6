// =====================================================================
//  TEST LEDS: comprueba que los 3 LEDs del receptor funcionan y están en su pin
//  Verde -> pin 12   |   Amarillo -> pin A1   |   Rojo -> pin A0
//  Abre el monitor serie (9600): dice qué LED DEBERÍA estar encendido en cada momento.
//  Si lo que ves no coincide, ese LED está mal (al revés, sin resistencia o en otro pin).
// =====================================================================

const int NUM_LEDS = 3;
const int pinesLed[NUM_LEDS] = {12, A1, A0};                 // verde, amarillo, rojo
const String nombresLed[NUM_LEDS] = {"VERDE", "AMARILLO", "ROJO"};   // el nombre de cada uno

const int TIEMPO_LED = 1000;                                 // ms que está encendido cada LED

void setup() {
   Serial.begin(9600);
   for (int k = 0; k < NUM_LEDS; k++) {
      pinMode(pinesLed[k], OUTPUT);                          // A0 y A1 también sirven como salidas digitales
      digitalWrite(pinesLed[k], LOW);                        // todos empiezan apagados
   }
   Serial.println("Test de LEDs del receptor");
}

void loop() {
   // 1) De uno en uno: solo tiene que estar encendido el que dice el monitor
   for (int k = 0; k < NUM_LEDS; k++) {
      Serial.print("Debe estar encendido SOLO el ");
      Serial.print(nombresLed[k]);
      Serial.print(" (pin ");
      Serial.print(pinesLed[k]);                             // A0 y A1 salen como 14 y 15 (es su número interno)
      Serial.println(")");

      digitalWrite(pinesLed[k], HIGH);                       // enciende
      delay(TIEMPO_LED);
      digitalWrite(pinesLed[k], LOW);                        // apaga
      delay(300);                                            // pausa con todo apagado: se ve bien el cambio
   }

   // 2) Los tres a la vez
   Serial.println("Deben estar encendidos LOS TRES");
   for (int k = 0; k < NUM_LEDS; k++) {
      digitalWrite(pinesLed[k], HIGH);
   }
   delay(TIEMPO_LED);

   // 3) Todos apagados
   Serial.println("Deben estar TODOS APAGADOS");
   for (int k = 0; k < NUM_LEDS; k++) {
      digitalWrite(pinesLed[k], LOW);
   }
   delay(TIEMPO_LED);

   Serial.println("--------------------------");
}
