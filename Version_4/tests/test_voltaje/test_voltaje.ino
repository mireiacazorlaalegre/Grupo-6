// =====================================================================
//  TEST VOLTAJE: usa el Arduino de tierra como voltímetro para revisar el LoRa
//  A0 -> punto medio del divisor (lo que le llega al RXD del LoRa): debe ser ~3,3 V
//  A1 -> pin VCC del LoRa: no debe bajar mucho cuando el LoRa transmite
// =====================================================================
#include <SoftwareSerial.h>

SoftwareSerial mySerial(10, 11);       // igual que en el receptor: RX 10, TX 11

// --- LEER VOLTIOS: convierte la lectura analógica (0-1023) en voltios (0-5 V) ---
// parámetro: pin = entrada analógica (A0, A1...); devuelve: la tensión en voltios
float leerVoltios(int pin) {
   int lectura = analogRead(pin);      // 0 = 0 V, 1023 = 5 V
   return lectura * 5.0 / 1023.0;
}

void setup() {
   Serial.begin(9600);
   mySerial.begin(9600);               // el pin 11 queda en reposo a 5 V, como en el programa real
}

void loop() {
   // 1) medidas en reposo (el LoRa no transmite)
   float divisor = leerVoltios(A0);
   float vccReposo = leerVoltios(A1);

   // 2) hacemos transmitir al LoRa y buscamos la tensión más baja de VCC durante 1 s
   mySerial.println("prueba de voltaje 1234567890");
   float vccMinimo = 10.0;             // empieza alto: cualquier medida será menor
   unsigned long fin = millis() + 1000;
   while (millis() < fin) {
      float v = leerVoltios(A1);
      if (v < vccMinimo) {
         vccMinimo = v;                // nos quedamos con la más baja
      }
   }

   // 3) resultados
   Serial.print("Divisor (RXD LoRa): ");
   Serial.print(divisor);
   Serial.print(" V  |  VCC LoRa en reposo: ");
   Serial.print(vccReposo);
   Serial.print(" V  |  VCC minimo transmitiendo: ");
   Serial.print(vccMinimo);
   Serial.println(" V");

   delay(2000);                        // una medida cada 3 s más o menos
}
