#include <SoftwareSerial.h>
SoftwareSerial mySerial(10, 11);       // RX, TX

void setup() {
   Serial.begin(9600);                 // con el PC (monitor serie)
   mySerial.begin(9600);               // con el LoRa
   Serial.println("Esperando...");
}

void loop() {
   if (mySerial.available()) {
      String linea = mySerial.readStringUntil('\n');
      Serial.println("Recibido: " + linea);
   }
}