#include <SoftwareSerial.h>
SoftwareSerial mySerial(10, 11);       // RX, TX (los mismos que el programa real)
int n = 0;

void setup() {
   mySerial.begin(9600);
}

void loop() {
   mySerial.println("hola " + String(n));
   n = n + 1;
   delay(1000);
}