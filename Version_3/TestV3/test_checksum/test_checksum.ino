// TEST DEL CHECKSUM: se carga en el Arduino del satélite en lugar de transmisor_def_3.
// Envía a tierra un mensaje bueno y otro estropeado, cada 2 s.
// El checksum de "1:24.50:50.00" es 145 (suma de sus caracteres = 913; 913 % 256 = 145).

#include <SoftwareSerial.h>
SoftwareSerial mySerial(10, 11);       
void setup() {
   mySerial.begin(9600);
}

void loop() {
   mySerial.println("1:24.50:50.00|145");   // bueno: el checksum coincide -> tierra lo acepta
   delay(2000);
   mySerial.println("1:24.50:50.01|145");   // estropeado: última cifra cambiada, checksum del bueno -> tierra lo descarta
   delay(2000);
}