// =====================================================================
//  PROTOCOLO DE APLICACIÓN  (formato "codigo:dato:dato|checksum", una línea por mensaje)
//  checksum: suma de los caracteres que hay antes del '|', truncada a un byte (0-255)
//
//  Satélite -> Tierra
//    1 (BINARIO, 6 bytes): [cabecera][t alto][t bajo][h alto][h bajo][checksum]   cabecera = 136
//      t y h en DÉCIMAS (28.1 ºC -> 281) como enteros de 16 bits. Tierra lo reenvía al PC como "1:temp:hum"
//    2 (BINARIO, 5 bytes): [cabecera][ang/10][d1][d2][checksum]   cabecera = [1][código 4 bits][000] = 144
//      d1 = sensor 1 a "ang" (0-180º), d2 = sensor 2 a ang+180º, en cm (0-255); 0 = sin eco
//      checksum = (cabecera + ang/10 + d1 + d2) % 256. Tierra lo reenvía al PC como texto "2:ang:d1:d2"
//    3:                 fallo del sensor de temperatura/humedad
//    4:media            media de las 10 últimas temperaturas (solo si se calcula en el satélite)
//    5:sensor           fallo del sensor de distancia 1 o 2 (no responde)
//    6 (BINARIO, 8 bytes): [cabecera][x alto][x bajo][y alto][y bajo][z alto][z bajo][checksum]
//      cabecera = [1][código 4 bits][000] = 176; x, y, z en km como enteros de 16 bits con signo (-32768 a 32767)
//      checksum = suma de los 7 bytes anteriores % 256. Tierra lo reenvía al PC como texto "6:x:y:z"
//    7 (BINARIO, 3 bytes): [cabecera][codigo][checksum]   cabecera = 184
//      confirmación: "he recibido bien la orden con ese código". Tierra lo reenvía al PC como "7:codigo"
//    8:                 mensaje corrupto (el checksum no coincide)
//    9 (BINARIO, 2 bytes): [cabecera][checksum]   cabecera = 200
//      "CAMBIO": va SIEMPRE al final de cada trama del satélite y significa "he terminado, te toca"
//      (V4 paso 5). Tierra lo reenvía al PC como "9:" (sigue sirviendo de latido)
//    Todos los binarios: checksum = suma de los bytes anteriores % 256
//
//  Tierra -> Satélite
//    1:segundos         nuevo periodo de envío de T/H (1-60 s)
//    2:grados           orientación fija del radar (0-350º, múltiplo de 10)
//    3:                 parar envío de T/H
//    4:                 reanudar envío de T/H
//    6:                 parar radar
//    7:                 reanudar radar
//    8:milisegundos     nuevo periodo del radar (15-200 ms por grado)
//    9:                 modo rastreo: el radar vuelve a barrer (no confundir con el latido, que va al revés)
//    5:1 / 5:0          la media la calcula el satélite (1) o tierra (0)
//    10:                parar envío de la posición
//    11:                reanudar envío de la posición
//    12:segundos        nuevo periodo de envío de la posición (1-60 s)
//    13:                "nada, te toca" (tierra no tiene órdenes en su turno)
//
//  Arduino de tierra -> PC (no viene del satélite: lo genera el lector NFC de tierra)
//    10:1:uid           se ha pasado una tarjeta: ya se puede usar el satélite
//    10:2               el lector NFC no responde (cables o interruptores SET0/SET1 mal)
//  Mientras no se pase una tarjeta, tierra no deja pasar al satélite ninguna orden del PC.
//
//  PROTOCOLO POR TURNOS: tierra SOLO transmite justo después de recibir un "cambio"
//  del satélite, y una sola vez: la primera orden de la cola o, si no hay, "13:". Las órdenes que llegan
//  del PC (y las de arranque) se guardan en una cola hasta que sea el turno de tierra.
// =====================================================================

#include <SoftwareSerial.h>                // comunicación con el satélite
#include <LiquidCrystal.h>                 // pantalla LCD
#include <Wire.h>                          // Bus I2C (pines A4 = SDA y A5 = SCL)
#include <Adafruit_PN532.h>                // Lector PN532

LiquidCrystal lcd(7, 6, 5, 4, 3, 2);   // RS, E, D4, D5, D6, D7
SoftwareSerial mySerial(10, 11);       // RX, TX

const int CODIGO_RADAR = 2;            // Código del radar en la cabecera binaria
const int CODIGO_POSICION = 6;         // Código de la posición en la cabecera binaria
const int CODIGO_TH = 1;               // Código de la T/H en la cabecera binaria
const int CODIGO_ACK = 7;              // Código de la confirmación
const int CODIGO_LATIDO = 9;           // Código del latido
const long MAX_KM = 7000;              // Ninguna coordenada puede pasar de ±7000 km (la órbita es de 6771)

// ---------- PROTOCOLO POR TURNOS ----------
// PROBLEMA: tierra enviaba las órdenes en cuanto llegaban del PC, aunque el satélite estuviera transmitiendo;
// como el LoRa no oye mientras transmite, la mayoría de órdenes se perdían.
// SOLUCIÓN: las órdenes esperan en una cola y solo se envían en el turno de tierra (tras un "cambio").
const int MAX_COLA = 8;                // órdenes que pueden esperar a la vez
String colaOrdenes[MAX_COLA];          // vector con las órdenes pendientes (la primera es la siguiente en salir)
int numOrdenes = 0;                    // cuántas órdenes hay ahora en la cola
bool turnoTierra = false;              // true = el satélite ha dicho "cambio" y tierra tiene que contestar
unsigned long momentoRespuesta = 0;    // momento en que tierra contestará
const long ESPERA_CAMBIO = 300;        // ms de espera tras el "cambio", para que el LoRa del satélite vuelva a escuchar

// ---------- CONTROL DE ACCESO ----------
// PROBLEMA: cualquiera que abra la interfaz puede dar órdenes al satélite.
// SOLUCIÓN: hasta que no se pasa una tarjeta por el lector, tierra no deja pasar órdenes.
const int PIN_NFC_IRQ = 8;             // el PN532 avisa por aquí cuando tiene una respuesta
const int PIN_NFC_RST = 9;             // para reiniciar el PN532
Adafruit_PN532 nfc(PIN_NFC_IRQ, PIN_NFC_RST);   // lector por I2C

bool autorizado = false;               // true = ya se ha pasado una tarjeta
bool nfcFunciona = false;              // false = el lector no ha respondido al arrancar
unsigned long proximaLecturaNFC = 0;   // momento de la siguiente lectura
const long PERIODO_NFC = 500;          // se mira si hay tarjeta cada 0,5 s
const int TIEMPO_LECTURA = 50;         // ms que se espera a una tarjeta en cada lectura (así no se pierden mensajes del LoRa)

// ---------- LEDs ----------
// NUEVO (3 LEDs) PROBLEMA: con un solo LED no se distinguía si llegaban datos, si se había dado una orden o si había un error.
// SOLUCIÓN: un LED para cada cosa. Antes: led1, stateLed1 y nextMillis2 (un solo LED en el pin 12)
const int NUM_LEDS = 3;
const int VERDE = 0;                   // posición de cada LED en los vectores
const int AMARILLO = 1;
const int ROJO = 2;
const int pinesLed[NUM_LEDS] = {12, A1, A0};   // verde: llega información | amarillo: orden de la interfaz | rojo: error
unsigned long apagarLed[NUM_LEDS] = {0, 0, 0};  // momento de apagar cada LED (0 = ya está apagado)
const long interval2 = 200;            // cada LED se queda encendido 0,2 s

// ---------- Fallo de conexión ---------- (gracias al latido siempre llega algo)
unsigned long ultimoMensaje = 0;       // momento del último mensaje válido
const long timeoutConexion = 12000;    // 12 s sin mensajes = 3 latidos perdidos (el latido ahora es cada 4 s; antes 6 s)
bool mostrandoFalloConexion = false;   // true = el LCD ya muestra el error

// ---------- Fallo de los sensores de distancia ----------
// mientras un sensor falla, el satélite manda "5:n" en cada medida; si en 2 s no llega ninguno, ya funciona
bool falloDist1 = false;
bool falloDist2 = false;
unsigned long ultimoFalloDist1 = 0;    // momento del último "5:1"
unsigned long ultimoFalloDist2 = 0;    // momento del último "5:2"
const long tiempoFalloDist = 2000;
String textoFila1 = "(^_^)";           // lo que hay ahora en la fila de abajo del LCD

void setup() {
   Serial.begin(9600);                 // con el PC
   mySerial.begin(9600);               // con el satélite
   // Las órdenes de arranque ya no se envían con delay(600) entre ellas:
   // se ponen en la cola y salen una por turno, sin pisarse con el satélite
   ponerEnCola("3:");               // al arrancar tierra, el satélite deja de enviar T/H
   ponerEnCola("6:");               // y para el radar, hasta que se pulse INICIAR
   ponerEnCola("9:");               // y vuelve al modo rastreo, por si estaba en orientación fija
   ponerEnCola("10:");              // y para el envío de la posición
   ponerEnCola("5:0");              // y la media la vuelve a calcular tierra (como empieza Python)
   for (int k = 0; k < NUM_LEDS; k++) {   // NUEVO (3 LEDs): antes pinMode(led1, OUTPUT)
      pinMode(pinesLed[k], OUTPUT);       // A0 y A1 también sirven como salidas digitales
   }
   Serial.setTimeout(50);              // readStringUntil espera como mucho 50 ms
   mySerial.setTimeout(50);

   delay(500);                         // espera a que el LCD tenga la alimentación estable
   lcd.begin(16, 2);                   // LCD de 16 columnas y 2 filas
   lcd.print("Pase tarjeta NFC");      // Antes "Pulse INICIAR:"
   lcd.setCursor(0, 1);                // segunda fila
   lcd.print("(^_^)");                 // solo caracteres que el LCD sabe mostrar

   // Arrancar el lector y comprobar que responde
   nfc.begin();
   if (nfc.getFirmwareVersion() == 0) {   // 0 = no contesta
      nfcFunciona = false;
      escribirFila(0, "Fallo lector NFC");
      Serial.println("10:2");             // avisa a Python
   }
   else {
      nfcFunciona = true;
      nfc.SAMConfig();                    // modo normal: leer tarjetas
   }
   ultimoMensaje = millis();           // empieza a contar desde ahora
}

void loop() {
   // ----- RECEPCIÓN DE MENSAJES DEL SATÉLITE -----
   if (mySerial.available()) {
      // PROBLEMA: ahora llegan mensajes de texto y binarios por el mismo LoRa.
      // SOLUCIÓN: se lee primero un solo byte; si es >= 128 es una cabecera binaria
      int primero = mySerial.read();
      if (primero >= 128) {
         procesarMensaje(recibirCompacto(primero));       // lo convierte a texto ("2:ang:d1:d2") o "8:"
      }
      else {                                              // mensaje de texto, igual que en la V3
         String data = String((char) primero) + mySerial.readStringUntil('\n');   // El primer carácter ya se había leído
         data.trim();                                     // quita '\r' y '\n'

         if (data.length() > 0 && esMensajeValido(data)) {   // descarta mensajes estropeados
            // buscar el '|' del checksum
            int barra = -1;                               // posición del '|' (-1 = no hay)
            for (int k = 0; k < data.length(); k++) {
               if (data.charAt(k) == '|') {
                  barra = k;
               }
            }
            // comprobar checksum: si no coincide, el mensaje se ha estropeado
            bool mensajeOk = false;
            if (barra > 0) {
               String cuerpo = data.substring(0, barra);       // lo de antes del '|': "3:"
               int chk = data.substring(barra + 1).toInt();    // el número de después: 109
               if (calcularChecksum(cuerpo) == chk) {
                  data = cuerpo;                               // a partir de aquí, el mensaje sin el checksum
                  mensajeOk = true;
               }
            }
            if (!mensajeOk) {
               data = "8:";
            }
            procesarMensaje(data);                        // Lo común, ahora en una función
         }
      }
   }

   // ----- FALLO DE CONEXIÓN ----- (solo se escribe una vez)
   if (!mostrandoFalloConexion && millis() - ultimoMensaje >= timeoutConexion) {
      lcd.clear();
      lcd.print("ERROR:");
      lcd.setCursor(0, 1);
      lcd.print("Fallo conexion");
      mostrandoFalloConexion = true;
      digitalWrite(pinesLed[ROJO], HIGH);   // NUEVO (3 LEDs): rojo FIJO mientras no haya conexión
   }

   // ----- FILA DE ABAJO: ESTADO DE LOS SENSORES DE DISTANCIA -----
   actualizarFilaRadar();

   // ----- ÓRDENES DEL PC HACIA EL SATÉLITE -----
   if (Serial.available()) {
      String orden = Serial.readStringUntil('\n');    // no espera los 50 ms si llega el '\n'
      orden.trim();
      // Sin tarjeta, las órdenes del PC se descartan
      if (orden.length() > 0 && autorizado) {
         ponerEnCola(orden);                       // Antes enviarMensaje(orden); ahora espera su turno
         encenderLed(AMARILLO);                    // NUEVO (3 LEDs): se ha pulsado un botón de la interfaz
      }
   }

   // ----- LECTURA DE TARJETAS: solo mientras no se ha autorizado a nadie -----
   if (!autorizado && nfcFunciona && millis() >= proximaLecturaNFC) {
      leerTarjeta();
   }

   // ----- TURNO DE TIERRA: contesta UNA vez al "cambio" del satélite -----
   if (turnoTierra && millis() >= momentoRespuesta) {
      if (numOrdenes > 0) {
         enviarMensaje(colaOrdenes[0]);            // la primera orden de la cola
         quitarPrimera();
      }
      else {
         enviarMensaje("13:");                     // no hay órdenes: "nada, te toca"
      }
      turnoTierra = false;                         // ya ha hablado: hasta el próximo "cambio" no puede volver a hablar
   }

   // ----- APAGADO DE LOS LEDS -----
   revisarLeds();                                  // NUEVO (3 LEDs): antes solo se apagaba led1
}

// --- NUEVO (3 LEDs) ENCENDER LED: enciende un LED y apunta cuándo se tiene que apagar ---
// parámetro: n = VERDE, AMARILLO o ROJO (posición en los vectores). No devuelve nada
void encenderLed(int n) {
   digitalWrite(pinesLed[n], HIGH);
   apagarLed[n] = millis() + interval2;            // se apagará dentro de 0,2 s
}

// --- NUEVO (3 LEDs) REVISAR LEDS: apaga los LEDs a los que ya les ha pasado el tiempo ---
// el rojo no se apaga mientras haya fallo de conexión (ahí tiene que estar fijo)
// no tiene parámetros ni devuelve nada
void revisarLeds() {
   for (int k = 0; k < NUM_LEDS; k++) {
      bool rojoFijo = (k == ROJO && mostrandoFalloConexion);
      if (apagarLed[k] != 0 && millis() >= apagarLed[k] && !rojoFijo) {
         digitalWrite(pinesLed[k], LOW);
         apagarLed[k] = 0;                         // apagado: ya no hay que vigilarlo
      }
   }
}

// --- MOSTRAR EN LCD: escribe en la fila de arriba los datos de T/H o el fallo del sensor ---
void mostrarEnLCD(String data) {
   int sep = data.indexOf(':', 2);          // posición del segundo ':'

   if (data.startsWith("1:") && sep != -1) {     // datos T/H en la fila de arriba
      escribirFila(0, "T" + data.substring(2, sep) + "C H" + data.substring(sep + 1) + "%");   // "T24.50C H50.00%"
   }
   else if (data.startsWith("3:")) {             // fallo del sensor de T/H
      escribirFila(0, "Fallo sensor T/H");
   }
}

// --- ESCRIBIR FILA: escribe el texto y borra con espacios lo que sobraba de antes ---
void escribirFila(int fila, String texto) {
   lcd.setCursor(0, fila);                  // fila 0 = arriba, 1 = abajo
   lcd.print(texto);
   for (int k = texto.length(); k < 16; k++) {   // rellena hasta las 16 columnas
      lcd.print(' ');
   }
}

// --- FILA DEL RADAR: estado de los sensores de distancia; solo se reescribe si cambia (así no parpadea) ---
void actualizarFilaRadar() {
   if (mostrandoFalloConexion) {
      return;                                   // el error de conexión ocupa toda la pantalla
   }
   if (falloDist1 && millis() - ultimoFalloDist1 > tiempoFalloDist) {
      falloDist1 = false;                       // 2 s sin "5:1": el sensor 1 ya funciona
   }
   if (falloDist2 && millis() - ultimoFalloDist2 > tiempoFalloDist) {
      falloDist2 = false;                       // 2 s sin "5:2": el sensor 2 ya funciona
   }

   String texto = textoFila1;                   // por defecto, se deja como está
   if (falloDist1 && falloDist2) {
      texto = "Fallo dist 1 y 2";
   }
   else if (falloDist1) {
      texto = "Fallo dist. 1";
   }
   else if (falloDist2) {
      texto = "Fallo dist. 2";
   }
   else if (textoFila1.startsWith("Fallo")) {
      texto = "Radar OK";                       // había un fallo y ya se ha arreglado
   }

   if (texto != textoFila1) {                   // solo si ha cambiado
      escribirFila(1, texto);
      textoFila1 = texto;
   }
}

// --- MENSAJE VÁLIDO: solo puede tener dígitos, ':', '.', '-' o '|' ---
bool esMensajeValido(String data) {
   for (int k = 0; k < data.length(); k++) {
      char c = data.charAt(k);
      bool esDigito = (c >= '0' && c <= '9');
      if (!esDigito && c != ':' && c != '.' && c != '-' && c != '|') {
         return false;                       // carácter raro: mensaje estropeado
      }
   }
   return true;                              // todos los caracteres son válidos
}

// --- CHECKSUM: cuenta los carácteres del mensaje y devuelve la suma de sus códigos ---
int calcularChecksum(String mensaje) {
   int suma = 0;
   for (int k = 0; k < mensaje.length(); k++) {    // recorre todo el mensaje y suma
      suma = suma + mensaje.charAt(k);
   }
   suma = suma % 256;                              // truncar a byte
   return suma;
}

// --- PROCESAR MENSAJE: reenvía al PC y actualiza conexión, radar y LCD ---
// (es el código que antes estaba dentro del loop; ahora lo usan los mensajes de texto y los binarios)
// parámetro: data = mensaje ya sin checksum, por ejemplo "1:24.50:50.00" o "8:". No devuelve nada
void procesarMensaje(String data) {
   Serial.println(data);                        // reenvía TODO al PC (Python)
   ultimoMensaje = millis();                    // la conexión funciona

   if (data == "9:") {                          // "cambio" del satélite -> turno de tierra
      turnoTierra = true;
      momentoRespuesta = millis() + ESPERA_CAMBIO;
   }

   if (mostrandoFalloConexion) {                // la conexión ha vuelto
      lcd.clear();
      lcd.print("Conexion OK");
      mostrandoFalloConexion = false;
      textoFila1 = "";                          // la fila de abajo ha quedado vacía
      digitalWrite(pinesLed[ROJO], LOW);        // NUEVO (3 LEDs): se apaga el rojo fijo
   }

   // NUEVO (3 LEDs): rojo si es un error (fallo T/H, fallo distancia o mensaje corrupto); verde si es información
   if (data.startsWith("3:") || data.startsWith("5:") || data == "8:") {
      encenderLed(ROJO);
   }
   else {
      encenderLed(VERDE);
   }

   if (data == "5:1") {                         // fallo del sensor de distancia 1
      falloDist1 = true;
      ultimoFalloDist1 = millis();
   }
   if (data == "5:2") {                         // fallo del sensor de distancia 2
      falloDist2 = true;
      ultimoFalloDist2 = millis();
   }

   // solo T/H (1) y fallo de sensor (3) van al LCD:
   // el radar (2) llega muy seguido y el latido (9) no aporta nada al usuario
   // NUEVO (3 LEDs): de aquí se ha quitado el encendido de led1 (ahora lo hace el bloque de arriba)
   if (data.startsWith("1:") || data.startsWith("3:")) {
      mostrarEnLCD(data);
   }
}

// --- RECIBIR COMPACTO: según el código de la cabecera, lee los bytes que faltan ---
// parámetro: cabecera = primer byte, ya leído (>= 128)
// devuelve: el mensaje en texto (el que entiende Python) o "8:" si está estropeado o no se conoce
String recibirCompacto(int cabecera) {
   int codigo = (cabecera & 0b01111000) >> 3;          // saca los 4 bits del código

   if (codigo == CODIGO_RADAR) {                       // radar: faltan 4 bytes
      uint8_t resto[4];                                // ang/10, d1, d2, checksum
      int leidos = mySerial.readBytes(resto, 4);
      if (leidos < 4) {
         return "8:";                                  // ha llegado incompleto
      }
      int chk = (cabecera + resto[0] + resto[1] + resto[2]) % 256;
      if (chk != resto[3] || resto[0] > 18) {
         return "8:";                                  // checksum mal o ángulo imposible
      }
      return "2:" + String(resto[0] * 10) + ":" + String(resto[1]) + ":" + String(resto[2]);
   }
   if (codigo == CODIGO_POSICION) {                    // Posición: faltan 7 bytes
      uint8_t resto[7];                                // x alto, x bajo, y alto, y bajo, z alto, z bajo, checksum
      int leidos = mySerial.readBytes(resto, 7);
      if (leidos < 7) {
         return "8:";                                  // ha llegado incompleto
      }
      int suma = cabecera;                             // se recalcula el checksum
      for (int k = 0; k < 6; k++) {
         suma = suma + resto[k];
      }
      if (suma % 256 != resto[6]) {
         return "8:";                                  // checksum mal
      }
      long x = leerEntero16(resto[0], resto[1]);
      long y = leerEntero16(resto[2], resto[3]);
      long z = leerEntero16(resto[4], resto[5]);
      if (abs(x) > MAX_KM || abs(y) > MAX_KM || abs(z) > MAX_KM) {
         return "8:";                                  // posición imposible
      }
      return "6:" + String(x) + ":" + String(y) + ":" + String(z);
   }
   if (codigo == CODIGO_TH) {                          // T/H: faltan 5 bytes
      uint8_t resto[5];                                // t alto, t bajo, h alto, h bajo, checksum
      if (!leerResto(cabecera, resto, 5)) {
         return "8:";                                  // incompleto o checksum mal
      }
      float t = leerEntero16(resto[0], resto[1]) / 10.0;   // de décimas a grados: 281 -> 28.1
      float h = leerEntero16(resto[2], resto[3]) / 10.0;
      if (t < -40 || t > 80 || h < 0 || h > 100) {
         return "8:";                                  // valores imposibles para el sensor
      }
      return "1:" + String(t) + ":" + String(h);       // el mismo texto de siempre: "1:28.10:36.00"
   }
   if (codigo == CODIGO_ACK) {                         // Confirmación: faltan 2 bytes
      uint8_t resto[2];                                // código de la orden, checksum
      if (!leerResto(cabecera, resto, 2)) {
         return "8:";
      }
      if (resto[0] < 1 || resto[0] > 12) {
         return "8:";                                  // no existe ninguna orden con ese código
      }
      return "7:" + String(resto[0]);
   }
   if (codigo == CODIGO_LATIDO) {                      // Latido: falta 1 byte
      uint8_t resto[1];                                // solo el checksum
      if (!leerResto(cabecera, resto, 1)) {
         return "8:";
      }
      return "9:";
   }
   // los fallos de sensor (3, 5) y la media (4) siguen en texto: se envían muy pocas veces
   return "8:";                                        // código que todavía no sabemos leer
}

// --- LEER ENTERO 16: junta 2 bytes en un entero con signo ---
// parámetros: alto = byte de arriba; bajo = byte de abajo
// devuelve: el número de -32768 a 32767 (los valores >= 32768 eran negativos: se les resta 65536)
long leerEntero16(uint8_t alto, uint8_t bajo) {
   long v = ((long) alto << 8) | bajo;       // alto * 256 + bajo: de 0 a 65535
   if (v >= 32768) {
      v = v - 65536;                         // ej.: 61024 -> -4512
   }
   return v;
}

// --- ENVIAR MENSAJE: envia todo en un solo mensaje---
void enviarMensaje(String mensaje) {
   int checksum = calcularChecksum (mensaje);
   mySerial.print(mensaje);
   mySerial.print("|");
   mySerial.println(checksum);
}

// --- LEER RESTO: lee los bytes que faltan de un mensaje binario y comprueba el checksum ---
// parámetros: cabecera = primer byte (ya leído); resto = vector donde se guardan los bytes;
//             n = bytes que faltan (el último es el checksum)
// devuelve: true si han llegado los n bytes y el checksum coincide; false si no
bool leerResto(int cabecera, uint8_t resto[], int n) {
   int leidos = mySerial.readBytes(resto, n);
   if (leidos < n) {
      return false;                            // ha llegado incompleto
   }
   int suma = cabecera;                        // el checksum incluye la cabecera
   for (int k = 0; k < n - 1; k++) {           // todos menos el último (que es el checksum)
      suma = suma + resto[k];
   }
   return suma % 256 == resto[n - 1];
}

// --- CÓDIGO DE: devuelve el código de una orden (lo de antes del primer ':') ---
// parámetro: orden = por ejemplo "12:5"; devuelve: "12" (o la orden entera si no tiene ':')
String codigoDe(String orden) {
   int dosPuntos = orden.indexOf(':');
   if (dosPuntos == -1) {
      return orden;
   }
   return orden.substring(0, dosPuntos);
}

// --- PONER EN COLA: guarda una orden hasta el turno de tierra ---
// Si ya hay en la cola una orden con el mismo código (por ejemplo, Python la ha reintentado o el usuario
// ha cambiado el periodo dos veces), la sustituye en vez de repetirla. Si la cola está llena, la descarta
// (robustez: nunca se escribe fuera del vector; Python la volverá a intentar al no recibir confirmación).
// parámetro: orden = texto sin checksum, por ejemplo "4:" o "12:5". No devuelve nada
void ponerEnCola(String orden) {
   for (int k = 0; k < numOrdenes; k++) {
      if (codigoDe(colaOrdenes[k]) == codigoDe(orden)) {
         colaOrdenes[k] = orden;              // misma orden: se actualiza y no se repite
         return;
      }
   }
   if (numOrdenes < MAX_COLA) {
      colaOrdenes[numOrdenes] = orden;        // se añade al final
      numOrdenes = numOrdenes + 1;
   }
}

// --- QUITAR PRIMERA: borra la primera orden de la cola y corre las demás una posición ---
// no tiene parámetros ni devuelve nada
void quitarPrimera() {
   for (int k = 1; k < numOrdenes; k++) {
      colaOrdenes[k - 1] = colaOrdenes[k];    // cada una pasa a ocupar el sitio de la anterior
   }
   numOrdenes = numOrdenes - 1;
}

// --- LEER TARJETA: mira si hay una tarjeta en el lector y, si la hay, desbloquea el sistema ---
// no tiene parámetros ni devuelve nada; avisa a Python con "10:1:uid" y lo muestra en el LCD
void leerTarjeta() {
   uint8_t uid[7];                                // número de la tarjeta: 4 o 7 bytes según el tipo
   uint8_t largo = 0;                             // cuántos bytes tiene de verdad
   bool hayTarjeta = nfc.readPassiveTargetID(PN532_MIFARE_ISO14443A, uid, &largo, TIEMPO_LECTURA);
   proximaLecturaNFC = millis() + PERIODO_NFC;    // la siguiente lectura, dentro de 0,5 s
   if (!hayTarjeta) {
      return;                                     // no hay ninguna tarjeta encima
   }

   // juntar los 4 primeros bytes en un solo número (como leerEntero16, pero con 4 bytes)
   unsigned long numero = 0;
   for (int k = 0; k < 4 && k < largo; k++) {
      numero = (numero << 8) | uid[k];            // corre lo que había un byte a la izquierda y pone el nuevo
   }

   autorizado = true;                             // a partir de ahora pasan todas las órdenes
   Serial.println("10:1:" + String(numero));
   escribirFila(0, "Acceso concedido");
}
