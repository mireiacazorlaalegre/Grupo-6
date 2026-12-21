// =====================================================================
//  PROTOCOLO DE APLICACIÓN  (formato "codigo:dato:dato|checksum", una línea por mensaje)
//  checksum: suma de los caracteres que hay antes del '|', truncada a un byte (0-255)    ejemplo: "1:24.50:50.00|145"
//
//  Satélite -> Tierra
//    1 (BINARIO, 6 bytes): [cabecera][t alto][t bajo][h alto][h bajo][checksum]   cabecera = 136   // NUEVO (V4 paso 3)
//      t y h en DÉCIMAS (28.1 ºC -> 281) como enteros de 16 bits. Tierra lo reenvía al PC como "1:temp:hum"
//    2 (BINARIO, 5 bytes): [cabecera][ang/10][d1][d2][checksum]   cabecera = [1][código 4 bits][000] = 144   // NUEVO (V4 paso 1)
//      d1 = sensor 1 a "ang" (0-180º), d2 = sensor 2 a ang+180º, en cm (0-255); 0 = sin eco
//      checksum = (cabecera + ang/10 + d1 + d2) % 256. Tierra lo reenvía al PC como texto "2:ang:d1:d2"
//    3:                 fallo del sensor de temperatura/humedad
//    4:media          // =====================================================================
//  PROTOCOLO DE APLICACIÓN  (formato "codigo:dato:dato|checksum", una línea por mensaje)
//  checksum: suma de los caracteres que hay antes del '|', truncada a un byte (0-255)    ejemplo: "1:24.50:50.00|145"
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
//      "CAMBIO": va SIEMPRE al final de cada trama y significa "he terminado, te toca" (V4 paso 5).
//      Tierra lo reenvía al PC como "9:" (sigue sirviendo de latido para vigilar la conexión)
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
//    10:                parar envío de la posición
//    11:                reanudar envío de la posición
//    12:segundos        nuevo periodo de envío de la posición (1-60 s)
//    5:1 / 5:0          la media la calcula el satélite (1) o tierra (0)
//    13:                "nada, te toca". Tierra lo envía en su turno cuando no tiene órdenes
//
//  PROTOCOLO POR TURNOS (como un walkie-talkie: cada uno dice "cambio"):
//    1. El satélite NO envía nada en el momento: todo lo que genera (T/H, radar, posición, confirmaciones,
//       avisos) se guarda en el vector "trama".
//    2. Cuando es su turno, envía la trama entera de una vez y acaba con el "cambio" (latido, código 9).
//       Después tiene PROHIBIDO transmitir.
//    3. Tierra contesta UNA vez: con una orden o con "13:" (nada). Al recibirla, vuelve a ser turno del satélite.
//    4. Si tierra no contesta en ESPERA_MAX (mensaje perdido), el satélite recupera el turno él solo,
//       así el sistema nunca se queda bloqueado. Tierra nunca habla sin haber recibido un "cambio".
// =====================================================================

#include <SoftwareSerial.h>         // comunicación con tierra
#include <DHT.h>                    // sensor de temperatura y humedad
#include <PWMServo.h>               // servo (sustituye a Servo.h, que se lleva mal con SoftwareSerial)

// ---------- Sensor de temperatura y humedad ----------
#define DHTPIN 2
#define DHTTYPE DHT11
DHT dht(DHTPIN, DHTTYPE);

// ---------- Radar: dos HC-SR04 espalda con espalda sobre el servo ----------
const int trig1 = 4;                // sensor 1: mira hacia 0-180º
const int echo1 = 5;
const int trig2 = 6;                // sensor 2: mira hacia 180-360º
const int echo2 = 7;
const int pinServo = 9;             // PWMServo solo funciona en los pines 9 y 10 (el 10 es del SoftwareSerial)
PWMServo miServo;

const long timeoutEco = 12000;      // tiempo máximo de eco (µs): unos 2 m

// ---------- LED y estado ----------
const int led1 = 12;                // se enciende al enviar datos de T/H
bool stateLed1 = LOW;
bool enviarDatos = false;           // empieza parado: arranca con la orden 4: (INICIAR)
bool enviarRadar = false;           // empieza parado: arranca con la orden 7:

SoftwareSerial mySerial(10, 11);    // RX en el pin 10, TX en el pin 11

// ---------- Posición del radar ----------
int angulo = 0;                     // ángulo actual del servo (0-180)
int paso = 1;                       // +1 = hacia 180, -1 = hacia 0 (grados por paso)
bool modoFijo = false;              // false = rastreo (barrido), true = orientación fija (orden 2:)

// ---------- Tiempos (con millis, sin delay) ----------
unsigned long nextMillis1;          // próximo envío de T/H
unsigned long nextMillis2;          // momento de apagar el LED
unsigned long nextTimeoutSensor;    // próximo aviso de fallo de sensor
unsigned long nextMillisRadar;      // próximo paso del radar

long interval1 = 3000;              // periodo T/H (ms), se puede cambiar desde tierra
const long interval2 = 200;         // LED encendido 0,2 s
const long interval3 = 5000;        // espera para declarar fallo de sensor: 5 s
// A 30 ms/grado y midiendo cada 10º salía un mensaje cada 0,3 s
// y el LoRa no daba abasto (rojo fijo, se cortaba la conexión). Ahora se mide cada 20º (PASO_MEDIDA)
// a 100 ms/grado: sale 1 mensaje cada 2 s y el barrido de 0 a 180º tarda 18 s.
long intervalRadar = 100;           // ms entre grados (se cambia con la orden 8:)
const int PASO_MEDIDA = 20;         // Grados entre dos medidas
const int CODIGO_RADAR = 2;         // Código del radar en la cabecera binaria (4 bits: 0-15)
const int CODIGO_POSICION = 6;      // Código de la posición en la cabecera binaria
const int CODIGO_TH = 1;            // Código de la T/H en la cabecera binaria
const int CODIGO_ACK = 7;           // Código de la confirmación
const int CODIGO_LATIDO = 9;        // Código del latido

// ---------- PROTOCOLO POR TURNOS ----------
// PROBLEMA: el LoRa es como un walkie-talkie (mientras transmite no oye) y es lento (~0,6 s por mensaje).
// Satélite y tierra hablaban cada uno cuando quería, se pisaban y se perdían casi todas las órdenes.
// SOLUCIÓN: hablar por turnos. El satélite guarda todo en la trama y solo la envía en su turno.
// (Sustituye a la "confirmación con retraso" de antes: ackPendiente, momentoAck y retrasoAck ya no existen;
//  la confirmación va dentro de la trama siguiente, que siempre sale después de que tierra haya acabado.)
const int MAX_TRAMA = 60;           // bytes máximos de una trama
uint8_t trama[MAX_TRAMA];           // vector donde se van guardando los mensajes hasta que sea el turno
int largoTrama = 0;                 // cuántos bytes hay guardados ahora en la trama
bool miTurno = true;                // true = el satélite puede hablar (empieza él)
unsigned long finEspera = 0;        // si tierra no ha contestado en este momento, el satélite recupera el turno
const long ESPERA_MAX = 3000;       // ms que espera la respuesta de tierra (su mensaje tarda ~0,6 s en el aire)
unsigned long nextTrama = 0;        // antes de este momento no se envía la siguiente trama
const long PERIODO_MIN_TRAMA = 1000;   // como mucho una trama por segundo (para no hablar sin parar)
const long ESPERA_CAMBIO = 300;     // ms que se espera tras recibir a tierra, para que su LoRa vuelva a escuchar

bool esperandoTimeoutSensor = false;   // true desde el primer fallo del DHT11

// ---------- Cola circular con las 10 últimas temperaturas ----------
bool mediaEnSatelite = false;       // false = la calcula tierra; true = la calcula el satélite (orden 5:)
const int TAM_COLA = 10;
float cola[TAM_COLA];               // vector de tamaño fijo con las últimas temperaturas
int posCola = 0;                    // posición donde se escribirá la siguiente temperatura
int cuantosCola = 0;                // cuántas temperaturas hay de verdad (máximo TAM_COLA)

// ---------- Simulación de la órbita ----------
const double G = 6.67430e-11;                   // constante de gravitación (m^3 kg^-1 s^-2)
const double M = 5.97219e24;                    // masa de la Tierra (kg)
const double R_EARTH = 6371000;                 // radio de la Tierra (m)
const double ALTITUDE = 400000;                 // altura del satélite (m)
const double EARTH_ROTATION_RATE = 7.2921159e-5;   // rotación de la Tierra (rad/s)
long intervalPosicion = 1000;                   // periodo de envío de la posición (ms)
bool enviarPosicion = false;                    // empieza parado: arranca al pulsar INICIAR
const double TIME_COMPRESSION = 90.0;           // el tiempo va 90 veces más rápido

unsigned long nextUpdate;                       // próxima vez que se calcula la posición
double real_orbital_period;                     // periodo real de la órbita (s)
double r;                                       // distancia del centro de la Tierra al satélite (m)

// ---------- Fallos de los sensores de distancia ----------
int fallosDist[3] = {0, 0, 0};      // lecturas seguidas sin respuesta de cada sensor (se usan [1] y [2])
const int maxFallosDist = 3;        // a partir de 3 seguidas se avisa a tierra

void setup() {
   mySerial.begin(9600);
   Serial.begin(9600);
   pinMode(led1, OUTPUT);
   mySerial.setTimeout(500);        // readStringUntil espera hasta 500 ms
                                    // (con 50 ms se perdían las órdenes de 7 o más caracteres, como "11:|156":
                                    //  el LoRa las entrega en dos trozos y el segundo llegaba tarde)

   pinMode(trig1, OUTPUT);
   pinMode(echo1, INPUT);
   pinMode(trig2, OUTPUT);
   pinMode(echo2, INPUT);
   miServo.attach(pinServo);
   miServo.write(angulo);           // el servo empieza en 0º
   delay(500);                      // le da tiempo a llegar (solo una vez, en setup)
   miServo.detach();                // radar parado: el servo sin señal no tiembla

   nextMillis1 = millis() + interval1;
   nextMillisRadar = millis();
   dht.begin();

   nextUpdate = millis() + intervalPosicion;
   r = R_EARTH + ALTITUDE;
   real_orbital_period = 2 * PI * sqrt(pow(r, 3) / (G * M));
}

void loop() {
   // ----- LECTURA Y ENVÍO DE T/H -----
   if (enviarDatos && millis() >= nextMillis1) {
      float h = dht.readHumidity();
      float t = dht.readTemperature();

      if (isnan(h) || isnan(t)) {            // lectura fallida
         if (!esperandoTimeoutSensor) {      // primer fallo: empieza a contar
            esperandoTimeoutSensor = true;
            nextTimeoutSensor = millis() + interval3;
         }
      }
      else {
         esperandoTimeoutSensor = false;     // lectura buena: se olvida el fallo
         // PROBLEMA: "1:28.00:36.00|xxx" en texto (~19 bytes) tenía la radio del satélite
         // ocupada más de 1 s de cada 3 y, mientras transmite, el satélite no oye las órdenes de tierra.
         // SOLUCIÓN: se envía en binario, 6 bytes (ver enviarTHCompacto)
         enviarTHCompacto(t, h);
         anadirCola(t);                      // la cola se rellena siempre (cuesta muy poco)

         if (mediaEnSatelite && cuantosCola == TAM_COLA) {
            enviarMensaje("4:" + String(calcularMedia()));   // código 4 = media calculada en el satélite
         }

         stateLed1 = HIGH;                   // enciende el LED al enviar
         digitalWrite(led1, stateLed1);
         nextMillis2 = millis() + interval2;
      }
   
      nextMillis1 = millis() + interval1;
   }

   // ----- AVISO DE FALLO DE SENSOR ----- (si sigue fallando 5 s después del primer fallo)
   if (enviarDatos && esperandoTimeoutSensor && millis() >= nextTimeoutSensor) {             
      enviarMensaje("3:");                 // código 3 = fallo sensor
      Serial.println("Error: fallo sensor");
      nextTimeoutSensor = millis() + interval3;
   }

   // ----- RADAR -----
   if (enviarRadar && millis() >= nextMillisRadar) {
      if (modoFijo) {
         // orientación fija: el servo no se mueve y mide siempre en el mismo ángulo,
         // tan a menudo como en el barrido (cada 10 pasos)
         medirRadar(angulo);                             // los dos sensores, un solo mensaje
         nextMillisRadar = millis() + intervalRadar * PASO_MEDIDA;   // Mismo ritmo que el barrido
      }
      else {
         // rastreo: avanza 1 grado cada intervalRadar y mide cada 10 grados
         if (angulo % PASO_MEDIDA == 0) {       // Solo mide en 0, 20, 40, ... 180
            medirRadar(angulo);                 // los dos sensores, un solo mensaje
         }

         angulo = angulo + paso;                // siguiente grado
         if (angulo >= 180) {                   // llega al final: da la vuelta
            angulo = 180;
            paso = -1;
         }
         if (angulo <= 0) {                     // llega al principio: da la vuelta
            angulo = 0;
            paso = 1;
         }
         miServo.write(angulo);                 // se mueve ahora; tiene intervalRadar ms para llegar

         nextMillisRadar = millis() + intervalRadar;
      }
   }

   // ----- TURNO DEL SATÉLITE -----
   // (sustituye al bloque LATIDO: ahora el latido es el "cambio" que va al final de cada trama)
   if (!miTurno && millis() >= finEspera) {   // tierra no ha contestado a tiempo (mensaje perdido):
      miTurno = true;                         // el satélite recupera el turno para no quedarse bloqueado
   }
   if (miTurno && millis() >= nextTrama) {    // es su turno y ha pasado el tiempo mínimo entre tramas
      enviarTrama();                          // envía todo lo guardado + "cambio" y deja de hablar
   }

   // ----- POSICIÓN DEL SATÉLITE -----
   if (enviarPosicion && millis() >= nextUpdate) {
      simulate_orbit(millis(), radians(41.3), 1);   // Inclinada 41,3° (latitud de Castelldefels) y con rotación de la Tierra; antes (0, 0): ecuatorial y sin rotación
      nextUpdate = millis() + intervalPosicion;
   }

   // ----- RECEPCIÓN DE ÓRDENES -----
   if (mySerial.available()) {
      String orden = mySerial.readStringUntil('\n');   // lee un mensaje entero
      orden.trim();                                    // quita espacios, '\r' y '\n'
      Serial.println(orden);                           // para depurar

      // Tierra ha hablado (aunque el mensaje llegue estropeado, su turno ha terminado):
      // vuelve a ser el turno del satélite, pero espera un poco a que el LoRa de tierra vuelva a escuchar
      miTurno = true;
      if (nextTrama < millis() + ESPERA_CAMBIO) {
         nextTrama = millis() + ESPERA_CAMBIO;
      }

      // buscar el '|' del checksum y el primer ':'
      int barra = -1;                                  // posición del '|' (-1 = no hay)
      int fin = -1;                                    // posición del primer ':'
      for (int k = 0; k < orden.length(); k++) {
         if (orden.charAt(k) == '|') {
            barra = k;
         }
         if (orden.charAt(k) == ':' && fin == -1) {    // solo el primero
            fin = k;
         }
      }
      // comprobar checksum: si no coincide, la orden se ha estropeado
      bool ordenOk = false;
      if (barra > 0) {
         String cuerpo = orden.substring(0, barra);       // lo de antes del '|': "3:"
         int chk = orden.substring(barra + 1).toInt();    // el número de después: 109
         if (calcularChecksum(cuerpo) == chk) {
            orden = cuerpo;                               // a partir de aquí, la orden sin el checksum
            ordenOk = true;
         }
      }
      if (!ordenOk) {
         Serial.println("Orden corrupta");
      }
      if (ordenOk && fin > 0) {                                   // ignora mensajes sin código
         int codigo = orden.substring(0, fin).toInt();

         if (codigo == 1) {                            // nuevo periodo T/H (segundos)
            long valor = orden.substring(fin + 1).toInt();
            if (valor >= 1 && valor <= 60) {           // toInt() da 0 si no es un número
               interval1 = valor * 1000;               // de segundos a ms
               nextMillis1 = millis() + interval1;
            }
            else {
               Serial.println("Periodo no valido");
            }
         }
         else if (codigo == 3) {                       // parar T/H
            enviarDatos = false;
            esperandoTimeoutSensor = false;
         }
         else if (codigo == 4) {                       // reanudar T/H
            if (!enviarDatos) {                        // si ya estaba en marcha, no hace nada
               enviarDatos = true;
               nextMillis1 = millis();                 // envía enseguida
            }
         }
         else if (codigo == 6) {                       // parar radar
            if (enviarRadar) {                         // si ya estaba parado, no hace nada
               enviarRadar = false;
               miServo.detach();                       // sin señal: el servo se queda quieto y no tiembla
            }
         }
         else if (codigo == 7) {                       // reanudar radar
            if (!enviarRadar) {                        // si ya estaba en marcha, no hace nada
               enviarRadar = true;
               miServo.attach(pinServo);               // vuelve a darle señal al servo
               miServo.write(angulo);                  // sigue desde donde se quedó
               nextMillisRadar = millis() + 300;       // primer paso cuando el servo ya está colocado
            }
         }
         else if (codigo == 2) {                       // orientación fija del radar
            String texto = orden.substring(fin + 1);
            long grados = texto.toInt();
            bool esNumero = texto.length() > 0 && texto.charAt(0) >= '0' && texto.charAt(0) <= '9';   // toInt() también da 0 con letras
            if (esNumero && grados >= 0 && grados <= 350 && grados % 10 == 0) {
               modoFijo = true;
               if (grados <= 180) {
                  angulo = grados;                     // apunta el sensor 1
               }
               else {
                  angulo = grados - 180;               // apunta el sensor 2 (mira al revés)
               }
               if (enviarRadar) {
                  miServo.write(angulo);               // si el radar está parado, se colocará al reanudar
               }
               nextMillisRadar = millis() + 300;       // primera medida cuando el servo ya ha llegado
            }
            else {
               Serial.println("Orientacion no valida");
            }
         }
         else if (codigo == 9) {                       // modo rastreo: vuelve a barrer
            modoFijo = false;
         }
         else if (codigo == 5) {                       // dónde se calcula la media
            String texto = orden.substring(fin + 1);
            if (texto == "1") {
               mediaEnSatelite = true;                 // la calcula el satélite
            }
            else if (texto == "0") {
               mediaEnSatelite = false;                // la calcula tierra
            }
            else {
               Serial.println("Orden de media no valida");
            }
         }
         else if (codigo == 8) {                       // periodo del radar (ms por grado)
            long valor = orden.substring(fin + 1).toInt();
            if (valor >= 15 && valor <= 200) {         // menos de 15 ms: el servo no llega
               intervalRadar = valor;
            }
            else {
               Serial.println("Periodo radar no valido");
            }
         }
         else if (codigo == 10) {                      // parar posición
            enviarPosicion = false;
         }
         else if (codigo == 11) {                      // reanudar posición
            if (!enviarPosicion) {                     // si ya estaba en marcha, no hace nada
               enviarPosicion = true;
               nextUpdate = millis();                  // envía enseguida
            }
         }
         else if (codigo == 12) {                      // nuevo periodo de la posición (segundos)
            long valor = orden.substring(fin + 1).toInt();
            if (valor >= 1 && valor <= 60) {           // toInt() da 0 si no es un número
               intervalPosicion = valor * 1000;        // de segundos a ms
               nextUpdate = millis() + intervalPosicion;
            }
            else {
               Serial.println("Periodo posicion no valido");
            }
         }
         if (codigo != 13) {                           // "13:" (nada) no se confirma
            enviarAckCompacto(codigo);                 // la confirmación se guarda en la trama y sale en este turno
         }
      }
   }

   // ----- APAGADO DEL LED -----
   if (stateLed1 && millis() >= nextMillis2) {
      stateLed1 = LOW;
      digitalWrite(led1, stateLed1);
   }
}

// --- MEDIR DISTANCIA: devuelve los cm, 0 si no hay eco o -1 si el sensor no responde ---
float medirDistancia(int trig, int echo) {
   digitalWrite(trig, LOW);                  // pulso de 10 µs para disparar el sensor
   delayMicroseconds(2);
   digitalWrite(trig, HIGH);
   delayMicroseconds(10);
   digitalWrite(trig, LOW);

   // un sensor que funciona pone el echo en HIGH en menos de 1 ms
   unsigned long inicio = micros();
   while (digitalRead(echo) == LOW) {
      if (micros() - inicio > 3000) {
         return -1;                          // no responde: fallo del sensor
      }
   }

   // mientras está en HIGH, el sonido va y vuelve
   unsigned long subida = micros();
   while (digitalRead(echo) == HIGH) {
      if (micros() - subida > timeoutEco) {
         return 0;                           // no vuelve el eco: no hay objeto cerca
      }
   }
   return (micros() - subida) * 0.0343 / 2;  // ida y vuelta -> dividir entre 2
}

// --- COLA CIRCULAR: cuando está llena se sustituye la más antigua ---
void anadirCola(float valor) {
   cola[posCola] = valor;                   // escribe en la posición actual
   posCola = posCola + 1;
   if (posCola == TAM_COLA) {               // final del vector: vuelve al principio
      posCola = 0;
   }
   if (cuantosCola < TAM_COLA) {            // mientras no esté llena, hay una temperatura más
      cuantosCola = cuantosCola + 1;
   }
}

// --- MEDIA: de las temperaturas que hay en la cola ---
float calcularMedia() {
   if (cuantosCola == 0) {
      return 0;
   }
   float suma = 0;
   for (int k = 0; k < cuantosCola; k++) {  // solo las posiciones que tienen datos de verdad
      suma = suma + cola[k];
   }
   return suma / cuantosCola;
}

// --- MEDIR RADAR: mide con los dos sensores y lo envía en un solo mensaje binario ---
// parámetro: ang = ángulo del sensor 1 (0-180); el sensor 2 mira a ang + 180. No devuelve nada
void medirRadar(int ang) {
   float d1 = comprobarSensor(1, medirDistancia(trig1, echo1));
   float d2 = comprobarSensor(2, medirDistancia(trig2, echo2));
   // PROBLEMA: "2:ang:d1:d2|chk" en texto ocupaba unos 18 bytes y saturaba el LoRa.
   // SOLUCIÓN: se envían los números en binario, 5 bytes (ver enviarRadarCompacto)
   enviarRadarCompacto(ang, d1, d2);
}

// --- ENVIAR RADAR COMPACTO: envía el radar en 5 bytes binarios ---
// [cabecera] [ang/10] [d1] [d2] [checksum]      cabecera = [1][código 4 bits][000]
// parámetros: ang = 0-180 (múltiplo de 10); d1, d2 = distancias en cm. No devuelve nada
void enviarRadarCompacto(int ang, float d1, float d2) {
   int dist1 = (int)(d1 + 0.5);              // redondea al entero más cercano
   int dist2 = (int)(d2 + 0.5);
   if (dist1 > 255) {                        // un byte solo llega hasta 255
      dist1 = 255;
   }
   if (dist2 > 255) {
      dist2 = 255;
   }

   uint8_t buffer[5];                                   // el mensaje entero: 5 bytes
   buffer[0] = (1 << 7) | (CODIGO_RADAR << 3);          // cabecera: marca + código = 144
   buffer[1] = ang / 10;                                // 0-180 -> 0-18
   buffer[2] = dist1;
   buffer[3] = dist2;
   buffer[4] = (buffer[0] + buffer[1] + buffer[2] + buffer[3]) % 256;   // checksum
   anadirATrama(buffer, 5);                             // Antes mySerial.write: ahora se guarda hasta el turno
}

// --- COMPROBAR SENSOR: cuenta los fallos seguidos y avisa con "5:sensor" a partir de 3 ---
// parámetros: sensor = 1 o 2; d = lo que ha devuelto medirDistancia (-1 = no responde)
// devuelve: la distancia en cm, o 0 si el sensor no ha respondido
float comprobarSensor(int sensor, float d) {
   if (d < 0) {                                       // el sensor no ha respondido
      fallosDist[sensor] = fallosDist[sensor] + 1;
      if (fallosDist[sensor] >= maxFallosDist) {
         enviarMensaje("5:" + String(sensor));        // código 5 = fallo sensor distancia
      }
      return 0;                                       // en el radar se dibuja como "sin eco"
   }
   fallosDist[sensor] = 0;                            // responde: se reinicia la cuenta
   return d;
}

// --- TEXTO ENTERO: convierte un número a texto sin decimales y SIN espacios ---
// PROBLEMA: String(valor, 0) rellena con un espacio los números de una cifra ("0" -> " 0").
// El receptor descarta los mensajes con caracteres raros (el espacio lo es), así que se perdían
// casi todos los mensajes del radar (distancia 0 = sin eco) y muchas posiciones (z = 0).
// parámetro: valor = número a convertir; devuelve: el texto, por ejemplo "45" o "-6751"
String textoEntero(double valor) {
   String texto = String(valor, 0);
   texto.trim();                            // quita los espacios del principio y del final
   return texto;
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

// --- ENVIAR MENSAJE: prepara "mensaje|checksum" para tierra (solo los avisos de texto: 3:, 4:media, 5:sensor) ---
// Antes se enviaba con print/println; ahora los mismos caracteres se guardan en la trama
// parámetro: mensaje = texto con el formato "codigo:dato:dato"; no devuelve nada
void enviarMensaje(String mensaje) {
   int checksum = calcularChecksum (mensaje);
   String texto = mensaje + "|" + String(checksum) + "\r\n";   // lo mismo que escribían print + println
   uint8_t bytes[30];                                // los avisos de texto son cortos (menos de 20 caracteres)
   int n = texto.length();
   if (n > 30) {
      n = 30;                                        // por si acaso: nunca se escribe fuera del vector
   }
   for (int k = 0; k < n; k++) {
      bytes[k] = texto.charAt(k);                    // cada carácter es un byte (su código ASCII)
   }
   anadirATrama(bytes, n);
}

// --- SIMULAR ÓRBITA: calcula la posición del satélite y la envía a tierra (código del profesor) ---
void simulate_orbit(unsigned long millis, double inclination, int ecef) {
   double time = (millis / 1000) * TIME_COMPRESSION;        // tiempo real de la órbita
   double angle = 2 * PI * (time / real_orbital_period);    // ángulo en radianes
   double x = r * cos(angle);                               // coordenada X (m)
   double y = r * sin(angle) * cos(inclination);            // coordenada Y (m)
   double z = r * sin(angle) * sin(inclination);            // coordenada Z (m)

   if (ecef) {
      double theta = EARTH_ROTATION_RATE * time + radians(2.0 - 90.0 - 5.8);   // giro de la Tierra + giro para que pase por Castelldefels
      double x_ecef = x * cos(theta) - y * sin(theta);
      double y_ecef = x * sin(theta) + y * cos(theta);
      x = x_ecef;
      y = y_ecef;
   }

   // PROBLEMA: "6:-4512:5049:0|xxx" en texto ocupaba unos 19 bytes cada segundo
   // (casi 3/4 del tráfico del satélite) y las órdenes de tierra chocaban con él.
   // SOLUCIÓN: se envía en binario, 8 bytes (ver enviarPosicionCompacta)
   int xKm = (int) round(x / 1000);                         // de metros a km, redondeado
   int yKm = (int) round(y / 1000);
   int zKm = (int) round(z / 1000);
   enviarPosicionCompacta(xKm, yKm, zKm);
}

// --- PONER ENTERO 16: guarda un entero con signo en 2 bytes del buffer ---
// parámetros: buffer = vector donde se escribe; pos = posición del primer byte; valor = -32768 a 32767
// los negativos se guardan como 65536 + valor (así lo hace el ordenador: "complemento a 2")
// no devuelve nada (escribe en buffer[pos] y buffer[pos + 1])
void ponerEntero16(uint8_t buffer[], int pos, int valor) {
   long v = valor;
   if (v < 0) {
      v = v + 65536;                         // ej.: -4512 -> 61024
   }
   buffer[pos] = (v >> 8) & 0xFF;            // byte alto: los 8 bits de arriba
   buffer[pos + 1] = v & 0xFF;               // byte bajo: los 8 bits de abajo
}

// --- ENVIAR POSICIÓN COMPACTA: envía la posición en 8 bytes binarios ---
// [cabecera] [x alto][x bajo] [y alto][y bajo] [z alto][z bajo] [checksum]
// parámetros: xKm, yKm, zKm = coordenadas en km (caben de sobra: como mucho ±6771). No devuelve nada
void enviarPosicionCompacta(int xKm, int yKm, int zKm) {
   uint8_t buffer[8];                                   // el mensaje entero: 8 bytes
   buffer[0] = (1 << 7) | (CODIGO_POSICION << 3);       // cabecera: marca + código = 176
   ponerEntero16(buffer, 1, xKm);                       // bytes 1 y 2
   ponerEntero16(buffer, 3, yKm);                       // bytes 3 y 4
   ponerEntero16(buffer, 5, zKm);                       // bytes 5 y 6
   int suma = 0;
   for (int k = 0; k < 7; k++) {                        // checksum de los 7 primeros bytes
      suma = suma + buffer[k];
   }
   buffer[7] = suma % 256;
   anadirATrama(buffer, 8);                             // Antes mySerial.write: ahora se guarda hasta el turno
}

// --- ENVIAR COMPACTO: añade el checksum al final y envía un mensaje binario ---
// (lo usan todos los mensajes binarios nuevos: así el checksum y el latido se tratan en un solo sitio)
// parámetros: buffer = mensaje con la cabecera en buffer[0] y un hueco libre al final para el checksum;
//             largo = bytes del mensaje SIN contar el checksum. No devuelve nada
void enviarCompacto(uint8_t buffer[], int largo) {
   int suma = 0;
   for (int k = 0; k < largo; k++) {                    // suma todos los bytes del mensaje
      suma = suma + buffer[k];
   }
   buffer[largo] = suma % 256;                          // el checksum va en el último byte
   anadirATrama(buffer, largo + 1);                     // Antes mySerial.write: ahora se guarda hasta el turno
}

// --- ENVIAR T/H COMPACTO: [cabecera][t alto][t bajo][h alto][h bajo][checksum] ---
// t y h se envían en décimas como enteros de 16 bits (28.1 ºC -> 281), así no hacen falta decimales
// parámetros: t = temperatura (ºC); h = humedad (%). No devuelve nada
void enviarTHCompacto(float t, float h) {
   uint8_t buffer[6];                                   // 5 bytes de mensaje + 1 de checksum
   buffer[0] = (1 << 7) | (CODIGO_TH << 3);             // cabecera: marca + código = 136
   ponerEntero16(buffer, 1, (int) round(t * 10));       // bytes 1 y 2: temperatura en décimas
   ponerEntero16(buffer, 3, (int) round(h * 10));       // bytes 3 y 4: humedad en décimas
   enviarCompacto(buffer, 5);                           // añade el checksum (byte 5) y envía
}

// --- ENVIAR ACK COMPACTO: [cabecera][codigo][checksum] ---
// parámetro: codigo = código de la orden que se confirma (1-12). No devuelve nada
void enviarAckCompacto(int codigo) {
   uint8_t buffer[3];
   buffer[0] = (1 << 7) | (CODIGO_ACK << 3);            // cabecera: marca + código = 184
   buffer[1] = codigo;                                  // el código cabe de sobra en un byte
   enviarCompacto(buffer, 2);
}

// --- AÑADIR A TRAMA: guarda los bytes de un mensaje al final de la trama ---
// parámetros: datos = vector con el mensaje (ya con su checksum); n = cuántos bytes tiene. No devuelve nada
// Se reservan siempre 2 bytes al final para el "cambio"; si no cabe, el mensaje se descarta (robustez:
// nunca se escribe fuera del vector) y se avisa por el monitor serie.
void anadirATrama(uint8_t datos[], int n) {
   if (largoTrama + n > MAX_TRAMA - 2) {
      Serial.println("Trama llena: mensaje descartado");
      return;
   }
   for (int k = 0; k < n; k++) {
      trama[largoTrama + k] = datos[k];     // se copia detrás de lo que ya había
   }
   largoTrama = largoTrama + n;
}

// --- ENVIAR TRAMA: envía todo lo guardado + "cambio" y cede el turno a tierra ---
// "cambio" = latido binario [200][200] (cabecera del código 9 + checksum, que con un solo byte es igual)
// no tiene parámetros ni devuelve nada
void enviarTrama() {
   trama[largoTrama] = (1 << 7) | (CODIGO_LATIDO << 3);   // cabecera del "cambio" = 200
   trama[largoTrama + 1] = trama[largoTrama];              // su checksum (suma de 1 byte) = 200
   largoTrama = largoTrama + 2;
   mySerial.write(trama, largoTrama);       // TODA la trama de una vez: el LoRa la envía en un solo paquete
   largoTrama = 0;                          // trama vacía para el siguiente turno
   miTurno = false;                         // a partir de aquí el satélite NO puede hablar
   finEspera = millis() + ESPERA_MAX;       // ...salvo que tierra no conteste en ESPERA_MAX
   nextTrama = millis() + PERIODO_MIN_TRAMA;
}
s  media de las 10 últimas temperaturas (solo si se calcula en el satélite)
//    5:sensor           fallo del sensor de distancia 1 o 2 (no responde)
//    6 (BINARIO, 8 bytes): [cabecera][x alto][x bajo][y alto][y bajo][z alto][z bajo][checksum]   // NUEVO (V4 paso 2)
//      cabecera = [1][código 4 bits][000] = 176; x, y, z en km como enteros de 16 bits con signo (-32768 a 32767)
//      checksum = suma de los 7 bytes anteriores % 256. Tierra lo reenvía al PC como texto "6:x:y:z"
//    7 (BINARIO, 3 bytes): [cabecera][codigo][checksum]   cabecera = 184   // NUEVO (V4 paso 3)
//      confirmación: "he recibido bien la orden con ese código". Tierra lo reenvía al PC como "7:codigo"
//    8:                 mensaje corrupto (el checksum no coincide)
//    9 (BINARIO, 2 bytes): [cabecera][checksum]   cabecera = 200   // NUEVO (V4 paso 3)
//      "CAMBIO": va SIEMPRE al final de cada trama y significa "he terminado, te toca" (V4 paso 5).
//      Tierra lo reenvía al PC como "9:" (sigue sirviendo de latido para vigilar la conexión)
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
//    10:                parar envío de la posición
//    11:                reanudar envío de la posición
//    12:segundos        nuevo periodo de envío de la posición (1-60 s)
//    5:1 / 5:0          la media la calcula el satélite (1) o tierra (0)
//    13:                NUEVO (V4 paso 5): "nada, te toca". Tierra lo envía en su turno cuando no tiene órdenes
//
//  NUEVO (V4 paso 5) PROTOCOLO POR TURNOS (como un walkie-talkie: cada uno dice "cambio"):
//    1. El satélite NO envía nada en el momento: todo lo que genera (T/H, radar, posición, confirmaciones,
//       avisos) se guarda en el vector "trama".
//    2. Cuando es su turno, envía la trama entera de una vez y acaba con el "cambio" (latido, código 9).
//       Después tiene PROHIBIDO transmitir.
//    3. Tierra contesta UNA vez: con una orden o con "13:" (nada). Al recibirla, vuelve a ser turno del satélite.
//    4. Si tierra no contesta en ESPERA_MAX (mensaje perdido), el satélite recupera el turno él solo,
//       así el sistema nunca se queda bloqueado. Tierra nunca habla sin haber recibido un "cambio".
// =====================================================================

#include <SoftwareSerial.h>         // comunicación con tierra
#include <DHT.h>                    // sensor de temperatura y humedad
#include <PWMServo.h>               // servo (sustituye a Servo.h, que se lleva mal con SoftwareSerial)

// ---------- Sensor de temperatura y humedad ----------
#define DHTPIN 2
#define DHTTYPE DHT11
DHT dht(DHTPIN, DHTTYPE);

// ---------- Radar: dos HC-SR04 espalda con espalda sobre el servo ----------
const int trig1 = 4;                // sensor 1: mira hacia 0-180º
const int echo1 = 5;
const int trig2 = 6;                // sensor 2: mira hacia 180-360º
const int echo2 = 7;
const int pinServo = 9;             // PWMServo solo funciona en los pines 9 y 10 (el 10 es del SoftwareSerial)
PWMServo miServo;

const long timeoutEco = 12000;      // tiempo máximo de eco (µs): unos 2 m

// ---------- LED y estado ----------
const int led1 = 12;                // se enciende al enviar datos de T/H
bool stateLed1 = LOW;
bool enviarDatos = false;           // empieza parado: arranca con la orden 4: (INICIAR)
bool enviarRadar = false;           // empieza parado: arranca con la orden 7:

SoftwareSerial mySerial(10, 11);    // RX en el pin 10, TX en el pin 11

// ---------- Posición del radar ----------
int angulo = 0;                     // ángulo actual del servo (0-180)
int paso = 1;                       // +1 = hacia 180, -1 = hacia 0 (grados por paso)
bool modoFijo = false;              // false = rastreo (barrido), true = orientación fija (orden 2:)

// ---------- Tiempos (con millis, sin delay) ----------
unsigned long nextMillis1;          // próximo envío de T/H
unsigned long nextMillis2;          // momento de apagar el LED
unsigned long nextTimeoutSensor;    // próximo aviso de fallo de sensor
unsigned long nextMillisRadar;      // próximo paso del radar

long interval1 = 3000;              // periodo T/H (ms), se puede cambiar desde tierra
const long interval2 = 200;         // LED encendido 0,2 s
const long interval3 = 5000;        // espera para declarar fallo de sensor: 5 s
// NUEVO (V4 paso 5): se ha QUITADO el temporizador del latido (intervalLatido / nextMillisLatido):
// ahora el latido es el "cambio" que cierra cada trama, así que sale en cada turno.
// NUEVO (radar sin saturar el LoRa): a 30 ms/grado y midiendo cada 10º salía un mensaje cada 0,3 s
// y el LoRa no daba abasto (rojo fijo, se cortaba la conexión). Ahora se mide cada 20º (PASO_MEDIDA)
// a 100 ms/grado: sale 1 mensaje cada 2 s y el barrido de 0 a 180º tarda 18 s.
long intervalRadar = 100;           // ms entre grados (se cambia con la orden 8:)
const int PASO_MEDIDA = 20;         // NUEVO (radar sin saturar el LoRa): grados entre dos medidas
const int CODIGO_RADAR = 2;         // NUEVO (V4 paso 1): código del radar en la cabecera binaria (4 bits: 0-15)
const int CODIGO_POSICION = 6;      // NUEVO (V4 paso 2): código de la posición en la cabecera binaria
const int CODIGO_TH = 1;            // NUEVO (V4 paso 3): código de la T/H en la cabecera binaria
const int CODIGO_ACK = 7;           // NUEVO (V4 paso 3): código de la confirmación
const int CODIGO_LATIDO = 9;        // NUEVO (V4 paso 3): código del latido

// ---------- NUEVO (V4 paso 5) PROTOCOLO POR TURNOS ----------
// PROBLEMA: el LoRa es como un walkie-talkie (mientras transmite no oye) y es lento (~0,6 s por mensaje).
// Satélite y tierra hablaban cada uno cuando quería, se pisaban y se perdían casi todas las órdenes.
// SOLUCIÓN: hablar por turnos. El satélite guarda todo en la trama y solo la envía en su turno.
// (Sustituye a la "confirmación con retraso" de antes: ackPendiente, momentoAck y retrasoAck ya no existen;
//  la confirmación va dentro de la trama siguiente, que siempre sale después de que tierra haya acabado.)
const int MAX_TRAMA = 60;           // bytes máximos de una trama
uint8_t trama[MAX_TRAMA];           // vector donde se van guardando los mensajes hasta que sea el turno
int largoTrama = 0;                 // cuántos bytes hay guardados ahora en la trama
bool miTurno = true;                // true = el satélite puede hablar (empieza él)
unsigned long finEspera = 0;        // si tierra no ha contestado en este momento, el satélite recupera el turno
const long ESPERA_MAX = 3000;       // ms que espera la respuesta de tierra (su mensaje tarda ~0,6 s en el aire)
unsigned long nextTrama = 0;        // antes de este momento no se envía la siguiente trama
const long PERIODO_MIN_TRAMA = 1000;   // como mucho una trama por segundo (para no hablar sin parar)
const long ESPERA_CAMBIO = 300;     // ms que se espera tras recibir a tierra, para que su LoRa vuelva a escuchar

bool esperandoTimeoutSensor = false;   // true desde el primer fallo del DHT11

// ---------- Cola circular con las 10 últimas temperaturas ----------
bool mediaEnSatelite = false;       // false = la calcula tierra; true = la calcula el satélite (orden 5:)
const int TAM_COLA = 10;
float cola[TAM_COLA];               // vector de tamaño fijo con las últimas temperaturas
int posCola = 0;                    // posición donde se escribirá la siguiente temperatura
int cuantosCola = 0;                // cuántas temperaturas hay de verdad (máximo TAM_COLA)

// ---------- Simulación de la órbita ----------
const double G = 6.67430e-11;                   // constante de gravitación (m^3 kg^-1 s^-2)
const double M = 5.97219e24;                    // masa de la Tierra (kg)
const double R_EARTH = 6371000;                 // radio de la Tierra (m)
const double ALTITUDE = 400000;                 // altura del satélite (m)
const double EARTH_ROTATION_RATE = 7.2921159e-5;   // rotación de la Tierra (rad/s)
long intervalPosicion = 1000;                   // periodo de envío de la posición (ms)
bool enviarPosicion = false;                    // empieza parado: arranca al pulsar INICIAR
const double TIME_COMPRESSION = 90.0;           // el tiempo va 90 veces más rápido

unsigned long nextUpdate;                       // próxima vez que se calcula la posición
double real_orbital_period;                     // periodo real de la órbita (s)
double r;                                       // distancia del centro de la Tierra al satélite (m)

// ---------- Fallos de los sensores de distancia ----------
int fallosDist[3] = {0, 0, 0};      // lecturas seguidas sin respuesta de cada sensor (se usan [1] y [2])
const int maxFallosDist = 3;        // a partir de 3 seguidas se avisa a tierra

void setup() {
   mySerial.begin(9600);
   Serial.begin(9600);
   pinMode(led1, OUTPUT);
   mySerial.setTimeout(500);        // NUEVO (órdenes largas): readStringUntil espera hasta 500 ms
                                    // (con 50 ms se perdían las órdenes de 7 o más caracteres, como "11:|156":
                                    //  el LoRa las entrega en dos trozos y el segundo llegaba tarde)

   pinMode(trig1, OUTPUT);
   pinMode(echo1, INPUT);
   pinMode(trig2, OUTPUT);
   pinMode(echo2, INPUT);
   miServo.attach(pinServo);
   miServo.write(angulo);           // el servo empieza en 0º
   delay(500);                      // le da tiempo a llegar (solo una vez, en setup)
   miServo.detach();                // radar parado: el servo sin señal no tiembla

   nextMillis1 = millis() + interval1;
   nextMillisRadar = millis();
   dht.begin();

   nextUpdate = millis() + intervalPosicion;
   r = R_EARTH + ALTITUDE;
   real_orbital_period = 2 * PI * sqrt(pow(r, 3) / (G * M));
}

void loop() {
   // ----- LECTURA Y ENVÍO DE T/H -----
   if (enviarDatos && millis() >= nextMillis1) {
      float h = dht.readHumidity();
      float t = dht.readTemperature();

      if (isnan(h) || isnan(t)) {            // lectura fallida
         if (!esperandoTimeoutSensor) {      // primer fallo: empieza a contar
            esperandoTimeoutSensor = true;
            nextTimeoutSensor = millis() + interval3;
         }
      }
      else {
         esperandoTimeoutSensor = false;     // lectura buena: se olvida el fallo
         // NUEVO (V4 paso 3): PROBLEMA: "1:28.00:36.00|xxx" en texto (~19 bytes) tenía la radio del satélite
         // ocupada más de 1 s de cada 3 y, mientras transmite, el satélite no oye las órdenes de tierra.
         // SOLUCIÓN: se envía en binario, 6 bytes (ver enviarTHCompacto)
         enviarTHCompacto(t, h);
         anadirCola(t);                      // la cola se rellena siempre (cuesta muy poco)

         if (mediaEnSatelite && cuantosCola == TAM_COLA) {
            enviarMensaje("4:" + String(calcularMedia()));   // código 4 = media calculada en el satélite
         }

         stateLed1 = HIGH;                   // enciende el LED al enviar
         digitalWrite(led1, stateLed1);
         nextMillis2 = millis() + interval2;
      }
   
      nextMillis1 = millis() + interval1;
   }

   // ----- AVISO DE FALLO DE SENSOR ----- (si sigue fallando 5 s después del primer fallo)
   if (enviarDatos && esperandoTimeoutSensor && millis() >= nextTimeoutSensor) {             
      enviarMensaje("3:");                 // código 3 = fallo sensor
      Serial.println("Error: fallo sensor");
      nextTimeoutSensor = millis() + interval3;
   }

   // ----- RADAR -----
   if (enviarRadar && millis() >= nextMillisRadar) {
      if (modoFijo) {
         // orientación fija: el servo no se mueve y mide siempre en el mismo ángulo,
         // tan a menudo como en el barrido (cada 10 pasos)
         medirRadar(angulo);                             // los dos sensores, un solo mensaje   // NUEVO (problema 1)
         nextMillisRadar = millis() + intervalRadar * PASO_MEDIDA;   // NUEVO (radar sin saturar el LoRa): mismo ritmo que el barrido
      }
      else {
         // rastreo: avanza 1 grado cada intervalRadar y mide cada 10 grados
         if (angulo % PASO_MEDIDA == 0) {       // NUEVO (radar sin saturar el LoRa): solo mide en 0, 20, 40, ... 180
            medirRadar(angulo);                 // los dos sensores, un solo mensaje   // NUEVO (problema 1)
         }

         angulo = angulo + paso;                // siguiente grado
         if (angulo >= 180) {                   // llega al final: da la vuelta
            angulo = 180;
            paso = -1;
         }
         if (angulo <= 0) {                     // llega al principio: da la vuelta
            angulo = 0;
            paso = 1;
         }
         miServo.write(angulo);                 // se mueve ahora; tiene intervalRadar ms para llegar

         nextMillisRadar = millis() + intervalRadar;
      }
   }

   // ----- NUEVO (V4 paso 5) TURNO DEL SATÉLITE -----
   // (sustituye al bloque LATIDO: ahora el latido es el "cambio" que va al final de cada trama)
   if (!miTurno && millis() >= finEspera) {   // tierra no ha contestado a tiempo (mensaje perdido):
      miTurno = true;                         // el satélite recupera el turno para no quedarse bloqueado
   }
   if (miTurno && millis() >= nextTrama) {    // es su turno y ha pasado el tiempo mínimo entre tramas
      enviarTrama();                          // envía todo lo guardado + "cambio" y deja de hablar
   }

   // ----- POSICIÓN DEL SATÉLITE -----
   if (enviarPosicion && millis() >= nextUpdate) {
      simulate_orbit(millis(), radians(41.3), 1);        // órbita ecuatorial (inclinación 0) sin rotación de la Tierra
      nextUpdate = millis() + intervalPosicion;
   }

   // (NUEVO V4 paso 5: aquí estaba el bloque "confirmación con retraso"; ya no hace falta,
   //  la confirmación se guarda en la trama al recibir la orden, más abajo)

   // ----- RECEPCIÓN DE ÓRDENES -----
   if (mySerial.available()) {
      String orden = mySerial.readStringUntil('\n');   // lee un mensaje entero
      orden.trim();                                    // quita espacios, '\r' y '\n'
      Serial.println(orden);                           // para depurar

      // NUEVO (V4 paso 5): tierra ha hablado (aunque el mensaje llegue estropeado, su turno ha terminado):
      // vuelve a ser el turno del satélite, pero espera un poco a que el LoRa de tierra vuelva a escuchar
      miTurno = true;
      if (nextTrama < millis() + ESPERA_CAMBIO) {
         nextTrama = millis() + ESPERA_CAMBIO;
      }

      // buscar el '|' del checksum y el primer ':'
      int barra = -1;                                  // posición del '|' (-1 = no hay)
      int fin = -1;                                    // posición del primer ':'
      for (int k = 0; k < orden.length(); k++) {
         if (orden.charAt(k) == '|') {
            barra = k;
         }
         if (orden.charAt(k) == ':' && fin == -1) {    // solo el primero
            fin = k;
         }
      }
      // comprobar checksum: si no coincide, la orden se ha estropeado
      bool ordenOk = false;
      if (barra > 0) {
         String cuerpo = orden.substring(0, barra);       // lo de antes del '|': "3:"
         int chk = orden.substring(barra + 1).toInt();    // el número de después: 109
         if (calcularChecksum(cuerpo) == chk) {
            orden = cuerpo;                               // a partir de aquí, la orden sin el checksum
            ordenOk = true;
         }
      }
      if (!ordenOk) {
         Serial.println("Orden corrupta");
      }
      if (ordenOk && fin > 0) {                                   // ignora mensajes sin código
         int codigo = orden.substring(0, fin).toInt();

         if (codigo == 1) {                            // nuevo periodo T/H (segundos)
            long valor = orden.substring(fin + 1).toInt();
            if (valor >= 1 && valor <= 60) {           // toInt() da 0 si no es un número
               interval1 = valor * 1000;               // de segundos a ms
               nextMillis1 = millis() + interval1;
            }
            else {
               Serial.println("Periodo no valido");
            }
         }
         else if (codigo == 3) {                       // parar T/H
            enviarDatos = false;
            esperandoTimeoutSensor = false;
         }
         else if (codigo == 4) {                       // reanudar T/H
            if (!enviarDatos) {                        // si ya estaba en marcha, no hace nada
               enviarDatos = true;
               nextMillis1 = millis();                 // envía enseguida
            }
         }
         else if (codigo == 6) {                       // parar radar
            if (enviarRadar) {                         // si ya estaba parado, no hace nada
               enviarRadar = false;
               miServo.detach();                       // sin señal: el servo se queda quieto y no tiembla
            }
         }
         else if (codigo == 7) {                       // reanudar radar
            if (!enviarRadar) {                        // si ya estaba en marcha, no hace nada
               enviarRadar = true;
               miServo.attach(pinServo);               // vuelve a darle señal al servo
               miServo.write(angulo);                  // sigue desde donde se quedó
               nextMillisRadar = millis() + 300;       // primer paso cuando el servo ya está colocado
            }
         }
         else if (codigo == 2) {                       // orientación fija del radar
            String texto = orden.substring(fin + 1);
            long grados = texto.toInt();
            bool esNumero = texto.length() > 0 && texto.charAt(0) >= '0' && texto.charAt(0) <= '9';   // toInt() también da 0 con letras
            if (esNumero && grados >= 0 && grados <= 350 && grados % 10 == 0) {
               modoFijo = true;
               if (grados <= 180) {
                  angulo = grados;                     // apunta el sensor 1
               }
               else {
                  angulo = grados - 180;               // apunta el sensor 2 (mira al revés)
               }
               if (enviarRadar) {
                  miServo.write(angulo);               // si el radar está parado, se colocará al reanudar
               }
               nextMillisRadar = millis() + 300;       // primera medida cuando el servo ya ha llegado
            }
            else {
               Serial.println("Orientacion no valida");
            }
         }
         else if (codigo == 9) {                       // modo rastreo: vuelve a barrer
            modoFijo = false;
         }
         else if (codigo == 5) {                       // dónde se calcula la media
            String texto = orden.substring(fin + 1);
            if (texto == "1") {
               mediaEnSatelite = true;                 // la calcula el satélite
            }
            else if (texto == "0") {
               mediaEnSatelite = false;                // la calcula tierra
            }
            else {
               Serial.println("Orden de media no valida");
            }
         }
         else if (codigo == 8) {                       // periodo del radar (ms por grado)
            long valor = orden.substring(fin + 1).toInt();
            if (valor >= 15 && valor <= 200) {         // menos de 15 ms: el servo no llega
               intervalRadar = valor;
            }
            else {
               Serial.println("Periodo radar no valido");
            }
         }
         else if (codigo == 10) {                      // parar posición
            enviarPosicion = false;
         }
         else if (codigo == 11) {                      // reanudar posición
            if (!enviarPosicion) {                     // si ya estaba en marcha, no hace nada
               enviarPosicion = true;
               nextUpdate = millis();                  // envía enseguida
            }
         }
         else if (codigo == 12) {                      // nuevo periodo de la posición (segundos)
            long valor = orden.substring(fin + 1).toInt();
            if (valor >= 1 && valor <= 60) {           // toInt() da 0 si no es un número
               intervalPosicion = valor * 1000;        // de segundos a ms
               nextUpdate = millis() + intervalPosicion;
            }
            else {
               Serial.println("Periodo posicion no valido");
            }
         }
         if (codigo != 13) {                           // NUEVO (V4 paso 5): "13:" (nada) no se confirma
            enviarAckCompacto(codigo);                 // la confirmación se guarda en la trama y sale en este turno
         }
      }
   }

   // ----- APAGADO DEL LED -----
   if (stateLed1 && millis() >= nextMillis2) {
      stateLed1 = LOW;
      digitalWrite(led1, stateLed1);
   }
}

// --- MEDIR DISTANCIA: devuelve los cm, 0 si no hay eco o -1 si el sensor no responde ---
float medirDistancia(int trig, int echo) {
   digitalWrite(trig, LOW);                  // pulso de 10 µs para disparar el sensor
   delayMicroseconds(2);
   digitalWrite(trig, HIGH);
   delayMicroseconds(10);
   digitalWrite(trig, LOW);

   // un sensor que funciona pone el echo en HIGH en menos de 1 ms
   unsigned long inicio = micros();
   while (digitalRead(echo) == LOW) {
      if (micros() - inicio > 3000) {
         return -1;                          // no responde: fallo del sensor
      }
   }

   // mientras está en HIGH, el sonido va y vuelve
   unsigned long subida = micros();
   while (digitalRead(echo) == HIGH) {
      if (micros() - subida > timeoutEco) {
         return 0;                           // no vuelve el eco: no hay objeto cerca
      }
   }
   return (micros() - subida) * 0.0343 / 2;  // ida y vuelta -> dividir entre 2
}

// --- COLA CIRCULAR: cuando está llena se sustituye la más antigua ---
void anadirCola(float valor) {
   cola[posCola] = valor;                   // escribe en la posición actual
   posCola = posCola + 1;
   if (posCola == TAM_COLA) {               // final del vector: vuelve al principio
      posCola = 0;
   }
   if (cuantosCola < TAM_COLA) {            // mientras no esté llena, hay una temperatura más
      cuantosCola = cuantosCola + 1;
   }
}

// --- MEDIA: de las temperaturas que hay en la cola ---
float calcularMedia() {
   if (cuantosCola == 0) {
      return 0;
   }
   float suma = 0;
   for (int k = 0; k < cuantosCola; k++) {  // solo las posiciones que tienen datos de verdad
      suma = suma + cola[k];
   }
   return suma / cuantosCola;
}

// --- MEDIR RADAR: mide con los dos sensores y lo envía en un solo mensaje binario ---
// parámetro: ang = ángulo del sensor 1 (0-180); el sensor 2 mira a ang + 180. No devuelve nada
void medirRadar(int ang) {
   float d1 = comprobarSensor(1, medirDistancia(trig1, echo1));
   float d2 = comprobarSensor(2, medirDistancia(trig2, echo2));
   // NUEVO (V4 paso 1): PROBLEMA: "2:ang:d1:d2|chk" en texto ocupaba unos 18 bytes y saturaba el LoRa.
   // SOLUCIÓN: se envían los números en binario, 5 bytes (ver enviarRadarCompacto)
   enviarRadarCompacto(ang, d1, d2);
}

// --- ENVIAR RADAR COMPACTO: envía el radar en 5 bytes binarios ---
// [cabecera] [ang/10] [d1] [d2] [checksum]      cabecera = [1][código 4 bits][000]
// parámetros: ang = 0-180 (múltiplo de 10); d1, d2 = distancias en cm. No devuelve nada
void enviarRadarCompacto(int ang, float d1, float d2) {
   int dist1 = (int)(d1 + 0.5);              // redondea al entero más cercano
   int dist2 = (int)(d2 + 0.5);
   if (dist1 > 255) {                        // un byte solo llega hasta 255
      dist1 = 255;
   }
   if (dist2 > 255) {
      dist2 = 255;
   }

   uint8_t buffer[5];                                   // el mensaje entero: 5 bytes
   buffer[0] = (1 << 7) | (CODIGO_RADAR << 3);          // cabecera: marca + código = 144
   buffer[1] = ang / 10;                                // 0-180 -> 0-18
   buffer[2] = dist1;
   buffer[3] = dist2;
   buffer[4] = (buffer[0] + buffer[1] + buffer[2] + buffer[3]) % 256;   // checksum
   anadirATrama(buffer, 5);                             // NUEVO (V4 paso 5): antes mySerial.write: ahora se guarda hasta el turno
}

// --- COMPROBAR SENSOR: cuenta los fallos seguidos y avisa con "5:sensor" a partir de 3 ---
// parámetros: sensor = 1 o 2; d = lo que ha devuelto medirDistancia (-1 = no responde)
// devuelve: la distancia en cm, o 0 si el sensor no ha respondido
float comprobarSensor(int sensor, float d) {
   if (d < 0) {                                       // el sensor no ha respondido
      fallosDist[sensor] = fallosDist[sensor] + 1;
      if (fallosDist[sensor] >= maxFallosDist) {
         enviarMensaje("5:" + String(sensor));        // código 5 = fallo sensor distancia
      }
      return 0;                                       // en el radar se dibuja como "sin eco"
   }
   fallosDist[sensor] = 0;                            // responde: se reinicia la cuenta
   return d;
}
// ===== fin NUEVO (problema 1) =====

// --- TEXTO ENTERO: convierte un número a texto sin decimales y SIN espacios ---
// PROBLEMA: String(valor, 0) rellena con un espacio los números de una cifra ("0" -> " 0").
// El receptor descarta los mensajes con caracteres raros (el espacio lo es), así que se perdían
// casi todos los mensajes del radar (distancia 0 = sin eco) y muchas posiciones (z = 0).
// parámetro: valor = número a convertir; devuelve: el texto, por ejemplo "45" o "-6751"
String textoEntero(double valor) {
   String texto = String(valor, 0);
   texto.trim();                            // quita los espacios del principio y del final
   return texto;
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

// --- ENVIAR MENSAJE: prepara "mensaje|checksum" para tierra (solo los avisos de texto: 3:, 4:media, 5:sensor) ---
// antes se enviaba con print/println; ahora los mismos caracteres se guardan en la trama
// parámetro: mensaje = texto con el formato "codigo:dato:dato"; no devuelve nada
void enviarMensaje(String mensaje) {
   int checksum = calcularChecksum (mensaje);
   String texto = mensaje + "|" + String(checksum) + "\r\n";   // lo mismo que escribían print + println
   uint8_t bytes[30];                                // los avisos de texto son cortos (menos de 20 caracteres)
   int n = texto.length();
   if (n > 30) {
      n = 30;                                        // por si acaso: nunca se escribe fuera del vector
   }
   for (int k = 0; k < n; k++) {
      bytes[k] = texto.charAt(k);                    // cada carácter es un byte (su código ASCII)
   }
   anadirATrama(bytes, n);
}

// --- SIMULAR ÓRBITA: calcula la posición del satélite y la envía a tierra (código del profesor) ---
void simulate_orbit(unsigned long millis, double inclination, int ecef) {
   double time = (millis / 1000) * TIME_COMPRESSION;        // tiempo real de la órbita
   double angle = 2 * PI * (time / real_orbital_period);    // ángulo en radianes
   double x = r * cos(angle);                               // coordenada X (m)
   double y = r * sin(angle) * cos(inclination);            // coordenada Y (m)
   double z = r * sin(angle) * sin(inclination);            // coordenada Z (m)

   if (ecef) {
      double theta = EARTH_ROTATION_RATE * time + radians(2.0 - 90.0 - 5.8);   // giro de la Tierra + giro para que pase por Castelldefels
      double x_ecef = x * cos(theta) - y * sin(theta);
      double y_ecef = x * sin(theta) + y * cos(theta);
      x = x_ecef;
      y = y_ecef;
   }

   // PROBLEMA: "6:-4512:5049:0|xxx" en texto ocupaba unos 19 bytes cada segundo
   // (casi 3/4 del tráfico del satélite) y las órdenes de tierra chocaban con él.
   // SOLUCIÓN: se envía en binario, 8 bytes (ver enviarPosicionCompacta)
   int xKm = (int) round(x / 1000);                         // de metros a km, redondeado
   int yKm = (int) round(y / 1000);
   int zKm = (int) round(z / 1000);
   enviarPosicionCompacta(xKm, yKm, zKm);
}

// --- PONER ENTERO 16: guarda un entero con signo en 2 bytes del buffer ---
// parámetros: buffer = vector donde se escribe; pos = posición del primer byte; valor = -32768 a 32767
// los negativos se guardan como 65536 + valor (así lo hace el ordenador: "complemento a 2")
// no devuelve nada (escribe en buffer[pos] y buffer[pos + 1])
void ponerEntero16(uint8_t buffer[], int pos, int valor) {
   long v = valor;
   if (v < 0) {
      v = v + 65536;                         // ej.: -4512 -> 61024
   }
   buffer[pos] = (v >> 8) & 0xFF;            // byte alto: los 8 bits de arriba
   buffer[pos + 1] = v & 0xFF;               // byte bajo: los 8 bits de abajo
}

// --- ENVIAR POSICIÓN COMPACTA: envía la posición en 8 bytes binarios ---
// [cabecera] [x alto][x bajo] [y alto][y bajo] [z alto][z bajo] [checksum]
// parámetros: xKm, yKm, zKm = coordenadas en km (caben de sobra: como mucho ±6771). No devuelve nada
void enviarPosicionCompacta(int xKm, int yKm, int zKm) {
   uint8_t buffer[8];                                   // el mensaje entero: 8 bytes
   buffer[0] = (1 << 7) | (CODIGO_POSICION << 3);       // cabecera: marca + código = 176
   ponerEntero16(buffer, 1, xKm);                       // bytes 1 y 2
   ponerEntero16(buffer, 3, yKm);                       // bytes 3 y 4
   ponerEntero16(buffer, 5, zKm);                       // bytes 5 y 6
   int suma = 0;
   for (int k = 0; k < 7; k++) {                        // checksum de los 7 primeros bytes
      suma = suma + buffer[k];
   }
   buffer[7] = suma % 256;
   anadirATrama(buffer, 8);                             // NUEVO (V4 paso 5): antes mySerial.write: ahora se guarda hasta el turno
}

// --- ENVIAR COMPACTO: añade el checksum al final y envía un mensaje binario ---
// (lo usan todos los mensajes binarios nuevos: así el checksum y el latido se tratan en un solo sitio)
// parámetros: buffer = mensaje con la cabecera en buffer[0] y un hueco libre al final para el checksum;
//             largo = bytes del mensaje SIN contar el checksum. No devuelve nada
void enviarCompacto(uint8_t buffer[], int largo) {
   int suma = 0;
   for (int k = 0; k < largo; k++) {                    // suma todos los bytes del mensaje
      suma = suma + buffer[k];
   }
   buffer[largo] = suma % 256;                          // el checksum va en el último byte
   anadirATrama(buffer, largo + 1);                     // NUEVO (V4 paso 5): antes mySerial.write: ahora se guarda hasta el turno
}

// --- ENVIAR T/H COMPACTO: [cabecera][t alto][t bajo][h alto][h bajo][checksum] ---
// t y h se envían en décimas como enteros de 16 bits (28.1 ºC -> 281), así no hacen falta decimales
// parámetros: t = temperatura (ºC); h = humedad (%). No devuelve nada
void enviarTHCompacto(float t, float h) {
   uint8_t buffer[6];                                   // 5 bytes de mensaje + 1 de checksum
   buffer[0] = (1 << 7) | (CODIGO_TH << 3);             // cabecera: marca + código = 136
   ponerEntero16(buffer, 1, (int) round(t * 10));       // bytes 1 y 2: temperatura en décimas
   ponerEntero16(buffer, 3, (int) round(h * 10));       // bytes 3 y 4: humedad en décimas
   enviarCompacto(buffer, 5);                           // añade el checksum (byte 5) y envía
}

// --- ENVIAR ACK COMPACTO: [cabecera][codigo][checksum] ---
// parámetro: codigo = código de la orden que se confirma (1-12). No devuelve nada
void enviarAckCompacto(int codigo) {
   uint8_t buffer[3];
   buffer[0] = (1 << 7) | (CODIGO_ACK << 3);            // cabecera: marca + código = 184
   buffer[1] = codigo;                                  // el código cabe de sobra en un byte
   enviarCompacto(buffer, 2);
}

// (NUEVO V4 paso 5: aquí estaba enviarLatidoCompacto(); el latido ahora es el "cambio" que añade enviarTrama())

// --- NUEVO (V4 paso 5) AÑADIR A TRAMA: guarda los bytes de un mensaje al final de la trama ---
// parámetros: datos = vector con el mensaje (ya con su checksum); n = cuántos bytes tiene. No devuelve nada
// Se reservan siempre 2 bytes al final para el "cambio"; si no cabe, el mensaje se descarta (robustez:
// nunca se escribe fuera del vector) y se avisa por el monitor serie.
void anadirATrama(uint8_t datos[], int n) {
   if (largoTrama + n > MAX_TRAMA - 2) {
      Serial.println("Trama llena: mensaje descartado");
      return;
   }
   for (int k = 0; k < n; k++) {
      trama[largoTrama + k] = datos[k];     // se copia detrás de lo que ya había
   }
   largoTrama = largoTrama + n;
}

// --- NUEVO (V4 paso 5) ENVIAR TRAMA: envía todo lo guardado + "cambio" y cede el turno a tierra ---
// "cambio" = latido binario [200][200] (cabecera del código 9 + checksum, que con un solo byte es igual)
// no tiene parámetros ni devuelve nada
void enviarTrama() {
   trama[largoTrama] = (1 << 7) | (CODIGO_LATIDO << 3);   // cabecera del "cambio" = 200
   trama[largoTrama + 1] = trama[largoTrama];              // su checksum (suma de 1 byte) = 200
   largoTrama = largoTrama + 2;
   mySerial.write(trama, largoTrama);       // TODA la trama de una vez: el LoRa la envía en un solo paquete
   largoTrama = 0;                          // trama vacía para el siguiente turno
   miTurno = false;                         // a partir de aquí el satélite NO puede hablar
   finEspera = millis() + ESPERA_MAX;       // ...salvo que tierra no conteste en ESPERA_MAX
   nextTrama = millis() + PERIODO_MIN_TRAMA;
}
