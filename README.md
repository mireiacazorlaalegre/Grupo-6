# Sistema Satelital — Grupo 6

Proyecto de Ciencias de la Computación

## Equipo

| Miembro | Parte principal |
| --- | --- |
| Ane Badiola García | Interfaz visual, sensor HC-SR04 y servo |
| Jan | Montaje Arduino, protocolo de aplicación |
| Mireia Cazorla Alegre | GitHub, media de temperatura, cola circular |

## Descripción del sistema

El sistema simula un satélite que se comunica con una estación de tierra:

- **Satélite (Arduino):** mide temperatura y humedad con un DHT11 y, desde la versión 2, vigila los objetos cercanos con un radar: dos sensores de ultrasonidos HC-SR04 montados espalda con espalda sobre un servo, de forma que entre los dos cubren 360°. Desde la versión 3 también calcula y envía su posición en la órbita.
- **Estación de tierra (Arduino + LCD 16x2):** recibe los mensajes del satélite, comprueba con el checksum que no se hayan estropeado por el camino, muestra el estado en el LCD y los reenvía al PC. También reenvía al satélite las órdenes que llegan del PC.
- **Interfaz gráfica:** muestra los datos en gráficas (temperatura/humedad, radar y órbita), gestiona las alarmas, permite al usuario enviar órdenes al satélite y guarda un registro de eventos que se puede consultar y filtrar.

Desde la versión 3, los dos Arduinos se comunican por radio con módulos **LoRa** en lugar de por cable.

## Versiones

| Versión | Qué incluye | Vídeo |
| --- | --- | --- |
| 1 | Envío de temperatura y humedad, LCD en tierra, gráfica en tiempo real, órdenes de parar/reanudar y alarmas (fallo de sensor y de conexión) | [Ver vídeo V1](https://drive.google.com/file/d/1DW6Z_8IgxookbccRerrv29M3-voX5HDI/view?usp=sharing) |
| 2 | Radar de 360° con servo + 2 HC-SR04, media de las 10 últimas temperaturas (cola circular) en tierra o en el satélite, alarma de temperatura media, cambio de periodos y orientación del radar desde la interfaz | ([Ver Vídeo 2](https://drive.google.com/file/d/1q4tF_KL9SYcIomtGKmw3714wYmAoL_Bu/view?usp=sharing)) |
| 3 | Comunicación inalámbrica con LoRa, detección de mensajes estropeados con checksum, confirmación de órdenes con reintentos, posición del satélite en una gráfica de la órbita y registro de eventos (comandos, alarmas y observaciones) guardado en fichero y consultable con filtros | ([Ver el Vídeo 3](https://drive.google.com/file/d/1wS3wIZsHxDzEPiw07r7-wtmRMeO5uimQ/view?usp=sharing)) |
| 4 | ([Ver  el vídeo 4]()) | — |
## Estructura del repositorio

- **Version_3/**
  - transmisor_def_3/transmisor_def_3.ino → Arduino del satélite
  - RECEPTOR_DEF_3/RECEPTOR_DEF_3.ino → Arduino de tierra (LCD)
  - Tierra_DEF_3.py → Interfaz gráfica
  - registro_eventos.txt → fichero de eventos (lo crea la interfaz; se incluye como ejemplo)
  - TestV3/
    - test_checksum → prueba del checksum: envía un mensaje bueno y otro estropeado
    - test_lora_trans → prueba de envío por LoRa (manda "hola 0", "hola 1"… cada segundo)
    - test_lora_recep → prueba de recepción por LoRa (muestra en el monitor serie lo que llega)

Las carpetas Version_1 y Version_2 contienen los códigos y los tests de las versiones anteriores. Cada archivo .ino está dentro de una carpeta con su mismo nombre porque el IDE de Arduino lo exige para abrirlo.
## Cómo ponerlo en marcha

**Librerías de Python:** pyserial y matplotlib (se instalan con: pip install pyserial matplotlib). El resto (tkinter, threading, datetime, os…) ya vienen con Python.

1. Conectar un módulo LoRa a cada Arduino (los dos configurados con la misma frecuencia).
2. Cargar transmisor_def_3.ino en el Arduino del satélite.
3. Cargar RECEPTOR_DEF_3.ino en el Arduino de tierra. Al arrancar, deja el satélite parado (T/H, radar y posición) y en modo rastreo.
4. En Tierra_DEF_3.py, cambiar device = 'COM5' por el puerto del Arduino de tierra.
5. Ejecutar Tierra_DEF_3.py y pulsar **INICIAR**.
### Conexiones del satélite

- **DHT11:** pin 2
- **HC-SR04 sensor 1 (0–180°):** Trig 4, Echo 5
- **HC-SR04 sensor 2 (180–360°):** Trig 6, Echo 7
- **Servo:** pin 9 (PWMServo solo funciona en los pines 9 y 10)
- **Módulo LoRa:** pines 10 (RX) y 11 (TX), los mismos que usaba el cable en las versiones 1 y 2
- **LED de envío:** pin 12

### Conexiones de la estación de tierra

- **LCD 16x2 (RS, E, D4, D5, D6, D7):** pines 7, 6, 5, 4, 3, 2
- **Módulo LoRa:** pines 10 (RX) y 11 (TX)
- **LED de recepción:** pin 12

## Protocolo de aplicación

## Protocolo de aplicación

Cada mensaje es una línea de texto con el formato **codigo:dato:dato|checksum**.

El **checksum** es la suma de los códigos de todos los caracteres que hay antes del '|', truncada a un byte (el resto de dividir entre 256). Por ejemplo: **3:|109** ('3' = 51, ':' = 58). El que recibe vuelve a calcularlo y, si no coincide, descarta el mensaje.

**Satélite → Tierra**

- **1:temp:hum** — temperatura (°C) y humedad (%)
- **2:ang:d1:d2** — distancias (cm, sin decimales): sensor 1 en el ángulo "ang" (0–180°) y sensor 2 en ang + 180°; 0 = sin eco
- **3:** — fallo del sensor de temperatura/humedad
- **4:media** — media de las 10 últimas temperaturas (solo si la calcula el satélite)
- **5:sensor** — fallo del sensor de distancia 1 o 2
- **6:x:y:z** — posición del satélite (km, sin decimales)
- **7:codigo** — confirmación: "he recibido bien la orden con ese código"
- **9:** — latido: solo se envía si en 2 s no ha salido ningún otro mensaje

**Arduino de tierra → PC**

- Reenvía los mensajes del satélite **sin el checksum** cuando el checksum es correcto.
- **8:** — mensaje corrupto: ha llegado un mensaje cuyo checksum no coincide.

**Tierra → Satélite**

- **1:segundos** — nuevo periodo de envío de T/H (1–60 s)
- **2:grados** — orientación fija del radar (0–350°, múltiplo de 10)
- **3:** / **4:** — parar / reanudar el envío de T/H
- **5:1** / **5:0** — la media la calcula el satélite (1) o tierra (0)
- **6:** / **7:** — parar / reanudar el radar
- **8:milisegundos** — nuevo periodo del radar (15–200 ms por grado)
- **9:** — modo rastreo: el radar vuelve a hacer el barrido
- **10:** / **11:** — parar / reanudar el envío de la posición
- **12:segundos** — nuevo periodo de envío de la posición (1–60 s)

**Satélite → Tierra**

- **1:temp:hum** — temperatura (°C) y humedad (%)
- **2:angulo:dist** — distancia (cm) medida en un ángulo (0–360°); 0 = sin eco
- **3:** — fallo del sensor de temperatura/humedad
- **4:media** — media de las 10 últimas temperaturas (solo si la calcula el satélite)
- **5:sensor** — fallo del sensor de distancia 1 o 2
- **9:** — latido (cada 2 s): la conexión sigue viva

**Tierra → Satélite**

- **1:segundos** — nuevo periodo de envío de T/H (1–60 s)
- **2:grados** — orientación fija del radar (0–350°, múltiplo de 10)
- **3:** / **4:** — parar / reanudar el envío de T/H
- **5:1** / **5:0** — la media la calcula el satélite (1) o tierra (0)
- **6:** / **7:** — parar / reanudar el radar
- **8:milisegundos** — nuevo periodo del radar (15–200 ms por grado)
- **9:** — modo rastreo: el radar vuelve a hacer el barrido

## Funcionalidades extra

### 1.Control de acceso con tarjeta NFC

Sin pasar una tarjeta por el lector, *nadie puede dar órdenes al satélite. La interfaz arranca tapada por una **pantalla de bloqueo* que pide la tarjeta. Al pasarla aparece "ACCESO CONCEDIDO" y se desbloquea el panel de control. Serivrá para maximizar la seguridad del sistema de tierra.

*Cómo funciona:*
- El PN532 va conectado al *Arduino de tierra* por *I2C* (A4 = SDA, A5 = SCL, IRQ en el pin 8 y RST en el pin 9).
- Cada 0,5 s el Arduino mira si hay una tarjeta. Solo espera 50 ms en cada lectura para *no perder mensajes del LoRa* mientras tanto.
- El *bloqueo es doble*:
  - En el *Arduino de tierra*: mientras autorizado sea false, descarta cualquier orden que llegue del PC. El bloqueo no se salta ni tocando el Python.
  - En *Python: todos los botones e interruptores pasan antes por hay_acceso(). Sin tarjeta no se envía nada y aparece el aviso *"🔒 Pasa una tarjeta por el lector NFC".
- Nuevos mensajes *Arduino de tierra → PC* (no vienen del satélite):

| Mensaje | Significado |
|---|---|
| 10:1:uid | Se ha pasado una tarjeta (con su número): acceso concedido |
| 10:2 | El lector NFC no responde (cables o interruptores SET0/SET1 mal) |

Al arrancar se comprueba que el lector contesta (getFirmwareVersion()). Si no contesta, el LCD muestra "Fallo lector NFC" y la interfaz avisa con un botón rojo "LECTOR NFC". El programa no se queda colgado.

### 2. Pantalla LCD 16×2 en la estación de tierra

El Arduino de tierra muestra el estado del sistema *sin necesidad de ordenador*.

| Situación | Fila de arriba | Fila de abajo |
|---|---|---|
| Arranque | Pase tarjeta NFC | (^_^) |
| Tarjeta leída | Acceso concedido | |
| Datos llegando | T24.50C H50.00% | Radar OK |
| Fallo del DHT11 | Fallo sensor T/H | |
| Fallo de un sensor de distancia | | Fallo dist. 1 / Fallo dist. 2 / Fallo dist 1 y 2 |
| 12 s sin mensajes | ERROR: | Fallo conexion |
| Vuelve la conexión | Conexion OK | |

*Detalles:*
- La función escribirFila() rellena con espacios hasta las 16 columnas, así no quedan restos del texto anterior.
- La fila del radar *solo se reescribe si cambia*, para que la pantalla no parpadee.
- El fallo de un sensor de distancia se borra solo cuando pasan 2 s sin recibir otro 5:n, así que el LCD sabe cuándo el sensor vuelve a funcionar.

### 3. 📡 Protocolo por turnos ("cambio", como un walkie-talkie)

*El problema que encontramos:* el LoRa *no oye mientras transmite* y es lento (unos 0,6 s por mensaje). El satélite y tierra hablaban cada uno cuando quería, se pisaban y *se perdían casi todas las órdenes*.

*La guía* propone reconfigurar los chips LoRa (identificador o frecuencia). Ese cambio sirve contra las *interferencias de otros grupos, pero **no contra los choques entre nuestros dos equipos*. Por eso diseñamos nuestro propio protocolo de turnos:

1. El satélite *no envía nada en el momento*: todo lo que genera (T/H, radar, posición, confirmaciones, avisos) lo guarda en un vector trama[60].
2. En su turno envía *la trama entera de una vez* y la cierra con un *"cambio"* (código 9). A partir de ese momento *tiene prohibido transmitir*.
3. Tierra contesta *una sola vez: con la primera orden de su cola o con 13: ("nada, te toca"*).
4. Si la respuesta de tierra se pierde, el satélite *recupera el turno solo* a los 3 s (ESPERA_MAX). Así *el sistema nunca se queda bloqueado*.


SATÉLITE:  [T/H][radar][posición][ACK][CAMBIO] ─────────────────── [T/H][radar][CAMBIO] ...
TIERRA:                                      ── 300 ms ── "4:|xxx" ──


- Las órdenes del PC esperan en una *cola de 8 órdenes* en el Arduino de tierra. Si llega una orden con el mismo código que otra que ya está esperando, *la sustituye* en vez de repetirla.
- El "cambio" también sirve de *latido*: si tierra no recibe nada en 12 s, salta la alarma de fallo de conexión.
- Si la trama se llena, el mensaje se descarta con aviso y nunca se escribe fuera del vector.

### 4. ✅ Confirmación de órdenes (ACK) con reintentos

*Qué hace:* cada orden que llega bien al satélite se confirma con un mensaje 7:codigo.
- Python guarda las órdenes en pendientes y solo deja *una orden "en el aire"* a la vez.
- Si la confirmación no llega en *5 s, la reenvía, **hasta 5 intentos. Después avisa al usuario: *"⚠️ El satélite no confirma la orden X tras 5 intentos".
- Las órdenes también llevan *checksum* de tierra al satélite. Si una orden llega estropeada, el satélite la ignora y no la confirma, así que Python la reenvía.

### 5. 🎯 Radar de 360° con dos sensores

La guía usa un solo HC-SR04. Nosotros montamos *dos sensores espalda con espalda* sobre el servo: el sensor 1 cubre de 0 a 180° y el sensor 2 de 180 a 360°. Con un barrido de 180° del servo vemos *toda la vuelta*.
- *Modo rastreo:* barrido continuo, con una medida cada 20°.
- *Modo fijo:* el usuario elige una orientación entre 0 y 350° (múltiplo de 10). Si es mayor de 180°, apunta el sensor 2.
- La interfaz muestra el *objeto más cercano* y a qué ángulo está.
- *Robustez:* se distingue "no hay eco" (no hay ningún objeto) de "el sensor no responde". Con 3 fallos seguidos de un sensor se avisa a tierra con 5:1 o 5:2.
- El servo se suelta (detach()) cuando el radar está parado, así *no tiembla*. Usamos PWMServo en lugar de Servo.h porque esta última da problemas con SoftwareSerial.

### 6. 🌍 Órbita en 3D realista

La guía (reto 7.3) propone la órbita en 3D. Nosotros además:
- pintamos la Tierra con una *foto real* (MapOfEarth.jpg), proyectada sobre la esfera punto a punto;
- usamos una *órbita inclinada 41,3°, la latitud de **Castelldefels, con **rotación de la Tierra*;
- marcamos *Castelldefels* con un punto amarillo sobre la superficie;
- dejamos *girar la vista con el ratón* y ponemos un fondo de estrellas.

*Robustez:* si falta la foto, la Tierra se dibuja azul y el programa no se cae.

### 7. 🧮 Media de temperatura: en el satélite o en tierra

El usuario elige *dónde se calcula la media* de las 10 últimas temperaturas, con la orden 5:1 (satélite) o 5:0 (tierra). Las dos versiones usan una *cola circular. Si el satélite debería enviar la media y no lo hace durante 3 lecturas seguidas, la interfaz avisa y **reenvía la orden sola*.

### 8. 🖥️ Interfaz nueva

- Estilo "centro de control" con fondo de estrellas, *tarjetas* con los valores grandes y una *fila de estados* con punto de color (sensor T/H, radar, media, conexión).
- *Interruptores ON/OFF* en lugar de dos botones PARAR y REANUDAR.
- *Terminal integrada* que muestra en colores los mensajes que entran (←), los que salen (→) y los eventos. Guarda las últimas 200 líneas.
- *Barra de mensajes* que explica cada acción y cada error de entrada. Por ejemplo: "⚠️ Orientación: tiene que ser múltiplo de 10" o "⚠️ Límite: debe estar entre 0 y 50 °C".
- *Registro de eventos* en una ventana aparte, con filtros por fecha, por tipo y un botón "Hoy".

### 9. 🔧 Test de voltaje del LoRa

test_voltaje.ino convierte el Arduino en un *voltímetro* para diagnosticar el montaje del LoRa:
- *A0:* salida del divisor de tensión que va al RXD del LoRa (debe dar unos 3,3 V).
- *A1:* VCC del LoRa, medido mientras transmite, para ver si *cae la alimentación*.

---

## 📦 Reto 7.1 de la guía: comunicaciones más ligeras

Los mensajes *del satélite a tierra* que se envían más a menudo pasan de *texto a binario*:

| Mensaje | En texto (V3) | En binario (V4) | Ahorro |
|---|---|---|---|
| T/H 1:28.00:36.00\|xxx | ~19 bytes | *6 bytes* | ~68 % |
| Radar 2:ang:d1:d2\|xxx | ~18 bytes | *5 bytes* | ~72 % |
| Posición 6:x:y:z\|xxx | ~19 bytes | *8 bytes* | ~58 % |
| Confirmación 7:codigo | — | *3 bytes* | |
| Cambio / latido 9: | — | *2 bytes* | |

*Formato de la cabecera (1 byte):* [1][código, 4 bits][000]. El primer bit siempre vale 1, así que la cabecera es *≥ 128. Los caracteres de texto son < 128, así que **el receptor sabe si el mensaje es binario o de texto mirando solo el primer byte*.

- La T/H se envía en *décimas* como entero de 16 bits (28,1 °C → 281), así no hacen falta decimales.
- La posición se envía en *km* como entero de 16 bits con signo (complemento a 2: los negativos se guardan como 65536 + valor).
- *Todos los mensajes binarios llevan checksum*: la suma de los bytes anteriores, módulo 256.
- *Robustez:* el receptor también *descarta valores imposibles*: ángulo > 180°, coordenadas > ±7000 km, T fuera de −40…80 °C, H fuera de 0…100 %, o un código de orden inexistente.
- El Arduino de tierra traduce los binarios a texto (1:temp:hum, 2:ang:d1:d2…) antes de pasarlos a Python, así que *la interfaz no ha tenido que cambiar su forma de leer*.
- Los avisos poco frecuentes (3:, 4:media, 5:sensor) y las órdenes de tierra siguen en texto, con checksum.

---


**Diseño 3D del tierra**



## Delcaración del uso de la IA
### Versión 1
Para esta primero versión del proyecto de hemos utilizado la inteligencia artificial como apoyo complementario y herramienta de ayuda. En concreto, nos ha ayudado en el diseño de la interfaz:  la elaboración del código de los distintos elementos visuales, como la implementación del bucle para crear estrellas en el fondo, con el objetivo de conseguir un resultado más estético. Además, también ha sido una herramienta útil a la hora de detectar y corregir errores a lo largo del desarrollo, como por ejemplo, cuando nuestra pantalla LCD parpadeaba sin razón, la IA supo identificarlo y corregir el problema. 
Las decisiones, el planteamiento y el contenido del trabajo han sido elaborado por nosotros y hemos revisado críticamente todo lo propuesto por la IA antes de incorporarlo al resultado final

### Versión 2
En la segunda versión de este proyecto hemos vuelto a utilizar herramientas de inteligencia artificial como apoyo complementario durante el proceso. En esta ocasión, nos han ayudado principalmente con el funcionamiento del servo, con el que habíamos tenido problemas, permitiéndonos identificar las causas y encontrar una solución. Además, nos han servido para comprender mejor determinadas partes del código, para recibir sugerencias orientadas a mejorarlo y simplificarlo, y para entender algunos conceptos técnicos relacionados con el montaje y la programación. Por último, también las hemos empleado para detectar y corregir errores durante las pruebas.

### Versión 3
Para esta tercera versión del proyecto, hemos recurrido a la inteligencia artificial en diferentes momentos del desarrollo, principalmente como herramienta de apoyo para superar dificultades técnicas y mejorar el resultado final. Uno de los aspectos en los que más nos ha ayudado ha sido con el LoRa, ya que inicialmente tuvimos problemas para establecer una comunicación correcta: primero no conseguíamos que detectara la información y, posteriormente, tampoco conseguia recibirla. Gracias a la IA pudimos investigar posibles causas y encontrar soluciones a los errores que iban apareciendo. También nos ha servido de ayuda para trabajar con fragmentos de código más complejos, entender mejor su funcionamiento y agilizar la resolución de problemas. Por último, la hemos utilizado para reorganizar y perfeccionar la interfaz, buscando una distribución más coherente de los elementos y una presentación más clara.






