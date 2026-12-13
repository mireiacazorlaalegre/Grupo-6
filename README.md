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

## Delcaración del uso de la IA
### Versión 1
Para esta primero versión del proyecto de hemos utilizado la inteligencia artificial como apoyo complementario y herramienta de ayuda. En concreto, nos ha ayudado en el diseño de la interfaz:  la elaboración del código de los distintos elementos visuales, como la implementación del bucle para crear estrellas en el fondo, con el objetivo de conseguir un resultado más estético. Además, también ha sido una herramienta útil a la hora de detectar y corregir errores a lo largo del desarrollo, como por ejemplo, cuando nuestra pantalla LCD parpadeaba sin razón, la IA supo identificarlo y corregir el problema. 
Las decisiones, el planteamiento y el contenido del trabajo han sido elaborado por nosotros y hemos revisado críticamente todo lo propuesto por la IA antes de incorporarlo al resultado final

### Versión 2
En la segunda versión de este proyecto hemos vuelto a utilizar herramientas de inteligencia artificial como apoyo complementario durante el proceso. En esta ocasión, nos han ayudado principalmente con el funcionamiento del servo, con el que habíamos tenido problemas, permitiéndonos identificar las causas y encontrar una solución. Además, nos han servido para comprender mejor determinadas partes del código, para recibir sugerencias orientadas a mejorarlo y simplificarlo, y para entender algunos conceptos técnicos relacionados con el montaje y la programación. Por último, también las hemos empleado para detectar y corregir errores durante las pruebas.

### Versión 3
Para esta tercera versión del proyecto, hemos recurrido a la inteligencia artificial en diferentes momentos del desarrollo, principalmente como herramienta de apoyo para superar dificultades técnicas y mejorar el resultado final. Uno de los aspectos en los que más nos ha ayudado ha sido con el LoRa, ya que inicialmente tuvimos problemas para establecer una comunicación correcta: primero no conseguíamos que detectara la información y, posteriormente, tampoco conseguia recibirla. Gracias a la IA pudimos investigar posibles causas y encontrar soluciones a los errores que iban apareciendo. También nos ha servido de ayuda para trabajar con fragmentos de código más complejos, entender mejor su funcionamiento y agilizar la resolución de problemas. Por último, la hemos utilizado para reorganizar y perfeccionar la interfaz, buscando una distribución más coherente de los elementos y una presentación más clara.






