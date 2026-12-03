# =====================================================================
#  PROTOCOLO DE APLICACIÓN
#
#  Satélite -> Tierra
#    1:temp:hum     datos de temperatura (ºC) y humedad (%)
#    2:ang:d1:d2    distancias (cm, sin decimales): sensor 1 a "ang" (0-180º) y sensor 2 a ang+180º; 0 = sin eco
#    3:             fallo del sensor de temperatura/humedad
#    4:media        media de las 10 últimas temperaturas (solo si se calcula en el satélite)
#    5:sensor       fallo del sensor de distancia 1 o 2 (no responde)
#    6:x:y:z        posición del satélite (km, sin decimales)
#    7:codigo       confirmación: "he recibido bien la orden con ese código"
#    8:             mensaje corrupto (el checksum no coincide)
#    9:             latido: solo si en 2 s no se ha enviado nada más (la conexión sigue viva)
#
#  Cada orden se envía una vez y se guarda en "pendientes" hasta que llega su "7:codigo".
#  Si no llega en 1 s se reenvía (máximo 5 intentos); después se avisa al usuario.
#
#  Tierra -> Satélite
#    1:segundos     nuevo periodo de envío de T/H (1-60 s)
#    2:grados       orientación fija del radar (0-350º, múltiplo de 10)
#    3:             parar envío de T/H
#    4:             reanudar envío de T/H
#    6:             parar radar
#    7:             reanudar radar
#    8:milisegundos nuevo periodo del radar (15-200 ms por grado)
#    9:             modo rastreo: el radar vuelve a barrer (no confundir con el latido, que va al revés)
#    5:1 / 5:0      la media la calcula el satélite (1) o tierra (0)
#    10:            parar envío de la posición
#    11:            reanudar envío de la posición
#    12:segundos    nuevo periodo de envío de la posición (1-60 s)
#
#  Registro de eventos (fichero registro_eventos.txt, una línea por evento)
#    formato de cada línea:   AAAA-MM-DD HH:MM:SS;Tipo;Descripción
#    Tipo = Comando (órdenes de tierra al satélite) | Alarma | Observación (texto del usuario)
# =====================================================================

from tkinter import *      
import serial              # comunicación
from matplotlib.figure import Figure    # gráficas
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg     # incrustar gráficas
import threading           # hilos
import os                  # ruta del fichero de eventos
from datetime import datetime, timedelta   # fecha y hora de los eventos y filtros por fecha
from tkinter import ttk    # tabla (Treeview) y barra de desplazamiento del registro de eventos
import random
import time                # para medir el tiempo desde el último mensaje
import math                # pasar grados a radianes
from matplotlib.patches import Circle   # círculo de la Tierra en la gráfica de la órbita

# ---------- Colores ----------
FONDO = "#0B1A2E"      # Azul marino
BORDE = "#2A4468"      # Líneas separadoras
TEXTO2 = "#A9B3C4"     # Texto secundario
C_TEMP = "#FE4E4E"     # Temperatura
C_HUM = "#9CC8F0"      # Humedad
C_CERCA = "#E9D7A5"    # Objeto más cercano
C_RADAR = "#9FE2BF"      # Radar y estados correctos
C_INICIAR = "#FFFFFF"  # Botón INICIAR
C_PARAR = "#F28B82"    # Botones de parar
C_REANUDAR = "#7FD6E8" # Botones de reanudar
C_APLICAR = "#E9D7A5"  # Botón de aplicar
C_ALARMA = "#FF5C5C"   # Alarmas (fallo de sensor, de conexión y de temperatura media)
C_MEDIA = "#ECF65C"    # Línea de la media de temperatura

# ---------- Comunicación y datos ----------
device = 'COM5'
ser = serial.Serial(device, baudrate=9600, timeout=1)  # 9600 baudios, espera máx. 1 s al leer
hilo_iniciado = False       # True cuando se ha pulsado INICIAR
alarma_sensor = False       # True cuando el satélite avisa de fallo (código 3)
ultimo_mensaje = 0          # momento (en segundos) del último mensaje válido
TIMEOUT_CONEXION = 6        # segundos sin mensajes para declarar fallo de conexión
ultimo_corrupto = 0         # momento del último mensaje corrupto 
temperaturas = []
humedades = []
eje_x = []
i = 0
distancias_radar = [0] * 36   # última distancia medida en cada ángulo (0º, 10º, ..., 350º)
angulo_actual = 0             # último ángulo del sensor 1 recibido (para la línea de barrido)
ultimo_fallo_dist = [0, 0, 0] # momento del último "5:n" de cada sensor de distancia (se usan [1] y [2])
TIEMPO_FALLO_DIST = 2         # si en 2 s no llega otro "5:n", el sensor vuelve a funcionar
posiciones = []               # puntos de la órbita: cada elemento es [x, y] (km)
MAX_PUNTOS_ORBITA = 70        # solo se guardan los últimos 70 (algo más de una vuelta a 1 s)
periodo_posicion = 1          # último periodo de posición enviado al satélite (s)

# --- Cola circular con las 10 últimas temperaturas ---
TAM_COLA = 10           # cuántas temperaturas entran en la media
cola = [0.0] * TAM_COLA # vector de tamaño fijo: aquí se guardan las temperaturas
pos_cola = 0            # posición donde se escribirá la siguiente temperatura
cuantos_cola = 0        # cuántas temperaturas hay de verdad en la cola (máximo TAM_COLA)

# --- Variables para la media y la alarma ---
medias = []             # valores medios calculados
eje_x_media = []        # posición X de cada media
limite = 28.0           # límite de temperatura (lo fija el usuario)
consecutivos = 0        # cuántas medias seguidas superan el límite
alarma_activa = False   # True si 3 medias seguidas superan el límite
media_en_satelite = False   # False = la media la calcula tierra; True = la calcula el satélite
sin_media = 0           # T/H seguidas que han llegado sin su "4:" (cuando calcula el satélite)
MAX_SIN_MEDIA = 3       # a partir de 3 seguidas: aviso y se reenvía "5:1"
aviso_media = False     # True = el satélite debería mandar la media y no lo hace
reenviar_media = False  # True = dibujar() tiene que reenviar "5:1" (las órdenes se envían desde la ventana)

# --- Confirmación de órdenes (ACK) ---
pendientes = []         # cola de órdenes: cada una es [orden, código, intentos, momento del último envío]
                        # solo la primera está "en el aire"; las demás esperan su turno
confirmadas = []        # códigos confirmados por el satélite ("7:codigo"); los apunta el hilo de recepción
TIEMPO_ACK = 1.5        # segundos que se espera la confirmación antes de reenviar (el satélite tarda 300 ms en confirmar)
cerrando = False        # True cuando el usuario cierra la ventana
MAX_INTENTOS = 5        # intentos antes de avisar al usuario


# ---------- Registro de eventos ----------
# tipos: Comando (órdenes al satélite), Alarma (fallos y avisos) y Observación (texto del usuario)
# cada línea del fichero: AAAA-MM-DD HH:MM:SS;Tipo;Descripción (se añade al final: no se pierde al cerrar)
FICHERO_EVENTOS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "registro_eventos.txt")
TIPO_COMANDO = "Comando"
TIPO_ALARMA = "Alarma"
TIPO_OBSERVACION = "Observación"
TIPOS_EVENTO = [TIPO_COMANDO, TIPO_ALARMA, TIPO_OBSERVACION]
FORMATO_FECHA = "%Y-%m-%d %H:%M:%S"     # formato de la fecha/hora en el fichero y en la tabla
eventos = []                            # lista de eventos: cada elemento es (datetime, tipo, descripción)
cerrojo_eventos = threading.Lock()      # el hilo de recepción y la ventana escriben a la vez: se protege la lista
eventos_nuevos = False                  # True = hay eventos nuevos que la tabla del registro aún no muestra
ventanaRegistro = None                  # ventana de consulta de eventos (None = cerrada)
fallo_conexion = False                  # True = ya se registró la alarma de fallo de conexión (evita repetirla)
fallo_dist = [False, False, False]      # lo mismo para cada sensor de distancia (se usan [1] y [2])


# --- CARGAR EVENTOS: lee el fichero de eventos al arrancar (las líneas mal escritas se saltan) ---
#     sin parámetros
#     no devuelve nada: rellena la lista eventos (si no hay fichero, se queda vacía)
def cargar_eventos():
    if not os.path.exists(FICHERO_EVENTOS):
        return
    try:
        with open(FICHERO_EVENTOS, "r", encoding="utf-8") as f:
            for linea in f:
                partes = linea.rstrip("\n").split(";", 2)     # fecha ; tipo ; descripción (puede llevar ";")
                if len(partes) != 3 or partes[1] not in TIPOS_EVENTO:
                    continue
                try:
                    momento = datetime.strptime(partes[0], FORMATO_FECHA)
                except ValueError:
                    continue
                eventos.append((momento, partes[1], partes[2]))
    except OSError:
        print("No se ha podido leer " + FICHERO_EVENTOS)


# --- REGISTRAR EVENTO: guarda un evento con la fecha y hora actuales en la lista y en el fichero ---
#     parámetros: tipo -> TIPO_COMANDO, TIPO_ALARMA o TIPO_OBSERVACION; descripcion -> texto del evento
#     no devuelve nada
def registrar_evento(tipo, descripcion):
    global eventos_nuevos
    descripcion = " ".join(str(descripcion).split())      # una sola línea: sin saltos de línea ni espacios repetidos
    momento = datetime.now().replace(microsecond=0)
    with cerrojo_eventos:
        eventos.append((momento, tipo, descripcion))
        try:
            with open(FICHERO_EVENTOS, "a", encoding="utf-8") as f:
                f.write(momento.strftime(FORMATO_FECHA) + ";" + tipo + ";" + descripcion + "\n")
        except OSError:
            print("No se ha podido escribir en " + FICHERO_EVENTOS)
        eventos_nuevos = True                              # avisa a dibujar() para que actualice la tabla
    print("[EVENTO] " + momento.strftime(FORMATO_FECHA) + " | " + tipo + " | " + descripcion)


# --- PARSEAR FECHA: pasa el texto de un filtro de fecha a datetime (AAAA-MM-DD o DD/MM/AAAA, con hora o sin) ---
#     parámetros: texto -> lo escrito por el usuario; es_hasta -> True si es el límite de arriba
#                 (si falta la hora, el "hasta" incluye el día o el minuto entero)
#     devuelve: el datetime, o None si está vacío (lanza ValueError si está mal escrita)
def parsear_fecha(texto, es_hasta):
    texto = texto.strip()
    if texto == "":
        return None
    formatos = [("%Y-%m-%d %H:%M:%S", 0), ("%Y-%m-%d %H:%M", 59), ("%Y-%m-%d", 86399),
                ("%d/%m/%Y %H:%M:%S", 0), ("%d/%m/%Y %H:%M", 59), ("%d/%m/%Y", 86399)]   # (formato, segundos que se suman al "hasta")
    for formato, extra in formatos:
        try:
            fecha = datetime.strptime(texto, formato)
        except ValueError:
            continue
        if es_hasta:
            fecha = fecha + timedelta(seconds=extra)
        return fecha
    raise ValueError("fecha '" + texto + "' no válida (use AAAA-MM-DD o AAAA-MM-DD HH:MM)")


# --- FILTRAR EVENTOS: busca los eventos que cumplen el filtro ---
#     parámetros: desde, hasta -> datetime (None = sin límite); tipos -> lista de tipos que se quieren ver
#     devuelve: la lista de eventos (fecha, tipo, descripción) en orden
def filtrar_eventos(desde, hasta, tipos):
    with cerrojo_eventos:
        copia = eventos[:]                                 # copia: otro hilo puede añadir eventos mientras se filtra
    resultado = []
    for evento in copia:
        if evento[1] not in tipos:
            continue
        if desde is not None and evento[0] < desde:
            continue
        if hasta is not None and evento[0] > hasta:
            continue
        resultado.append(evento)
    return resultado


# --- COLA CIRCULAR: cuando está llena se sustituye la más antigua ---
#     parámetro: valor -> temperatura que se añade
#     no devuelve nada
def anadir_cola(valor):
    global pos_cola, cuantos_cola
    cola[pos_cola] = valor              # escribe en la posición actual (si ya había algo, lo sustituye)
    pos_cola = pos_cola + 1
    if pos_cola == TAM_COLA:            # ha llegado al final del vector: vuelve al principio
        pos_cola = 0
    if cuantos_cola < TAM_COLA:         # mientras no esté llena, hay una temperatura más
        cuantos_cola = cuantos_cola + 1


# --- MEDIA: de las temperaturas que hay en la cola ---
#     sin parámetros
#     devuelve: la media (0 si la cola está vacía)
def calcular_media():
    if cuantos_cola == 0:
        return 0
    suma = 0
    for k in range(cuantos_cola):       # solo las posiciones que tienen datos de verdad
        suma = suma + cola[k]
    return suma / cuantos_cola


# --- REGISTRAR MEDIA: la guarda para la gráfica y comprueba la alarma ---
#     parámetro: media -> valor medio de las 10 últimas temperaturas
#     no devuelve nada
def registrar_media(media):
    if len(eje_x) > 0:                  # la media va en la X de la última temperatura
        eje_x_media.append(eje_x[-1])
        medias.append(media)
        comprobar_alarma(media)


# --- COMPROBAR ALARMA: 3 medias seguidas por encima del límite (registra cuándo salta y cuándo se va) ---
#     parámetro: media -> la última media
#     no devuelve nada
def comprobar_alarma(media):
    global consecutivos, alarma_activa
    if media > limite:
        consecutivos = consecutivos + 1     # se suma a la racha
    else:
        consecutivos = 0                    # se rompe la racha
    estaba_activa = alarma_activa                       # para saber si la alarma acaba de cambiar
    alarma_activa = consecutivos >= 3
    if alarma_activa and not estaba_activa:             # la alarma acaba de saltar: se registra una sola vez
        registrar_evento(TIPO_ALARMA, "Temperatura media excesiva: " + str(round(media, 1))
                         + " °C, 3 medias seguidas por encima del límite de " + str(limite) + " °C")
    elif estaba_activa and not alarma_activa:           # la alarma acaba de desaparecer
        registrar_evento(TIPO_ALARMA, "Temperatura media de nuevo por debajo del límite ("
                         + str(round(media, 1)) + " °C, límite " + str(limite) + " °C)")


# --- RECEPCIÓN: lee los mensajes del satélite y actúa en consecuencia (va en un hilo aparte) ---
#     sin parámetros; no devuelve nada
def recepcion():
    global i, alarma_sensor, ultimo_mensaje, angulo_actual, ultimo_corrupto
    global sin_media, aviso_media, reenviar_media
    while not cerrando:                               # al cerrar la ventana, el hilo termina
        try:
            linea = ser.readline().decode('utf-8').rstrip()   # espera como mucho 1 s
            if linea == "":                                   # no ha llegado nada en 1 s
                continue
            print(linea)
            partes = linea.split(':')                         
            codigo = int(partes[0])                           # el primer trozo es el código
            ultimo_mensaje = time.time()                      # mensaje válido: la conexión funciona
            if codigo == 1:                                   # datos T/H
                temperatura = float(partes[1])
                humedad = float(partes[2])
                eje_x.append(i)
                temperaturas.append(temperatura)
                humedades.append(humedad)
                i = i + 1
                if alarma_sensor:                             # estaba en fallo: se recupera
                    registrar_evento(TIPO_ALARMA, "Sensor T/H recuperado: vuelven a llegar datos correctos")
                alarma_sensor = False                         # vuelven a llegar datos buenos

                # --- media de los 10 últimos valores (cola circular) ---
                anadir_cola(temperatura)                      # la cola se rellena siempre
                if not media_en_satelite and cuantos_cola == TAM_COLA:
                    registrar_media(calcular_media())         # la calcula tierra

                # --- vigilancia: si calcula el satélite, tras cada T/H debería llegar un "4:" ---
                if media_en_satelite and cuantos_cola == TAM_COLA:
                    sin_media = sin_media + 1                 # una T/H más sin media (el "4:" la pondrá a 0)
                    if sin_media >= MAX_SIN_MEDIA:
                        if not aviso_media:                   # primer aviso: se registra una sola vez
                            registrar_evento(TIPO_ALARMA, "El satélite no envía la media de temperatura ("
                                             + str(MAX_SIN_MEDIA) + " datos T/H seguidos sin media)")
                        aviso_media = True
                        if sin_media % MAX_SIN_MEDIA == 0:    # reintenta cada 3 T/H, no en todas
                            reenviar_media = True
            elif codigo == 4:                                 # la calcula en el satélite
                media = float(partes[1])
                if media_en_satelite:                         # solo se usa si la ha pedido el usuario
                    registrar_media(media)
                    sin_media = 0                             # ha llegado la media: todo correcto
                    if aviso_media:
                        registrar_evento(TIPO_ALARMA, "El satélite vuelve a enviar la media de temperatura")
                    aviso_media = False
            elif codigo == 3:                                 # fallo del sensor
                if not alarma_sensor:                         # solo el primer aviso (el satélite repite el 3:)
                    registrar_evento(TIPO_ALARMA, "Fallo del sensor de temperatura/humedad (el satélite no puede leerlo)")
                alarma_sensor = True
            elif codigo == 2:                                 # datos del radar: "2:ang:d1:d2"
                angulo = int(partes[1])                       # ángulo del sensor 1 (0-180)
                d1 = float(partes[2])                         # distancia del sensor 1
                d2 = float(partes[3])                         # distancia del sensor 2 (mira a angulo + 180)
                distancias_radar[(angulo % 360) // 10] = d1               # sensor 1 en su ángulo
                distancias_radar[((angulo + 180) % 360) // 10] = d2       # sensor 2, en el ángulo opuesto
                angulo_actual = angulo                        # para la línea de barrido
            elif codigo == 5:                                 # fallo de un sensor de distancia
                sensor = int(partes[1])
                if sensor == 1 or sensor == 2:
                    ultimo_fallo_dist[sensor] = time.time()
                    if sensor == 1:                           # borra sus puntos viejos del radar
                        for k in range(0, 18):                # 0º a 170º
                            distancias_radar[k] = 0
                    else:
                        for k in range(19, 36):               # 190º a 350º
                            distancias_radar[k] = 0
            elif codigo == 6:                                 # posición del satélite
                x = float(partes[1])                      # el satélite ya la manda en km
                y = float(partes[2])
                posiciones.append([x, y])                     # el punto entero de una vez
                if len(posiciones) > MAX_PUNTOS_ORBITA:       # demasiados: se quita el más antiguo
                    del posiciones[0]
            elif codigo == 7:                                 # confirmación de una orden
                confirmadas.append(int(partes[1]))            # dibujar() la quitará de pendientes
            elif codigo == 8:                                 # mensaje corrupto (lo avisa el Arduino de tierra)
                if time.time() - ultimo_corrupto > 2:         # varios seguidos = un solo evento
                    registrar_evento(TIPO_ALARMA, "Mensaje corrupto: el checksum no coincide")
                ultimo_corrupto = time.time()
            # código 9 (latido): solo sirve para actualizar ultimo_mensaje
        except (UnicodeDecodeError, IndexError, ValueError):  # línea defectuosa: se ignora
            pass
        except Exception:                                     # puerto cerrado o USB desconectado
            if cerrando:                                      # se está cerrando la ventana: el hilo termina sin error
                return
            time.sleep(1)                                     # si no, espera y vuelve a intentarlo (avisará la alarma de conexión)


# --- DIBUJAR: números, gráficas y alarmas (se repite cada 0,5 s) ---
#     sin parámetros; no devuelve nada
def dibujar():
    global reenviar_media, fallo_conexion
    # --- Gráfica de temperatura y humedad ---
    n = len(humedades)                                # humedades se rellena la última
    lineaTemp.set_data(eje_x[:n], temperaturas[:n])
    lineaHum.set_data(eje_x[:n], humedades[:n])

    # --- media, límite y alarma ---
    m = len(medias)
    lineaMedia.set_data(eje_x_media[:m], medias[:m])                        # dibuja la línea de la media
    lineaLimite.set_data([max(0, i - 100), max(100, i)], [limite, limite])  # línea horizontal del límite
    if media_en_satelite:                                                   # quién calcula la media
        donde = " (satélite)"
    else:
        donde = " (tierra)"
    if alarma_activa:                                                        # 3 medias seguidas por encima del límite
        estadoMedia.config(text="●  ALARMA: temperatura media alta" + donde, fg=C_ALARMA)
    elif aviso_media:                                                        # el satélite no manda la media
        estadoMedia.config(text="●  ⚠ El satélite no envía la media (reintentando)", fg=C_ALARMA)
    elif hilo_iniciado:
        estadoMedia.config(text="●  Temp. media: OK" + donde, fg=C_RADAR)

    revisar_confirmaciones()                                                 # órdenes confirmadas / reenvíos

    if reenviar_media:                                                       # lo ha pedido el hilo de recepción
        reenviar_media = False
        enviar("5:1")                                                        # se repite la orden perdida
        registrar_evento(TIPO_COMANDO, "Reenvío automático: la media la calcula el satélite (5:1)")

    ax.set_xlim(max(0, i - 100), max(100, i))                               # se ven solo las últimas 100 muestras

    # --- eje de temperatura: siempre se ven el límite y las temperaturas visibles ---
    bajo = limite                                     # empieza con el límite...
    alto = limite
    for t in temperaturas[max(0, n - 100):n]:         # ...y busca el mínimo y el máximo de las últimas 100
        if t < bajo:
            bajo = t
        if t > alto:
            alto = t
    ax.set_ylim(min(15, bajo - 2), max(35, alto + 2)) # como mínimo 15-35 °C, con 2 °C de margen
    canvas.draw_idle()                                                      # vuelve a dibujar la gráfica

    # --- Números de temperatura y humedad + ALARMA DEL SENSOR ---
    if alarma_sensor:                                                   # el satélite ha mandado un 3: (fallo del DHT11)
        valorTemp.config(text="FALLO", fg=C_ALARMA)
        valorHum.config(text="FALLO", fg=C_ALARMA)
        estadoSensor.config(text="●  Sensor T/H: FALLO", fg=C_ALARMA)
    else:
        if n > 0:
            valorTemp.config(text=str(temperaturas[n - 1]) + " °C", fg=C_TEMP)   # último valor
            valorHum.config(text=str(humedades[n - 1]) + " %", fg=C_HUM)
        if hilo_iniciado:
            estadoSensor.config(text="●  Sensor T/H: OK", fg=C_RADAR)

    # --- Radar, línea de barrido y objeto más cercano ---
    radianes = []
    distancias = []
    mas_cerca = 0                                     # 0 = todavía no hay ningún objeto
    angulo_cerca = 0
    for k in range(36):
        d = distancias_radar[k]
        if d > 0:                                     # solo los ángulos con eco
            radianes.append(math.radians(k * 10))     # de grados a radianes
            distancias.append(d)
            if mas_cerca == 0 or d < mas_cerca:       # busca el mínimo
                mas_cerca = d
                angulo_cerca = k * 10
    puntosRadar.set_data(radianes, distancias)
    a = math.radians(angulo_actual)                   # línea que pasa por el centro: sensor 1 y sensor 2
    barrido.set_data([a, a, a + math.pi, a + math.pi], [200, 0, 0, 200])
    canvasRadar.draw_idle()
    if mas_cerca > 0:
        valorCerca.config(text=str(round(mas_cerca)) + " cm")
        valorCercaAngulo.config(text="a " + str(angulo_cerca) + "°")

    # --- ALARMA DE LOS SENSORES DE DISTANCIA ---
    fallo1 = time.time() - ultimo_fallo_dist[1] < TIEMPO_FALLO_DIST
    fallo2 = time.time() - ultimo_fallo_dist[2] < TIEMPO_FALLO_DIST
    for numero, fallo in ((1, fallo1), (2, fallo2)):                            # registra cada cambio de estado una vez
        if fallo and not fallo_dist[numero]:
            registrar_evento(TIPO_ALARMA, "Fallo del sensor de distancia " + str(numero) + " (no responde)")
        elif not fallo and fallo_dist[numero]:
            registrar_evento(TIPO_ALARMA, "Sensor de distancia " + str(numero) + " recuperado")
        fallo_dist[numero] = fallo
    if fallo1 and fallo2:                                                       # Fallan los dos
        estadoRadar.config(text="●  FALLO SENSORES DIST. 1 Y 2", fg=C_ALARMA)
    elif fallo1:                                                                # Falla el primero solo
        estadoRadar.config(text="●  FALLO SENSOR DIST. 1", fg=C_ALARMA)
    elif fallo2:                                                                # Falla el segundo solo
        estadoRadar.config(text="●  FALLO SENSOR DIST. 2", fg=C_ALARMA)
    elif hilo_iniciado:                                                         # No fallan
        estadoRadar.config(text="●  Radar: OK", fg=C_RADAR)

    # --- Órbita del satélite ---
    puntos = posiciones[:]                            # copia: el hilo de recepción puede cambiar la lista
    xs = []
    ys = []
    for punto in puntos:                              # separa las X y las Y para matplotlib
        xs.append(punto[0])
        ys.append(punto[1])
    lineaOrbita.set_data(xs, ys)                      # trayectoria reciente
    if len(puntos) > 0:
        puntoSatelite.set_data([xs[-1]], [ys[-1]])    # último punto
    else:
        puntoSatelite.set_data([], [])                # lista vacía (recién reanudado): sin punto
    canvasOrbita.draw_idle()                          # vuelve a dibujar la órbita

    # --- ALARMA DE CONEXIÓN Y MENSAJES CORRUPTOS ---
    if hilo_iniciado:                                 # solo se vigila tras pulsar INICIAR
        if time.time() - ultimo_mensaje > TIMEOUT_CONEXION:
            if not fallo_conexion:                    # primer instante del fallo: se registra una sola vez
                fallo_conexion = True
                registrar_evento(TIPO_ALARMA, "Fallo de conexión: no llegan mensajes del satélite desde hace más de "
                                 + str(TIMEOUT_CONEXION) + " s")
            estado.config(text="●  FALLO DE CONEXIÓN", fg=C_ALARMA)
        else:
            if fallo_conexion:                        # vuelven los mensajes
                fallo_conexion = False
                registrar_evento(TIPO_ALARMA, "Conexión con el satélite recuperada")
            if time.time() - ultimo_corrupto < 2:     # ha llegado un mensaje corrupto hace menos de 2 s
                estado.config(text="●  MENSAJE CORRUPTO", fg=C_ALARMA)
            else:
                estado.config(text="●  Recibiendo datos", fg=C_RADAR)

    if eventos_nuevos and ventanaRegistro is not None:   # hay eventos nuevos y el registro está abierto: se actualiza
        refrescar_registro()

    window.after(500, dibujar)


# --- ESCRIBIR: manda una orden por el puerto serie (una sola vez) ---
#     parámetro: mensaje -> orden con el formato "codigo:dato"
#     no devuelve nada
def escribir(mensaje):
    ser.write((mensaje + '\n').encode('utf-8'))


# ---------- Envío de órdenes: de una en una, con confirmación ----------
# las órdenes se apuntan en "pendientes" y solo sale la primera; cuando llega su "7:codigo" sale la siguiente
# así el LoRa nunca tiene dos órdenes a la vez (si se juntan, llegan mezcladas y el checksum las descarta)

# --- ENVIAR: apunta una orden en la cola (si ya había una con el mismo código, la sustituye) ---
#     parámetro: mensaje -> orden con el formato "codigo:dato"
#     no devuelve nada
def enviar(mensaje):
    codigo = int(mensaje.split(':')[0])
    for p in pendientes:                        # ya hay una orden con este código en la cola:
        if p[1] == codigo:                      # la nueva la sustituye (ej.: cambiar el periodo dos veces)
            p[0] = mensaje
            if p[2] > 0:                        # es la que está saliendo ahora: se manda ya la nueva
                p[2] = 0
                enviar_primera()
            return
    pendientes.append([mensaje, codigo, 0, 0])  # [orden, código, intentos, momento del último envío]
    if len(pendientes) == 1:                    # la cola estaba vacía: sale enseguida
        enviar_primera()


# --- ENVIAR PRIMERA: manda por el puerto la primera orden de la cola (la única que está "en el aire") ---
#     sin parámetros; no devuelve nada
def enviar_primera():
    p = pendientes[0]
    escribir(p[0])
    p[2] = p[2] + 1                             # un intento más
    p[3] = time.time() + random.random() * 0.7  # espera entre 1,5 y 2,2 s: así el reintento no coincide
                                                # siempre con un envío del satélite


# --- REVISAR CONFIRMACIONES: avanza la cola y reenvía la primera si no se ha confirmado (desde dibujar) ---
#     sin parámetros; no devuelve nada
def revisar_confirmaciones():
    while len(confirmadas) > 0:                 # 1) confirmaciones que ha recibido el hilo
        codigo = confirmadas.pop(0)
        if len(pendientes) > 0 and pendientes[0][1] == codigo:   # confirma la que estaba saliendo
            del pendientes[0]
            if len(pendientes) > 0:
                enviar_primera()                # turno de la siguiente

    if len(pendientes) > 0 and time.time() - pendientes[0][3] >= TIEMPO_ACK:   # 2) 1 s sin confirmación
        if pendientes[0][2] < MAX_INTENTOS:
            enviar_primera()                    # otro intento, solo de esta
        else:                                   # 5 intentos: se avisa y se pasa a la siguiente
            mensaje.config(text="⚠ El satélite no confirma la orden " + pendientes[0][0], fg=C_ALARMA)
            registrar_evento(TIPO_ALARMA, "El satélite no confirma la orden " + pendientes[0][0]
                             + " tras " + str(MAX_INTENTOS) + " intentos")
            del pendientes[0]
            if len(pendientes) > 0:
                enviar_primera()


# --- LEER ENTERO: comprueba si el número de una casilla es válido ---
#     parámetros: casilla -> Entry; nombre -> para el aviso; minimo, maximo -> rango permitido
#     devuelve: el número, o None si no es válido (el aviso sale en mensaje)
def leerEntero(casilla, nombre, minimo, maximo):
    texto = casilla.get()
    try:
        valor = int(texto)
    except ValueError:                                  # no es un número entero
        mensaje.config(text="⚠ " + nombre + ": '" + texto + "' no es un número entero", fg=C_ALARMA)
        return None
    if valor < minimo or valor > maximo:                # fuera de rango
        mensaje.config(text="⚠ " + nombre + ": debe estar entre " + str(minimo) + " y " + str(maximo), fg=C_ALARMA)
        return None
    return valor


# ---------- Funciones de los botones ----------
# todas reciben evento (el clic, no se usa) y no devuelven nada
def IniciarClick(evento):           # INICIAR: arranca la recepción, T/H, la posición y el radar
    global hilo_iniciado, ultimo_mensaje
    if not hilo_iniciado:                              # solo la primera vez
        ser.reset_input_buffer()                       # descarta lo recibido antes de INICIAR
        ultimo_mensaje = time.time()                   # empieza a contar desde ahora
        hilo_iniciado = True
    # el radar va el último: con el radar en marcha el satélite envía mucho y le cuesta oír las órdenes
    enviar("4:")                                       # reanudar T/H
    enviar("11:")                                      # reanudar posición
    enviar("7:")                                       # reanudar radar
    registrar_evento(TIPO_COMANDO, "INICIAR: reanudar T/H (4:), posición (11:) y radar (7:)")
    mensaje.config(text="Sistema en marcha", fg="white")

def PararTHClick(evento):
    enviar("3:")
    registrar_evento(TIPO_COMANDO, "Parar el envío de temperatura/humedad (3:)")
    mensaje.config(text="Envío de T/H parado", fg="white")

def ReanudarTHClick(evento):
    enviar("4:")
    registrar_evento(TIPO_COMANDO, "Reanudar el envío de temperatura/humedad (4:)")
    mensaje.config(text="Envío de T/H en marcha", fg="white")

def PararRadarClick(evento):
    enviar("6:")
    registrar_evento(TIPO_COMANDO, "Parar el radar (6:)")
    mensaje.config(text="Radar parado", fg="white")

def ReanudarRadarClick(evento):
    enviar("7:")
    registrar_evento(TIPO_COMANDO, "Reanudar el radar (7:)")
    mensaje.config(text="Radar en marcha", fg="white")

def AplicarClick(evento):                               # comprueba los tres periodos y, si están bien, los envía
    global periodo_posicion
    periodo_th = leerEntero(entradaTemp, "Periodo T/H", 1, 60)
    if periodo_th is None:                              # el aviso ya está en mensaje
        return
    periodo_radar = leerEntero(entradaDist, "Periodo radar", 15, 200)
    if periodo_radar is None:
        return
    periodo_pos = leerEntero(entradaPos, "Periodo posición", 1, 60)
    if periodo_pos is None:
        return
    if periodo_pos != periodo_posicion:                 # cambia el periodo: los puntos viejos ya no encajan
        posiciones.clear()                              # se empieza la trayectoria de nuevo
        periodo_posicion = periodo_pos
    enviar("1:" + str(periodo_th))
    enviar("8:" + str(periodo_radar))
    enviar("12:" + str(periodo_pos))
    registrar_evento(TIPO_COMANDO, "Cambiar periodos: T/H " + str(periodo_th) + " s (1:" + str(periodo_th)
                     + "), radar " + str(periodo_radar) + " ms/grado (8:" + str(periodo_radar)
                     + "), posición " + str(periodo_pos) + " s (12:" + str(periodo_pos) + ")")
    mensaje.config(text="Periodos aplicados: T/H " + str(periodo_th) + " s, radar "
                   + str(periodo_radar) + " ms/grado, posición " + str(periodo_pos) + " s", fg="white")

def OrientarClick(evento):                              # orientación fija del radar
    valor = leerEntero(entradaOrientacion, "Orientación", 0, 350)
    if valor is None:                                   # el aviso ya está en mensaje
        return
    if valor % 10 != 0:                                 # el radar mide de 10 en 10 grados
        mensaje.config(text="⚠ Orientación: tiene que ser múltiplo de 10 (0, 10, 20... 350)", fg=C_ALARMA)
        return
    enviar("2:" + str(valor))
    registrar_evento(TIPO_COMANDO, "Orientar el radar a " + str(valor) + "° (2:" + str(valor) + ")")
    mensaje.config(text="Radar fijo hacia " + str(valor) + "°", fg="white")

def RastreoClick(evento):                                # modo rastreo 
    enviar("9:")
    registrar_evento(TIPO_COMANDO, "Radar en modo rastreo: barrido continuo (9:)")
    mensaje.config(text="Radar en modo rastreo (barrido)", fg="white")

def PararPosicionClick(evento):
    enviar("10:")
    registrar_evento(TIPO_COMANDO, "Parar el envío de la posición (10:)")
    mensaje.config(text="Envío de la posición parado", fg="white")

def ReanudarPosicionClick(evento):
    posiciones.clear()                                  # sin esto, se uniría el último punto viejo con el
                                                        # primero nuevo: una raya que cruza la Tierra
    enviar("11:")
    registrar_evento(TIPO_COMANDO, "Reanudar el envío de la posición (11:)")
    mensaje.config(text="Envío de la posición en marcha", fg="white")

def marcarModoMedia():
    if media_en_satelite:                                       # resalta el boton de satélite
        botonMediaSatelite.config(bg=C_APLICAR, fg=FONDO)
        botonMediaTierra.config(bg=FONDO, fg=C_APLICAR)
    else:                                                       # resalta el boton de tierra
        botonMediaTierra.config(bg=C_APLICAR, fg=FONDO)
        botonMediaSatelite.config(bg=FONDO, fg=C_APLICAR)

def MediaTierraClick(evento):        # la media la calcula tierra
    global media_en_satelite, sin_media, aviso_media
    media_en_satelite = False
    sin_media = 0                                       # ya no se espera ningún "4:"
    aviso_media = False
    enviar("5:0")
    registrar_evento(TIPO_COMANDO, "La media de temperatura la calcula tierra (5:0)")
    marcarModoMedia()
    mensaje.config(text="La media la calcula tierra", fg="white")

def MediaSateliteClick(evento):     # la media la calcula el satélite
    global media_en_satelite, sin_media, aviso_media
    media_en_satelite = True
    sin_media = 0                                       # empieza a vigilar desde cero
    aviso_media = False
    enviar("5:1")
    registrar_evento(TIPO_COMANDO, "La media de temperatura la calcula el satélite (5:1)")
    marcarModoMedia()
    mensaje.config(text="La media la calcula el satélite", fg="white")

def FijarLimiteClick(evento):       # fija el límite de la temperatura media
    global limite
    try:
        valor = float(entradaLimite.get().replace(",", "."))
    except ValueError:
        mensaje.config(text="⚠ Límite: '" + entradaLimite.get() + "' no es un número", fg=C_ALARMA)
        return
    if valor < 0 or valor > 50:                               # rango que mide el DHT11
        mensaje.config(text="⚠ Límite: debe estar entre 0 y 50 °C", fg=C_ALARMA)
        return
    limite = valor
    registrar_evento(TIPO_COMANDO, "Límite de temperatura media fijado en " + str(limite) + " °C (se aplica en tierra, no se envía al satélite)")
    mensaje.config(text="Límite de temperatura media: " + str(limite) + " °C", fg="white")

# ---------- Observaciones del usuario y ventana del registro ----------
# --- AÑADIR OBSERVACIÓN: guarda como evento el texto escrito por el usuario y vacía la casilla ---
#     parámetro: evento -> el clic o la tecla Enter (no se usa)
#     no devuelve nada
def AnadirObservacionClick(evento=None):
    texto = entradaObservacion.get().strip()
    if texto == "":                                     # no se registran observaciones vacías
        mensaje.config(text="⚠ Observación vacía: escriba algo antes de añadirla", fg=C_ALARMA)
        return
    registrar_evento(TIPO_OBSERVACION, texto)
    entradaObservacion.delete(0, END)                   # casilla lista para la siguiente observación
    mensaje.config(text="Observación registrada", fg="white")


# --- REFRESCAR REGISTRO: rellena la tabla con los eventos que cumplen los filtros de la ventana ---
#     sin parámetros (lee las fechas y los tipos marcados)
#     no devuelve nada
def refrescar_registro():
    global eventos_nuevos
    if ventanaRegistro is None:
        return
    eventos_nuevos = False                              # se pone a False antes de leer: no se pierde ningún evento nuevo
    try:
        desde = parsear_fecha(entradaDesde.get(), False)
        hasta = parsear_fecha(entradaHasta.get(), True)
    except ValueError as error:                         # fecha mal escrita
        mensajeRegistro.config(text="⚠ " + str(error), fg=C_ALARMA)
        return
    if desde is not None and hasta is not None and desde > hasta:
        mensajeRegistro.config(text="⚠ La fecha \"desde\" es posterior a la fecha \"hasta\"", fg=C_ALARMA)
        return
    tipos = []                                          # tipos marcados
    if varComando.get():
        tipos.append(TIPO_COMANDO)
    if varAlarma.get():
        tipos.append(TIPO_ALARMA)
    if varObservacion.get():
        tipos.append(TIPO_OBSERVACION)
    lista = filtrar_eventos(desde, hasta, tipos)
    for fila in arbol.get_children():                   # vacía la tabla
        arbol.delete(fila)
    for momento, tipo, descripcion in lista:
        arbol.insert("", END, values=(momento.strftime(FORMATO_FECHA), tipo, descripcion), tags=(tipo,))
    filas = arbol.get_children()
    if len(filas) > 0:
        arbol.see(filas[-1])                            # baja hasta el evento más reciente
    with cerrojo_eventos:
        total = len(eventos)
    mensajeRegistro.config(text="Mostrando " + str(len(lista)) + " de " + str(total) + " eventos", fg=TEXTO2)


# --- Botones de la ventana del registro: cambian los filtros y actualizan la tabla ---
#     parámetro: evento -> el clic (no se usa); no devuelven nada
def FiltrarClick(evento=None):
    refrescar_registro()

def HoyClick(evento=None):                              # filtra solo los eventos de hoy
    hoy = datetime.now().strftime("%Y-%m-%d")
    entradaDesde.delete(0, END)
    entradaDesde.insert(0, hoy)
    entradaHasta.delete(0, END)
    entradaHasta.insert(0, hoy)
    refrescar_registro()

def LimpiarFiltrosClick(evento=None):                   # quita todos los filtros: se ven todos los eventos
    entradaDesde.delete(0, END)
    entradaHasta.delete(0, END)
    varComando.set(True)
    varAlarma.set(True)
    varObservacion.set(True)
    refrescar_registro()


# --- CERRAR REGISTRO: cierra la ventana del registro (los eventos siguen en el fichero) ---
#     sin parámetros; no devuelve nada
def cerrar_registro():
    global ventanaRegistro
    ventanaRegistro.destroy()
    ventanaRegistro = None


# --- ABRIR REGISTRO: ventana para consultar los eventos, con filtros por día/hora y por tipo ---
#     parámetro: evento -> el clic (no se usa); no devuelve nada
#     mientras está abierta, dibujar() la actualiza cuando hay eventos nuevos
def AbrirRegistroClick(evento=None):
    global ventanaRegistro, entradaDesde, entradaHasta, varComando, varAlarma, varObservacion
    global arbol, mensajeRegistro
    if ventanaRegistro is not None:                     # ya está abierta: se trae al frente
        ventanaRegistro.lift()
        ventanaRegistro.focus_force()
        return
    ventanaRegistro = Toplevel(window)
    ventanaRegistro.title("Registro de eventos")
    ventanaRegistro.geometry("1000x560")
    ventanaRegistro.configure(bg=FONDO)
    ventanaRegistro.protocol("WM_DELETE_WINDOW", cerrar_registro)

    # --- Filtros ---
    filtros = Frame(ventanaRegistro, bg=FONDO)
    filtros.pack(fill=X, padx=20, pady=(15, 5))
    Label(filtros, text="Desde", bg=FONDO, fg=TEXTO2, font=("Helvetica", 12)).pack(side=LEFT, padx=(0, 6))
    entradaDesde = Entry(filtros, width=17, bg=FONDO, fg="white", font=("Helvetica", 12), highlightthickness=1,
                         highlightbackground=BORDE, insertbackground="white")
    entradaDesde.pack(side=LEFT)
    Label(filtros, text="Hasta", bg=FONDO, fg=TEXTO2, font=("Helvetica", 12)).pack(side=LEFT, padx=(15, 6))
    entradaHasta = Entry(filtros, width=17, bg=FONDO, fg="white", font=("Helvetica", 12), highlightthickness=1,
                         highlightbackground=BORDE, insertbackground="white")
    entradaHasta.pack(side=LEFT)
    entradaDesde.bind("<Return>", FiltrarClick)         # Enter en una casilla de fecha = filtrar
    entradaHasta.bind("<Return>", FiltrarClick)
    Label(filtros, text="(AAAA-MM-DD  o  AAAA-MM-DD HH:MM)", bg=FONDO, fg=TEXTO2,
          font=("Helvetica", 10)).pack(side=LEFT, padx=(10, 0))

    # --- Tipos de evento ---
    tipos = Frame(ventanaRegistro, bg=FONDO)
    tipos.pack(fill=X, padx=20, pady=5)
    Label(tipos, text="Tipo", bg=FONDO, fg=TEXTO2, font=("Helvetica", 12)).pack(side=LEFT, padx=(0, 10))
    varComando = BooleanVar(value=True)
    varAlarma = BooleanVar(value=True)
    varObservacion = BooleanVar(value=True)
    for texto, variable, color in ((TIPO_COMANDO + "s", varComando, C_REANUDAR),
                                   (TIPO_ALARMA + "s", varAlarma, C_ALARMA),
                                   (TIPO_OBSERVACION + "es", varObservacion, C_CERCA)):
        Checkbutton(tipos, text=texto, variable=variable, command=refrescar_registro, bg=FONDO, fg=color,
                    selectcolor=FONDO, activebackground=FONDO, activeforeground=color,
                    font=("Helvetica", 12, "bold")).pack(side=LEFT, padx=8)

    # --- Botones: FILTRAR, HOY, TODOS ---
    for texto, funcion, color in (("FILTRAR", FiltrarClick, C_APLICAR), ("HOY", HoyClick, C_REANUDAR),
                                  ("QUITAR FILTROS", LimpiarFiltrosClick, C_PARAR)):
        borde = Frame(tipos, bg=color, padx=2, pady=2)
        borde.pack(side=LEFT, padx=(15, 0))
        boton = Label(borde, text=texto, bg=FONDO, fg=color, font=("Helvetica", 11, "bold"),
                      padx=10, pady=3, cursor="hand2")
        boton.pack()
        boton.bind("<Button-1>", funcion)

    mensajeRegistro = Label(ventanaRegistro, text="", bg=FONDO, fg=TEXTO2, font=("Helvetica", 11), anchor="w")
    mensajeRegistro.pack(fill=X, padx=20, pady=(5, 0))

    # --- Tabla de eventos ---
    estilo = ttk.Style(ventanaRegistro)
    estilo.theme_use("clam")                            # tema que permite cambiar los colores
    estilo.configure("Registro.Treeview", background=FONDO, fieldbackground=FONDO, foreground="white",
                     rowheight=24, bordercolor=BORDE, font=("Helvetica", 11))
    estilo.configure("Registro.Treeview.Heading", background=BORDE, foreground="white",
                     font=("Helvetica", 11, "bold"), relief="flat")
    estilo.map("Registro.Treeview", background=[("selected", BORDE)])
    estilo.configure("Vertical.TScrollbar", background=BORDE, troughcolor=FONDO, bordercolor=FONDO, arrowcolor="white")
    zonaTabla = Frame(ventanaRegistro, bg=FONDO)
    zonaTabla.pack(fill=BOTH, expand=True, padx=20, pady=(5, 15))
    arbol = ttk.Treeview(zonaTabla, columns=("fecha", "tipo", "descripcion"), show="headings", style="Registro.Treeview")
    arbol.heading("fecha", text="Día / hora")
    arbol.heading("tipo", text="Tipo")
    arbol.heading("descripcion", text="Descripción")
    arbol.column("fecha", width=160, stretch=False)
    arbol.column("tipo", width=110, stretch=False)
    arbol.column("descripcion", width=650, stretch=True)
    arbol.tag_configure(TIPO_COMANDO, foreground=C_REANUDAR)         # cada tipo con su color
    arbol.tag_configure(TIPO_ALARMA, foreground=C_ALARMA)
    arbol.tag_configure(TIPO_OBSERVACION, foreground=C_CERCA)
    barra = ttk.Scrollbar(zonaTabla, orient="vertical", command=arbol.yview)
    arbol.configure(yscrollcommand=barra.set)
    barra.pack(side=RIGHT, fill=Y)
    arbol.pack(side=LEFT, fill=BOTH, expand=True)
    refrescar_registro()


# --- PARAR AL ARRANCAR: el satélite puede seguir en marcha de la vez anterior, se le manda parar ---
#     sin parámetros; no devuelve nada
def parar_al_arrancar():
    enviar("3:")                                       # parar T/H
    enviar("6:")                                       # parar radar
    enviar("10:")                                      # parar posición
    registrar_evento(TIPO_COMANDO, "Arranque: parar T/H (3:), radar (6:) y posición (10:)")


# --- CERRAR: cierra el puerto y la ventana ---
#     sin parámetros; no devuelve nada
def cerrar():
    global cerrando
    cerrando = True             # avisa al hilo de recepción antes de cerrar el puerto
    time.sleep(1.1)             # le da tiempo a terminar su readline (espera como mucho 1 s)
    ser.close()
    window.destroy()


# ---------- Ventana ----------
window = Tk()
window.title("Estación de Tierra")
window.geometry("1400x960")                 # sitio para la fila de observaciones
window.configure(bg=FONDO)

# Columnas y filas
window.columnconfigure(0, weight=1, uniform="col")
window.columnconfigure(1, weight=1, uniform="col")
window.columnconfigure(2, weight=1, uniform="col")
window.rowconfigure(5, weight=1)

# ---------- Estrellas ----------
fondo = Canvas(window, bg=FONDO, highlightthickness=0)
fondo.place(x=0, y=0, relwidth=1, relheight=1)
for _ in range(150):
    x = random.randint(0, 1600)
    y = random.randint(0, 1000)
    fondo.create_oval(x, y, x + 2, y + 2, fill="white", outline="")

# ---------- Fila 0: título ----------
Label(window, text="ESTACIÓN DE TIERRA", bg=FONDO, fg="white",
      font=("Helvetica", 24, "bold")).grid(row=0, column=0, columnspan=3, pady=(20, 0))

# ---------- Fila 1: estado (ALARMAS de conexión y de sensor) ----------
cajaEstado = Frame(window, bg=FONDO)                    
cajaEstado.grid(row=1, column=0, columnspan=3, pady=(0, 10))
estado = Label(cajaEstado, text="●  Sin datos (pulse INICIAR)", bg=FONDO, fg=TEXTO2, font=("Helvetica", 13))
estado.pack(side=LEFT, padx=12)
estadoSensor = Label(cajaEstado, text="●  Sensor T/H: --", bg=FONDO, fg=TEXTO2, font=("Helvetica", 13))
estadoSensor.pack(side=LEFT, padx=12)
estadoMedia = Label(cajaEstado, text="●  Temp. media: --", bg=FONDO, fg=TEXTO2, font=("Helvetica", 13))   # alarma de la temperatura media
estadoMedia.pack(side=LEFT, padx=12)
estadoRadar = Label(cajaEstado, text="●  Radar: --", bg=FONDO, fg=TEXTO2, font=("Helvetica", 13))   # fallo sensores distancia
estadoRadar.pack(side=LEFT, padx=12)

# ---------- Fila 2: línea separadora ----------
Frame(window, bg=BORDE, height=1).grid(row=2, column=0, columnspan=3, sticky="ew", padx=40)

# ---------- Fila 3: números ----------
# Temperatura (columna 0)
cajaTemp = Frame(window, bg=FONDO)
cajaTemp.grid(row=3, column=0, pady=15)
Label(cajaTemp, text="TEMPERATURA", bg=FONDO, fg=TEXTO2, font=("Helvetica", 11, "bold")).pack()
valorTemp = Label(cajaTemp, text="--", bg=FONDO, fg=C_TEMP, font=("Helvetica", 34, "bold"))
valorTemp.pack()

# Humedad (columna 1)
cajaHum = Frame(window, bg=FONDO)
cajaHum.grid(row=3, column=1, pady=15)
Label(cajaHum, text="HUMEDAD", bg=FONDO, fg=TEXTO2, font=("Helvetica", 11, "bold")).pack()
valorHum = Label(cajaHum, text="--", bg=FONDO, fg=C_HUM, font=("Helvetica", 34, "bold"))
valorHum.pack()

# Objeto más cercano (columna 2)
cajaCerca = Frame(window, bg=FONDO)
cajaCerca.grid(row=3, column=2, pady=15)
Label(cajaCerca, text="MÁS CERCANO", bg=FONDO, fg=TEXTO2, font=("Helvetica", 11, "bold")).pack()
valorCerca = Label(cajaCerca, text="--", bg=FONDO, fg=C_CERCA, font=("Helvetica", 34, "bold"))
valorCerca.pack()
valorCercaAngulo = Label(cajaCerca, text="", bg=FONDO, fg=TEXTO2, font=("Helvetica", 11))   
valorCercaAngulo.pack()

# Líneas verticales entre los números
Frame(window, bg=BORDE, width=1).grid(row=3, column=1, sticky="nsw", pady=15)
Frame(window, bg=BORDE, width=1).grid(row=3, column=2, sticky="nsw", pady=15)

# ---------- Fila 4: línea separadora ----------
Frame(window, bg=BORDE, height=1).grid(row=4, column=0, columnspan=3, sticky="ew", padx=40)

# ---------- Fila 5: gráfica y radar ----------
zonaGraficas = Frame(window, bg=FONDO)
zonaGraficas.grid(row=5, column=0, columnspan=3, sticky="nsew", padx=40, pady=10)

# --- Gráfica de temperatura y humedad ---
fig = Figure(figsize=(4, 3), facecolor=FONDO)

estrellas = fig.add_axes([0, 0, 1, 1])        # Estrellas detrás de la gráfica
estrellas.axis("off")
estrellas.scatter([random.random() for _ in range(35)], [random.random() for _ in range(35)], s=2, color="white")

# Eje de la temperatura (izquierda)
ax = fig.add_subplot(111, facecolor="none", frame_on=False, xlim=(0, 100), ylim=(15, 35))   #  más margen para ver el límite
ax.grid(axis="y", color=BORDE)
ax.tick_params(colors=TEXTO2, length=0)
ax.set_ylabel("Temperatura (°C)", color=C_TEMP)                              # eje izquierdo
ax.set_xlabel("Nº de muestra", color=TEXTO2)
lineaTemp, = ax.plot([], [], color=C_TEMP, linewidth=2, label="Temperatura")
lineaMedia, = ax.plot([], [], color=C_MEDIA, linewidth=2, label="Media 10 últimas")      # media de los 10 últimos
lineaLimite, = ax.plot([], [], color=C_ALARMA, linestyle="--", linewidth=1, label="Límite")  # línea del límite

# Eje de la humedad (derecha)
ax2 = ax.twinx()
ax2.set_frame_on(False)
ax2.set_ylim(0, 100)
ax2.tick_params(colors=TEXTO2, length=0)
ax2.set_ylabel("Humedad (%)", color=C_HUM)                                    # eje derecho
lineaHum, = ax2.plot([], [], color=C_HUM, linewidth=2, label="Humedad")

# Leyenda con las 4 líneas, FUERA de la gráfica (encima), en una sola fila para no tapar datos.
# bbox_to_anchor=(0.5, 1.0) = punto de anclaje: centro horizontal (0.5) del borde de arriba (1.0)
# loc="lower center"       = la leyenda se apoya en ese punto por su centro de abajo
ax2.legend(handles=[lineaTemp, lineaMedia, lineaLimite, lineaHum], loc="lower center",
           bbox_to_anchor=(0.5, 1.0), ncol=4, fontsize=7, frameon=False, labelcolor=TEXTO2)
fig.subplots_adjust(left=0.16, right=0.84, bottom=0.17, top=0.88)   # márgenes: títulos de ejes y leyenda

# Meter la gráfica en la ventana
canvas = FigureCanvasTkAgg(fig, master=zonaGraficas)
canvas.get_tk_widget().configure(bg=FONDO, highlightthickness=0)
canvas.get_tk_widget().pack(side=LEFT, fill=BOTH, expand=True)

# Línea vertical entre la gráfica y el radar
Frame(zonaGraficas, bg=BORDE, width=1).pack(side=LEFT, fill=Y, padx=10)

# --- Radar (mitad derecha) ---
figRadar = Figure(figsize=(4, 3), facecolor=FONDO)            # Figura con el mismo azul que la ventana

# Capa de estrellas detrás del radar
estrellasR = figRadar.add_axes([0, 0, 1, 1])  # Ocupa toda la figura
estrellasR.axis("off")                        # Sin ejes ni números
estrellasR.scatter([random.random() for _ in range(30)],
                   [random.random() for _ in range(30)], s=2, color="white")   # 30 estrellas al azar

# Gráfica circular (polar)
axRadar = figRadar.add_subplot(111, projection="polar", facecolor="none")   # Círculo sin fondo
axRadar.set_ylim(0, 100)
axRadar.set_yticks([25, 50, 75, 100])
axRadar.grid(color=C_RADAR, alpha=0.3)
axRadar.spines["polar"].set_color(C_RADAR)
axRadar.tick_params(colors=TEXTO2)
axRadar.set_title("Radar (anillos en cm)", color=TEXTO2, fontsize=10)      # qué miden los anillos
barrido, = axRadar.plot([], [], color=C_RADAR, linewidth=2)                 # línea que gira con el servo
puntosRadar, = axRadar.plot([], [], 'o', color=C_CERCA, markersize=6)      

# Meter el radar en la ventana
canvasRadar = FigureCanvasTkAgg(figRadar, master=zonaGraficas)
canvasRadar.get_tk_widget().configure(bg=FONDO, highlightthickness=0)
canvasRadar.get_tk_widget().pack(side=LEFT, fill=BOTH, expand=True)

# Línea vertical entre el radar y la órbita
Frame(zonaGraficas, bg=BORDE, width=1).pack(side=LEFT, fill=Y, padx=10)

# --- Órbita del satélite (vista desde el polo norte) ---
figOrbita = Figure(figsize=(4, 3), facecolor=FONDO)
axOrbita = figOrbita.add_subplot(111, facecolor="none")
axOrbita.set_xlim(-8000, 8000)                   # la órbita tiene radio 6771 km: cabe con margen
axOrbita.set_ylim(-8000, 8000)
axOrbita.set_aspect("equal")                     # proporción 1:1 para que la órbita salga redonda
axOrbita.set_title("Órbita (vista desde el polo norte)", color=TEXTO2, fontsize=10)
axOrbita.set_xlabel("X (km)", color=TEXTO2)
axOrbita.set_ylabel("Y (km)", color=TEXTO2)
axOrbita.tick_params(colors=TEXTO2)
axOrbita.grid(color=BORDE)
for lado in axOrbita.spines.values():            # bordes del recuadro
    lado.set_color(BORDE)
axOrbita.add_patch(Circle((0, 0), 6371, color="orange", fill=False, label="Tierra"))   # superficie de la Tierra
lineaOrbita, = axOrbita.plot([], [], color=C_HUM, linewidth=1, label="Órbita")           # trayectoria del satélite
puntoSatelite, = axOrbita.plot([], [], 'o', color=C_ALARMA, markersize=7, label="Satélite ahora")   # último punto
# Leyenda FUERA de la gráfica, debajo del título del eje X, en una fila
axOrbita.legend(loc="upper center", bbox_to_anchor=(0.5, -0.32), ncol=3, fontsize=7,
                frameon=False, labelcolor=TEXTO2)
figOrbita.subplots_adjust(top=0.88, bottom=0.33)   # sitio para el título (arriba) y la leyenda (abajo)

# Meter la órbita en la ventana
canvasOrbita = FigureCanvasTkAgg(figOrbita, master=zonaGraficas)
canvasOrbita.get_tk_widget().configure(bg=FONDO, highlightthickness=0)
canvasOrbita.get_tk_widget().pack(side=LEFT, fill=BOTH, expand=True)

# ---------- Fila 6: línea separadora ----------
Frame(window, bg=BORDE, height=1).grid(row=6, column=0, columnspan=3, sticky="ew", padx=40)

# ---------- Fila 7: controles ----------
SEP_BOTON = 10     # espacio a cada lado de un botón (px): entre dos botones quedan 20
SEP_FILA = 16      # espacio entre una fila de controles y la de encima (px)
# --- Temperatura / humedad (columna 0) ---
cajaControlTH = Frame(window, bg=FONDO)
cajaControlTH.grid(row=7, column=0, pady=20, sticky="e")
Label(cajaControlTH, text="TEMPERATURA / HUMEDAD", bg=FONDO, fg=TEXTO2,
      font=("Helvetica", 11, "bold")).pack(pady=(0, 10))

# Fila de botones
botonesTH = Frame(cajaControlTH, bg=FONDO)
botonesTH.pack()
bordePararTH = Frame(botonesTH, bg=C_PARAR, padx=2, pady=2)
bordePararTH.pack(side=LEFT, padx=SEP_BOTON)
botonPararTH = Label(bordePararTH, text="PARAR T/H", bg=FONDO, fg=C_PARAR, font=("Helvetica", 13, "bold"),
                     padx=15, pady=8, cursor="hand2")
botonPararTH.pack()
botonPararTH.bind("<Button-1>", PararTHClick)                 
bordeReanudarTH = Frame(botonesTH, bg=C_REANUDAR, padx=2, pady=2)
bordeReanudarTH.pack(side=LEFT, padx=SEP_BOTON)
botonReanudarTH = Label(bordeReanudarTH, text="REANUDAR T/H", bg=FONDO, fg=C_REANUDAR, font=("Helvetica", 13, "bold"),
                        padx=15, pady=8, cursor="hand2")
botonReanudarTH.pack()
botonReanudarTH.bind("<Button-1>", ReanudarTHClick)           

# Fila de periodo
periodoTH = Frame(cajaControlTH, bg=FONDO)
periodoTH.pack(pady=(SEP_FILA, 0))
Label(periodoTH, text="Periodo (1-60 s)", bg=FONDO, fg=TEXTO2, font=("Helvetica", 13)).pack(side=LEFT, padx=(0, 10))
entradaTemp = Entry(periodoTH, width=6, justify=CENTER, bg=FONDO, fg="white", font=("Helvetica", 14),
                    highlightthickness=1, highlightbackground=BORDE, insertbackground="white")
entradaTemp.insert(0, "3")                         # valor inicial: el del satélite
entradaTemp.pack(side=LEFT)

# Fila del límite de la temperatura media 
filaLimite = Frame(cajaControlTH, bg=FONDO)
filaLimite.pack(pady=(SEP_FILA, 0))
Label(filaLimite, text="Límite media (°C)", bg=FONDO, fg=TEXTO2, font=("Helvetica", 13)).pack(side=LEFT, padx=(0, 10))
entradaLimite = Entry(filaLimite, width=6, justify=CENTER, bg=FONDO, fg="white", font=("Helvetica", 14),
                      highlightthickness=1, highlightbackground=BORDE, insertbackground="white")
entradaLimite.insert(0, "28")
entradaLimite.pack(side=LEFT)
bordeFijar = Frame(filaLimite, bg=C_APLICAR, padx=2, pady=2)
bordeFijar.pack(side=LEFT, padx=(2 * SEP_BOTON, 0))
botonFijar = Label(bordeFijar, text="FIJAR", bg=FONDO, fg=C_APLICAR, font=("Helvetica", 11, "bold"),
                   padx=10, pady=3, cursor="hand2")
botonFijar.pack()
botonFijar.bind("<Button-1>", FijarLimiteClick)

# Fila para elegir dónde se calcula la media 
filaMedia = Frame(cajaControlTH, bg=FONDO)
filaMedia.pack(pady=(SEP_FILA, 0))
Label(filaMedia, text="Media en", bg=FONDO, fg=TEXTO2, font=("Helvetica", 13)).pack(side=LEFT, padx=(0, 10))
bordeMediaTierra = Frame(filaMedia, bg=C_APLICAR, padx=2, pady=2)
bordeMediaTierra.pack(side=LEFT)
botonMediaTierra = Label(bordeMediaTierra, text="TIERRA", font=("Helvetica", 11, "bold"),
                         padx=8, pady=3, cursor="hand2")
botonMediaTierra.pack()
botonMediaTierra.bind("<Button-1>", MediaTierraClick)
bordeMediaSatelite = Frame(filaMedia, bg=C_APLICAR, padx=2, pady=2)
bordeMediaSatelite.pack(side=LEFT, padx=(2 * SEP_BOTON, 0))
botonMediaSatelite = Label(bordeMediaSatelite, text="SATÉLITE", font=("Helvetica", 11, "bold"),
                           padx=8, pady=3, cursor="hand2")
botonMediaSatelite.pack()
botonMediaSatelite.bind("<Button-1>", MediaSateliteClick)
marcarModoMedia()                                  # al empezar, resalta TIERRA

# --- INICIAR, APLICAR y mensajes (columna 1) ---
cajaCentro = Frame(window, bg=FONDO)
cajaCentro.grid(row=7, column=1, pady=20)
haloIniciar = Frame(cajaCentro, bg="#3B4E6B", padx=4, pady=4)
haloIniciar.pack(pady=(0, 15))
botonIniciar = Label(haloIniciar, text="▶  INICIAR", bg=C_INICIAR, fg=FONDO, font=("Helvetica", 20, "bold"),
                     padx=35, pady=12, cursor="hand2")
botonIniciar.pack()
botonIniciar.bind("<Button-1>", IniciarClick)                 
bordeAplicar = Frame(cajaCentro, bg=C_APLICAR, padx=2, pady=2)
bordeAplicar.pack()
botonAplicar = Label(bordeAplicar, text="APLICAR PERIODOS", bg=FONDO, fg=C_APLICAR, font=("Helvetica", 13, "bold"),
                     padx=15, pady=8, cursor="hand2")
botonAplicar.pack()
botonAplicar.bind("<Button-1>", AplicarClick)   

# Controles de la posición
Label(cajaCentro, text="POSICIÓN", bg=FONDO, fg=TEXTO2,
      font=("Helvetica", 11, "bold")).pack(pady=(SEP_FILA + 8, 8))
filaPosicion = Frame(cajaCentro, bg=FONDO)
filaPosicion.pack()
bordePararP = Frame(filaPosicion, bg=C_PARAR, padx=2, pady=2)
bordePararP.pack(side=LEFT, padx=SEP_BOTON)
botonPararP = Label(bordePararP, text="PARAR", bg=FONDO, fg=C_PARAR, font=("Helvetica", 11, "bold"),
                    padx=8, pady=3, cursor="hand2")
botonPararP.pack()
botonPararP.bind("<Button-1>", PararPosicionClick)
bordeReanudarP = Frame(filaPosicion, bg=C_REANUDAR, padx=2, pady=2)
bordeReanudarP.pack(side=LEFT, padx=SEP_BOTON)
botonReanudarP = Label(bordeReanudarP, text="REANUDAR", bg=FONDO, fg=C_REANUDAR, font=("Helvetica", 11, "bold"),
                       padx=8, pady=3, cursor="hand2")
botonReanudarP.pack()
botonReanudarP.bind("<Button-1>", ReanudarPosicionClick)
periodoP = Frame(cajaCentro, bg=FONDO)
periodoP.pack(pady=(SEP_FILA, 0))
Label(periodoP, text="Periodo (1-60 s)", bg=FONDO, fg=TEXTO2, font=("Helvetica", 13)).pack(side=LEFT, padx=(0, 10))
entradaPos = Entry(periodoP, width=4, justify=CENTER, bg=FONDO, fg="white", font=("Helvetica", 14),
                   highlightthickness=1, highlightbackground=BORDE, insertbackground="white")
entradaPos.insert(0, "1")                          # valor inicial: el del satélite
entradaPos.pack(side=LEFT) 

mensaje = Label(cajaCentro, text="", bg=FONDO, fg="white", font=("Helvetica", 11),
                wraplength=360)                               
mensaje.pack(pady=(10, 0))

# --- Radar (columna 2) ---
cajaControlR = Frame(window, bg=FONDO)
cajaControlR.grid(row=7, column=2, pady=20, sticky="w")
Label(cajaControlR, text="RADAR", bg=FONDO, fg=TEXTO2,
      font=("Helvetica", 11, "bold")).pack(pady=(0, 10))

botonesR = Frame(cajaControlR, bg=FONDO)
botonesR.pack()
bordePararR = Frame(botonesR, bg=C_PARAR, padx=2, pady=2)
bordePararR.pack(side=LEFT, padx=SEP_BOTON)
botonPararR = Label(bordePararR, text="PARAR RADAR", bg=FONDO, fg=C_PARAR, font=("Helvetica", 13, "bold"),
                    padx=15, pady=8, cursor="hand2")
botonPararR.pack()
botonPararR.bind("<Button-1>", PararRadarClick)               
bordeReanudarR = Frame(botonesR, bg=C_REANUDAR, padx=2, pady=2)
bordeReanudarR.pack(side=LEFT, padx=SEP_BOTON)
botonReanudarR = Label(bordeReanudarR, text="REANUDAR RADAR", bg=FONDO, fg=C_REANUDAR, font=("Helvetica", 13, "bold"),
                       padx=15, pady=8, cursor="hand2")
botonReanudarR.pack()
botonReanudarR.bind("<Button-1>", ReanudarRadarClick)         

periodoR = Frame(cajaControlR, bg=FONDO)
periodoR.pack(pady=(SEP_FILA, 0))
Label(periodoR, text="Periodo (15-200 ms/grado)", bg=FONDO, fg=TEXTO2, font=("Helvetica", 13)).pack(side=LEFT, padx=(0, 10))
entradaDist = Entry(periodoR, width=6, justify=CENTER, bg=FONDO, fg="white", font=("Helvetica", 14),
                    highlightthickness=1, highlightbackground=BORDE, insertbackground="white")
entradaDist.insert(0, "100")                       # valor inicial: el del satélite (ms por grado)
entradaDist.pack(side=LEFT)

# Fila de orientación fija / rastreo
filaOrientar = Frame(cajaControlR, bg=FONDO)
filaOrientar.pack(pady=(SEP_FILA, 0))
Label(filaOrientar, text="Orientar a (°)", bg=FONDO, fg=TEXTO2, font=("Helvetica", 13)).pack(side=LEFT, padx=(0, 10))
entradaOrientacion = Entry(filaOrientar, width=5, justify=CENTER, bg=FONDO, fg="white", font=("Helvetica", 14),
                           highlightthickness=1, highlightbackground=BORDE, insertbackground="white")
entradaOrientacion.insert(0, "90")
entradaOrientacion.pack(side=LEFT)
bordeOrientar = Frame(filaOrientar, bg=C_APLICAR, padx=2, pady=2)
bordeOrientar.pack(side=LEFT, padx=(2 * SEP_BOTON, 0))
botonOrientar = Label(bordeOrientar, text="ORIENTAR", bg=FONDO, fg=C_APLICAR, font=("Helvetica", 11, "bold"),
                      padx=8, pady=3, cursor="hand2")
botonOrientar.pack()
botonOrientar.bind("<Button-1>", OrientarClick)
bordeRastreo = Frame(filaOrientar, bg=C_REANUDAR, padx=2, pady=2)
bordeRastreo.pack(side=LEFT, padx=(2 * SEP_BOTON, 0))
botonRastreo = Label(bordeRastreo, text="RASTREO", bg=FONDO, fg=C_REANUDAR, font=("Helvetica", 11, "bold"),
                     padx=8, pady=3, cursor="hand2")
botonRastreo.pack()
botonRastreo.bind("<Button-1>", RastreoClick)

# ---------- Fila 8: observaciones del usuario y acceso al registro de eventos ----------
cajaObservaciones = Frame(window, bg=FONDO)
cajaObservaciones.grid(row=8, column=0, columnspan=3, pady=(0, 15))
Label(cajaObservaciones, text="OBSERVACIÓN", bg=FONDO, fg=TEXTO2,
      font=("Helvetica", 11, "bold")).pack(side=LEFT, padx=(0, 10))
entradaObservacion = Entry(cajaObservaciones, width=70, bg=FONDO, fg="white", font=("Helvetica", 13),
                           highlightthickness=1, highlightbackground=BORDE, insertbackground="white")
entradaObservacion.pack(side=LEFT)
entradaObservacion.bind("<Return>", AnadirObservacionClick)      # Enter = añadir
bordeObservar = Frame(cajaObservaciones, bg=C_APLICAR, padx=2, pady=2)
bordeObservar.pack(side=LEFT, padx=(2 * SEP_BOTON, 0))
botonObservar = Label(bordeObservar, text="AÑADIR", bg=FONDO, fg=C_APLICAR, font=("Helvetica", 11, "bold"),
                      padx=10, pady=3, cursor="hand2")
botonObservar.pack()
botonObservar.bind("<Button-1>", AnadirObservacionClick)
bordeRegistro = Frame(cajaObservaciones, bg=C_REANUDAR, padx=2, pady=2)
bordeRegistro.pack(side=LEFT, padx=(2 * SEP_BOTON, 0))
botonRegistro = Label(bordeRegistro, text="VER REGISTRO DE EVENTOS", bg=FONDO, fg=C_REANUDAR,
                      font=("Helvetica", 11, "bold"), padx=10, pady=3, cursor="hand2")
botonRegistro.pack()
botonRegistro.bind("<Button-1>", AbrirRegistroClick)

cargar_eventos()                                   # eventos guardados en sesiones anteriores
window.protocol("WM_DELETE_WINDOW", cerrar)
threadRecepcion = threading.Thread(target=recepcion, daemon=True)   # el hilo arranca ya, para leer las confirmaciones
threadRecepcion.start()
window.after(4000, parar_al_arrancar)              # 4 s: lo que tarda el Arduino de tierra en reiniciarse
dibujar()
window.mainloop()