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
#    9:             "cambio": el satélite lo envía al final de cada trama (también sirve de latido)
#
#   (NFC) Arduino de tierra -> PC (lo genera el lector NFC de tierra, no el satélite)
#    10:1:uid       se ha pasado una tarjeta: se desbloquean INICIAR y el resto de controles
#    10:2           el lector NFC no responde
#
#  Cada orden se envía una vez y se guarda en "pendientes" hasta que llega su "7:codigo".
#  Si no llega en TIEMPO_ACK s se reenvía (máximo MAX_INTENTOS intentos); después se avisa al usuario.
#
# PROTOCOLO POR TURNOS: el Arduino de tierra guarda las órdenes en una cola y solo las
#  envía al satélite en su turno (justo después de cada "cambio"). Python no cambia su forma de enviar;
#  solo espera más la confirmación, porque ahora llega en la trama siguiente del satélite.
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
#    13:             "nada, te toca" (lo envía el Arduino de tierra, no Python)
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
import numpy as np         # arrays para la esfera de la Tierra en 3D
import matplotlib.image as mpimg    # leer la foto de la Tierra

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
PANEL = "#10223A"      # Fondo de la barra lateral y de los recuadros
C_TERMINAL = "#060F1C"  # Fondo de la terminal (más oscuro que FONDO)

# ---------- Comunicación y datos ----------
device = 'COM5'
ser = serial.Serial(device, baudrate=9600, timeout=1)  # 9600 baudios, espera máx. 1 s al leer
hilo_iniciado = False       # True cuando se ha pulsado INICIAR
alarma_sensor = False       # True cuando el satélite avisa de fallo (código 3)
ultimo_mensaje = 0          # momento (en segundos) del último mensaje válido
TIMEOUT_CONEXION = 12       # segundos sin mensajes para declarar fallo de conexión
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

NFC_ESPERANDO = 0
NFC_OK = 1
NFC_FALLO = 3
estado_nfc = NFC_ESPERANDO
nfc_cambiado = False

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
TIEMPO_ACK = 5          # segundos que se espera la confirmación antes de reenviar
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
lineas_terminal = []                    # líneas que esperan a salir en la terminal: cada una es [texto, tipo]
MAX_LINEAS_TERMINAL = 200               # la terminal solo guarda las últimas 200 líneas


# --- ESCRIBIR EN TERMINAL: apunta una línea para que salga en la terminal de la interfaz ---
#     parámetros: texto (lo que se escribe), tipo ("entra", "sale" o "evento": decide el color)
#     no devuelve nada
#     se puede llamar desde el hilo de recepción: solo apunta en la lista; la ventana la escribe después
def escribir_terminal(texto, tipo):
    lineas_terminal.append([time.strftime("%H:%M:%S") + "  " + texto, tipo])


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
    escribir_terminal("[" + tipo + "] " + descripcion, "evento")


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
    global estado_nfc, nfc_cambiado
    while not cerrando:                               # al cerrar la ventana, el hilo termina
        try:
            linea = ser.readline().decode('utf-8').rstrip()   # espera como mucho 1 s
            if linea == "":                                   # no ha llegado nada en 1 s
                continue
            print(linea)
            escribir_terminal("← " + linea, "entra")           # mensaje del satélite
            partes = linea.split(':')                         
            codigo = int(partes[0])                           # el primer trozo es el código
            if not hilo_iniciado and codigo != 7 and codigo != 10:
                continue                                      # antes de INICIAR solo interesan las
                                                              # confirmaciones (7) y el lector NFC (10)
            if codigo != 10:
                ultimo_mensaje = time.time()                  # mensaje válido: la conexión funciona
            if codigo == 10:
                resultado = int(partes[1])
                if resultado == 1:
                    estado_nfc = NFC_OK
                    registrar_evento(TIPO_COMANDO, "Acceso NFC concedido (tarjeta " + partes[2] + ")")
                elif resultado == 2:
                    estado_nfc = NFC_FALLO
                    registrar_evento(TIPO_ALARMA, "El lector NFC no responde: no se puede iniciar el sistema")
                nfc_cambiado = True
            elif codigo == 1:                                   # datos T/H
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
                x = float(partes[1])                          # el satélite ya la manda en km
                y = float(partes[2])
                z = float(partes[3])
                posiciones.append([x, y, z])                  # el punto entero de una vez                    # el punto entero de una vez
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


# --- ÓRBITA PREVISTA: círculo de la órbita en la que está ahora el satélite ---
#     parámetros: punto -> última posición [x, y, z] (km); anterior -> la de antes (para saber si sube o baja)
#     devuelve: tres listas (xs, ys, zs) con los puntos del círculo
R_ORBITA = 6771                                   # radio de la órbita (km): 6371 + 400
INCLINACION = math.radians(41.3)                  # misma inclinación que el satélite (latitud de Castelldefels)
def orbita_prevista(punto, anterior):
    # 1) ¿en qué punto de la vuelta está? (el ángulo "a" de simulate_orbit)
    s = punto[2] / (R_ORBITA * math.sin(INCLINACION))    # sin(a), sacado de z = R·sin(a)·sin(i)
    if s > 1:                                            # por el redondeo a km puede pasarse un poco
        s = 1
    if s < -1:
        s = -1
    c = math.sqrt(1 - s * s)                             # cos(a), de momento positivo
    if punto[2] < anterior[2]:                           # z baja: está en la mitad de la vuelta con cos(a) < 0
        c = -c
    a = math.atan2(s, c)                                 # el ángulo a partir de su seno y su coseno
    # 2) ¿cuánto ha girado la órbita? (el theta del satélite)
    x0 = R_ORBITA * math.cos(a)                          # dónde estaría sin girar
    y0 = R_ORBITA * math.sin(a) * math.cos(INCLINACION)
    giro = math.atan2(punto[1], punto[0]) - math.atan2(y0, x0)   # diferencia de longitud = giro
    # 3) el círculo de siempre, girado ese ángulo (como x_ecef / y_ecef en el satélite)
    xs = []
    ys = []
    zs = []
    for grado in range(0, 361, 5):
        a = math.radians(grado)
        x = R_ORBITA * math.cos(a)
        y = R_ORBITA * math.sin(a) * math.cos(INCLINACION)
        xs.append(x * math.cos(giro) - y * math.sin(giro))
        ys.append(x * math.sin(giro) + y * math.cos(giro))
        zs.append(R_ORBITA * math.sin(a) * math.sin(INCLINACION))
    return xs, ys, zs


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
        puntoMedia.config(fg=C_ALARMA)                                       # rojo
        estadoMedia.config(text="Temp. media: ALARMA" + donde)
    elif aviso_media:                                                        # el satélite no manda la media
        puntoMedia.config(fg=C_MEDIA)                                        # amarillo: aviso
        estadoMedia.config(text="Temp. media: sin datos" + donde)
    elif hilo_iniciado:
        puntoMedia.config(fg=C_RADAR)                                        # verde
        estadoMedia.config(text="Temp. media" + donde)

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
        puntoSensor.config(fg=C_ALARMA)                                 # rojo
        estadoSensor.config(text="Sensor T/H: FALLO")
    else:
        if n > 0:
            valorTemp.config(text=str(temperaturas[n - 1]) + " °C", fg=C_TEMP)   # último valor
            valorHum.config(text=str(humedades[n - 1]) + " %", fg=C_HUM)
        if hilo_iniciado:
            puntoSensor.config(fg=C_RADAR)                              # verde
            estadoSensor.config(text="Sensor T/H")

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
    # abanico de 20º alrededor de la línea, uno por sensor
    zona1 = [[a, 0]]                                  # empieza en el centro
    zona2 = [[a + math.pi, 0]]
    for k in range(11):                               # arco de a-10º a a+10º, cada 2º
        desvio = math.radians(-10 + k * 2)
        zona1.append([a + desvio, 100])
        zona2.append([a + math.pi + desvio, 100])
    abanico1.set_xy(zona1)
    abanico2.set_xy(zona2)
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
    if fallo1 and fallo2:                                                       # fallan los dos
        puntoRadar.config(fg=C_ALARMA)
        estadoRadar.config(text="Radar: FALLO 1 y 2")
    elif fallo1:                                                                # falla el primero solo
        puntoRadar.config(fg=C_ALARMA)
        estadoRadar.config(text="Radar: FALLO 1")
    elif fallo2:                                                                # falla el segundo solo
        puntoRadar.config(fg=C_ALARMA)
        estadoRadar.config(text="Radar: FALLO 2")
    elif hilo_iniciado:                                                         # no fallan
        puntoRadar.config(fg=C_RADAR)
        estadoRadar.config(text="Radar")

    # --- Órbita del satélite ---
    puntos = posiciones[:]                            # copia: el hilo de recepción puede cambiar la lista
    xs = []
    ys = []
    zs = []
    for punto in puntos:                              # separa las X, las Y y las Z para matplotlib
        xs.append(punto[0])
        ys.append(punto[1])
        zs.append(punto[2])
    lineaOrbita.set_data_3d(xs, ys, zs)               # trayectoria reciente
    if len(puntos) >= 2:                              # hacen falta dos puntos para saber si sube o baja
        cx, cy, cz = orbita_prevista(puntos[-1], puntos[-2])
        lineaPrevista.set_data_3d(cx, cy, cz)
    else:
        lineaPrevista.set_data_3d([], [], [])         # sin datos: sin línea
    if len(puntos) > 0:
        puntoSatelite.set_data_3d([xs[-1]], [ys[-1]], [zs[-1]])   # último punto
    else:
        puntoSatelite.set_data_3d([], [], [])         # lista vacía (recién reanudado): sin punto
    canvasOrbita.draw_idle()                          # vuelve a dibujar la órbita

    # --- ALARMA DE CONEXIÓN Y MENSAJES CORRUPTOS ---
    if hilo_iniciado:                                 # solo se vigila tras pulsar INICIAR
        if time.time() - ultimo_mensaje > TIMEOUT_CONEXION:
            if not fallo_conexion:                    # primer instante del fallo: se registra una sola vez
                fallo_conexion = True
                registrar_evento(TIPO_ALARMA, "Fallo de conexión: no llegan mensajes del satélite desde hace más de "
                                 + str(TIMEOUT_CONEXION) + " s")
            puntoConexion.config(fg=C_ALARMA)         # rojo: no llega nada
            estado.config(text="Conexión: FALLO")
        else:
            if fallo_conexion:                        # vuelven los mensajes
                fallo_conexion = False
                registrar_evento(TIPO_ALARMA, "Conexión con el satélite recuperada")
            if time.time() - ultimo_corrupto < 2:     # ha llegado un mensaje corrupto hace menos de 2 s
                puntoConexion.config(fg=C_MEDIA)      # amarillo: llega, pero estropeado
                estado.config(text="Conexión: mensaje corrupto")
            else:
                puntoConexion.config(fg=C_RADAR)      # verde: todo bien
                estado.config(text="Conexión")

    if eventos_nuevos and ventanaRegistro is not None:   # hay eventos nuevos y el registro está abierto: se actualiza
        refrescar_registro()

    window.after(500, dibujar)


# --- ESCRIBIR: manda una orden por el puerto serie (una sola vez) ---
#     parámetro: mensaje -> orden con el formato "codigo:dato"
#     no devuelve nada
def escribir(mensaje):
    ser.write((mensaje + '\n').encode('utf-8'))
    escribir_terminal("→ " + mensaje, "sale")           # orden hacia el satélite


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


def hay_acceso():
    if estado_nfc == NFC_OK:
        return True
    if estado_nfc == NFC_FALLO:
        mensaje.config(text=" El lector NFC no responde:", fg=C_ALARMA)
    else:
        mensaje.config(text=" Pasa una tarjeta por el lector NFC", fg=C_ALARMA)
    return False


def vigilar_nfc():
    global nfc_cambiado
    if nfc_cambiado:
        nfc_cambiado = False
        if estado_nfc == NFC_OK:
            botonIniciar.config(text=" INICIAR", bg=C_RADAR)
            estadoBloqueo.config(text="ACCESO CONCEDIDO", fg=C_RADAR)
            textoBloqueo.config(text="Abriendo el panel de control...", fg="white")
            window.after(1500, bloqueo.destroy)
            mensaje.config(text="Acceso concedido: ya puedes pulsar INICIAR", fg=C_RADAR)
            parar_al_arrancar()          # ahora sí llegan (el Arduino de tierra ya está autorizado)
        elif estado_nfc == NFC_FALLO:
            botonIniciar.config(text="⚠  LECTOR NFC", bg=C_ALARMA)
            textoBloqueo.config(text="El lector NFC no responde:", fg=C_ALARMA)
            mensaje.config(text="⚠ El lector NFC no responde: ", fg=C_ALARMA)
    window.after(300, vigilar_nfc)


# ---------- Funciones de los botones ----------
# todas reciben evento (el clic, no se usa) y no devuelven nada
def IniciarClick(evento):           # INICIAR: arranca la recepción, T/H, la posición y el radar
    global hilo_iniciado, ultimo_mensaje
    if not hay_acceso():
        return
    if not hilo_iniciado:                              # solo la primera vez
        ser.reset_input_buffer()                       # descarta lo recibido antes de INICIAR
        ultimo_mensaje = time.time()                   # empieza a contar desde ahora
        hilo_iniciado = True
    # el radar va el último: con el radar en marcha el satélite envía mucho y le cuesta oír las órdenes
    posiciones.clear()
    enviar("4:")                                       # reanudar T/H
    enviar("7:")                                       # reanudar radar
    enviar("11:")                                      # reanudar posición
    registrar_evento(TIPO_COMANDO, "INICIAR: reanudar T/H (4:), radar (7:) y posición (11:)")
    poner_interruptor(interruptorTH, True)             # los tres interruptores pasan a ON
    poner_interruptor(interruptorRadar, True)
    poner_interruptor(interruptorPos, True)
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
    if not hay_acceso():
        return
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
    if not hay_acceso():
        return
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
    if not hay_acceso():
        return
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
        botonMediaTierra.config(bg=PANEL, fg=C_APLICAR)
    else:                                                       # resalta el boton de tierra
        botonMediaTierra.config(bg=C_APLICAR, fg=FONDO)
        botonMediaSatelite.config(bg=PANEL, fg=C_APLICAR)

def MediaTierraClick(evento):        # la media la calcula tierra
    global media_en_satelite, sin_media, aviso_media
    if not hay_acceso():
        return
    media_en_satelite = False
    sin_media = 0                                       # ya no se espera ningún "4:"
    aviso_media = False
    enviar("5:0")
    registrar_evento(TIPO_COMANDO, "La media de temperatura la calcula tierra (5:0)")
    marcarModoMedia()
    mensaje.config(text="La media la calcula tierra", fg="white")

def MediaSateliteClick(evento):     # la media la calcula el satélite
    global media_en_satelite, sin_media, aviso_media
    if not hay_acceso():
        return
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


#  INTERFAZ NUEVA: se va construyendo aquí, paso a paso


# --- PONER ESTRELLAS: fondo de estrellas detrás de todo lo que haya en un marco ---
#     parámetros: padre (el marco), color (de fondo), cuantas (número de estrellas)
#     no devuelve nada
#     hay que llamarla justo después de crear el marco: lo que se crea antes queda detrás
def poner_estrellas(padre, color, cuantas):
    cielo = Canvas(padre, bg=color, highlightthickness=0)
    cielo.place(x=0, y=0, relwidth=1, relheight=1)      # ocupa todo el marco
    for _ in range(cuantas):
        x = random.randint(0, 1600)
        y = random.randint(0, 1000)
        cielo.create_oval(x, y, x + 2, y + 2, fill="white", outline="")


# ---------- Barra de mensajes (abajo, de lado a lado) ----------
# se coloca antes que la barra lateral para que ocupe todo el ancho de la ventana
barraMensajes = Frame(window, bg=FONDO, highlightthickness=1, highlightbackground=BORDE)
barraMensajes.pack(side=BOTTOM, fill=X)
mensaje = Label(barraMensajes, text="● Sistema listo", bg=FONDO, fg="white",
                font=("Helvetica", 11), anchor="w")
mensaje.pack(fill=X, padx=15, pady=6)


# ---------- Barra lateral (izquierda) ----------
lateral = Frame(window, bg=PANEL, width=260, highlightthickness=1, highlightbackground=BORDE)
lateral.pack(side=LEFT, fill=Y)                  # a la izquierda, de arriba abajo
lateral.pack_propagate(False)                    # no encoge al meterle cosas
poner_estrellas(lateral, PANEL, 40)              # estrellas detrás de la barra lateral

Label(lateral, text="ESTACIÓN\nDE TIERRA", bg=PANEL, fg="white",
       font=("Helvetica", 20, "bold")).pack(pady=(25, 20))


# --- CREAR BOTÓN: botón con borde de color, como todos los de la interfaz ---
#     parámetros: padre (dónde va), texto, color, funcion (la del clic), tam (tamaño de letra)
#     devuelve: el borde (Frame); el botón (Label) queda en borde.boton, por si hay que cambiarle el color
def crear_boton(padre, texto, color, funcion, tam=11):
    borde = Frame(padre, bg=color, padx=2, pady=2)
    boton = Label(borde, text=texto, bg=PANEL, fg=color, font=("Helvetica", tam, "bold"),
                  padx=10, pady=4, cursor="hand2")
    boton.pack()
    boton.bind("<Button-1>", funcion)
    borde.boton = boton                          # para poder llegar al botón desde el borde
    return borde


# --- CREAR INTERRUPTOR: interruptor ON/OFF que sustituye a los botones PARAR y REANUDAR ---
#     parámetros: padre (dónde va), funcionOn (la de reanudar), funcionOff (la de parar)
#     devuelve: el interruptor (Canvas), para poder cambiarlo desde fuera con poner_interruptor()
def crear_interruptor(padre, funcionOn, funcionOff):
    lienzo = Canvas(padre, width=100, height=28, bg=PANEL, highlightthickness=0, cursor="hand2")
    lienzo.encendido = False                     # empieza apagado: el satélite arranca parado
    lienzo.funcionOn = funcionOn
    lienzo.funcionOff = funcionOff
    dibujar_interruptor(lienzo)
    lienzo.bind("<Button-1>", PulsarInterruptor)
    return lienzo


# --- DIBUJAR INTERRUPTOR: pinta la barra y la bolita según esté encendido o apagado ---
#     parámetros: lienzo (el interruptor); no devuelve nada
def dibujar_interruptor(lienzo):
    lienzo.delete("all")                         # borra el dibujo anterior
    if lienzo.encendido:
        color = C_RADAR                          # verde y bolita a la derecha
        bolita = 46
        texto = "ON"
    else:
        color = BORDE                            # gris y bolita a la izquierda
        bolita = 14
        texto = "OFF"
    lienzo.create_oval(2, 2, 26, 26, fill=color, outline="")         # extremo izquierdo redondo
    lienzo.create_oval(34, 2, 58, 26, fill=color, outline="")        # extremo derecho redondo
    lienzo.create_rectangle(14, 2, 46, 26, fill=color, outline="")   # parte del medio
    lienzo.create_oval(bolita - 10, 4, bolita + 10, 24, fill="white", outline="")   # la bolita
    lienzo.create_text(68, 14, text=texto, anchor="w", fill="white", font=("Helvetica", 12, "bold"))


# --- PULSAR INTERRUPTOR: al hacer clic cambia de lado y manda la orden que toca ---
#     parámetros: evento (el clic: evento.widget es el interruptor pulsado); no devuelve nada
def PulsarInterruptor(evento):
    if not hay_acceso():
        return
    lienzo = evento.widget
    lienzo.encendido = not lienzo.encendido      # cambia de lado
    dibujar_interruptor(lienzo)
    if lienzo.encendido:
        lienzo.funcionOn(evento)                 # ON: reanudar
    else:
        lienzo.funcionOff(evento)                # OFF: parar


# --- PONER INTERRUPTOR: lo cambia sin mandar ninguna orden (por ejemplo, al pulsar INICIAR) ---
#     parámetros: lienzo (el interruptor), encendido (True o False); no devuelve nada
def poner_interruptor(lienzo, encendido):
    lienzo.encendido = encendido
    dibujar_interruptor(lienzo)


# --- Desplegable: qué controles se ven (T/H, Radar o Posición) ---
estiloDesplegable = ttk.Style()
estiloDesplegable.theme_use("clam")              # tema que deja cambiar los colores
estiloDesplegable.configure("TCombobox", fieldbackground=FONDO, background=BORDE, foreground="white")
desplegable = ttk.Combobox(lateral, values=["T/H", "Radar", "Posición"], state="readonly",
                           font=("Helvetica", 13))
desplegable.current(0)                           # empieza en T/H
desplegable.pack(fill=X, padx=20)

# --- Zona donde aparecen los controles de lo elegido ---
zonaControles = Frame(lateral, bg=PANEL)
zonaControles.pack(fill=X, padx=20, pady=15)

# controles de T/H
controlesTH = Frame(zonaControles, bg=PANEL)
filaInterruptorTH = Frame(controlesTH, bg=PANEL)
filaInterruptorTH.pack(fill=X, pady=(0, 10))
Label(filaInterruptorTH, text="Envío", bg=PANEL, fg=TEXTO2, font=("Helvetica", 12)).pack(side=LEFT)
interruptorTH = crear_interruptor(filaInterruptorTH, ReanudarTHClick, PararTHClick)
interruptorTH.pack(side=RIGHT)
filaPeriodoTH = Frame(controlesTH, bg=PANEL)
filaPeriodoTH.pack(fill=X, pady=4)
Label(filaPeriodoTH, text="Periodo (s)", bg=PANEL, fg=TEXTO2, font=("Helvetica", 12)).pack(side=LEFT)
entradaTemp = Entry(filaPeriodoTH, width=5, justify=CENTER, bg=FONDO, fg="white", font=("Helvetica", 12),
                    highlightthickness=1, highlightbackground=BORDE, insertbackground="white")
entradaTemp.insert(0, "3")                       # valor inicial: el del satélite
entradaTemp.pack(side=RIGHT)
filaLimite = Frame(controlesTH, bg=PANEL)
filaLimite.pack(fill=X, pady=4)
Label(filaLimite, text="Límite (°C)", bg=PANEL, fg=TEXTO2, font=("Helvetica", 12)).pack(side=LEFT)
crear_boton(filaLimite, "FIJAR", C_APLICAR, FijarLimiteClick, 10).pack(side=RIGHT, padx=(5, 0))
entradaLimite = Entry(filaLimite, width=5, justify=CENTER, bg=FONDO, fg="white", font=("Helvetica", 12),
                      highlightthickness=1, highlightbackground=BORDE, insertbackground="white")
entradaLimite.insert(0, "28")
entradaLimite.pack(side=RIGHT)
filaMedia = Frame(controlesTH, bg=PANEL)
filaMedia.pack(fill=X, pady=4)
Label(filaMedia, text="Media en", bg=PANEL, fg=TEXTO2, font=("Helvetica", 12)).pack(side=LEFT)
bordeMediaSatelite = crear_boton(filaMedia, "SATÉLITE", C_APLICAR, MediaSateliteClick, 10)
bordeMediaSatelite.pack(side=RIGHT, padx=(5, 0))
botonMediaSatelite = bordeMediaSatelite.boton    # marcarModoMedia() le cambia el color
bordeMediaTierra = crear_boton(filaMedia, "TIERRA", C_APLICAR, MediaTierraClick, 10)
bordeMediaTierra.pack(side=RIGHT)
botonMediaTierra = bordeMediaTierra.boton
# controles del radar
controlesRadar = Frame(zonaControles, bg=PANEL)
filaInterruptorR = Frame(controlesRadar, bg=PANEL)
filaInterruptorR.pack(fill=X, pady=(0, 10))
Label(filaInterruptorR, text="Envío", bg=PANEL, fg=TEXTO2, font=("Helvetica", 12)).pack(side=LEFT)
interruptorRadar = crear_interruptor(filaInterruptorR, ReanudarRadarClick, PararRadarClick)
interruptorRadar.pack(side=RIGHT)
filaPeriodoR = Frame(controlesRadar, bg=PANEL)
filaPeriodoR.pack(fill=X, pady=4)
Label(filaPeriodoR, text="Periodo (ms/grado)", bg=PANEL, fg=TEXTO2, font=("Helvetica", 12)).pack(side=LEFT)
entradaDist = Entry(filaPeriodoR, width=5, justify=CENTER, bg=FONDO, fg="white", font=("Helvetica", 12),
                    highlightthickness=1, highlightbackground=BORDE, insertbackground="white")
entradaDist.insert(0, "100")                     # valor inicial: el del satélite (ms por grado)
entradaDist.pack(side=RIGHT)
filaOrientar = Frame(controlesRadar, bg=PANEL)
filaOrientar.pack(fill=X, pady=4)
Label(filaOrientar, text="Orientar a (°)", bg=PANEL, fg=TEXTO2, font=("Helvetica", 12)).pack(side=LEFT)
entradaOrientacion = Entry(filaOrientar, width=5, justify=CENTER, bg=FONDO, fg="white", font=("Helvetica", 12),
                           highlightthickness=1, highlightbackground=BORDE, insertbackground="white")
entradaOrientacion.insert(0, "90")
entradaOrientacion.pack(side=RIGHT)
filaBotonesOrientar = Frame(controlesRadar, bg=PANEL)
filaBotonesOrientar.pack(pady=(10, 0))
crear_boton(filaBotonesOrientar, "ORIENTAR", C_APLICAR, OrientarClick).pack(side=LEFT, padx=5)
crear_boton(filaBotonesOrientar, "RASTREO", C_REANUDAR, RastreoClick).pack(side=LEFT, padx=5)

# controles de la posición
controlesPos = Frame(zonaControles, bg=PANEL)
filaInterruptorP = Frame(controlesPos, bg=PANEL)
filaInterruptorP.pack(fill=X, pady=(0, 10))
Label(filaInterruptorP, text="Envío", bg=PANEL, fg=TEXTO2, font=("Helvetica", 12)).pack(side=LEFT)
interruptorPos = crear_interruptor(filaInterruptorP, ReanudarPosicionClick, PararPosicionClick)
interruptorPos.pack(side=RIGHT)
filaPeriodoP = Frame(controlesPos, bg=PANEL)
filaPeriodoP.pack(fill=X, pady=4)
Label(filaPeriodoP, text="Periodo (s)", bg=PANEL, fg=TEXTO2, font=("Helvetica", 12)).pack(side=LEFT)
entradaPos = Entry(filaPeriodoP, width=5, justify=CENTER, bg=FONDO, fg="white", font=("Helvetica", 12),
                   highlightthickness=1, highlightbackground=BORDE, insertbackground="white")
entradaPos.insert(0, "1")                        # valor inicial: el del satélite
entradaPos.pack(side=RIGHT)


# --- CAMBIAR CONTROLES: enseña solo los controles de lo elegido en el desplegable ---
def CambiarControles(evento=None):
    controlesTH.pack_forget()                    # se esconden los tres...
    controlesRadar.pack_forget()
    controlesPos.pack_forget()
    elegido = desplegable.get()
    if elegido == "T/H":                         # ...y se enseña el elegido
        controlesTH.pack(fill=X)
    elif elegido == "Radar":
        controlesRadar.pack(fill=X)
    else:
        controlesPos.pack(fill=X)

desplegable.bind("<<ComboboxSelected>>", CambiarControles)
CambiarControles()                               # al empezar, los de T/H
marcarModoMedia()                                # resalta TIERRA

# --- Debajo de los controles: APLICAR, INICIAR, observaciones y registro ---
bordeAplicar = crear_boton(lateral, "APLICAR PERIODOS", C_APLICAR, AplicarClick)
bordeAplicar.pack(fill=X, padx=20, pady=(15, 0))
bordeAplicar.boton.config(bg=C_APLICAR, fg=FONDO)     # relleno amarillo y texto oscuro
botonIniciar = Label(lateral, text="PASA TARJETA", bg=BORDE, fg=FONDO, font=("Helvetica", 18, "bold"),
                     pady=10, cursor="hand2")
botonIniciar.pack(fill=X, padx=20, pady=(10, 0))
botonIniciar.bind("<Button-1>", IniciarClick)
Frame(lateral, bg=BORDE, height=1).pack(fill=X, padx=20, pady=15)   # línea separadora
Label(lateral, text="Observaciones", bg=PANEL, fg=TEXTO2, font=("Helvetica", 12),
      anchor="w").pack(fill=X, padx=20)
filaObservacion = Frame(lateral, bg=PANEL)
filaObservacion.pack(fill=X, padx=20, pady=5)
entradaObservacion = Entry(filaObservacion, bg=FONDO, fg="white", font=("Helvetica", 12),
                           highlightthickness=1, highlightbackground=BORDE, insertbackground="white")
entradaObservacion.pack(side=LEFT, fill=X, expand=True)
entradaObservacion.bind("<Return>", AnadirObservacionClick)   # Enter = añadir
crear_boton(filaObservacion, "+", C_APLICAR, AnadirObservacionClick).pack(side=LEFT, padx=(5, 0))
crear_boton(lateral, "VER REGISTRO DE EVENTOS", C_REANUDAR, AbrirRegistroClick).pack(fill=X, padx=20, pady=(5, 0))

# --- Terminal (mensajes que entran y salen, y eventos): ocupa todo lo que queda de la barra ---
Frame(lateral, bg=BORDE, height=1).pack(fill=X, padx=20, pady=15)   # línea separadora
Label(lateral, text="Terminal", bg=PANEL, fg=TEXTO2, font=("Helvetica", 12),
      anchor="w").pack(fill=X, padx=20)
terminal = Text(lateral, bg=C_TERMINAL, fg="white", font=("Menlo", 10), wrap=WORD,
                highlightthickness=1, highlightbackground=BORDE, relief="flat", padx=6, pady=4)
terminal.pack(fill=BOTH, expand=True, padx=20, pady=(5, 20))     # se estira hasta abajo
terminal.tag_configure("entra", foreground=C_RADAR)       # verde: lo que llega del satélite
terminal.tag_configure("sale", foreground=C_REANUDAR)     # azul: las órdenes que se envían
terminal.tag_configure("evento", foreground=C_MEDIA)      # amarillo: eventos y alarmas
terminal.config(state=DISABLED)                           # el usuario no puede escribir en ella

# ---------- Zona principal (derecha) ----------
principal = Frame(window, bg=FONDO)
principal.pack(side=LEFT, fill=BOTH, expand=True)   # ocupa todo lo que sobra
poner_estrellas(principal, FONDO, 150)              # estrellas detrás de la zona principal (se ven en los huecos)
principal.columnconfigure(0, weight=1, uniform="col")   # 3 columnas iguales
principal.columnconfigure(1, weight=1, uniform="col")
principal.columnconfigure(2, weight=1, uniform="col")
principal.rowconfigure(3, weight=1)                       # la fila 3 (gráficas) ocupa todo el alto que sobra

# --- Fila 0: avisos de estado ---
cajaEstado = Frame(principal, bg=FONDO)
cajaEstado.grid(row=0, column=0, columnspan=3, pady=(15, 10))


# --- CREAR ESTADO: un aviso de la fila de estado (punto de color + texto) ---
def crear_estado(texto):
    punto = Label(cajaEstado, text="●", bg=FONDO, fg=TEXTO2, font=("Helvetica", 16))   # gris: todavía sin datos
    punto.pack(side=LEFT)
    etiqueta = Label(cajaEstado, text=texto, bg=FONDO, fg="white", font=("Helvetica", 13))
    etiqueta.pack(side=LEFT, padx=(4, 25))                  # pegado a su punto, separado del siguiente
    return punto, etiqueta

puntoConexion, estado = crear_estado("Conexión")
puntoSensor, estadoSensor = crear_estado("Sensor T/H")
puntoMedia, estadoMedia = crear_estado("Temp. media")
puntoRadar, estadoRadar = crear_estado("Radar")

# --- CREAR TARJETA: recuadro con borde, título arriba y valor grande debajo ---
def crear_tarjeta(columna, titulo, color):
    tarjeta = Frame(principal, bg=FONDO)
    tarjeta.grid(row=1, column=columna, padx=10, pady=5)    # centrada y estrecha: alrededor se ven las estrellas
    Label(tarjeta, text=titulo, bg=FONDO, fg=TEXTO2, font=("Helvetica", 11, "bold")).pack(pady=(10, 0))
    valor = Label(tarjeta, text="--", bg=FONDO, fg=color, font=("Helvetica", 28, "bold"))
    valor.pack(pady=(0, 10))
    return tarjeta, valor

# --- Fila 1: tarjetas ---
tarjetaTemp, valorTemp = crear_tarjeta(0, " TEMPERATURA", C_TEMP)
tarjetaHum, valorHum = crear_tarjeta(1, " HUMEDAD", C_HUM)
tarjetaCerca, valorCerca = crear_tarjeta(2, " OBJETO MÁS CERCANO", C_CERCA)
valorCercaAngulo = Label(tarjetaCerca, text="", bg=FONDO, fg=TEXTO2, font=("Helvetica", 11))   # ángulo del objeto
valorCercaAngulo.pack(pady=(0, 8))

# líneas separadoras: verticales entre las tarjetas y horizontal debajo de ellas
Frame(principal, bg=BORDE, width=1).grid(row=1, column=1, sticky="nsw", pady=10)
Frame(principal, bg=BORDE, width=1).grid(row=1, column=2, sticky="nsw", pady=10)
Frame(principal, bg=BORDE, height=1).grid(row=2, column=0, columnspan=3, sticky="ew", padx=20)

# --- Fila 3: zona de las gráficas ---
zonaGraficas = Frame(principal, bg=FONDO)
zonaGraficas.grid(row=3, column=0, columnspan=3, sticky="nsew", padx=10, pady=10)
zonaGraficas.columnconfigure(0, weight=1, uniform="graf")  # 2 columnas iguales
zonaGraficas.columnconfigure(1, weight=1, uniform="graf")
zonaGraficas.rowconfigure(0, weight=1, uniform="filas")    # 2 filas iguales
zonaGraficas.rowconfigure(1, weight=1, uniform="filas")


# --- CREAR RECUADRO: recuadro con borde y título, donde irá una gráfica ---
def crear_recuadro(titulo, fila, columna, filas):
    recuadro = Frame(zonaGraficas, bg=FONDO)
    recuadro.grid(row=fila, column=columna, rowspan=filas, sticky="nsew", padx=5, pady=5)
    Label(recuadro, text=titulo, bg=FONDO, fg="white", font=("Helvetica", 12, "bold"),
          anchor="w").pack(fill=X, padx=10, pady=(8, 0))
    return recuadro

cajaOrbita = crear_recuadro("Órbita", 0, 0, 2)                    # izquierda, ocupa las dos filas
cajaTH = crear_recuadro("Temperatura y humedad", 0, 1, 1)         # arriba a la derecha
cajaRadar = crear_recuadro("Radar", 1, 1, 1)                  # abajo a la derecha

# líneas separadoras: vertical entre la órbita y las otras dos, horizontal entre T/H y radar
Frame(zonaGraficas, bg=BORDE, width=1).grid(row=0, column=1, rowspan=2, sticky="nsw", pady=10)
Frame(zonaGraficas, bg=BORDE, height=1).grid(row=1, column=1, sticky="new", padx=20)

# --- Gráfica de temperatura y humedad ---
fig = Figure(figsize=(4, 2.5), facecolor=FONDO)

estrellas = fig.add_axes([0, 0, 1, 1])        # capa de estrellas detrás de la gráfica
estrellas.axis("off")
estrellas.scatter([random.random() for _ in range(35)], [random.random() for _ in range(35)], s=2, color="white")

# Eje de la temperatura (izquierda)
ax = fig.add_subplot(111, facecolor="none", frame_on=False, xlim=(0, 100), ylim=(15, 35))
ax.grid(axis="y", color=BORDE)
ax.tick_params(colors=TEXTO2, length=0, labelsize=8)
ax.set_ylabel("Temperatura (°C)", color=C_TEMP, fontsize=9)
ax.set_xlabel("Nº de muestra", color=TEXTO2, fontsize=9)
lineaTemp, = ax.plot([], [], color=C_TEMP, linewidth=2, label="Temperatura")
lineaMedia, = ax.plot([], [], color=C_MEDIA, linewidth=2, label="Media 10 últimas")
lineaLimite, = ax.plot([], [], color=C_ALARMA, linestyle="--", linewidth=1, label="Límite")

# Eje de la humedad (derecha)
ax2 = ax.twinx()
ax2.set_frame_on(False)
ax2.set_ylim(0, 100)
ax2.tick_params(colors=TEXTO2, length=0, labelsize=8)
ax2.set_ylabel("Humedad (%)", color=C_HUM, fontsize=9)
lineaHum, = ax2.plot([], [], color=C_HUM, linewidth=2, label="Humedad")

# Leyenda encima de la gráfica, en una fila
ax2.legend(handles=[lineaTemp, lineaMedia, lineaLimite, lineaHum], loc="lower center",
           bbox_to_anchor=(0.5, 1.0), ncol=4, fontsize=7, frameon=False, labelcolor=TEXTO2)
fig.subplots_adjust(left=0.13, right=0.87, bottom=0.2, top=0.85)   # márgenes: títulos de ejes y leyenda

# Meter la gráfica en su recuadro
canvas = FigureCanvasTkAgg(fig, master=cajaTH)
canvas.get_tk_widget().configure(bg=FONDO, highlightthickness=0)
canvas.get_tk_widget().pack(fill=BOTH, expand=True)

# --- Radar ---
figRadar = Figure(figsize=(4, 2.5), facecolor=FONDO)

estrellasR = figRadar.add_axes([0, 0, 1, 1])  # capa de estrellas detrás del radar
estrellasR.axis("off")
estrellasR.scatter([random.random() for _ in range(30)], [random.random() for _ in range(30)], s=2, color="white")

axRadar = figRadar.add_subplot(111, projection="polar", facecolor="none")   # gráfica circular, sin fondo
axRadar.set_ylim(0, 100)                                     # de 0 a 100 cm
axRadar.set_yticks([25, 50, 75, 100])                        # anillos cada 25 cm
axRadar.grid(color=C_RADAR, alpha=0.3)
axRadar.spines["polar"].set_color(C_RADAR)
axRadar.tick_params(colors=TEXTO2, labelsize=8)
abanico1, = axRadar.fill([0, 0], [0, 0], color=C_RADAR, alpha=0.3)        # zona que mira el sensor 1
abanico2, = axRadar.fill([0, 0], [0, 0], color=C_RADAR, alpha=0.3)        # zona que mira el sensor 2
barrido, = axRadar.plot([], [], color=C_RADAR, linewidth=2)               # línea que gira con el servo
puntosRadar, = axRadar.plot([], [], 'o', color=C_ALARMA, markersize=5)    # objetos detectados
figRadar.subplots_adjust(top=0.9, bottom=0.08)

# Meter el radar en su recuadro
canvasRadar = FigureCanvasTkAgg(figRadar, master=cajaRadar)
canvasRadar.get_tk_widget().configure(bg=FONDO, highlightthickness=0)
canvasRadar.get_tk_widget().pack(fill=BOTH, expand=True)

# --- Órbita del satélite en 3D ---
figOrbita = Figure(figsize=(4, 4), facecolor=FONDO)

estrellasO = figOrbita.add_axes([0, 0, 1, 1])  # capa de estrellas detrás de la órbita
estrellasO.axis("off")
estrellasO.scatter([random.random() for _ in range(50)], [random.random() for _ in range(50)], s=2, color="white")

axOrbita = figOrbita.add_subplot(111, projection="3d", computed_zorder=False)   # el orden de dibujo lo marca zorder
axOrbita.set_facecolor("none")                   # transparente: se ven las estrellas
axOrbita.set_axis_off()                          # sin ejes ni rejilla, solo la Tierra y la órbita
axOrbita.set_xlim(-7000, 7000)                   # en km: la órbita (6771 km) cabe justa
axOrbita.set_ylim(-7000, 7000)
axOrbita.set_zlim(-7000, 7000)
axOrbita.set_box_aspect((1, 1, 1))               # proporción 1:1:1 para que la Tierra salga redonda
figOrbita.subplots_adjust(left=0, right=1, bottom=0, top=1)   # la gráfica ocupa toda la figura: Tierra más grande

# Tierra: esfera hecha con una rejilla de latitudes y longitudes, pintada con foto
RUTA_FOTO = os.path.join(os.path.dirname(os.path.abspath(__file__)), "MapOfEarth.jpg")
try:
    foto = mpimg.imread(RUTA_FOTO)
    if foto.max() > 1:                           # JPG: colores de 0 a 255; matplotlib los quiere de 0 a 1
        foto = foto / 255
except (FileNotFoundError, OSError):             # no está la foto: la Tierra sale azul
    foto = None
    print("No se encuentra " + RUTA_FOTO + ": la Tierra sale de un solo color")

tierraX = []
tierraY = []
tierraZ = []
tierraColor = []
for n_lat in range(61):                          # de polo a polo, cada 3º
    lat = -90 + n_lat * 3
    filaX = []
    filaY = []
    filaZ = []
    filaColor = []
    for n_lon in range(121):                     # la vuelta entera, cada 3º (de -180º a 180º)
        lon = -180 + n_lon * 3
        filaX.append(6371 * math.cos(math.radians(lat)) * math.cos(math.radians(lon)))
        filaY.append(6371 * math.cos(math.radians(lat)) * math.sin(math.radians(lon)))
        filaZ.append(6371 * math.sin(math.radians(lat)))
        if foto is not None:                     # el píxel de la foto que corresponde a esta latitud y longitud
            fila = int((90 - lat) / 180 * (len(foto) - 1))          # arriba de la foto = polo norte
            columna = int((lon + 180) / 360 * (len(foto[0]) - 1))   # izquierda de la foto = -180º
            filaColor.append(foto[fila][columna])
    tierraX.append(filaX)
    tierraY.append(filaY)
    tierraZ.append(filaZ)
    tierraColor.append(filaColor)

if foto is not None:
    axOrbita.plot_surface(np.array(tierraX), np.array(tierraY), np.array(tierraZ), facecolors=np.array(tierraColor),
                          rstride=1, cstride=1, linewidth=0, antialiased=False, shade=False, zorder=1)
else:
    axOrbita.plot_surface(np.array(tierraX), np.array(tierraY), np.array(tierraZ), color="#2E6FBF", linewidth=0, zorder=1)

# Órbita prevista: línea discontinua que pasa por la posición actual del satélite (la mueve dibujar())
lineaPrevista, = axOrbita.plot([], [], [], color="white", linestyle="--", linewidth=1, zorder=2)
axOrbita.plot([6400 * math.cos(math.radians(41.3)) * math.cos(math.radians(2.0))], [6400 * math.cos(math.radians(41.3)) * math.sin(math.radians(2.0))], [6400 * math.sin(math.radians(41.3))], "o", color=C_MEDIA, markersize=6, zorder=4)   # Castelldefels

lineaOrbita, = axOrbita.plot([], [], [], color=C_HUM, linewidth=2, zorder=3)     # trayectoria reciente
puntoSatelite, = axOrbita.plot([], [], [], 'o', color="#FFD93D", markersize=8, zorder=4)   # satélite ahora (encima de todo)
axOrbita.view_init(elev=20, azim=-60)            # punto de vista: un poco por encima del ecuador

# Meter la órbita en su recuadro
canvasOrbita = FigureCanvasTkAgg(figOrbita, master=cajaOrbita)
canvasOrbita.get_tk_widget().configure(bg=FONDO, highlightthickness=0)
canvasOrbita.get_tk_widget().pack(fill=BOTH, expand=True)
axOrbita.mouse_init()                            # se puede girar con el ratón

# --- ACTUALIZAR TERMINAL: pasa a la terminal las líneas apuntadas (se repite cada 0,3 s) ---
#     sin parámetros; no devuelve nada
def actualizar_terminal():
    if len(lineas_terminal) > 0:
        terminal.config(state=NORMAL)                     # se desbloquea un momento para escribir
        while len(lineas_terminal) > 0:
            texto, tipo = lineas_terminal.pop(0)
            terminal.insert(END, texto + "\n", tipo)
        total = int(terminal.index("end-1c").split(".")[0])     # cuántas líneas hay
        if total > MAX_LINEAS_TERMINAL:                   # demasiadas: se borran las más antiguas
            terminal.delete("1.0", str(total - MAX_LINEAS_TERMINAL) + ".0")
        terminal.see(END)                                 # baja hasta la última línea
        terminal.config(state=DISABLED)
    window.after(300, actualizar_terminal)

bloqueo = Frame(window, bg=FONDO)
bloqueo.place(x=0, y=0, relwidth=1, relheight=1)
poner_estrellas(bloqueo, FONDO, 300)
Label(bloqueo, text="SISTEMA SATELITAL  ·  CIENCIAS DE LA COMPUTACIÓN  ·  EETAC", bg=FONDO, fg=TEXTO2,
      font=("Helvetica", 14)).place(relx=0.5, rely=0.22, anchor="center")
Label(bloqueo, text="PANEL DE CONTROL", bg=FONDO, fg="white",
      font=("Helvetica", 56, "bold")).place(relx=0.5, rely=0.31, anchor="center")
Label(bloqueo, text="ESTACIÓN DE TIERRA", bg=FONDO, fg=C_REANUDAR,
      font=("Helvetica", 26, "bold")).place(relx=0.5, rely=0.40, anchor="center")
Frame(bloqueo, bg=BORDE, height=2, width=500).place(relx=0.5, rely=0.47, anchor="center")
estadoBloqueo = Label(bloqueo, text="ACCESO RESTRINGIDO", bg=FONDO, fg=C_ALARMA,
                      font=("Helvetica", 40, "bold"))
estadoBloqueo.place(relx=0.5, rely=0.56, anchor="center")
textoBloqueo = Label(bloqueo, text="Pasa tu tarjeta por el lector NFC", bg=FONDO, fg="white",
                     font=("Helvetica", 20))
textoBloqueo.place(relx=0.5, rely=0.64, anchor="center")
Label(bloqueo, text="GRUPO 6  ·  Ane Badiola  ·  Jan Sancho  ·  Mireia Cazorla", bg=FONDO, fg=TEXTO2,
      font=("Helvetica", 14, "bold")).place(relx=0.5, rely=0.92, anchor="center")

cargar_eventos()                                   # eventos guardados en sesiones anteriores
window.protocol("WM_DELETE_WINDOW", cerrar)
threadRecepcion = threading.Thread(target=recepcion, daemon=True)   # el hilo arranca ya, para leer las confirmaciones
threadRecepcion.start()
actualizar_terminal()                              # empieza a escribir en la terminal
vigilar_nfc()
dibujar()                                       
window.mainloop()