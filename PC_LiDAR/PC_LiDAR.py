"""
Micros_Control.py - Radar del LiDAR del autito

Recibe por UDP (puerto 5005) las tramas que el STM32 manda al ESP8266:
    AA 55 | N (uint16 LE) | N distancias uint16 LE en mm | suma de los 2N bytes (uint8)
Cada trama es una vuelta completa: la distancia i corresponde al grado i.

Muestra solo lo que está entre DIST_MIN y DIST_MAX, como un radar visto desde arriba.
"""

import socket
import time

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap

# ======================================
# CONFIGURACION
# ======================================

PUERTO = 5005           # el mismo que en el ESP8266
N_PUNTOS = 360          # LIDAR_PUNTOS en el STM
LARGO_TRAMA = 4 + 2 * N_PUNTOS + 1

DIST_MIN = 0.05         # m: descarta el propio auto (cables, placas, chasis)
DIST_MAX = 1.00         # m: alcance que se muestra

ESTELA = 4              # vueltas anteriores que quedan como "rastro" tenue
ALERTA = 0.30           # m: por debajo de esto, el obstáculo más cercano se marca en rojo

# Orientación: ajustar si el frente del LiDAR no queda arriba
GIRO_GRADOS = 0         # desfasaje: 90, 180, -90...
ESPEJAR = False         # True si la imagen sale invertida izquierda/derecha

# Calibración de distancia: se resta a todas las medidas (resultado de CALIBRAR)
OFFSET_CM = 0.0

# Modo calibración: poner el LiDAR dentro de una caja de medidas conocidas
CALIBRAR = False
CAJA_CM = (26.0, 19.0)  # medidas INTERIORES de la caja (largo, ancho), en cualquier orden
VUELTAS_CALIB = 40      # vueltas que promedia antes de calcular

SIMULAR = False         # True para ver el gráfico sin el auto (datos inventados)

# ======================================
# COLORES
# ======================================

FONDO = "#0b1015"
GRILLA = "#1f2a33"
TEXTO = "#8fa3b3"
TEXTO_FUERTE = "#e6eef5"
ROJO = "#ff4d5e"

# cerca = cálido, lejos = frío
MAPA = LinearSegmentedColormap.from_list(
    "radar", ["#ff4d5e", "#ffb347", "#3ddc97", "#2bb3ff"])

# ======================================
# RECEPCION UDP
# ======================================

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", PUERTO))
sock.setblocking(False)

buffer = bytearray()
bytes_total = 0


def leer_udp():
    """Agrega al buffer todo lo que llegó desde la última vez."""
    global bytes_total
    while True:
        try:
            datos, _ = sock.recvfrom(2048)
        except BlockingIOError:
            return
        except ConnectionResetError:          # aviso espurio de Windows en UDP
            continue
        buffer.extend(datos)
        bytes_total += len(datos)


def extraer_vuelta():
    """Busca tramas completas en el buffer y devuelve la última válida (o None)."""
    global buffer
    ultima = None

    while True:
        i = buffer.find(b"\xAA\x55")
        if i < 0:
            buffer = buffer[-1:]
            break
        if len(buffer) - i < LARGO_TRAMA:
            buffer = buffer[i:]
            break

        trama = buffer[i:i + LARGO_TRAMA]
        n = trama[2] | (trama[3] << 8)
        datos = trama[4:4 + 2 * N_PUNTOS]

        if n == N_PUNTOS and (sum(datos) & 0xFF) == trama[-1]:
            ultima = np.frombuffer(bytes(datos), dtype="<u2").astype(float) / 1000.0
            buffer = buffer[i + LARGO_TRAMA:]
        else:
            buffer = buffer[i + 1:]

    return ultima


def simular_vuelta(t):
    """Habitación chica con un objeto que se mueve, para probar sin el auto."""
    ang = np.radians(np.arange(N_PUNTOS))
    dx, dy = np.sin(ang), np.cos(ang)
    with np.errstate(divide="ignore"):
        d = np.minimum(np.abs(0.8 / np.where(dx == 0, 1e-9, dx)),
                       np.abs(0.6 / np.where(dy == 0, 1e-9, dy)))
    objeto = (np.abs(((np.degrees(ang) - (t * 40) % 360) + 180) % 360 - 180) < 12)
    d[objeto] = 0.35
    d += np.random.normal(0, 0.008, N_PUNTOS)
    d[np.random.rand(N_PUNTOS) < 0.05] = 0
    return d


def nube_xy(d_m, offset_m):
    """Pasa una vuelta (m) a puntos x, y en el sistema del LiDAR, ya con el offset restado."""
    ang = np.radians(np.arange(N_PUNTOS))
    ok = d_m > 0
    r = d_m[ok] - offset_m
    return np.column_stack((r * np.sin(ang[ok]), r * np.cos(ang[ok])))


def medir_caja(xy):
    """Giro de la caja y sus medidas interiores.

    El giro sale de la dirección de los tramos entre puntos vecinos (las paredes),
    que no depende de dónde esté el LiDAR dentro de la caja.
    """
    seg = np.diff(np.vstack((xy, xy[:1])), axis=0)
    largo_seg = np.hypot(seg[:, 0], seg[:, 1])
    ok = (largo_seg > 0.001) & (largo_seg < 0.03)       # descarta saltos entre paredes
    dirs = np.arctan2(seg[ok, 0], seg[ok, 1])
    # Promedio circular de la dirección "módulo 90°" (x4 convierte 90° en una vuelta)
    z = np.sum(largo_seg[ok] * np.exp(4j * dirs))
    phi = np.degrees(np.angle(z) / 4)

    rot = np.radians(phi)
    c = xy - xy.mean(axis=0)
    u = c @ np.array([np.cos(rot), -np.sin(rot)])
    v = c @ np.array([np.sin(rot), np.cos(rot)])
    du = np.percentile(u, 99) - np.percentile(u, 1)
    dv = np.percentile(v, 99) - np.percentile(v, 1)
    return phi, max(du, dv), min(du, dv)


def calibrar(vueltas_crudas):
    """Busca el offset que hace que la caja medida tenga las medidas reales."""
    datos = np.array(vueltas_crudas)
    datos[datos == 0] = np.nan
    mediana = np.nan_to_num(np.nanmedian(datos, axis=0))
    if (mediana > 0).sum() < 200:
        return "Muy pocos puntos: revisá que el LiDAR esté dentro de la caja."

    real_largo = max(CAJA_CM) / 100
    real_ancho = min(CAJA_CM) / 100

    mejor = None
    for off in np.arange(-0.05, 0.10, 0.001):          # prueba de -5 a +10 cm
        phi, largo, ancho = medir_caja(nube_xy(mediana, off))
        err = (largo - real_largo) ** 2 + (ancho - real_ancho) ** 2
        if mejor is None or err < mejor[0]:
            mejor = (err, off, phi, largo, ancho)

    _, off, phi, largo, ancho = mejor
    _, largo0, ancho0 = medir_caja(nube_xy(mediana, 0.0))

    # Giro para que los lados de la caja queden alineados con los ejes del radar
    giro = -phi
    if ESPEJAR:
        giro = -giro

    texto = ("CALIBRACION (caja real %.1f x %.1f cm)\n"
             "  Sin corregir: %.1f x %.1f cm\n"
             "  Corregido:    %.1f x %.1f cm\n"
             "  -> OFFSET_CM = %.1f\n"
             "  -> GIRO_GRADOS = %.0f  (la caja estaba girada %.1f°)"
             % (real_largo * 100, real_ancho * 100,
                largo0 * 100, ancho0 * 100,
                largo * 100, ancho * 100,
                off * 100, round(GIRO_GRADOS + giro) + 0, -giro))
    if abs(largo - real_largo) > 0.015 or abs(ancho - real_ancho) > 0.015:
        texto += ("\n  Atención: no ajusta bien con un offset solo. Revisá las medidas de la caja "
                  "o probá en una caja más grande.")
    return texto


# ======================================
# GRAFICO
# ======================================

plt.rcParams["font.family"] = "DejaVu Sans"
plt.rcParams["toolbar"] = "None"

fig = plt.figure(figsize=(7.5, 8), facecolor=FONDO)
fig.canvas.manager.set_window_title("Radar LiDAR - Autito")

ax = fig.add_axes([0.08, 0.11, 0.84, 0.74], projection="polar", facecolor=FONDO)
ax.set_theta_zero_location("N")       # 0° = frente del auto, arriba
ax.set_theta_direction(-1)            # horario, como gira el LiDAR
ax.set_ylim(0, DIST_MAX)

# Anillos cada 25 cm
anillos = np.arange(0.25, DIST_MAX + 0.001, 0.25)
ax.set_yticks(anillos)
ax.set_yticklabels(["%d cm" % round(r * 100) for r in anillos],
                   color=TEXTO, fontsize=8)
ax.set_rlabel_position(135)
ax.set_xticks(np.radians(np.arange(0, 360, 30)))
ax.set_xticklabels(["%d°" % g for g in range(0, 360, 30)], color=TEXTO, fontsize=8)
ax.grid(color=GRILLA, linewidth=0.8)
ax.spines["polar"].set_color(GRILLA)

# Zona que se descarta (el propio auto)
ax.fill_between(np.linspace(0, 2 * np.pi, 100), 0, DIST_MIN,
                color="#121a21", zorder=1)
# El auto: triángulo apuntando al frente
ax.scatter([0], [0], marker="^", s=160, c=TEXTO_FUERTE, zorder=6)

# Estela (vueltas anteriores) y vuelta actual
estela = ax.scatter([], [], s=6, c=TEXTO, alpha=0.18, linewidths=0, zorder=2)
puntos = ax.scatter([], [], s=16, c=[], cmap=MAPA, vmin=DIST_MIN, vmax=DIST_MAX,
                    linewidths=0, zorder=4)
cercano, = ax.plot([], [], "o", ms=13, mfc="none", mew=1.8, color=ROJO, zorder=5)
linea_cercano, = ax.plot([], [], "-", lw=1, color=ROJO, alpha=0.6, zorder=3)

# Encabezado
fig.text(0.06, 0.95, "Radar LiDAR", color=TEXTO_FUERTE, fontsize=18, weight="bold")
subtitulo = fig.text(0.06, 0.915, "Alcance %d cm  ·  esperando datos en UDP %d"
                     % (DIST_MAX * 100, PUERTO), color=TEXTO, fontsize=9.5)

estado = fig.text(0.94, 0.955, "● SIN DATOS", color=ROJO, fontsize=10,
                  ha="right", weight="bold")
info = fig.text(0.94, 0.92, "", color=TEXTO, fontsize=9.5, ha="right")
obstaculo = fig.text(0.5, 0.035, "", color=TEXTO_FUERTE, fontsize=12,
                     ha="center", weight="bold")

# ======================================
# LOOP PRINCIPAL
# ======================================

angulos = np.radians(np.arange(N_PUNTOS))
if ESPEJAR:
    angulos = -angulos
angulos = angulos + np.radians(GIRO_GRADOS)

historial = []
crudas = []
calibrado = False
vueltas = 0
ultima_vuelta = 0.0
marcas_tiempo = []
t0 = time.time()

while plt.fignum_exists(fig.number):

    if SIMULAR:
        distancias = simular_vuelta(time.time() - t0)
    else:
        leer_udp()
        distancias = extraer_vuelta()

    ahora = time.time()

    if distancias is not None:
        # Calibración: junta vueltas sin corregir y calcula una sola vez
        if CALIBRAR and not calibrado:
            crudas.append(distancias.copy())
            obstaculo.set_text("Calibrando... %d / %d vueltas" % (len(crudas), VUELTAS_CALIB))
            if len(crudas) >= VUELTAS_CALIB:
                resultado = calibrar(crudas)
                print(resultado)
                fig.text(0.06, 0.865, resultado, color="#ffb347", fontsize=8.5,
                         family="monospace", va="top")
                calibrado = True

        # Corrección de distancia (los ceros siguen siendo "sin medida")
        medidos = distancias > 0
        distancias = np.where(medidos, distancias - OFFSET_CM / 100, 0)

        vueltas += 1
        ultima_vuelta = ahora
        marcas_tiempo = [t for t in marcas_tiempo if ahora - t < 2.0] + [ahora]

        validos = (distancias >= DIST_MIN) & (distancias <= DIST_MAX)
        theta = angulos[validos]
        r = distancias[validos]

        # Estela: las últimas vueltas, en gris tenue
        historial = (historial + [np.column_stack((theta, r))])[-(ESTELA + 1):]
        anteriores = historial[:-1]
        estela.set_offsets(np.vstack(anteriores) if anteriores else np.empty((0, 2)))

        # Vuelta actual, coloreada por distancia
        puntos.set_offsets(np.column_stack((theta, r)))
        puntos.set_array(r)

        # Obstáculo más cercano
        if CALIBRAR and not calibrado:
            pass
        elif r.size:
            k = np.argmin(r)
            grado = (np.degrees(theta[k]) % 360)
            color = ROJO if r[k] < ALERTA else TEXTO_FUERTE
            cercano.set_data([theta[k]], [r[k]])
            cercano.set_color(color)
            linea_cercano.set_data([theta[k], theta[k]], [0, r[k]])
            linea_cercano.set_color(color)
            obstaculo.set_text("Más cercano: %d cm a %d°" % (round(r[k] * 100), grado))
            obstaculo.set_color(color)
        elif not (CALIBRAR and not calibrado):
            cercano.set_data([], [])
            linea_cercano.set_data([], [])
            obstaculo.set_text("Nada dentro de %d cm" % (DIST_MAX * 100))
            obstaculo.set_color(TEXTO)

        hz = (len(marcas_tiempo) - 1) / (marcas_tiempo[-1] - marcas_tiempo[0]) \
            if len(marcas_tiempo) > 1 else 0
        info.set_text("%.1f vueltas/s  ·  %d puntos  ·  %d vueltas"
                      % (hz, r.size, vueltas))
        subtitulo.set_text("Alcance %d cm  ·  descarta menos de %d cm"
                           % (DIST_MAX * 100, DIST_MIN * 100))

    # Indicador de conexión
    if ahora - ultima_vuelta < 1.0:
        estado.set_text("● EN VIVO")
        estado.set_color("#3ddc97")
    elif vueltas:
        estado.set_text("● SIN SEÑAL")
        estado.set_color(ROJO)
    else:
        subtitulo.set_text("Alcance %d cm  ·  esperando datos en UDP %d  ·  %d bytes recibidos"
                           % (DIST_MAX * 100, PUERTO, bytes_total))

    plt.pause(0.05)
