#!/usr/bin/env python3
"""Gráficas de la presentación de manipulación, a partir de los registros de ../datos/ y del montaje medido.
Cada una se exporta en PDF al tamaño en bp de su hueco en la diapositiva, así que no se deforma ni cambia el
tamaño de letra.

    python3 graficas/generar_graficas.py                    # todas (desde presentacion/)
    python3 graficas/generar_graficas.py fig_curva_pasos    # solo algunas

Fuentes: datos/pasos_20261111_044016/analisis.csv (curva de pasos), datos/montaje_robot_*.yaml (el montaje
más reciente traído del robot), las carpetas tirada_* (en TIRADAS_ROBOT, una copia de las del robot con su
resumen.json; si no, las de datos/) y la tabla NIVEL2 de abajo (el resultado de cada tirada con un objeto).
"""

import collections
import csv
import glob
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from matplotlib import font_manager  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

AQUI = os.path.dirname(os.path.abspath(__file__))
PRES = os.path.dirname(AQUI)
MANIP = os.path.dirname(PRES)
DATOS = os.path.join(MANIP, "datos")

for f in ("Carlito-Regular.ttf", "Carlito-Bold.ttf"):
    font_manager.fontManager.addfont(os.path.join(PRES, "fuentes", f))

GRIS, CIAN, GRIS_CLARO, GRIS_MEDIO = "#4E4B4C", "#00E1FF", "#E4E4E4", "#8A8788"
CIAN_LINEA = "#00B8D9"      # el cian UTEC sobre blanco, un punto más oscuro para trazos finos
plt.rcParams.update({
    "font.family": "Carlito", "font.size": 12, "axes.labelsize": 12, "axes.titlesize": 13,
    "xtick.labelsize": 11, "ytick.labelsize": 11, "legend.fontsize": 11,
    "axes.edgecolor": GRIS, "axes.labelcolor": "black", "xtick.color": GRIS, "ytick.color": GRIS,
    "axes.spines.top": False, "axes.spines.right": False, "axes.linewidth": 0.8,
    "legend.frameon": False, "pdf.fonttype": 42,
})


def figura(ancho_bp, alto_bp):
    return plt.figure(figsize=(ancho_bp / 72.0, alto_bp / 72.0))


def guardar(fig, nombre):
    fig.savefig(os.path.join(AQUI, nombre + ".pdf"))
    plt.close(fig)
    print("  ", nombre)


# ── Montaje: la mesa, la zona, las bandejas y las cruces del nivel 1, vistos desde arriba ─────────────────
def fig_montaje():
    mon = yaml.safe_load(open(sorted(glob.glob(os.path.join(DATOS, "montaje_robot_*.yaml")))[-1]))
    fis = mon["mesa_fisica"]
    x0 = mon["mesa"]["T_torso_mesa"][0][3]
    fondo, ancho = fis["fondo_interior_m"], fis["ancho_interior_m"]
    fig = figura(410, 286)
    ax = fig.add_axes([0.12, 0.14, 0.86, 0.84])
    # ejes: y del torso en horizontal (izquierda del robot a la izquierda), x hacia delante en vertical
    ax.add_patch(Rectangle((-ancho / 2, x0), ancho, fondo, facecolor="#3A3A3A", edgecolor="black", lw=1.2))
    zr = mon["zona_recogida"]
    ax.add_patch(Rectangle((zr["y"][0] - 0.05, zr["x"][0] - 0.05), zr["y"][1] - zr["y"][0] + 0.10,
                           zr["x"][1] - zr["x"][0] + 0.10, fill=False, edgecolor=CIAN, lw=1.0, ls=(0, (4, 3))))
    ax.add_patch(Rectangle((zr["y"][0], zr["x"][0]), zr["y"][1] - zr["y"][0], zr["x"][1] - zr["x"][0],
                           facecolor=CIAN, alpha=0.35, edgecolor=CIAN, lw=1.5))
    ax.text(0.0, x0 - 0.035, "zona de recogida (cian)", ha="center", va="top", color=CIAN_LINEA, fontsize=10.5,
            weight="bold")
    colores = {"azul": "#1E6FE0", "roja": "#E02424", "blanca": "#F2F2F2", "naranja": "#FF8A00"}
    for nombre, b in sorted(mon["bandejas"].items()):
        c = (b.get("medida") or {}).get("centro") or b["centro"]
        h = b["hueco_m"] / 2 + b["pared_m"]
        ax.add_patch(Rectangle((c[1] - h, c[0] - h), 2 * h, 2 * h, facecolor=colores[b["color"]], edgecolor="black", lw=0.8))
        ax.text(c[1], c[0], nombre, ha="center", va="center", fontsize=13, weight="bold",
                color="black" if b["color"] in ("blanca", "naranja") else "white")
    for (x, y) in ((0.419, 0.025), (0.520, 0.124), (0.537, -0.106), (0.604, -0.004)):     # cruces del nivel 1 (§52)
        ax.plot(y, x, marker="x", color="white", ms=8, mew=2.2)
    # el robot: el torso en el origen y los pies
    ax.add_patch(Rectangle((-0.12, -0.06), 0.24, 0.12, facecolor=GRIS_CLARO, edgecolor=GRIS, lw=1))
    ax.text(0, 0, "torso", ha="center", va="center", fontsize=11, color=GRIS)
    ax.annotate("", xy=(0.30, x0), xytext=(0.30, 0.0), arrowprops=dict(arrowstyle="<->", color=GRIS, lw=1))
    ax.text(0.31, x0 / 2, f"{x0:.2f} m", ha="right", va="center", fontsize=11, color=GRIS, rotation=90)
    ax.text(0.40, x0 + fondo + 0.012, "labio frontal", ha="left", va="bottom", fontsize=10, color=GRIS)
    ax.set_xlim(0.47, -0.47)
    ax.set_ylim(-0.08, 0.84)
    ax.set_aspect("equal")
    ax.set_xlabel("y del torso (m, + a la izquierda del robot)")
    ax.set_ylabel("x del torso (m)")
    guardar(fig, "fig_montaje")


# ── Curva de pasos: inclinación y giro frente a la duración del movimiento ────────────────────────────────
def fig_curva_pasos():
    filas = list(csv.DictReader(open(os.path.join(DATOS, "pasos_20261111_044016", "analisis.csv"))))
    fig = figura(430, 250)
    ejes = [fig.add_axes([0.10, 0.20, 0.37, 0.66]), fig.add_axes([0.61, 0.20, 0.37, 0.66])]
    series = [("observacion", "ida", "observación, ida", GRIS, "o", "-"),
              ("observacion", "vuelta", "observación, vuelta", GRIS, "o", "--"),
              ("alcance_izq", "ida", "alcance, ida", CIAN_LINEA, "s", "-"),
              ("alcance_izq", "vuelta", "alcance, vuelta", CIAN_LINEA, "s", "--")]
    for ax, campo, titulo in ((ejes[0], "pitch_pico", "Inclinación (pitch) máxima"), (ejes[1], "yaw_pico", "Giro (yaw) máximo")):
        for mov, sentido, etiqueta, color, marca, ls in series:
            p = sorted((float(r["T"]), abs(float(r[campo]))) for r in filas if r["mov"] == mov and r["sentido"] == sentido)
            ax.plot([a for a, _ in p], [b for _, b in p], color=color, marker=marca, ls=ls, lw=1.4, ms=5, label=etiqueta)
        ax.set_title(titulo, loc="left")
        ax.set_xlabel("duración del movimiento (s)")
        ax.set_ylabel("grados")
        ax.set_xticks([8, 10, 20, 30])
        ax.set_ylim(0, 0.6)
    ejes[1].axhline(0.5, color=GRIS_MEDIO, lw=0.8, ls=":")
    ejes[1].text(30, 0.52, "umbral propio: 0.5°", ha="right", va="bottom", fontsize=10, color=GRIS)
    ejes[0].legend(loc="upper left", bbox_to_anchor=(0.0, 1.0), fontsize=10, ncol=1)
    guardar(fig, "fig_curva_pasos")


# ── Registro de tiradas: por día y por tipo ───────────────────────────────────────────────────────────────
# Las carpetas tirada_* del robot (101 hasta el 13 nov a las 13:55 de Lima): fecha, tipo y si la comprobación del montaje la paró. Las carpetas llevan el
# reloj del robot (hora de China, 13 h por delante de Lima): las fechas de la presentación son las de Lima.
DESFASE_RELOJ_H = 13


def tiradas_del_robot():
    import datetime
    import json
    carpeta = os.environ.get("TIRADAS_ROBOT")       # una copia con resumen.json de cada una (rsync)
    out = []
    for d in sorted(glob.glob(os.path.join(carpeta or DATOS, "tirada_2026111*"))):
        n = os.path.basename(d)
        if n.endswith("_sim"):
            continue
        t = datetime.datetime.strptime("_".join(n.split("_")[1:3]), "%Y%m%d_%H%M%S")
        fecha = (t - datetime.timedelta(hours=DESFASE_RELOJ_H)).strftime("%Y%m%d")
        tipo = n.split("_", 3)[3]
        try:
            motivo = json.load(open(os.path.join(d, "resumen.json"))).get("motivo", "")
        except (OSError, ValueError):
            motivo = ""
        out.append((fecha, tipo, motivo))
    return out


def fig_tiradas():
    filas = tiradas_del_robot()
    dias = ["20261110", "20261111", "20261112", "20261113"]
    etiquetas = ["10 nov", "11 nov", "12 nov", "13 nov"]
    cats = [("nivel1", "Nivel 1", GRIS), ("medir_mesa", "Toque de prueba", GRIS_MEDIO), ("nivel2", "Nivel 2", CIAN_LINEA)]
    fig = figura(420, 250)
    ax = fig.add_axes([0.10, 0.13, 0.88, 0.70])
    base = np.zeros(len(dias))
    for clave, nombre, color in cats:
        n = np.array([sum(1 for f, t, m in filas if f == d and t == clave and m != "montaje movido") for d in dias])
        ax.bar(etiquetas, n, bottom=base, color=color, label=nombre, width=0.6)
        base += n
    parados = np.array([sum(1 for f, t, m in filas if f == d and m == "montaje movido") for d in dias])
    ax.bar(etiquetas, parados, bottom=base, color="white", edgecolor=GRIS, hatch="///", lw=0.8, width=0.6,
           label="parada antes de mover (montaje movido)")
    for i, tot in enumerate(base + parados):
        ax.text(i, tot + 0.6, f"{int(tot)}", ha="center", va="bottom", fontsize=12, weight="bold")
    ax.set_ylabel("tiradas")
    ax.set_ylim(0, max(base + parados) * 1.18)
    ax.legend(loc="upper left", bbox_to_anchor=(0.0, 1.22), ncol=2, fontsize=10.5)
    guardar(fig, "fig_tiradas")


# ── Nivel 2: el resultado de cada tirada con un objeto, por objeto ────────────────────────────────────────
NIVEL2 = {   # tirada → (objeto, resultado), de los registros y RESULTADOS §55–75
    "105616": ("cubo", "no reconocido"), "105756": ("cubo", "no reconocido"), "105933": ("cubo", "no reconocido"),
    "231953": ("cubo", "fallido"), "003250": ("cubo", "fallido"), "010805": ("cubo", "corte de fuerza"),
    "011538": ("cubo", "colocado"), "014820": ("cubo", "colocado"), "023622": ("cubo", "corte de fuerza"),
    "081121": ("cubo", "corte de fuerza"), "082639": ("cubo", "fallido"), "090609": ("cubo", "colocado"),
    "092451": ("cubo", "colocado"),
    "094940": ("cilindro", "fallido"), "095442": ("cilindro", "fallido"), "235058": ("cilindro", "no reconocido"),
    "235217": ("cilindro", "no reconocido"), "000944": ("cilindro", "fallido"), "002656": ("cilindro", "colocado"),
    "004925": ("cilindro", "fallido"), "011303": ("cilindro", "colocado"),
    "012603": ("prisma", "no reconocido"), "012656": ("prisma", "no reconocido"), "013729": ("prisma", "colocado"),
    "014005": ("prisma", "sin plan"), "014122": ("prisma", "no reconocido"), "014239": ("prisma", "no reconocido"),
    "015840": ("prisma", "no reconocido"), "025236": ("prisma", "no reconocido"), "025513": ("prisma", "colocado"),
}


def fig_nivel2():
    objetos = ["cubo", "cilindro", "prisma", "esfera"]
    res = [("colocado", CIAN_LINEA), ("fallido", GRIS), ("corte de fuerza", "#B0AEAF"), ("no reconocido", GRIS_CLARO),
           ("sin plan", "white")]
    nombres = {"fallido": "fallido o escape", "corte de fuerza": "corte de fuerza"}
    fig = figura(270, 210)
    ax = fig.add_axes([0.13, 0.12, 0.85, 0.62])
    base = np.zeros(len(objetos))
    for r, color in res:
        n = np.array([sum(1 for o, x in NIVEL2.values() if o == ob and x == r) for ob in objetos])
        ax.bar(objetos, n, bottom=base, color=color, edgecolor=GRIS, lw=0.6, width=0.62, label=nombres.get(r, r))
        base += n
    for i, ob in enumerate(objetos):
        col = sum(1 for o, x in NIVEL2.values() if o == ob and x == "colocado")
        ax.text(i, base[i] + 0.3, f"{col}/{int(base[i])}" if base[i] else "en curso", ha="center", va="bottom",
                fontsize=11.5, weight="bold")
    ax.set_ylabel("tiradas")
    ax.set_ylim(0, 15.5)
    ax.set_yticks([0, 3, 6, 9, 12, 15])
    ax.legend(loc="upper left", bbox_to_anchor=(-0.12, 1.42), ncol=2, fontsize=10, columnspacing=1.0,
              handlelength=1.6)
    guardar(fig, "fig_nivel2")


FIGURAS = {"fig_montaje": fig_montaje, "fig_curva_pasos": fig_curva_pasos, "fig_tiradas": fig_tiradas,
           "fig_nivel2": fig_nivel2}

if __name__ == "__main__":
    for nombre in (sys.argv[1:] or FIGURAS):
        FIGURAS[nombre]()
