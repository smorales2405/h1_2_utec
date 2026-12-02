#!/usr/bin/env python3
"""Figuras propias del informe (las demás se reutilizan de ../presentacion/graficas y ../docs/img).

    python3 graficas/generar_graficas.py        (desde informe/)

fig_umbral_sombra.pdf (pregunta 6.2.2): umbral fijo frente a adaptativo sobre las imágenes de las tres
tiradas del nivel 3 con el hueco de 40 cm (con luz, con sombra en el tramo final y con toda la zona a
oscuras). Necesita los medidas_<umbral>.csv que deja herramientas/evaluar_percepcion.py en cada carpeta:

    python3 herramientas/evaluar_percepcion.py datos/tirada_20261110_{042852,043803,044157}_nivel3_escala1 --umbral adaptativo
    python3 herramientas/evaluar_percepcion.py datos/tirada_20261110_{042852,043803,044157}_nivel3_escala1 --umbral fijo
"""
import csv
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

AQUI = os.path.dirname(os.path.abspath(__file__))
INFORME = os.path.dirname(AQUI)
DATOS = os.path.join(os.path.dirname(INFORME), "datos")
SALIDA = os.path.join(INFORME, "figuras")

CONF_DETECCION = 0.5
TIRADAS = [("042852", "Con luz"), ("043803", "Sombra en el tramo final"), ("044157", "Toda la zona a oscuras")]
TRAMOS = [(0, 8), (8, 16), (16, 30), (30, 46)]
ETIQUETAS = ["0–8", "8–16", "16–30", "30–46"]

plt.rcParams.update({"font.family": "serif", "mathtext.fontset": "cm", "font.size": 9,
                     "axes.spines.top": False, "axes.spines.right": False})


def deteccion(hora, umbral):
    ruta = os.path.join(DATOS, f"tirada_20261110_{hora}_nivel3_escala1", f"medidas_{umbral}.csv")
    with open(ruta) as f:
        filas = list(csv.DictReader(f))
    t = np.array([float(r["t"]) for r in filas])
    t -= t[0]
    c = np.array([float(r["confianza"]) if r["confianza"] not in ("", "nan") else 0.0 for r in filas])
    por_tramo = [100 * np.mean(c[(t >= a) & (t < b)] >= CONF_DETECCION) for a, b in TRAMOS]
    return por_tramo, 100 * np.mean(c >= CONF_DETECCION)


def fig_umbral_sombra():
    fig, ejes = plt.subplots(1, 3, figsize=(6.3, 2.75), sharey=True)
    x = np.arange(len(TRAMOS))
    for ax, (hora, titulo) in zip(ejes, TIRADAS):
        ada, ada_tot = deteccion(hora, "adaptativo")
        fij, fij_tot = deteccion(hora, "fijo")
        ax.bar(x - 0.19, ada, 0.36, color="0.25", label="Adaptativo (6 veces el ruido)")
        ax.bar(x + 0.19, fij, 0.36, color="white", edgecolor="0.25", hatch="////", label="Fijo (15 niveles)")
        ax.set_title(f"{titulo}\n(total: {ada_tot:.0f} % frente a {fij_tot:.0f} %)", fontsize=8.5)
        ax.set_xticks(x)
        ax.set_xticklabels(ETIQUETAS, fontsize=8)
        ax.set_ylim(0, 105)
        ax.set_xlabel("tramo de tiempo [s]")
        ax.grid(axis="y", color="0.85", lw=0.6)
        ax.set_axisbelow(True)
    ejes[0].set_ylabel("fotogramas con la línea\ndetectada (conf. ≥ 0.5) [%]")
    manejadores, etiquetas = ejes[0].get_legend_handles_labels()
    fig.legend(manejadores, etiquetas, loc="lower center", ncol=2, fontsize=8, frameon=False)
    fig.tight_layout(w_pad=0.6, rect=(0, 0.08, 1, 1))
    fig.savefig(os.path.join(SALIDA, "fig_umbral_sombra.pdf"))
    plt.close(fig)


if __name__ == "__main__":
    os.makedirs(SALIDA, exist_ok=True)
    fig_umbral_sombra()
    print("figuras/fig_umbral_sombra.pdf")
