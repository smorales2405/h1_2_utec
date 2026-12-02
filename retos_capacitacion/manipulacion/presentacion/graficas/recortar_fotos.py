#!/usr/bin/env python3
"""Fotos de la presentación de manipulación, recortadas a la proporción de su hueco y guardadas en
imagenes/fotos/ (y las de la percepción y el gemelo en imagenes/docs/) a 3 px por bp.

    python3 graficas/recortar_fotos.py            # todas (desde presentacion/)
    python3 graficas/recortar_fotos.py portada    # solo algunas

RECORTES: nombre → (fuente, centro del recorte (x, y) y alto que se usa, en fracción de la imagen, y hueco en bp
(ancho, alto)). Fuentes: «montajes/<archivo>» (fotos del equipo), «tirada:<carpeta>/<foto>» (las fotos de los
eventos de una tirada, en ../datos/<carpeta>/externa/) y «video:<archivo>@<s>» (un fotograma de un vídeo de
../datos/videos/). Las fotos y los vídeos se quedan en local (.gitignore).
"""

import os
import subprocess
import sys
import tempfile

import cv2
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
PRES = os.path.dirname(AQUI)
MANIP = os.path.dirname(PRES)
SALIDA = os.path.join(PRES, "imagenes", "fotos")
DOCS = os.path.join(PRES, "imagenes", "docs")
PX_POR_BP = 3

CUBO, CIL, PRI = "tirada_20261113_092451_nivel2", "tirada_20261114_011303_nivel2", "tirada_20261114_013729_nivel2"
RECORTES = {
    "portada": ("montajes/h1_2_arnes_manipulacion3.jpeg", (0.50, 0.50, 1.00), (392, 540)),
    "arnes_lado": ("montajes/h1_2_arnes_manipulacion1.jpeg", (0.50, 0.52, 0.86), (196, 300)),
    "arnes_colgado": ("montajes/h1_2_colgado.jpeg", (0.50, 0.42, 0.80), (196, 300)),
    "tablero": ("montajes/tablero_bandejas.jpeg", (0.50, 0.50, 0.92), (438, 200)),
    "arucos_manos": ("montajes/ArUcos_manos.jpeg", (0.50, 0.50, 1.00), (400, 225)),
    "n1_dianas": ("montajes/nivel 1/nivel1_dianas.jpeg", (0.50, 0.55, 0.70), (290, 163)),
    "n1_toque1": ("montajes/nivel 1/nivel1_diana2_toque.jpeg", (0.45, 0.55, 0.85), (140, 140)),
    "n1_toque2": ("montajes/nivel 1/nivel1_diana4_toque.jpeg", (0.50, 0.55, 0.85), (140, 140)),
    "cubo_cerrar": (f"tirada:{CUBO}/08_CERRAR.jpg", (0.46, 0.50, 0.80), (290, 163)),
    "cubo_soltar": (f"tirada:{CUBO}/10_SOLTAR.jpg", (0.40, 0.50, 0.80), (290, 163)),
    "cil_cerrar": (f"tirada:{CIL}/08_CERRAR.jpg", (0.56, 0.50, 0.80), (290, 163)),
    "cil_soltar": (f"tirada:{CIL}/10_SOLTAR.jpg", (0.62, 0.50, 0.80), (290, 163)),
    "pri_cerrar": (f"tirada:{PRI}/08_CERRAR.jpg", (0.50, 0.52, 0.80), (290, 163)),
    "pri_soltar": (f"tirada:{PRI}/10_SOLTAR.jpg", (0.62, 0.50, 0.80), (290, 163)),
    "simulacion": ("video:sim_nivel2_20261113_manos_nuevas.mp4@89", (0.50, 0.50, 1.00), (420, 236)),
    # cierre
    "g1": ("montajes/nivel 1/nivel1_diana3_toque.jpeg", (0.50, 0.55, 0.62), (207, 130)),
    "g2": (f"tirada:{CUBO}/09_TRANSPORTE_+6.0s.jpg", (0.48, 0.45, 0.62), (207, 130)),
    "g3": (f"tirada:{CIL}/09_TRANSPORTE_+6.0s.jpg", (0.52, 0.45, 0.62), (207, 130)),
    "g4": (f"tirada:{PRI}/09_TRANSPORTE_+6.0s.jpg", (0.50, 0.45, 0.62), (207, 130)),
}


def leer(fuente):
    if fuente.startswith("tirada:"):
        carpeta, foto = fuente[len("tirada:"):].split("/")
        return cv2.imread(os.path.join(MANIP, "datos", carpeta, "externa", foto))
    if fuente.startswith("video:"):
        nombre, t = fuente[len("video:"):].split("@")
        with tempfile.TemporaryDirectory() as d:
            out = os.path.join(d, "f.png")
            subprocess.run(["ffmpeg", "-v", "error", "-y", "-ss", t, "-i", os.path.join(MANIP, "datos", "videos", nombre),
                            "-frames:v", "1", out], check=True)
            return cv2.imread(out)
    return cv2.imread(os.path.join(MANIP, fuente))


def recortar(img, cx, cy, alto_rel, w_bp, h_bp):
    H, W = img.shape[:2]
    h = min(H, alto_rel * H)
    w = h * w_bp / h_bp
    if w > W:
        w, h = W, W * h_bp / w_bp
    x0 = int(round(min(max(cx * W - w / 2, 0), W - w)))
    y0 = int(round(min(max(cy * H - h / 2, 0), H - h)))
    rec = img[y0:y0 + int(round(h)), x0:x0 + int(round(w))]
    return cv2.resize(rec, (w_bp * PX_POR_BP, h_bp * PX_POR_BP), interpolation=cv2.INTER_AREA)


def docs():
    """La imagen del gemelo sobre la real (§20) y la percepción dibujada sobre tres capturas de la cámara del robot."""
    import shutil
    import yaml
    sys.path.insert(0, MANIP)
    from manip import calibracion as cb
    from manip import config
    from manip.cinematica import Cinematica
    from manip.fuentes import FuenteDataset, intrinsecos
    from manip.percepcion import Percepcion, dibujar
    os.makedirs(DOCS, exist_ok=True)
    shutil.copy(os.path.join(MANIP, "datos", "dataset_20261017_043829_mesa_arnes_centrada", "gemelo_vs_real.png"),
                os.path.join(DOCS, "gemelo_vs_real.png"))
    mapa = cv2.imread(os.path.join(MANIP, "datos", "evaluacion_lowcmd_20261015", "mapa_alcance.png"))
    cv2.imwrite(os.path.join(DOCS, "mapa_alcance.png"), mapa[:636])     # sin la leyenda (va en el pie)
    cfg, obj = config.cargar(), config.cargar_objetos()
    cin = Cinematica.desde_config(cfg)
    capturas = {"per_esfera_cubo": ("dataset_20261112_104835_esfera_cubo", "montaje_robot_202611121040.yaml"),
                "per_cilindro": ("dataset_20261113_235731_diag_cilindro", "montaje_robot_202611132345.yaml"),
                "per_prisma": ("dataset_20261114_012820_diag_prisma", "montaje_robot_202611132345.yaml")}
    for nombre, (dataset, montaje) in capturas.items():
        mon = yaml.safe_load(open(os.path.join(MANIP, "datos", montaje)))
        fuente = FuenteDataset(os.path.join(MANIP, "datos", dataset))
        cal = cb.cargar_o_urdf(cin, fuente.meta)
        per = Percepcion(cfg, mon, obj, cal, cin)
        fs = list(fuente)[:5]
        esc = per.procesar_varios(fs)
        img = dibujar(fs[-1].color, esc, mon, cal, intrinsecos(fs[-1], "color"))
        img = img[int(0.40 * img.shape[0]):]          # solo la mesa: sin el laboratorio ni la gente del fondo
        cv2.imwrite(os.path.join(DOCS, nombre + ".png"), img)
        print("  ", nombre, [(o.clase, round(o.confianza, 2)) for o in esc.objetos])


def main():
    os.makedirs(SALIDA, exist_ok=True)
    nombres = sys.argv[1:] or list(RECORTES) + ["docs"]
    for n in nombres:
        if n == "docs":
            docs()
            continue
        fuente, (cx, cy, alto), (w, h) = RECORTES[n]
        img = leer(fuente)
        cv2.imwrite(os.path.join(SALIDA, n + ".jpg"), recortar(img, cx, cy, alto, w, h), [cv2.IMWRITE_JPEG_QUALITY, 88])
        print("  ", n)


if __name__ == "__main__":
    main()
