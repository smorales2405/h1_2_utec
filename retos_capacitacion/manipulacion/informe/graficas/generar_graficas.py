#!/usr/bin/env python3
"""Figuras propias del informe: fotogramas de los vídeos de las tiradas y del gemelo.

    python3 graficas/generar_graficas.py      (desde informe/)

Escribe en figuras/:
- sim_esfera_7cm.jpg: el nivel 2 en el gemelo con la esfera de 7 cm (../datos/videos/sim_nivel2_20261118_esfera_7cm.mp4).
- foto_*.jpg: fotogramas de las tiradas 063422 (los cuatro objetos), 035310 (la esfera de 7 cm) y 044420 (el prisma
  de pie). Llevan el laboratorio: solo en local (.gitignore).
Las demás figuras se toman de ../presentacion/ (graficas/, imagenes/fotos/, imagenes/docs/ y main.pdf).
"""

import os

import cv2

AQUI = os.path.dirname(os.path.abspath(__file__))
INFORME = os.path.dirname(AQUI)
DATOS = os.path.join(os.path.dirname(INFORME), "datos")
SALIDA = os.path.join(INFORME, "figuras")

# nombre -> (vídeo en ../datos/, segundo, recorte (x0, y0, x1, y1) en fracciones de la imagen, ancho de salida)
FOTOGRAMAS = {
    "sim_esfera_7cm": ("videos/sim_nivel2_20261118_esfera_7cm.mp4", 125.0, (0.0, 0.0, 1.0, 1.0), 960),
    "foto_063422_inicio": ("externa/externa_20261117_173420.mp4", 20.0, (0.0, 0.18, 1.0, 1.0), 800),
    "foto_063422_final": ("externa/externa_20261117_173420.mp4", 325.0, (0.0, 0.18, 1.0, 1.0), 800),
    "foto_esfera7_cierre": ("tirada_20261119_035310_nivel2/externa/agarre_2.mp4", 6.0, (0.0, 0.0, 1.0, 1.0), 640),
    "foto_esfera7_bandeja": ("tirada_20261119_035310_nivel2/externa/agarre_2.mp4", 25.0, (0.0, 0.0, 1.0, 1.0), 640),
    "foto_prisma_pie_pinza": ("tirada_20261119_044420_nivel2/externa/agarre_2.mp4", 10.0, (0.0, 0.0, 1.0, 1.0), 640),
    "foto_prisma_pie_bandeja": ("tirada_20261119_044420_nivel2/externa/agarre_2.mp4", 30.0, (0.0, 0.0, 1.0, 1.0), 640),
}


def fotogramas():
    for nombre, (video, t, (x0, y0, x1, y1), ancho) in FOTOGRAMAS.items():
        cap = cv2.VideoCapture(os.path.join(DATOS, video))
        cap.set(cv2.CAP_PROP_POS_MSEC, t * 1000.0)
        ok, im = cap.read()
        if not ok:
            print("   sin fotograma:", nombre)
            continue
        h, w = im.shape[:2]
        im = im[int(y0 * h):int(y1 * h), int(x0 * w):int(x1 * w)]
        im = cv2.resize(im, (ancho, round(im.shape[0] * ancho / im.shape[1])), interpolation=cv2.INTER_AREA)
        cv2.imwrite(os.path.join(SALIDA, nombre + ".jpg"), im, [cv2.IMWRITE_JPEG_QUALITY, 88])
        print("  ", nombre)


if __name__ == "__main__":
    os.makedirs(SALIDA, exist_ok=True)
    fotogramas()
