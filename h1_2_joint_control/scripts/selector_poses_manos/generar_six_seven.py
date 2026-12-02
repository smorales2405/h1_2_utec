#!/usr/bin/env python3
"""Genera poses/6_six_seven.json: el gesto six-seven (~/h1_2_six_seven en el robot) como rutina de pasos.

El original (six_seven_daemon.py, valores por defecto) lleva los brazos a una postura con las palmas hacia
arriba y oscila los dos codos en contrafase, ±10° alrededor de esa postura, durante 10 s, con una envolvente
que sube y baja la amplitud en el primer y el último medio periodo. Los dedos no se tocan: quedan abiertos.

Como rutina:
  1. postura, en 3 s (el primer movimiento del ejecutor dura 3 s como mínimo; el original iba a 0.75 rad/s,
     2.1 s para los 90° de la muñeca), y 0.5 s quieto, como la espera de quietud del original;
  2. un paso por cada extremo de la oscilación, cada medio periodo (0.55 s). El ejecutor interpola con
     perfil coseno, que entre dos extremos es exactamente medio periodo de una senoide: con los extremos
     del original, el movimiento es el mismo seno, con su envolvente en las amplitudes de cada extremo;
  3. el último paso deja los codos en la postura a los 10 s. La vuelta a la postura de Unitree la añade
     el ejecutor, como el original al soltar.
La cintura va a 0 en la rutina, pero en Motion Mode el ejecutor la sujeta donde esté.

    python3 generar_six_seven.py                       # escribe poses/6_six_seven.json
    python3 generar_six_seven.py --amplitud 8 --duracion 6 --salida /tmp/x.json
"""
from __future__ import annotations

import argparse
import json
import math
from datetime import datetime
from pathlib import Path

AQUI = Path(__file__).resolve().parent


def envolvente(t: float, dur: float, fade: float) -> float:
    """La de six_seven_daemon._envolvente."""
    if t <= 0.0 or t >= dur:
        return 0.0
    if t < fade:
        return 0.5 - 0.5 * math.cos(math.pi * t / fade)
    if t > dur - fade:
        return 0.5 - 0.5 * math.cos(math.pi * (dur - t) / fade)
    return 1.0


def generar(a) -> dict:
    r = math.radians
    postura = {
        12: 0.0,
        13: r(a.hombro_pitch), 14: +r(abs(a.hombro_roll)), 15: 0.0, 16: r(a.codo),
        17: r(a.palma_izq), 18: 0.0, 19: 0.0,
        20: r(a.hombro_pitch), 21: -r(abs(a.hombro_roll)), 22: 0.0, 23: r(a.codo),
        24: r(a.palma_der), 25: 0.0, 26: 0.0,
    }
    amp = abs(r(a.amplitud))
    freq = abs(a.velocidad) / (2.0 * math.pi * amp)          # como el original: --speed 1.0 rad/s de pico
    w = 2.0 * math.pi * freq
    fade = min(0.5 / freq, a.duracion / 3.0)

    def con_codos(t: float) -> dict:
        d = amp * envolvente(t, a.duracion, fade) * math.sin(w * t)
        p = dict(postura)
        p[16] = postura[16] - d                               # izquierdo, signo -1 en el original
        p[23] = postura[23] + d                               # derecho, signo +1
        return {str(k): round(v, 4) for k, v in p.items()}

    abierta = {k: 0.0 for k in ("little_1", "ring_1", "middle_1", "index_1", "thumb_1", "thumb_swing")}
    pasos = [
        {"nombre": "postura palmas arriba", "duracion": 3.0, "posiciones": con_codos(0.0),
         "manos": {"izq": dict(abierta), "der": dict(abierta)}},
        {"nombre": "quieto", "duracion": 0.5, "posiciones": con_codos(0.0)},
    ]
    t_prev, k = 0.0, 0
    while True:
        t = (k + 0.5) * math.pi / w                           # extremos del seno
        if t >= a.duracion:
            break
        pasos.append({"nombre": f"oscila {k + 1}", "duracion": round(t - t_prev, 4), "posiciones": con_codos(t)})
        t_prev, k = t, k + 1
    pasos.append({"nombre": "fin de la oscilación", "duracion": round(a.duracion - t_prev, 4),
                  "posiciones": con_codos(a.duracion)})
    return {
        "nombre_rutina": "six_seven",
        "fecha_creacion": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "robot": "unitree_h1_2",
        "modelo": "h1_2_27dof_manos_rh56dftp",
        "requiere_robot_quieto": True,
        "descripcion": (f"Gesto six-seven (~/h1_2_six_seven, six_seven_daemon.py) como rutina, generada con "
                        f"generar_six_seven.py: hombro pitch {a.hombro_pitch:g}°, roll ±{abs(a.hombro_roll):g}°, "
                        f"codo {a.codo:g}°, palmas arriba (muñeca roll {a.palma_izq:g}° / {a.palma_der:g}°); codos en "
                        f"contrafase ±{abs(a.amplitud):g}° a {freq:.3f} Hz durante {a.duracion:g} s, un paso por extremo "
                        f"(interpolación coseno = seno). Manos abiertas."),
        "numero_pasos": len(pasos),
        "pasos": pasos,
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--hombro-pitch", type=float, default=25.0, help="grados (original --shoulder-pitch-deg)")
    ap.add_argument("--hombro-roll", type=float, default=7.5, help="grados (original --shoulder-roll-deg)")
    ap.add_argument("--codo", type=float, default=0.0, help="grados (original --elbow-deg)")
    ap.add_argument("--palma-izq", type=float, default=-90.0, help="muñeca roll izquierda (original --palm-up-left-deg)")
    ap.add_argument("--palma-der", type=float, default=90.0, help="muñeca roll derecha (original --palm-up-right-deg)")
    ap.add_argument("--amplitud", type=float, default=10.0, help="grados del codo (original --amplitude-deg)")
    ap.add_argument("--velocidad", type=float, default=1.0, help="rad/s de pico (original --speed)")
    ap.add_argument("--duracion", type=float, default=10.0, help="s de oscilación (original --duration)")
    ap.add_argument("--salida", default=str(AQUI / "poses" / "6_six_seven.json"))
    a = ap.parse_args()
    rutina = generar(a)
    Path(a.salida).write_text(json.dumps(rutina, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"{a.salida}: {rutina['numero_pasos']} pasos. {rutina['descripcion']}")


if __name__ == "__main__":
    main()
