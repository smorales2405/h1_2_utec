#!/usr/bin/env python3
# -----------------------------------------------------------------------------
# Probar las rutinas de poses/ en MOTION MODE: el robot de pie (FSM 201) con la
# locomoción de Unitree equilibrándolo, y los brazos por rt/arm_sdk. Sirve para
# ver si el robot hace el gesto sin perder el equilibrio, con el arnés puesto
# (flojo: que sujete si cae, no que lo sostenga).
#
# Cada rutina empieza y termina en la postura de brazos de Unitree; por paso
# informa de la inclinación del tronco, el giro del cuerpo, cuánto se movieron
# las piernas (si dio pasos) y el error del brazo, y guarda un CSV + JSON en
# registros/. Detalle del motor: motion_arm_sdk.py.
#
#   python test_poses.py                    eth0 y las rutinas de poses/
#   python test_poses.py --lento 2          todo al doble de tiempo (primeras pruebas)
#   python test_poses.py --sin-manos        solo brazos
#   python test_poses.py lo --sin-manos     contra un robot simulado (dominio 1)
#
# En la terminal: número = probar esa rutina, l = listar, x = salir.
# En el mando: FLECHA ABAJO cancela (brazos a la postura de Unitree, manos abiertas);
# L2+B es la parada de emergencia de siempre (y suelta los brazos al momento).
# Si el tronco se inclina más de 15°, los brazos se sueltan solos.
# -----------------------------------------------------------------------------
from __future__ import annotations

import argparse
from pathlib import Path

import motion_arm_sdk as ma


def listar(poses_dir: Path):
    print("\n" + "=" * 72)
    print("TEST DE POSES EN MOTION MODE  (flecha abajo = cancelar · L2+B = emergencia)")
    print("=" * 72)
    print(f"Carpeta de rutinas: {poses_dir}")
    for n, f in ma.catalogo(poses_dir).items():
        print(f"{n:02d}. {f.name}")
    print("-" * 72)


def main():
    ap = argparse.ArgumentParser(description="Probar rutinas de poses en Motion Mode (rt/arm_sdk).")
    ma.argumentos_comunes(ap)
    ap.add_argument("--lento", type=float, default=1.0, help="multiplica la duración de cada paso (>= 1)")
    a = ap.parse_args()
    if a.lento < 1.0:
        ap.error("--lento no puede acelerar las rutinas (>= 1)")
    poses_dir = Path(a.poses).expanduser().resolve()

    print("=" * 72)
    print("H1-2 - test de poses en MOTION MODE (brazos por rt/arm_sdk, manos por Modbus)")
    print("  1. Robot DE PIE en Motion Mode (FSM 201, L2+UP), con el arnés puesto")
    print("  2. Espacio libre alrededor de los brazos")
    print("  3. Alguien con el mando: L2+B = emergencia, flecha abajo = cancelar el gesto")
    print("=" * 72)
    senales = ma.Senales("test_poses")
    senales.instalar()
    listo = ma.arrancar(a, senales)
    if listo is None:
        return
    robot, brazos, manos = listo
    try:
        listar(poses_dir)
        while not senales.pedida:
            senales.en_espera = True
            try:
                op = input("\nNúmero de rutina / l / x: ").strip().lower()
            except (ma.Salir, EOFError):
                break
            finally:
                senales.en_espera = False
            if op == "x":
                break
            if op == "l":
                listar(poses_dir)
                continue
            if not op.isdigit():
                print("[WARN] Usa un número, l o x.")
                continue
            ruta = ma.catalogo(poses_dir).get(int(op))
            if ruta is None:
                print(f"[WARN] No hay rutina {op}_*.json en {poses_dir}")
                continue
            ma.ejecutar_rutina(robot, brazos, manos, ruta, lento=a.lento, registrar=True)
    finally:
        manos.cerrar()
        print("[INFO] Fin: brazos con Unitree, manos con su SPEED_SET de antes.")


if __name__ == "__main__":
    main()
