#!/usr/bin/env python3
# -----------------------------------------------------------------------------
# Ejecutor de poses con el MANDO, en MOTION MODE: el robot de pie (FSM 201) con
# la locomoción de Unitree, y al pulsar una combinación hace la rutina asociada
# (brazos por rt/arm_sdk, manos por Modbus). Entre gesto y gesto no publica nada:
# los brazos son de Unitree. Detalle del motor: motion_arm_sdk.py.
#
#   python ejecutor_poses.py                 eth0 y las rutinas de poses/
#   python ejecutor_poses.py --sin-manos     solo brazos
#   python ejecutor_poses.py --en-seco       solo lee el mando y dice qué haría (no mueve nada)
#
# En el mando: la combinación de la tabla COMBOS hace su rutina; FLECHA ABAJO cancela
# el gesto en curso (brazos a la postura de Unitree, manos abiertas); L2+B es la
# parada de emergencia de siempre. Ctrl+C (o cortar el SSH) termina: si hay un
# gesto en curso, primero vuelve a la postura de Unitree con las manos abiertas.
# -----------------------------------------------------------------------------
from __future__ import annotations

import argparse
import time
from pathlib import Path

import motion_arm_sdk as ma

# =============================================================================
# COMBINACIÓN DEL MANDO -> NÚMERO DE RUTINA (poses/<número>_*.json)
#
# Para cambiar o añadir un gesto, edita esta tabla. Botones: R1 L1 R2 L2 start
# select F1 F3 A B X Y up down left right, unidos con '+'. La combinación tiene
# que ir EXACTA: sin ningún otro botón pulsado.
#
# No uses las de fábrica en Motion Mode: L2+B, L2+Y, L2+UP, L2+R2, L2+A, R2+X,
# START, SELECT+Y, SELECT+A, ni A, B, X o Y solos (altura y elevación de pierna).
# 'down' solo está reservado: cancela. R1 o L1 con A, B, X o Y está sin comprobar
# (puede que el firmware también los atienda): mejor con flechas.
# =============================================================================
COMBOS = {
    "R1+up": 1,
    "R1+right": 2,
    "R1+down": 3,
    "R1+left": 4,
    "L1+up": 6,
}
# =============================================================================

HZ_MANDO = 50


def tabla(poses_dir: Path, mascaras: dict):
    rutinas = ma.catalogo(poses_dir)
    print("\n" + "=" * 72)
    print("EJECUTOR DE POSES EN MOTION MODE  (flecha abajo = cancelar · L2+B = emergencia)")
    print("=" * 72)
    print(f"Carpeta de rutinas: {poses_dir}")
    for combo, n in COMBOS.items():
        r = rutinas.get(n)
        print(f"  {combo:12s} -> {n:2d}  {r.name if r else '(no existe: no hará nada)'}")
    print("-" * 72)
    print("Esperando al mando. Ctrl+C para salir.")


def en_seco(a, poses_dir: Path, mascaras: dict, senales: ma.Senales):
    """Solo lee el mando: dice qué rutina haría cada combinación, sin publicar nada ni tocar las manos."""
    robot = ma.Robot(a.interface)
    t0 = time.time()
    while robot.ultimo()[0] is None and time.time() - t0 < 8.0:
        time.sleep(0.05)
    if robot.ultimo()[0] is None:
        raise SystemExit(f"No llega rt/lowstate en 8 s (¿interfaz {a.interface}?)")
    tabla(poses_dir, mascaras)
    print("EN SECO: no se mueve nada. Pulsa las combinaciones para comprobarlas.")
    modo = {n: ma.mascara(c) for n, c in ma.COMBOS_DE_MODO.items()}
    anterior = 0
    while not senales.pedida:
        time.sleep(1.0 / HZ_MANDO)
        teclas = ma.teclas_de(robot.ultimo()[0])
        if teclas != anterior and teclas:
            nombres = "+".join(b for b, bit in ma.BOTONES.items() if teclas & (1 << bit))
            pulsada = next((c for c, m in mascaras.items() if teclas == m), None)
            if pulsada:
                ruta = ma.catalogo(poses_dir).get(COMBOS[pulsada])
                que = f"haría la rutina {COMBOS[pulsada]} ({ruta.name if ruta else 'no existe'})"
            elif ma.sola(teclas, "down"):
                que = "cancelaría el gesto en curso"
            elif any((teclas & m) == m for m in modo.values()):
                que = "cambio de modo de fábrica: soltaría los brazos"
            else:
                que = "nada"
            print(f"  [{teclas:#06x}] {nombres:24s} -> {que}")
        anterior = teclas
    print(f"\n[INFO] {senales.pedida}: salgo (en seco, no se movió nada).")


def main():
    ap = argparse.ArgumentParser(description="Ejecutar rutinas con el mando, en Motion Mode (rt/arm_sdk).")
    ma.argumentos_comunes(ap)
    ap.add_argument("--en-seco", action="store_true", help="solo lee el mando y dice qué haría, sin mover nada")
    a = ap.parse_args()
    poses_dir = Path(a.poses).expanduser().resolve()
    try:
        mascaras = {combo: ma.mascara(combo) for combo in COMBOS}
    except ValueError as e:
        raise SystemExit(f"Tabla COMBOS: {e}")
    reservadas = {ma.mascara("down")} | {ma.mascara(c) for c in ma.COMBOS_DE_MODO.values()}
    for combo, m in mascaras.items():
        if m in reservadas:
            raise SystemExit(f"Tabla COMBOS: '{combo}' está reservada (cancelar o cambio de modo de fábrica)")

    if a.en_seco:
        senales = ma.Senales("ejecutor_poses")
        senales.instalar()
        return en_seco(a, poses_dir, mascaras, senales)

    print("=" * 72)
    print("H1-2 - ejecutor de poses con el mando, en MOTION MODE")
    print("  1. Robot DE PIE en Motion Mode (FSM 201, L2+UP)")
    print("  2. Espacio libre alrededor de los brazos")
    print("  3. Alguien con el mando: L2+B = emergencia, flecha abajo = cancelar el gesto")
    print("=" * 72)
    senales = ma.Senales("ejecutor_poses")
    senales.instalar()
    listo = ma.arrancar(a, senales)
    if listo is None:
        return
    robot, brazos, manos = listo
    try:
        tabla(poses_dir, mascaras)
        anterior = 0
        while not senales.pedida:
            time.sleep(1.0 / HZ_MANDO)
            s, _ = robot.ultimo()
            if s is None:
                continue
            teclas = ma.teclas_de(s)
            pulsada = next((c for c, m in mascaras.items() if teclas == m and anterior != m), None)
            anterior = teclas
            if pulsada is None:
                continue
            n = COMBOS[pulsada]
            ruta = ma.catalogo(poses_dir).get(n)       # se relee: vale copiar rutinas con el ejecutor en marcha
            if ruta is None:
                print(f"\n[{pulsada}] No hay rutina {n}_*.json en {poses_dir}.")
                continue
            print(f"\n[{pulsada}] -> {ruta.name}")
            ma.ejecutar_rutina(robot, brazos, manos, ruta)
            if not senales.pedida:
                print("\nEsperando al mando. Ctrl+C para salir.")
            anterior = ma.teclas_de(robot.ultimo()[0])  # lo que siga pulsado al terminar no dispara otra
    finally:
        if senales.pedida:
            print(f"\n[INFO] {senales.pedida}: salgo.")
        manos.cerrar()
        print("[INFO] Fin: brazos con Unitree, manos con su SPEED_SET de antes.")


if __name__ == "__main__":
    main()
