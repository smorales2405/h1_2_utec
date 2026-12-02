#!/usr/bin/env python3
"""Rutinas de poses en MOTION MODE: brazos por rt/arm_sdk y manos por Modbus, con la locomoción activa.

Lo comparten test_poses.py y ejecutor_poses.py. A diferencia del selector (rt/lowcmd, Debug, robot colgado
sin equilibrio), aquí el control de marcha de Unitree sigue manteniendo al robot de pie (FSM 201) y nosotros
solo MEZCLAMOS los brazos: el peso viaja en el q del motor 27 (0 = brazos de Unitree, 1 = los nuestros).

Lo que se copia del six_seven (~/h1_2_six_seven en el robot, robot_onboard/ en el repo), que ya funciona así:
  - el mensaje: los 35 motores inicializados en su posición medida con kp = kd = 0, y solo los que se mandan
    con ganancias; mode_pr 0, mode_machine leído, CRC; 250 Hz;
  - las ganancias `tuned` de su gains.yaml (kp 280 en hombros pitch/roll, 126 en hombro yaw y codo, 100 en
    muñecas; cintura kp 200 / kd 2);
  - los cortes de seguridad: estado sin llegar 0.5 s, par por encima del 70 % de su máximo 0.3 s, 80 °C, y las
    combinaciones de cambio de modo del mando (sueltan los brazos al momento).

Lo propio:
  - Empieza y termina en la postura de Unitree: toma los brazos sosteniendo la postura MEDIDA (la que tiene el
    control de Unitree), recorre los pasos y vuelve a esa misma postura antes de bajar el peso.
  - Interpolación coseno entre pasos: el mismo camino en las juntas que el selector y el editor (las
    colisiones revisadas siguen valiendo), pero con velocidad cero en cada paso; se manda también dq.
  - La cintura (12) NO sigue a la rutina: se sujeta donde está, como hace el six_seven. Dejarla fuera de
    rt/arm_sdk no está probado (con peso 1 podría quedar sin rigidez mientras el robot se equilibra).
  - Flecha abajo (sola) cancela: brazos a la postura de Unitree y manos abiertas, y se suelta. Lo mismo con
    Ctrl+C, SIGTERM o si se corta el SSH (SIGHUP; la salida pasa a registros/).
  - Si el tronco se inclina más de INCLINACION_MAX, el peso baja a 0 en T_SOLTAR_YA: los brazos vuelven de
    golpe al control de Unitree (es la forma más rápida de devolverle el equilibrio) y las manos se abren.
  - Antes de cada gesto: FSM 201 (lee_fsm de ~/robotics40), el control de Unitree publicando rt/lowcmd,
    motores sin fallo y el tronco derecho.
"""
from __future__ import annotations

import csv
import json
import math
import os
import re
import signal
import struct
import subprocess
import sys
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

AQUI = Path(__file__).resolve().parent
sys.path.insert(0, str(AQUI))

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber  # noqa: E402
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_                                     # noqa: E402
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_                                  # noqa: E402
from unitree_sdk2py.utils.crc import CRC                                                               # noqa: E402

import gestos_mano as gm                                                                               # noqa: E402
import h1_2_robot_selector_manos as sel                                                                # noqa: E402

# ----------------------------------------------------------------------------- juntas y ganancias
TORSO = 12
BRAZOS = tuple(range(13, 27))
MANDADAS = BRAZOS + (TORSO,)            # lo que va por rt/arm_sdk
PESO = 27                               # el peso de la mezcla viaja en el q de este motor
PIERNAS = tuple(range(12))

# `tuned` de ~/h1_2_six_seven/gains.yaml (kp, kd)
GANANCIAS = {
    13: (280.0, 13.5), 14: (280.0, 13.5), 15: (126.0, 13.5), 16: (126.0, 13.5),
    17: (100.0, 4.0), 18: (100.0, 4.0), 19: (100.0, 9.0),
    20: (280.0, 13.5), 21: (280.0, 9.0), 22: (126.0, 13.5), 23: (126.0, 13.5),
    24: (100.0, 9.0), 25: (100.0, 6.0), 26: (100.0, 9.0),
    TORSO: (200.0, 2.0),
}
# par máximo del URDF (N·m), como joints.py del six_seven
PAR_MAX = {TORSO: 200.0, 13: 40.0, 14: 40.0, 15: 18.0, 16: 18.0, 17: 19.0, 18: 19.0, 19: 19.0,
           20: 40.0, 21: 40.0, 22: 18.0, 23: 18.0, 24: 19.0, 25: 19.0, 26: 19.0}

HZ = 250
FRACCION_PAR, T_PAR = 0.7, 0.3          # par > 70 % de su máximo durante 0.3 s -> soltar
TEMP_MAX = 80.0                          # °C
T_ESTADO = 0.5                           # s sin rt/lowstate -> soltar
T_TOMAR = 2.0                            # s: peso 0 -> 1 sosteniendo la postura medida
T_SOLTAR = 2.0                           # s: peso 1 -> 0 al terminar
T_SOLTAR_YA = 0.5                        # s: peso 1 -> 0 en una emergencia
T_VUELTA = 3.0                           # s: de vuelta a la postura de Unitree (también al cancelar)
INCLINACION_MAX = 15.0                   # grados de roll o pitch del tronco
MAX_ERR_BRAZO = 0.20                     # rad: si tras el primer paso el brazo no sigue, rt/arm_sdk no tiene efecto
PASOS_GRADOS = 8.0                       # grados: si una junta de las piernas se aparta más, seguramente dio pasos
HZ_CONTROL_MIN = 100.0                   # el control de Unitree publica rt/lowcmd a ~500 Hz
DUR_MIN_PRIMERO = sel.DURACION_MINIMA_PRIMER_MOVIMIENTO
LEE_FSM = Path.home() / "robotics40" / "lectores_h1_2" / "build" / "lee_fsm"
REGISTROS = AQUI / "registros"

# ----------------------------------------------------------------------------- mando
# Bits de `wireless_remote` (bytes 2-3), verificados sobre el robot por el six_seven.
BOTONES = {"R1": 0, "L1": 1, "start": 2, "select": 3, "R2": 4, "L2": 5, "F1": 6, "F3": 7,
           "A": 8, "B": 9, "X": 10, "Y": 11, "up": 12, "right": 13, "down": 14, "left": 15}
MODIFICADORES = sum(1 << BOTONES[b] for b in ("L1", "L2", "R1", "R2"))
# Combinaciones de fábrica que cambian el modo: si aparecen durante un gesto, se suelta al momento.
COMBOS_DE_MODO = {"L2+B (amortiguación)": "L2+B", "L2+Y (par cero)": "L2+Y", "L2+up (preparado)": "L2+up",
                  "R2+X (movimiento)": "R2+X", "L2+R2 (Debug)": "L2+R2"}


def mascara(combo: str) -> int:
    m = 0
    for parte in combo.replace(" ", "").split("+"):
        b = next((b for b in BOTONES if b.lower() == parte.lower()), None)
        if b is None:
            raise ValueError(f"botón desconocido '{parte}' en '{combo}' (botones: {', '.join(BOTONES)})")
        m |= 1 << BOTONES[b]
    return m


def sola(teclas: int, boton: str) -> bool:
    """El botón pulsado sin L1, L2, R1 ni R2 (con ellos son combinaciones de fábrica)."""
    return bool(teclas & (1 << BOTONES[boton])) and not (teclas & MODIFICADORES)


def teclas_de(estado) -> int:
    b = bytes(bytearray(estado.wireless_remote))
    return struct.unpack_from("<H", b, 2)[0] if len(b) >= 4 else 0


class Cancelado(Exception):
    """Flecha abajo o una señal: volver a la postura de Unitree con calma."""


class Aborto(Exception):
    """Emergencia: el peso ya está bajando deprisa."""


class Salir(Exception):
    """Una señal mientras se espera en la terminal."""


# ----------------------------------------------------------------------------- señales
class Senales:
    """Ctrl+C, SIGTERM y SIGHUP (se cortó el SSH) piden terminar. Con SIGHUP, la salida pasa a un archivo:
    la terminal ya no existe y escribir en ella haría fallar el cierre."""

    def __init__(self, nombre: str):
        self.pedida: str | None = None
        self.en_espera = False
        self.registro = REGISTROS / f"{nombre}_{datetime.now().strftime('%Y%m%d_%H%M%S')}.log"

    def instalar(self):
        for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(s, self._al_recibir)

    def _al_recibir(self, signum, _frame):
        nombre = signal.Signals(signum).name
        if signum == signal.SIGHUP:
            REGISTROS.mkdir(exist_ok=True)
            f = open(self.registro, "a", buffering=1, encoding="utf-8")
            sys.stdout = sys.stderr = f
            print(f"\n[{datetime.now():%H:%M:%S}] SIGHUP: se cortó la terminal; sigue aquí.")
        self.pedida = self.pedida or nombre
        if self.en_espera:
            raise Salir(nombre)


# ----------------------------------------------------------------------------- estado del robot
class Robot:
    """rt/lowstate y el rt/lowcmd del control de Unitree. Solo lee."""

    def __init__(self, iface: str):
        self.iface, self.sim = iface, iface == "lo"
        ChannelFactoryInitialize(1 if self.sim else 0, iface)
        self._cerrojo = threading.Lock()
        self.estado, self.t_estado = None, 0.0
        self._t_control = deque(maxlen=2000)
        self._sub = ChannelSubscriber("rt/lowstate", LowState_)
        self._sub.Init(self._al_estado, 10)
        self._sub_cmd = ChannelSubscriber("rt/lowcmd", LowCmd_)
        self._sub_cmd.Init(self._al_lowcmd, 10)
        self.aviso_fsm = False

    def _al_estado(self, m):
        with self._cerrojo:
            self.estado, self.t_estado = m, time.monotonic()

    def _al_lowcmd(self, _m):
        self._t_control.append(time.monotonic())

    def ultimo(self):
        with self._cerrojo:
            return self.estado, self.t_estado

    def hz_control(self, ventana: float = 1.0) -> float:
        """Mensajes por segundo del control de Unitree en rt/lowcmd (nosotros nunca publicamos ahí)."""
        desde = time.monotonic() - ventana
        return sum(1 for t in list(self._t_control) if t >= desde) / ventana

    def fallos(self, s) -> list[int]:
        return [i for i in range(27) if s.motor_state[i].motorstate != 0]

    @staticmethod
    def inclinacion(s) -> tuple[float, float, float]:
        r, p, y = (math.degrees(x) for x in s.imu_state.rpy)
        return r, p, y

    def fsm(self) -> int | None:
        """FSM con lee_fsm (C++, solo lectura, ~0.1 s). None si no se puede leer."""
        if self.sim or not LEE_FSM.is_file():
            return None
        env = {k: v for k, v in os.environ.items() if k not in ("CYCLONEDDS_URI", "RMW_IMPLEMENTATION")}
        try:
            out = subprocess.run([str(LEE_FSM), self.iface], capture_output=True, text=True, timeout=5, env=env).stdout
        except (subprocess.TimeoutExpired, OSError):
            return None
        m = re.search(r"GetFsmId\s*->\s*ret=0\s+valor=(-?\d+)", out)
        return int(m.group(1)) if m else None

    def comprobar_inicio(self) -> list[str]:
        """Problemas que impiden empezar ([] = todo bien). Tarda unos 4 s."""
        problemas = []
        t0 = time.monotonic()
        while self.ultimo()[0] is None and time.monotonic() - t0 < 8.0:
            time.sleep(0.05)
        s, _ = self.ultimo()
        if s is None:
            return [f"no llega rt/lowstate en 8 s (¿interfaz {self.iface}?)"]
        if self.fallos(s):
            problemas.append(f"motores con fallo: {self.fallos(s)}")
        if not self.sim:
            from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
            msc = MotionSwitcherClient()
            msc.SetTimeout(3.0)
            msc.Init()
            status, result = msc.CheckMode()
            nombre = (result or {}).get("name")
            if status != 0:
                problemas.append(f"el MotionSwitcher no responde (CheckMode {status})")
            elif not nombre:
                problemas.append("el robot está en Debug (CheckMode vacío): rt/arm_sdk no hace nada así. "
                                 "Reinícialo para volver a Motion Mode.")
        # otro programa en rt/arm_sdk (el six_seven, el otro script...): antes de crear nuestro publicador
        otros = [0]
        espia = ChannelSubscriber("rt/arm_sdk", LowCmd_)
        espia.Init(lambda _m: otros.__setitem__(0, otros[0] + 1), 10)
        time.sleep(2.0)
        espia.Close()
        if otros[0]:
            problemas.append(f"otro programa publica en rt/arm_sdk ({otros[0]} mensajes en 2 s): ciérralo antes")
        hz = self.hz_control()
        if hz < HZ_CONTROL_MIN:
            problemas.append(f"el control de Unitree no publica rt/lowcmd ({hz:.0f} Hz): ¿está en Motion Mode?")
        problema = self.comprobar_fsm()
        if problema:
            problemas.append(problema)
        return problemas

    def comprobar_fsm(self) -> str | None:
        f = self.fsm()
        if f is None:
            if not self.sim and not self.aviso_fsm:
                print(f"[AVISO] No puedo leer la FSM ({LEE_FSM}): no se comprueba que esté en 201.")
                self.aviso_fsm = True
            return None
        if f not in (201, 204):
            return f"la FSM es {f}, no 201: pon el robot de pie en Motion Mode (L2+UP)"
        return None

    def comprobar_gesto(self) -> str | None:
        """Antes de cada gesto. None si se puede."""
        s, t = self.ultimo()
        if s is None or time.monotonic() - t > T_ESTADO:
            return "rt/lowstate no llega"
        if self.fallos(s):
            return f"motores con fallo: {self.fallos(s)}"
        roll, pitch, _ = self.inclinacion(s)
        if max(abs(roll), abs(pitch)) > INCLINACION_MAX:
            return f"el tronco está inclinado (roll {roll:+.1f}°, pitch {pitch:+.1f}°)"
        hz = self.hz_control()
        if hz < HZ_CONTROL_MIN:
            return f"el control de Unitree no publica rt/lowcmd ({hz:.0f} Hz)"
        return self.comprobar_fsm()


# ----------------------------------------------------------------------------- brazos por rt/arm_sdk
class Brazos:
    """El lazo de rt/arm_sdk a 250 Hz: interpolación, peso y vigilancia. Solo publica entre tomar() y soltar()."""

    def __init__(self, robot: Robot, senales: Senales | None = None):
        self.robot, self.senales = robot, senales
        self.lim = {j: (lo + sel.MARGEN, hi - sel.MARGEN) for j, (lo, hi) in sel.LIMITES.items()}
        self.combos_modo = {n: mascara(c) for n, c in COMBOS_DE_MODO.items()}
        self.crc = CRC()
        self.msg = unitree_hg_msg_dds__LowCmd_()
        self.pub = ChannelPublisher("rt/arm_sdk", LowCmd_)
        self.pub.Init()
        self._cerrojo = threading.Lock()
        self._hilo = None
        self.activo = False
        self.registro = None                    # lista de filas CSV si se pide registrar

    # ------------------------------------------------- tomar y soltar
    def tomar(self):
        s, _ = self.robot.ultimo()
        self.msg.mode_pr = 0
        self.msg.mode_machine = s.mode_machine
        for i in range(35):
            c = self.msg.motor_cmd[i]
            c.mode, c.q, c.dq, c.tau, c.kp, c.kd = 1, float(s.motor_state[i].q), 0.0, 0.0, 0.0, 0.0
        q = {i: float(s.motor_state[i].q) for i in MANDADAS}
        with self._cerrojo:
            self.q_unitree = {i: q[i] for i in BRAZOS}       # la postura de Unitree: aquí se vuelve
            self.q_des = dict(q)
            self.dq_des = {i: 0.0 for i in MANDADAS}
            self.tramo = None                               # (q0, q1, T, t0)
            self.peso, self.peso_obj, self.vel_peso = 0.0, 1.0, 1.0 / T_TOMAR
            self.aborto: str | None = None
            self.cancelado: str | None = None
            self.par_alto = {}
            self.primer_movimiento = True
            self.piernas0 = [float(s.motor_state[i].q) for i in PIERNAS]
            self.yaw0 = self.robot.inclinacion(s)[2]
            self.t_inicio = time.monotonic()
        self.reiniciar_medidas()
        self.activo = True
        self._hilo = threading.Thread(target=self._lazo, daemon=True)
        self._hilo.start()
        self._esperar_peso(T_TOMAR + 0.3, cancelable=True)

    def soltar(self, rapido: bool = False):
        """Peso a 0 en rampa y deja de publicar: los brazos vuelven al control de Unitree."""
        with self._cerrojo:
            self.peso_obj, self.vel_peso = 0.0, 1.0 / (T_SOLTAR_YA if rapido else T_SOLTAR)
            self.tramo = None
        if self._hilo is not None:
            self._hilo.join(timeout=(T_SOLTAR_YA if rapido else T_SOLTAR) + 2.0)
        self._hilo = None
        self.activo = False

    def _esperar_peso(self, plazo: float, cancelable: bool):
        t0 = time.monotonic()
        while time.monotonic() - t0 < plazo:
            self._revisar(cancelable)
            time.sleep(0.01)

    # ------------------------------------------------- movimiento
    def mover(self, objetivo: dict, duracion: float, cancelable: bool = True) -> list:
        """A `objetivo` ({junta 13-26: rad}) en `duracion` s con perfil coseno. Las juntas que no vienen se
        quedan; la cintura no se toca. Devuelve las juntas recortadas a los límites del selector."""
        recortados = []
        with self._cerrojo:
            q0 = {i: self.q_des[i] for i in BRAZOS}
            q1 = dict(q0)
            for k, v in objetivo.items():
                j = int(k)
                if j in BRAZOS:
                    lo, hi = self.lim[j]
                    q1[j] = min(max(float(v), lo), hi)
                    if abs(q1[j] - float(v)) > 1e-6:
                        recortados.append((j, round(float(v), 3), round(q1[j], 3)))
            T = max(float(duracion), 0.02)
            if self.primer_movimiento:
                T = max(T, DUR_MIN_PRIMERO)
                self.primer_movimiento = False
            self.tramo = (q0, q1, T, time.monotonic())
            self.ultima_duracion = T
        while True:
            self._revisar(cancelable)
            with self._cerrojo:
                if self.tramo is None or time.monotonic() - self.tramo[3] >= self.tramo[2]:
                    break
            time.sleep(0.01)
        return recortados

    def _revisar(self, cancelable: bool):
        if self.aborto:
            raise Aborto(self.aborto)
        if cancelable and self.cancelado:
            raise Cancelado(self.cancelado)
        if cancelable and self.senales is not None and self.senales.pedida:
            raise Cancelado(f"señal {self.senales.pedida}")

    # ------------------------------------------------- medidas
    def reiniciar_medidas(self):
        with self._cerrojo:
            self.medidas = {"inclinacion": 0.0, "roll": 0.0, "pitch": 0.0, "yaw_max": 0.0,
                            "piernas": 0.0, "err_brazo": 0.0, "par": 0.0}

    def medidas_actuales(self) -> dict:
        with self._cerrojo:
            return dict(self.medidas)

    def error_brazos(self) -> tuple[int, float]:
        s, _ = self.robot.ultimo()
        with self._cerrojo:
            e = {i: abs(self.q_des[i] - float(s.motor_state[i].q)) for i in BRAZOS}
        j = max(e, key=e.get)
        return j, e[j]

    # ------------------------------------------------- lazo
    def _lazo(self):
        siguiente = time.monotonic()
        while True:
            try:
                if not self._ciclo():
                    return
            except Exception as e:                       # nunca dejar de publicar sin bajar el peso
                with self._cerrojo:
                    self.aborto = self.aborto or f"fallo en el lazo: {type(e).__name__}: {e}"
                    self.peso_obj, self.vel_peso = 0.0, 1.0 / T_SOLTAR_YA
            siguiente += 1.0 / HZ
            espera = siguiente - time.monotonic()
            if espera > 0:
                time.sleep(espera)
            else:
                siguiente = time.monotonic()

    def _emergencia(self, motivo: str):
        """Con el cerrojo tomado."""
        if self.aborto is None:
            self.aborto = motivo
            self.peso_obj, self.vel_peso = 0.0, 1.0 / T_SOLTAR_YA
            self.tramo = None

    def _ciclo(self) -> bool:
        ahora = time.monotonic()
        s, t_s = self.robot.ultimo()
        with self._cerrojo:
            # consigna
            if self.tramo is not None:
                q0, q1, T, t0 = self.tramo
                x = min(max((ahora - t0) / T, 0.0), 1.0)
                c, v = 0.5 - 0.5 * math.cos(math.pi * x), (math.pi / (2.0 * T)) * math.sin(math.pi * x)
                for i in BRAZOS:
                    self.q_des[i] = q0[i] + (q1[i] - q0[i]) * c
                    self.dq_des[i] = (q1[i] - q0[i]) * v if 0.0 < x < 1.0 else 0.0
            # vigilancia (solo mientras no se esté soltando ya por una emergencia)
            if self.aborto is None:
                if ahora - t_s > T_ESTADO:
                    self._emergencia(f"rt/lowstate lleva {ahora - t_s:.2f} s sin llegar")
                else:
                    self._vigilar(s, ahora)
            # peso
            paso = self.vel_peso / HZ
            self.peso = (min(self.peso_obj, self.peso + paso) if self.peso < self.peso_obj
                         else max(self.peso_obj, self.peso - paso))
            peso, q_des, dq_des = self.peso, dict(self.q_des), dict(self.dq_des)
            terminado = self.peso_obj == 0.0 and peso <= 0.0
        for i in MANDADAS:
            c = self.msg.motor_cmd[i]
            kp, kd = GANANCIAS[i]
            c.mode, c.q, c.dq, c.tau, c.kp, c.kd = 1, float(q_des[i]), float(dq_des[i]), 0.0, kp, kd
        self.msg.motor_cmd[PESO].q = float(peso)
        self.msg.crc = self.crc.Crc(self.msg)
        self.pub.Write(self.msg)
        if self.registro is not None and s is not None:
            r, p, y = self.robot.inclinacion(s)
            self.registro.append([round(ahora - self.t_inicio, 4), round(peso, 3), round(r, 2), round(p, 2), round(y, 2)]
                                 + [round(q_des[i], 4) for i in BRAZOS]
                                 + [round(float(s.motor_state[i].q), 4) for i in BRAZOS + (TORSO,) + PIERNAS])
        return not terminado

    def _vigilar(self, s, ahora):
        """Con el cerrojo tomado: emergencias, cancelación y medidas de equilibrio."""
        teclas = teclas_de(s)
        for nombre, m in self.combos_modo.items():
            if (teclas & m) == m:
                return self._emergencia(f"el mando pidió {nombre}")
        if sola(teclas, "down") and self.cancelado is None:
            self.cancelado = "flecha abajo"
        fallos = [i for i in range(27) if s.motor_state[i].motorstate != 0]
        if fallos:
            return self._emergencia(f"motores con fallo: {fallos}")
        for i in MANDADAS:
            tau = abs(float(s.motor_state[i].tau_est))
            if tau > FRACCION_PAR * PAR_MAX[i]:
                if ahora - self.par_alto.setdefault(i, ahora) > T_PAR:
                    return self._emergencia(f"junta {i} {T_PAR} s por encima del {FRACCION_PAR:.0%} de su par "
                                            f"({tau:.1f} de {PAR_MAX[i]:.0f} N·m)")
            else:
                self.par_alto.pop(i, None)
            if float(s.motor_state[i].temperature[0]) > TEMP_MAX:
                return self._emergencia(f"junta {i} a {s.motor_state[i].temperature[0]} °C")
        r, p, y = (math.degrees(x) for x in s.imu_state.rpy)
        m = self.medidas
        m["roll"], m["pitch"] = max(m["roll"], abs(r)), max(m["pitch"], abs(p))
        m["inclinacion"] = max(m["roll"], m["pitch"])
        dy = (y - self.yaw0 + 180.0) % 360.0 - 180.0
        m["yaw_max"] = dy if abs(dy) > abs(m["yaw_max"]) else m["yaw_max"]
        m["piernas"] = max(m["piernas"], max(abs(math.degrees(float(s.motor_state[i].q) - self.piernas0[i]))
                                             for i in PIERNAS))
        m["par"] = max(m["par"], max(abs(float(s.motor_state[i].tau_est)) / PAR_MAX[i] for i in BRAZOS))
        if max(abs(r), abs(p)) > INCLINACION_MAX:
            return self._emergencia(f"el tronco se inclinó {max(abs(r), abs(p)):.1f}° (> {INCLINACION_MAX:.0f}°)")


# ----------------------------------------------------------------------------- manos
class Manos:
    """Las dos manos Inspire (la clase Mano del selector), con un hilo por mano y paso."""

    def __init__(self):
        self.manos: dict[str, sel.Mano] = {}
        self._hilos: list = []

    def conectar(self, ips: dict, puerto: int) -> bool:
        for lado, ip in ips.items():
            try:
                self.manos[lado] = sel.Mano(lado, ip, puerto)
            except Exception as e:
                print(f"[ERROR] Mano {lado}: {e}")
                self.cerrar()
                return False
            print(f"[OK] Mano {lado} ({ip}): sin err.")
        return True

    def preparar(self):
        for m in self.manos.values():
            m.preparar()

    def lanzar(self, manos: dict | None, duracion: float):
        self.esperar()
        for lado, q in (manos or {}).items():
            m = self.manos.get(lado)
            if m is None or m.detenida:
                continue
            h = threading.Thread(target=m.tramo, args=(q, duracion), daemon=True)
            h.start()
            self._hilos.append((m, h))

    def esperar(self) -> list[str]:
        avisos = []
        for m, h in self._hilos:
            h.join()
            if m.detenida:
                avisos.append(f"[MANOS] {m.lado} PARADA: {m.detenida}")
        self._hilos = []
        return avisos

    def abrir(self, duracion: float = sel.T_ABRIR) -> threading.Thread:
        """Cancela lo que estén haciendo y las abre, en un hilo: los brazos pueden volver a la vez."""
        def _abrir():
            for m, h in self._hilos:
                m.cancelar = True
            for m, h in self._hilos:
                h.join(timeout=5.0)
            self._hilos = []
            for m in self.manos.values():
                m.cancelar, m.detenida = False, ""
            self.lanzar({lado: gm.gesto("abierta") for lado in self.manos}, duracion)
            self.esperar()
        h = threading.Thread(target=_abrir, daemon=True)
        h.start()
        return h

    def cerrar(self):
        for m in self.manos.values():
            try:
                m.restaurar()
            except Exception as e:
                print(f"[WARN] Mano {m.lado}: no se pudo restaurar SPEED_SET ({e}).")
            try:
                m.cerrar()
            except Exception:
                pass
        self.manos = {}


# ----------------------------------------------------------------------------- rutinas
def catalogo(poses_dir: Path) -> dict[int, Path]:
    salida = {}
    for f in sorted(poses_dir.glob("*.json")):
        m = re.match(r"^\s*(\d+)_", f.name)
        if m:
            salida.setdefault(int(m.group(1)), f)
    return salida


def cargar_rutina(ruta: Path) -> dict:
    """Como load_routine del selector: robot H1-2 y manos válidas."""
    rutina = json.loads(ruta.read_text(encoding="utf-8"))
    if rutina.get("robot") not in (None, "unitree_h1_2"):
        raise ValueError(f"{ruta.name} es para '{rutina.get('robot')}', no para el H1-2")
    if not rutina.get("pasos"):
        raise ValueError(f"{ruta.name} no tiene pasos")
    for n, paso in enumerate(rutina["pasos"], 1):
        for lado, q in (paso.get("manos") or {}).items():
            if lado not in gm.LADOS:
                raise ValueError(f"paso {n}: mano '{lado}' desconocida (izq o der)")
            gm.normalizar(q)
    return rutina


def _texto_medidas(m: dict, err: tuple[int, float] | None = None) -> str:
    t = (f"inclinación máx {m['inclinacion']:.1f}° (roll {m['roll']:.1f}, pitch {m['pitch']:.1f}), "
         f"giro desde el inicio {m['yaw_max']:+.1f}°, piernas hasta {m['piernas']:.1f}°")
    if m["piernas"] > PASOS_GRADOS:
        t += " (seguramente dio pasos)"
    if err is not None:
        t += f", error brazo {math.degrees(err[1]):.1f}° (junta {err[0]})"
    return t


def ejecutar_rutina(robot: Robot, brazos: Brazos, manos: Manos, ruta: Path, lento: float = 1.0,
                    registrar: bool = False) -> bool:
    """Toma los brazos, recorre la rutina y vuelve a la postura de Unitree con las manos abiertas.
    True si terminó entera; False si se canceló, abortó o no se pudo empezar."""
    try:
        rutina = cargar_rutina(ruta)
    except (ValueError, KeyError, OSError, json.JSONDecodeError) as e:
        print(f"[ERROR] {e}")
        return False
    problema = robot.comprobar_gesto()
    if problema:
        print(f"[NO EMPIEZA] {problema}.")
        return False
    pasos = rutina["pasos"]
    print(f"\n[RUTINA] {ruta.name}: {len(pasos)} pasos{f', {lento:g} veces más lenta' if lento != 1 else ''}. "
          f"Flecha abajo cancela; L2+B, emergencia.")
    brazos.registro = [] if registrar else None
    completa, emergencia = False, None
    try:
        brazos.tomar()
        print(f"  -> brazos tomados por rt/arm_sdk en {T_TOMAR:.0f} s (postura de Unitree)")
        for n, paso in enumerate(pasos, 1):
            dur = float(paso.get("duracion", 1.0)) * lento
            brazos.reiniciar_medidas()
            manos.lanzar(paso.get("manos"), dur)
            recortados = brazos.mover(paso.get("posiciones", {}), dur)
            avisos = manos.esperar()
            err = brazos.error_brazos()
            print(f"  -> {n:02d}. {paso.get('nombre', f'Paso {n}')} ({brazos.ultima_duracion:.1f} s): "
                  f"{_texto_medidas(brazos.medidas_actuales(), err)}")
            for a in avisos + ([f"[LÍMITE] recortados (junta, pedido, usado): {recortados}"] if recortados else []):
                print("       " + a)
            if n == 1 and err[1] > MAX_ERR_BRAZO:
                raise Cancelado(f"el brazo no sigue la consigna ({math.degrees(err[1]):.0f}° en la junta {err[0]}): "
                                f"rt/arm_sdk no tiene efecto (¿FSM fuera de 201?)")
        completa = True
    except Cancelado as c:
        print(f"[CANCELADO] {c}: vuelta a la postura de Unitree y manos abiertas.")
    except Aborto as a:
        emergencia = str(a)
    if emergencia is None:
        try:
            brazos.reiniciar_medidas()
            h = manos.abrir(sel.T_ABRIR * lento)
            brazos.mover(brazos.q_unitree, T_VUELTA * lento, cancelable=False)
            h.join()
            print(f"  -> vuelta a la postura de Unitree ({T_VUELTA * lento:.1f} s): "
                  f"{_texto_medidas(brazos.medidas_actuales())}")
            brazos.soltar()
            print(f"  -> brazos devueltos a Unitree (peso a 0 en {T_SOLTAR:.0f} s)")
        except Aborto as a:
            emergencia = str(a)
    if emergencia is not None:
        print(f"[EMERGENCIA] {emergencia}: peso a 0 en {T_SOLTAR_YA} s (los brazos vuelven a Unitree) y manos abiertas.")
        h = manos.abrir()
        brazos.soltar(rapido=True)
        h.join()
        completa = False
    if registrar and brazos.registro:
        _guardar_registro(ruta, brazos.registro, completa, emergencia)
    return completa


def _guardar_registro(ruta: Path, filas: list, completa: bool, emergencia: str | None):
    REGISTROS.mkdir(exist_ok=True)
    base = REGISTROS / f"test_{datetime.now():%Y%m%d_%H%M%S}_{ruta.stem}"
    cab = (["t", "peso", "roll", "pitch", "yaw"] + [f"q_cmd_{i}" for i in BRAZOS]
           + [f"q_{i}" for i in BRAZOS + (TORSO,) + PIERNAS])
    with open(f"{base}.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(cab)
        w.writerows(filas)
    resumen = {"rutina": ruta.name, "completa": completa, "emergencia": emergencia, "muestras": len(filas),
               "inclinacion_max": max(max(abs(r[2]), abs(r[3])) for r in filas)}
    Path(f"{base}.json").write_text(json.dumps(resumen, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"  -> registro: {base}.csv (250 Hz) y .json")


# ----------------------------------------------------------------------------- arranque común
def argumentos_comunes(ap):
    ap.add_argument("interface", nargs="?", default="eth0", help="eth0 en el robot; lo = robot simulado (dominio 1)")
    ap.add_argument("poses", nargs="?", default=str(AQUI / "poses"), help="carpeta de rutinas")
    ap.add_argument("--sin-manos", action="store_true", help="solo brazos: no conecta con las manos")
    ap.add_argument("--ip-izq", default=sel.IP_MANO["izq"])
    ap.add_argument("--ip-der", default=sel.IP_MANO["der"])
    ap.add_argument("--puerto-manos", type=int, default=sel.PUERTO_MANO)


def arrancar(a, senales: Senales):
    """Comprobaciones, manos y confirmación MOVER. Devuelve (robot, brazos, manos) o None."""
    robot = Robot(a.interface)
    print("[INFO] Comprobando el robot (unos 4 s, solo lectura)...")
    problemas = robot.comprobar_inicio()
    if problemas:
        for p in problemas:
            print(f"[ERROR] {p}")
        print("No se arranca.")
        return None
    s, _ = robot.ultimo()
    r, p, _ = Robot.inclinacion(s)
    print(f"[OK] Motion Mode: control de Unitree a {robot.hz_control():.0f} Hz, motores sin fallo, "
          f"tronco roll {r:+.1f}° pitch {p:+.1f}°, FSM {robot.fsm() or '(sin leer)'}.")
    manos = Manos()
    if not a.sin_manos and not manos.conectar({"izq": a.ip_izq, "der": a.ip_der}, a.puerto_manos):
        print("[ERROR] Sin las dos manos no se arranca. Para mover solo los brazos: --sin-manos")
        return None
    senales.en_espera = True
    try:
        ok = input("Escribe MOVER para empezar (cualquier otra cosa sale): ").strip() == "MOVER"
    except (Salir, EOFError):
        ok = False
    senales.en_espera = False
    if not ok:
        print("[INFO] Cancelado. No se ha mandado nada.")
        manos.cerrar()
        return None
    manos.preparar()
    return robot, Brazos(robot, senales), manos
