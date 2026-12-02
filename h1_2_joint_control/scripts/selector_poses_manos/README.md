# selector_poses_manos — rutinas de brazos y manos en el robot real

> **NUNCA SE HA EJECUTADO EN EL ROBOT.** Probado contra un robot y unas manos simulados (DDS en `lo`,
> Modbus TCP en local, 2026-10-01). Además, el selector de `code_cap` del que parte **tampoco ha movido
> nunca el robot**: la primera vez, colgado y con el responsable del laboratorio delante.

Es el selector de `code_cap/selector_poses_real/` con las **manos Inspire RH56DFTP**. Los brazos van igual
(las 27 juntas por `rt/lowcmd`, robot en Debug y **colgado**: en Debug las piernas no se sostienen); las
manos, por Modbus TCP. Las rutinas se diseñan en MuJoCo con `h1_2_mujoco/editor_mujoco.sh`.

Las mismas rutinas se ejecutan también en **Motion Mode**, con el robot de pie y la locomoción de Unitree
activa: `test_poses.sh` para probar si el robot hace el gesto sin perder el equilibrio, y `ejecutor_poses.sh`
para lanzarlas con el mando. Ver [Motion Mode](#motion-mode-test_poses-y-ejecutor_poses).

## Archivos

| Archivo | Qué es |
|---|---|
| `selector_manos.sh` | lanzador del selector (Debug, robot colgado), en el PC2 del robot |
| `test_poses.sh` / `test_poses.py` | probar rutinas en Motion Mode, en el PC2 |
| `ejecutor_poses.sh` / `ejecutor_poses.py` | lanzar rutinas con el mando en Motion Mode, en el PC2; la tabla `COMBOS` está al principio del `.py` |
| `motion_arm_sdk.py` | el motor de los dos anteriores: brazos por `rt/arm_sdk`, manos, mando, vigilancia |
| `generar_six_seven.py` | genera `poses/6_six_seven.json` a partir de los parámetros del six-seven original |
| `copiar_pose.sh` | copia una rutina de `poses/` al robot por su número (se ejecuta en el PC) |
| `h1_2_robot_selector_manos.py` | el selector |
| `gestos_mano.py` | gestos de mano y orden de `cerrada`; lo usa también el editor de MuJoCo |
| `conversion_angle_set.py` | radianes del URDF ↔ ANGLE_SET de la mano real |
| `poses/` | rutinas `.json`; `0_pose_segura.json` es la postura por defecto: la de brazos de Unitree en Motion Mode, medida en el robot (2026-10-06), con las manos abiertas |
| `registros/` | CSV y JSON de cada prueba de `test_poses`, y la salida si se corta el SSH (solo en el robot; no se versiona) |

## Llevarlo al robot

En el PC2 vive en **`~/utec/selector_poses_manos/`** (copiada el 2026-10-02). Se copia la carpeta entera: el
selector importa `gestos_mano.py` y `conversion_angle_set.py` de su propia carpeta y lee las rutinas de
`poses/`. Desde la raíz del repositorio, en el PC:

```bash
rsync -av --exclude '__pycache__' h1_2_joint_control/scripts/selector_poses_manos unitree@192.168.0.143:~/utec/
```

Para actualizarla tras cambiar el código o añadir rutinas, el mismo comando: solo copia lo que cambió.
**Sin `--delete`**, para no borrar las rutinas que se hayan creado en el robot. Por cable, `unitree@192.168.123.164`.

Para mandar **una sola rutina**, por su número, desde cualquier PC y cualquier usuario (busca `poses/` junto
al script, no en una ruta fija):

```bash
./copiar_pose.sh 3                                        # poses/3_*.json -> ~/utec/selector_poses_manos/poses/
ROBOT_SSH=unitree@192.168.123.164 ./copiar_pose.sh 3      # por cable
```

Si en el robot ya hay rutinas con ese número (`3_*.json`, aunque se llamen distinto), las sustituye; las de
otros números (`30_*.json` incluida) no se tocan. Antes comprueba que la rutina es un JSON válido del H1-2, y
después que llegó entera (sha256). Usa una sola conexión SSH: sin clave autorizada, pide la contraseña del
robot una vez. La rutina se escribe con un nombre temporal y luego se renombra, así que el selector, aunque
esté en marcha, nunca lee un archivo a medias: la versión nueva se usa la próxima vez que se elija ese número.

No hace falta configurar nada más en el robot (comprobado el 2026-10-02):
- `~/teleop_venv/bin/python` (Python 3.10, `pymodbus` 3.6.9) tiene todo lo que importa el selector; su copia
  del SDK (`~/pc2_offline/src/unitree_sdk2_python`) es idéntica a `~/unitree_sdk2_python` en las piezas que
  usa. `PY=/ruta/python` para otro.
- El lanzador quita el `CYCLONEDDS_URI` del SLAM que exporta el `.bashrc` del robot.

Se lanza desde el PC con `ssh -t` (hace falta terminal para teclear `COLGADO`, `SOLTAR` y `MOVER`):

```bash
ssh -t unitree@192.168.0.143 ~/utec/selector_poses_manos/selector_manos.sh --sin-manos
```

> **Si se corta el SSH**, el selector muere sin su cierre: ni pose segura, ni rampa a amortiguación, ni manos
> abiertas. Por WiFi es más probable: mejor por cable o desde una terminal en el propio PC2. El robot no tiene
> `tmux` ni `screen`.

## Cómo se lanza

```bash
./selector_manos.sh --sin-manos      # PRIMERA PRUEBA: solo brazos
./selector_manos.sh                  # brazos y manos, eth0 y las rutinas de poses/
```

Pide escribir `COLGADO`; si el servicio de movimiento sigue activo, `SOLTAR` (llama a `ReleaseMode()`: las
piernas se sueltan); y luego `MOVER`. Después: número = rutina, `l` = listar, `x` = salir.

**La pose segura es la postura por defecto.** Tras `MOVER`, el robot va a ella (3 s, manos abiertas). Cada
rutina parte de ahí y termina en ella: si su último paso no es la pose segura, el selector añade uno de 3 s
(no hace falta guardarlo en la rutina). Entre rutinas, el robot se queda sujetándola. Solo al salir (`x`)
pasa a amortiguación. Sin `poses/0_pose_segura.json`, el selector no arranca.

Antes, en el robot:
- robot **colgado** con los pies en el aire, Debug con `L2+R2` (`L2+A` da la postura de diagnóstico) y alguien
  con el mando: **L2 + B**;
- **nadie más mandando**. El lanzador no arranca si está activo el servicio `h1_2_six_seven`
  (`sudo systemctl stop h1_2_six_seven`) o un driver de manos (`inspire_ftp_dual_driver`: teleop XR o
  `manos.sh driver`);
- las manos sin error: `manos/manos.sh leer`, y si hace falta `manos/manos.sh borrar-error izq|der`.

Contra `unitree_mujoco` (que no tiene manos): `python3 h1_2_robot_selector_manos.py lo --sin-manos`.

## Protecciones

Las de los brazos son las del selector de `code_cap`: `CheckMode` vacío (o `ReleaseMode()` confirmado con
`SOLTAR`), 3 s escuchando `rt/lowcmd` sin que nadie publique, `MOVER`, límites web ∩ URDF con 0.05 rad de
margen, primer movimiento de al menos 3 s, amortiguación si falla un motor o se pierde `rt/lowstate`, y al
salir pose segura y kp → 0. Las de las manos:

- Al conectar solo **lee** (err y postura); no escribe nada hasta `MOVER`. Si una mano no conecta o tiene
  `err`, no arranca: `--sin-manos` para seguir solo con los brazos.
- Durante cada paso manda **ANGLE_SET interpolado a 25 Hz** desde lo último mandado, convertido con
  `conversion_angle_set.py`: los dedos llegan a la vez que el brazo y por el mismo camino que en el editor.
  El primer movimiento de cada mano dura al menos 3 s. `SPEED_SET` se pone a 1000 durante la sesión (la
  rampa la marca la interpolación) y se restaura al salir.
- **`cerrada`** va por fases en el orden de `puno()`: abrir la flexión del pulgar → rotación a su sitio →
  cerrar los cuatro dedos → flexionar el pulgar. Cada fase dura al menos 0.6 s y la siguiente no empieza
  hasta que la mano llega (±40 de ANGLE_SET, como mucho 2 s; si no llega, la mano se para).
- Si un dedo pasa de **800 gf** (el corte de `puno()`) o la mano da `err`, ese dedo se abre y la mano deja de
  recibir órdenes hasta el final de la sesión; los brazos siguen.
- Al salir, o si el robot pasa a amortiguación, **las manos se abren** (2 s).

## Formato

Las rutinas son las del editor de MuJoCo (ver `h1_2_mujoco/README.md`): `posiciones` con las juntas 12-26
en radianes y `manos` con las 6 juntas actuadas del URDF en radianes por mano. Un paso sin `manos` las deja
como están, así que las rutinas de `code_cap` (solo brazos) también valen.

## Motion Mode: `test_poses` y `ejecutor_poses`

> **Sin probar en el robot.** Probado contra un robot falso por DDS (`lo`), que mezcla los brazos según el peso
> de `rt/arm_sdk`, y unas manos falsas por Modbus (2026-10-06).

Las rutinas de `poses/` con el robot **de pie en Motion Mode** (FSM 201, `L2+UP`): la locomoción de Unitree lo
mantiene en equilibrio y los brazos se **mezclan** por `rt/arm_sdk` (el peso, en el motor 27: 0 = brazos de
Unitree, 1 = los de la rutina). No hace falta Debug, y no funciona en Debug: si el robot pasó por el selector,
hay que reiniciarlo.

```bash
ssh -t unitree@192.168.0.143 ~/utec/selector_poses_manos/test_poses.sh --lento 2   # primeras pruebas, el doble de lento
ssh -t unitree@192.168.0.143 ~/utec/selector_poses_manos/test_poses.sh             # número = rutina, l = listar, x = salir
ssh -t unitree@192.168.0.143 ~/utec/selector_poses_manos/ejecutor_poses.sh --en-seco   # comprobar el mando sin mover nada
ssh -t unitree@192.168.0.143 ~/utec/selector_poses_manos/ejecutor_poses.sh         # espera al mando
```

Los dos piden `MOVER` antes de empezar y aceptan `--sin-manos`.

**Cómo se ejecuta una rutina** (`motion_arm_sdk.py`):
- **Empieza y termina en la postura de brazos de Unitree.** Toma los brazos sosteniendo la postura medida
  (peso 0 → 1 en 2 s), recorre los pasos y vuelve a esa misma postura en 3 s, con las manos abriéndose; después
  baja el peso a 0 en 2 s y los brazos vuelven al control de Unitree. Entre rutinas no publica nada.
- **Interpolación coseno** entre pasos: el mismo camino en las juntas que el selector y el editor (las
  colisiones revisadas siguen valiendo), con velocidad cero en cada paso; se manda también la velocidad.
  El primer movimiento dura al menos 3 s.
- **Ganancias `tuned`** del six-seven (kp 280 en hombros pitch/roll, 126 en hombro yaw y codo, 100 en muñecas),
  250 Hz, y el mismo formato de mensaje que el six-seven, que ya funciona así en el robot.
- **La cintura no sigue a la rutina:** se sujeta donde esté (kp 200 / kd 2), como hace el six-seven. Dejarla fuera
  de `rt/arm_sdk` no está probado: con peso 1 podría quedar sin rigidez mientras el robot se equilibra.
- **Manos** como en el selector (la misma clase `Mano`): ANGLE_SET interpolado, `cerrada` por fases, corte a 800 gf.

**Qué informa `test_poses`**, por paso: la inclinación máxima del tronco (roll y pitch de la IMU), el giro del
cuerpo desde el inicio, cuánto se apartaron las juntas de las piernas (más de 8°: seguramente dio pasos) y el
error del brazo. Cada prueba deja en `registros/` un CSV a 250 Hz (peso, IMU, brazos mandados y medidos,
cintura y piernas) y un JSON de resumen.

**Protecciones** (las dos):

| Qué pasa | Qué hace |
|---|---|
| Flecha abajo (sola) | cancela: brazos a la postura de Unitree en 3 s, manos abiertas, y suelta |
| Ctrl+C, SIGTERM, se corta el SSH (SIGHUP) | lo mismo, y termina. Con SIGHUP la salida pasa a `registros/*.log` |
| `L2+B`, `L2+Y`, `L2+UP`, `R2+X`, `L2+R2` | suelta al momento: peso a 0 en 0.5 s (el mando manda) y manos abiertas |
| Tronco inclinado más de 15° | lo mismo: los brazos vuelven de golpe a Unitree, que es lo más rápido para el equilibrio |
| `rt/lowstate` sin llegar 0.5 s, motor en fallo, par > 70 % de su máximo 0.3 s, más de 80 °C | lo mismo |
| Tras el primer paso el brazo no sigue (> 0.2 rad) | cancela: `rt/arm_sdk` no tiene efecto |

Antes de arrancar comprueban que el robot está en Motion Mode (`CheckMode` = `ai`), que el control de Unitree
publica `rt/lowcmd`, la FSM (201, con `~/robotics40/lectores_h1_2/build/lee_fsm`), que no hay motores en fallo y
que **nadie más publica en `rt/arm_sdk`**. Antes de cada rutina, otra vez la FSM, el control de Unitree, los
motores y el tronco derecho. Los lanzadores no arrancan si están el six-seven, el selector, el otro script o un
driver de manos.

**El ejecutor:** al pulsar una combinación hace su rutina (`poses/<número>_*.json`, se relee cada vez: se pueden
copiar rutinas con el ejecutor en marcha) y vuelve a esperar. La combinación tiene que ir exacta, y si sigue
pulsada al terminar no se repite. La tabla está al principio de `ejecutor_poses.py`:

| Mando | Rutina |
|---|---|
| R1 + arriba | 1 |
| R1 + derecha | 2 |
| R1 + abajo | 3 |
| R1 + izquierda | 4 |
| L1 + arriba | 6 (`6_six_seven`) |
| abajo (sola) | cancela el gesto en curso |

Se evitan las combinaciones de fábrica de Motion Mode (`L2+B`, `L2+Y`, `L2+UP`, `L2+R2`, `L2+A`, `R2+X`, `START`,
`SELECT+Y`, `SELECT+A`, y A, B, X o Y solos: altura y elevación de pierna). Los bits del mando son los del
six-seven, verificados en el robot para SELECT, A y R2+arriba; R1, L1 y las flechas, con `--en-seco`.

**`6_six_seven.json`** es el gesto six-seven (`~/h1_2_six_seven`) como rutina, generado con
`generar_six_seven.py`: postura con las palmas arriba (hombro pitch 25°, roll ±7.5°, codo 0°, muñeca roll ∓90°)
y los codos en contrafase ±10° a 0.91 Hz durante 10 s, un paso por extremo. Entre dos extremos el perfil coseno
es exactamente medio periodo de un seno, así que es el mismo movimiento; donde la amplitud sube y baja (el
primer y el último medio periodo) difiere hasta 3.4°. Las ganancias son las mismas del original; no lleva su
recorte de autocolisión (el camino y los extremos se revisaron sin choques en el editor de MuJoCo). En el
selector de Debug, que interpola en línea recta, la oscilación sería en zigzag.

