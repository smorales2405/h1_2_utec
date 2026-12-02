#!/usr/bin/env bash
# Ejecutar rutinas con el MANDO en MOTION MODE (robot de pie, locomoción activa; brazos por rt/arm_sdk).
# La tabla combinación -> rutina está al principio de ejecutor_poses.py (COMBOS).
#   ./ejecutor_poses.sh              eth0 y las rutinas de poses/
#   ./ejecutor_poses.sh --sin-manos  solo brazos
#   ./ejecutor_poses.sh --en-seco    solo lee el mando y dice qué haría (no mueve nada)
# Se ejecuta EN EL PC2 del robot. Requisitos: robot DE PIE en Motion Mode (FSM 201, L2+UP), espacio libre
# alrededor de los brazos y alguien con el mando (L2+B = emergencia, flecha abajo = cancelar). Detalle: README.md
AQUI="$(cd "$(dirname "$0")" && pwd)"
PY=${PY:-/home/unitree/teleop_venv/bin/python}     # tiene unitree_sdk2py y pymodbus
export PYTHONNOUSERSITE=1                          # ~/.local se cuela en cualquier python 3.10 del PC2
export PYTHONUNBUFFERED=1
unset CYCLONEDDS_URI RMW_IMPLEMENTATION            # el del .bashrc (SLAM de fábrica) rompe el DDS del SDK
[ -x "$PY" ] || { echo "No encuentro $PY (PY=/ruta/python ./ejecutor_poses.sh)"; exit 1; }

# Nadie más mandando a los brazos ni a las manos.
for p in six_seven_daemon h1_2_robot_selector_manos test_poses.py ejecutor_poses.py; do
    if pgrep -f "$p" >/dev/null; then
        echo "Hay otro programa en marcha que manda los brazos ($p). Ciérralo antes."
        exit 1
    fi
done
if systemctl is-active --quiet h1_2_six_seven 2>/dev/null; then
    echo "El servicio h1_2_six_seven está activo. Páralo antes:  sudo systemctl stop h1_2_six_seven"
    exit 1
fi
case " $* " in
    *" --sin-manos "*) ;;
    *) if pgrep -f inspire_ftp_dual_driver >/dev/null; then
           echo "Hay un driver de manos en marcha (inspire_ftp_dual_driver: teleop XR o manos.sh driver). Páralo antes."
           exit 1
       fi ;;
esac

echo "=================================================================="
echo "  ESTO MUEVE EL ROBOT: brazos (rt/arm_sdk, Motion Mode) y manos"
echo "  L2 + B en el mando es la parada de emergencia. Tenlo en la mano."
echo "=================================================================="
exec "$PY" "$AQUI/ejecutor_poses.py" "$@"
