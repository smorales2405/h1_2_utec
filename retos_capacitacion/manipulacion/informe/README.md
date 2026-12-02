# Informe del reto R40-RT-H1_2-0002: clasificación de objetos con el Unitree H1-2

`main.pdf` (30 páginas): informe con el formato de las guías de laboratorio de UTEC (`utecinforme.cls`, la misma
clase que el informe del seguidor de línea, `../../seguidor_linea/informe/`): objetivos, descripción del reto y la
estación montada, equipo, arquitectura (sección 5) con la decisión del arnés por `rt/lowcmd`, plan por hitos
(sección 8), **respuestas a las preguntas 6.1–6.4**, resultados en el robot (las 144 tiradas, nivel 1 y nivel 2:
un objeto por tirada, los cuatro juntos con la tirada 063422, la esfera de 7 cm y el prisma de pie), métricas de la
sección 9, seguridad (sección 10) y conclusiones. Recoge los resultados hasta la última tirada en el robot, la
`tirada_20261119_044802_nivel2` (18 de noviembre de 2026).

## Compilar

```bash
python3 graficas/generar_graficas.py   # fotogramas propios en figuras/ (una vez)
./compilar.sh                          # pdflatex con latexmk (índice y referencias)
```

Las fotos y los vídeos no se suben al repositorio, así que `main.pdf` y `figuras/foto_*.jpg` tampoco (`.gitignore`).
Para compilar hacen falta, en local, `../presentacion/imagenes/` (de `../presentacion/graficas/recortar_fotos.py`),
`../presentacion/main.pdf` (los esquemas se recortan de sus diapositivas 6 y 15) y los vídeos de `../datos/`.

## Archivos

| Archivo o carpeta | Contenido |
| --- | --- |
| `main.tex` | Documento principal y orden de las secciones. |
| `utecinforme.cls` | Página, portada, cabecera y pie, recuadros de pregunta y respuesta, estilos de código y recorte de diapositivas. |
| `secciones/` | Una sección por archivo; las respuestas a la sección 6 en `06_1` a `06_4`. |
| `graficas/generar_graficas.py` | Fotogramas de los vídeos de las tiradas 063422, 035310 y 044420 y del gemelo con la esfera de 7 cm. |
| `figuras/` | Lo que escribe el script anterior (`foto_*.jpg` solo en local). |
| `imagenes/` | Logo de UTEC. |

Las demás figuras se toman de `../presentacion/graficas/`, `../presentacion/imagenes/fotos/` y
`../presentacion/imagenes/docs/`. Las cifras salen de `../docs/RESULTADOS.md` (§1–95) y de los registros de
`../datos/` (`eventos.csv`, `lowstate.csv` con el giro sin deriva, `manos.csv` y `resumen.json` de cada tirada).
Las fechas son las de Lima; las carpetas de `../datos/` llevan el reloj del robot, 13 h por delante.
