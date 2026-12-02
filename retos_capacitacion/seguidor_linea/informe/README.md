# Informe del reto R40-RT-H1_2-0001: seguidor de línea con el Unitree H1-2

`main.pdf` (30 páginas): informe con el formato de las guías de laboratorio de UTEC (`utecinforme.cls`, adaptada
de `nonlinearlabs.cls`): objetivos, descripción del reto, equipo, arquitectura (sección 5) con la tabla de archivos
del código, plan por hitos con la
evidencia de cada uno (sección 8), **respuestas a las preguntas 6.1–6.4**, resultados por nivel con el registro de
tiradas, métricas de la sección 9, seguridad (sección 10), conclusiones y un anexo para repetir una tirada.

## Compilar

```bash
./compilar.sh          # pdflatex con latexmk (índice y referencias)
```

## Archivos

| Archivo o carpeta | Contenido |
| --- | --- |
| `main.tex` | Documento principal y orden de las secciones. |
| `utecinforme.cls` | Página, portada, cabecera y pie, recuadros de pregunta y respuesta, estilos de código y de los esquemas. |
| `secciones/` | Una sección por archivo; las respuestas a la sección 6 en `06_1` a `06_4`. |
| `figuras/*.tex` | Esquemas en TikZ: pistas, arquitectura, despliegue, máquina de estados y geometría de la cámara. |
| `figuras/fig_umbral_sombra.pdf` | Umbral fijo frente a adaptativo con la sombra real (6.2.2), de `graficas/generar_graficas.py`. |
| `imagenes/` | Logo de UTEC. |

Las demás figuras se toman de `../presentacion/graficas/`, `../presentacion/imagenes/fotos/` y `../docs/img/`, y
el esquema del pure pursuit, de la diapositiva 11 de `../presentacion/main.pdf`. Las cifras salen de
`../docs/RESULTADOS.md`, de `herramientas/metricas.py` y de los registros de `../datos/`.

Para rehacer la figura de la 6.2.2 (con los datos en `../datos/`):

```bash
cd ..
python3 herramientas/evaluar_percepcion.py datos/tirada_20261110_{042852,043803,044157}_nivel3_escala1 --umbral adaptativo
python3 herramientas/evaluar_percepcion.py datos/tirada_20261110_{042852,043803,044157}_nivel3_escala1 --umbral fijo
cd informe && python3 graficas/generar_graficas.py
```
