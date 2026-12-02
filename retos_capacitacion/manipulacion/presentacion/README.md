# Presentación: manipulación con el Unitree H1-2

Socialización de los retos técnicos – Unitree H1-2 (13 de noviembre de 2026). Beamer 16:9 con el mismo formato
que la del seguidor de línea (`../../seguidor_linea/presentacion/`): cajas con posición fija, tablas con cabecera y
filas alternas, pies «Fig.» y los colores y el logo de UTEC (cian `00E1FF`, gris `4E4B4C`, gris claro `E4E4E4`).

Recoge los resultados hasta las 13:55 del 13 de noviembre: el nivel 1 completo y el nivel 2 con el cubo, el
cilindro y el prisma por separado. La esfera y la tirada con los cuatro objetos, en curso.

| # | Diapositiva | Bloque |
| --- | --- | --- |
| 1–2 | Portada · Equipo y responsabilidades | Apertura |
| 3–4 | Qué pide el reto · La estación, los objetos y los niveles (PDF frente a lo montado) | I · Interpretación del reto |
| 5–7 | De pie en el arnés por `rt/lowcmd` · Siete bloques e interfaces (sección 5) · Despliegue en el PC2 | II · Arquitectura |
| 8 | Plan por hitos (sección 8) y línea de tiempo | III · Plan de trabajo |
| 9–16 | Hito 0 (arnés) · Hito 1 (alcance) · Hito 2 (calibración; curva de pasos y tabla por objeto) · Percepción · Planificación · Supervisor · Hito 3 | IV · Desarrollo por hitos |
| 17–21 | Registro de las 101 tiradas · Nivel 1 · Nivel 2: cubo, cilindro y prisma | V · Resultados |
| 22–24 | Resumen (métricas de la sección 9) · Conclusiones y pendientes · Gracias | VI · Síntesis |

## Compilar

Con TeX Live (Beamer, fontspec, TikZ, xfp, colortbl, ragged2e) y **XeLaTeX**, dos pasadas:

```bash
./compilar.sh                 # latexmk -xelatex y la comprobación de márgenes
```

## Fotos y vídeos (solo en local)

Las fotos del laboratorio (`imagenes/fotos/`, `imagenes/docs/`), los vídeos (`videos/`) y `main.pdf` no se
suben (`.gitignore`): se regeneran con los scripts de `graficas/` a partir de `../montajes/` y `../datos/`.

- Las diapositivas 19–21 tienen un botón que abre `videos/nivel2_<objeto>.mp4` con el reproductor del sistema
  (clips de 720p sin audio, hechos con ffmpeg a partir del vídeo guardado con cada tirada: cubo `092451`,
  cilindro `011303` y prisma `013729`). La 14 abre `videos/simulacion.mp4`: el nivel 2 en el gemelo, ×2, rehecho el
  18 de noviembre con los agarres de `config/objetos.yaml` (la esfera de 7 cm con cuatro dedos;
  `herramientas/video_simulacion.py`, 2 min 43 s; los anteriores, del 29 de octubre y del 13 de noviembre, siguen en
  `../datos/videos/`). El PDF tiene que estar junto a la carpeta `videos/`.
- En `videos/` hay dos vídeos más, sin botón en las diapositivas: `nivel2_esfera_7cm.mp4` (la esfera de 7 cm cogida
  con cuatro dedos y colocada, tirada `035310`, 36 s) y `nivel2_tirada_completa.mp4` (la tirada `063422`, en la que
  los cuatro objetos llegaron a su bandeja, 5 min 30 s).
- El vídeo del nivel 1 (6 min) no va en el PDF: la diapositiva 18 solo lleva la marca «Vídeo nivel 1» y se pone
  a mano.

```bash
ffmpeg -i <vídeo de la tirada> -vf "scale=-2:720,fps=30" -c:v libx264 -crf 27 -pix_fmt yuv420p -an \
  -movflags +faststart videos/nivel2_cubo.mp4
```

## Guion

`guion/guion_presentacion.pdf`: el texto literal de cada diapositiva, con quién habla (Miguel 1–5 y 15–17,
Sergio 6–14, Axel 18–24; en la 2, cada uno su rol), los clics, los vídeos (cuánto se muestra y qué se ve
mientras corren), frases recortables, mapa de tiempos, cómo leer las cifras y preguntas probables.
`tiempos.py` calcula la duración de cada recuadro contando las palabras como se dicen (150 por minuto, más lo
que se muestra de los vídeos); `./compilar.sh` lo ejecuta y compila con XeLaTeX. Tras cambiar el texto, volver
a compilar para actualizar los tiempos.

## Fechas

En hora de Lima. Las carpetas `../datos/tirada_<fecha>_<hora>_<tipo>/` y los encabezados de
`../docs/RESULTADOS.md` llevan el reloj del robot, 13 h por delante: `tirada_20261114_011303` es del 13 de
noviembre a las 12:13.

## Archivos

| Archivo o carpeta | Contenido |
| --- | --- |
| `main.tex` | Documento principal y orden de las diapositivas. |
| `estilo.tex` | Página (960 × 540 bp), fuentes y colores UTEC. |
| `estilo_manipulacion.tex` | Cabecera, pie, cajas, tablas, cifras, filas problema/cambio/resultado, botón y marca de vídeo y estilos de los diagramas. |
| `diapositivas/` | Una diapositiva por archivo. |
| `graficas/generar_graficas.py` | Montaje, curva de pasos, tiradas por día y resultados del nivel 2 (PDF al tamaño de su hueco). |
| `graficas/recortar_fotos.py` | Fotos recortadas a su hueco; percepción dibujada sobre capturas reales; gemelo frente a la imagen real y mapa de alcance. |
| `verificar_margenes.py` | Comprueba sobre el PDF que nada se salga, pise el logo o el pie, ni se solape. |

Las cifras salen de `../docs/RESULTADOS.md` y de los registros de cada tirada (`lowstate.csv` con el giro sin
deriva, `manos.csv`, `eventos.csv` y `resumen.json`). La gráfica de tiradas por día cuenta las carpetas
`tirada_*` del robot: con una copia de ellas (al menos `eventos.csv` y `resumen.json`),

```bash
TIRADAS_ROBOT=<copia de las carpetas tirada_*> python3 graficas/generar_graficas.py
python3 graficas/recortar_fotos.py
```

Coordenadas en bp desde la esquina superior izquierda; en `\Texto` y `\Parrafo`, la `y` es la línea base de la
primera línea, y en `\Imagen`, el borde superior.
