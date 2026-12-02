#!/usr/bin/env bash
# Compila el informe con pdflatex (latexmk hace las pasadas necesarias para el índice y las referencias).
# Las figuras propias se rehacen con: python3 graficas/generar_graficas.py (necesita los datos en ../datos).
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
if command -v latexmk >/dev/null 2>&1; then
  latexmk -pdf -interaction=nonstopmode -halt-on-error main.tex
else
  pdflatex -interaction=nonstopmode -halt-on-error main.tex
  pdflatex -interaction=nonstopmode -halt-on-error main.tex
fi
