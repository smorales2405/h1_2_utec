#!/usr/bin/env bash
# Calcula los tiempos del guion (tiempos.tex) y lo compila con XeLaTeX.
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
python3 tiempos.py
if command -v latexmk >/dev/null 2>&1; then
  latexmk -xelatex -interaction=nonstopmode -halt-on-error guion_presentacion.tex
else
  xelatex -interaction=nonstopmode -halt-on-error guion_presentacion.tex
  xelatex -interaction=nonstopmode -halt-on-error guion_presentacion.tex
fi
