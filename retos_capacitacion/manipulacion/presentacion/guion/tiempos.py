#!/usr/bin/env python3
"""Calcula la duración de cada recuadro del guion y escribe tiempos.tex (tramos, mapa y reparto).

    python3 tiempos.py            (desde esta carpeta; lo llama compilar.sh)

Cuenta las palabras como se dicen: las cifras se desarrollan («1.66» son «uno punto sesenta y seis»,
cinco palabras) y «%» son dos. Ritmo de PPM palabras por minuto y una pausa de PAUSA s en cada
cambio (CLIC o paso a otro ponente). En un recuadro con vídeo (\\Video, con botón en el PDF, o \\VideoMano,
que se abre a mano), la duración es la que se muestra del vídeo más APERTURA s para abrirlo y cerrarlo, o
la de su texto si es más larga. Las frases \\Recorte{...} se
cuentan aparte, para dar también la duración sin ellas.
"""
import re
from pathlib import Path

AQUI = Path(__file__).resolve().parent
GUION = AQUI / "guion_presentacion.tex"
SALIDA = AQUI / "tiempos.tex"
PPM = 150
PAUSA = 1.0
APERTURA = 4.0

UNIDADES = ("cero uno dos tres cuatro cinco seis siete ocho nueve diez once doce trece catorce quince "
            "dieciséis diecisiete dieciocho diecinueve veinte veintiuno veintidós veintitrés veinticuatro "
            "veinticinco veintiséis veintisiete veintiocho veintinueve").split()
DECENAS = {3: "treinta", 4: "cuarenta", 5: "cincuenta", 6: "sesenta", 7: "setenta", 8: "ochenta", 9: "noventa"}
CENTENAS = ["", "ciento", "doscientos", "trescientos", "cuatrocientos", "quinientos", "seiscientos",
            "setecientos", "ochocientos", "novecientos"]


def entero(n):
    """Un entero en palabras (hasta 999 999)."""
    if n < 30:
        return UNIDADES[n]
    if n < 100:
        d, u = divmod(n, 10)
        return DECENAS[d] + ("" if u == 0 else " y " + UNIDADES[u])
    if n < 1000:
        c, r = divmod(n, 100)
        return ("cien" if n == 100 else CENTENAS[c]) + ("" if r == 0 else " " + entero(r))
    m, r = divmod(n, 1000)
    return ("mil" if m == 1 else entero(m) + " mil") + ("" if r == 0 else " " + entero(r))


def decimales(s):
    """La parte decimal como se dice: «05» → «cero cinco», «026» → «cero veintiséis»."""
    ceros = len(s) - len(s.lstrip("0"))
    resto = s.lstrip("0")
    return " ".join(["cero"] * ceros + ([entero(int(resto))] if resto else []))


def palabras_de(token):
    """Número de palabras con que se dice un token del texto."""
    t = token.strip(",.;:¿?¡!()«»\"'")
    if not t:
        return 0
    if t == "%":
        return 2
    if not re.search(r"\d", t):
        return 1 if re.search(r"\w", t) else 0
    m = re.fullmatch(r"([−-]?)(\d+)(?:\.(\d+))?", t)
    if m:
        signo, ent, dec = m.groups()
        n = len(entero(int(ent)).split()) + (1 if signo else 0)
        if dec:
            n += 1 + len(decimales(dec).split())
        return n
    # Siglas con cifras (L2, PC2, H1-2, D435i): cada grupo de letras es una palabra y cada grupo de
    # cifras, el número dicho.
    letras = len(re.findall(r"[^\W\d_]+", t))
    cifras = sum(len(entero(int(g)).split()) for g in re.findall(r"\d+", t))
    return letras + cifras


def contar(texto):
    return sum(palabras_de(tok) for tok in texto.split())


def limpiar(cuerpo):
    """Texto que se dice, sin las órdenes del guion."""
    t = re.sub(r"\\Clic(\[[^\]]*\])?", " ", cuerpo)
    t = re.sub(r"\\Pasa\{[^}]*\}", " ", t)
    t = re.sub(r"\\Video(?:Mano)?\{[^}]*\}\{[^}]*\}\{[^}]*\}", " ", t)
    t = t.replace(r"\%", " % ").replace("~", " ")
    t = re.sub(r"\\[A-Za-z]+", " ", t)
    return t.replace("{", " ").replace("}", " ")


def mmss(s):
    s = int(round(s))
    return f"{s // 60}:{s % 60:02d}"


def main():
    fuente = GUION.read_text(encoding="utf-8")
    fuente = re.sub(r"(?m)(?<!\\)%.*$", "", fuente)       # sin comentarios
    bloques = re.findall(r"\\begin\{Bloque\}\{([^}]*)\}\{([^}]*)\}\{([^}]*)\}(.*?)\\end\{Bloque\}",
                         fuente, flags=re.S)
    filas, t, t_sin, total_pal, ponentes = [], 0.0, 0.0, 0, {}
    for diap, titulo, ponente, cuerpo in bloques:
        recortes = " ".join(re.findall(r"\\Recorte\{([^}]*)\}", cuerpo))
        sin_rec = re.sub(r"\\Recorte\{[^}]*\}", " ", cuerpo)
        p_todo = contar(limpiar(cuerpo))
        p_rec = contar(limpiar(recortes))
        video = re.search(r"\\Video(?:Mano)?\{[^}]*\}\{([\d.]+)\}", cuerpo)
        cambio = PAUSA if re.search(r"\\Clic|\\Pasa", cuerpo) else 0.0
        dur = p_todo / PPM * 60
        dur_sin = (p_todo - p_rec) / PPM * 60
        if video:
            v = float(video.group(1)) + APERTURA
            dur, dur_sin = max(dur, v), max(dur_sin, v)
        dur += cambio
        dur_sin += cambio
        filas.append((diap, titulo, ponente, p_todo, dur, t, t + dur, bool(video)))
        t += dur
        t_sin += dur_sin
        total_pal += p_todo
        pp = ponentes.setdefault(ponente, [0, 0.0])
        pp[0] += p_todo
        pp[1] += dur
    clics = sum(len(re.findall(r"\\Clic", b[3])) for b in bloques)
    videos = sum(float(v) for v in re.findall(r"\\Video(?:Mano)?\{[^}]*\}\{([\d.]+)\}", fuente))

    out = ["% Generado por tiempos.py: no editar a mano.",
           f"\\def\\PPM{{{PPM}}}",
           f"\\def\\TiempoTotal{{{mmss(t)}}}",
           f"\\def\\TiempoSinRecortes{{{mmss(t_sin)}}}",
           f"\\def\\PalabrasTotal{{{total_pal}}}",
           f"\\def\\NumClics{{{clics}}}",
           f"\\def\\TiempoVideos{{{mmss(videos)}}}"]
    for i, (_, _, _, _, dur, a, b, _) in enumerate(filas, start=1):
        out.append(f"\\expandafter\\def\\csname tramo{i}\\endcsname{{{mmss(a)} – {mmss(b)}}}")
    mapa = []
    for diap, titulo, ponente, pal, dur, a, b, vid in filas:
        tit = titulo + (" (vídeo)" if vid and "vídeo" not in titulo.lower() else "")
        mapa.append(f"{diap} & {tit} & {ponente} & {pal} & {mmss(dur)} & {mmss(b)}\\\\")
    out.append("\\def\\MapaDeTiempos{%\n" + "\n".join(mapa) + "}")
    rep = [f"{p} & {v[0]} & {mmss(v[1])} & {round(100 * v[1] / t)} \\%\\\\" for p, v in ponentes.items()]
    out.append("\\def\\Reparto{%\n" + "\n".join(rep) + "}")
    SALIDA.write_text("\n".join(out) + "\n", encoding="utf-8")
    print(f"{len(filas)} recuadros · {total_pal} palabras · {mmss(t)} con todo · {mmss(t_sin)} sin recortables")
    for p, v in ponentes.items():
        print(f"   {p}: {v[0]} palabras, {mmss(v[1])}")


if __name__ == "__main__":
    main()
