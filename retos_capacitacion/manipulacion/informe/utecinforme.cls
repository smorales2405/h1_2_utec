% =========================================
% Clase del informe del reto R40-RT-H1_2-0002 (clasificación de objetos con el Unitree H1-2).
% La misma que la del informe del seguidor de línea (../../seguidor_linea/informe), con los datos de este reto.
% Adaptada de nonlinearlabs.cls (guías de laboratorio de Control de sistemas no lineales, UTEC):
% mismo tamaño de página, márgenes, cabecera, pie, portada y estilos de código.
% =========================================
\NeedsTeXFormat{LaTeX2e}
\ProvidesClass{utecinforme}[2026/11/15]
\DeclareOption*{\PassOptionsToClass{\CurrentOption}{article}}
\ProcessOptions\relax
\LoadClass[oneside, 12pt]{article}

% ==========
% paquetes
% ==========
\RequirePackage[utf8]{inputenc}
\RequirePackage[T1]{fontenc}
\RequirePackage{lmodern}
\RequirePackage{textcomp}
\RequirePackage[spanish,es-tabla,es-nodecimaldot,es-noshorthands]{babel}
\RequirePackage{geometry}
\RequirePackage{fancyhdr}
\RequirePackage{float}
\RequirePackage{graphicx, wrapfig, caption, subcaption}
\RequirePackage{amsmath, mathtools}
\RequirePackage{amssymb, amsfonts, amsthm}
\RequirePackage{xcolor}
\RequirePackage[most]{tcolorbox}
\RequirePackage{hyperref}
\RequirePackage{listings}
\RequirePackage{setspace}
\RequirePackage{array}
\RequirePackage{needspace}
\RequirePackage{booktabs}
\RequirePackage{tabularx}
\RequirePackage{longtable}
\RequirePackage[section,above]{placeins}   % los flotantes no cruzan el inicio de una sección
\RequirePackage{tikz}
\usetikzlibrary{arrows.meta, calc, positioning}

\definecolor{codegreen}{rgb}{0,0.6,0}
\definecolor{codegray}{rgb}{0.5,0.5,0.5}
\definecolor{codepurple}{rgb}{0.58,0,0.82}
\definecolor{backcolour}{rgb}{0.95,0.95,0.92}
\definecolor{darkgreen}{RGB}{1, 68, 33}
\definecolor{CianUTEC}{HTML}{00E1FF}
\definecolor{GrisUTEC}{HTML}{4E4B4C}

% Caracteres que inputenc no trae de serie.
\DeclareUnicodeCharacter{2212}{\ensuremath{-}}
\DeclareUnicodeCharacter{2264}{\ensuremath{\leq}}
\DeclareUnicodeCharacter{2265}{\ensuremath{\geq}}
\DeclareUnicodeCharacter{2248}{\ensuremath{\approx}}
\DeclareUnicodeCharacter{2192}{\ensuremath{\rightarrow}}
\DeclareUnicodeCharacter{2194}{\ensuremath{\leftrightarrow}}
\DeclareUnicodeCharacter{03B1}{\ensuremath{\alpha}}
\DeclareUnicodeCharacter{03B8}{\ensuremath{\theta}}
\DeclareUnicodeCharacter{03BA}{\ensuremath{\kappa}}
\DeclareUnicodeCharacter{03C9}{\ensuremath{\omega}}
\DeclareUnicodeCharacter{03C6}{\ensuremath{\varphi}}
\DeclareUnicodeCharacter{0394}{\ensuremath{\Delta}}
\DeclareUnicodeCharacter{00D8}{\O}
\DeclareUnicodeCharacter{2213}{\ensuremath{\mp}}

% ==================
% datos del documento
% ==================
\newcommand{\course}{Capacitación Unitree H1-2 -- Robotics 4.0 (R40-CAP-H1\_2-0001)}
\newcommand{\labnumber}{R40-RT-H1\_2-0002}
\newcommand{\labname}{Clasificación de objetos con brazos, manos y cámara}
\newcommand{\period}{noviembre de 2026}
\setcounter{tocdepth}{2}
\newcommand{\instructor}{Equipo Robotics 4.0}

% ==============
% página
% ==============
\geometry{%
  papersize={210mm, 300mm},
  left   = 30mm,
  right  = 30mm,
  top    = 30mm,
  bottom = 30mm,
  heightrounded,
}
\pagestyle{fancy}
\fancyhf{}
\setlength{\headheight}{15pt}
\lhead{\textit{\course}}
\rfoot{-~\thepage~-}
\lfoot{\textit{reto~\labnumber:~\labname}}
\renewcommand{\headrulewidth}{0.5pt}
\renewcommand{\footrulewidth}{0.5pt}

\setstretch{1.2}
\setlength{\emergencystretch}{3em}   % las rutas en \texttt no se parten: más margen para no salirse
\captionsetup{justification=centering}
\hypersetup{colorlinks=true, linkcolor=black, urlcolor=blue!50!black, citecolor=black}

% ===================
% portada
% ===================
\newcommand{\makefrontpage}{%
  \thispagestyle{empty}
  \begin{center}
    \textbf{{\LARGE Universidad de Ingeniería y Tecnología}\\ [0.5cm]
      {\Large Departamento de Ingeniería Mecatrónica}\\[1.5cm]
    }
    {\includegraphics[width=.4\textwidth]{imagenes/utec_logo.png}}\\[1.0cm]

    {\LARGE \textbf{\course}}\\[1cm]
    {\Large \textbf{Reto técnico \labnumber}}\\[1em]
    {\Large \labname}\\[1.0cm]
    {\Large \textbf{Instructor:}}\\ \vspace{1em}
    {\Large \instructor} \\[1.2cm]
    {\Large \textbf{Estudiantes:}} \\ \vspace{1em}
    {\Large Marko Puchuri \textperiodcentered{} {\large Operador de seguridad}\\[.5em]
      Sergio Morales \textperiodcentered{} {\large Responsable de desarrollo}\\[.5em]
      Miguel Olortegui \textperiodcentered{} {\large Responsable de desarrollo}\\[.5em]
      Axel Cespedes \textperiodcentered{} {\large Responsable de documentación}\\[1.0cm]}
    {\Large \textbf{UTEC}} \\[1.5em]
    {\LARGE \textbf{\period}}
  \end{center}
  \newpage
}

\renewcommand{\maketitle}{%
  \begin{center}
  \vspace*{1cm}
  {\huge \textbf{Reto técnico~\labnumber}} \\ \vspace{1em}
  {\LARGE \textbf{\labname}} \\ \vspace{1cm}
  \end{center}
}

% Flotantes cerca de donde se citan, pero sin dejar huecos al pie de las páginas.
\renewcommand{\topfraction}{0.85}
\renewcommand{\bottomfraction}{0.7}
\renewcommand{\textfraction}{0.12}
\renewcommand{\floatpagefraction}{0.75}
\setcounter{topnumber}{3}
\setcounter{bottomnumber}{2}
\setcounter{totalnumber}{4}
\captionsetup[figure]{labelfont={bf},name={Figura}}
\captionsetup[table]{labelfont={bf},name={Tabla}}
\addto\captionsspanish{\renewcommand{\contentsname}{Índice}}

% Pregunta del enunciado (sección 6 del PDF), antes de su respuesta.
\newtcolorbox{Pregunta}[1]{enhanced, breakable, colback=GrisUTEC!6, colframe=GrisUTEC,
  boxrule=0.5pt, arc=1.5pt, left=6pt, right=6pt, top=4pt, bottom=4pt,
  before skip=6pt, after skip=4pt, fonttitle=\bfseries\small, coltitle=white,
  colbacktitle=GrisUTEC, title={Pregunta #1}}
% Recuadro de respuesta corta: la cifra y el método en una línea.
\newtcolorbox{Respuesta}{enhanced, colback=CianUTEC!8, colframe=CianUTEC!70!black,
  boxrule=0.5pt, arc=1.5pt, left=6pt, right=6pt, top=3pt, bottom=3pt,
  before skip=4pt, after skip=6pt}

\renewcommand{\lstlistingname}{C\'odigo}
\lstdefinestyle{bash}{
  language={},
  basicstyle=\ttfamily\footnotesize,
  columns=fullflexible,
  keepspaces=true,
  numbers=none,
  frame=single,
  breaklines=true,
  tabsize=2,
  backgroundcolor=\color{gray!10},
  showstringspaces=false,
  literate={á}{{\'a}}1 {é}{{\'e}}1 {í}{{\'i}}1 {ó}{{\'o}}1 {ú}{{\'u}}1 {ñ}{{\~n}}1
}
\lstdefinestyle{python}{
  language=Python,
  basicstyle=\ttfamily\scriptsize,
  columns=fullflexible,
  keepspaces=true,
  keywordstyle=\color{blue}\bfseries,
  stringstyle=\color{red},
  commentstyle=\color{green!60!black},
  numbers=left,
  numberstyle=\tiny,
  numbersep=5pt,
  frame=single,
  breaklines=true,
  tabsize=4,
  backgroundcolor=\color{gray!10},
  showstringspaces=false,
  literate={á}{{\'a}}1 {é}{{\'e}}1 {í}{{\'i}}1 {ó}{{\'o}}1 {ú}{{\'u}}1 {ñ}{{\~n}}1
}

% Estilos de los esquemas (figuras/*.tex).
\tikzset{
  bloque/.style={draw=GrisUTEC, rounded corners=2pt, align=center, font=\footnotesize, inner sep=3pt, minimum height=0.9cm,
    execute at begin node={\hyphenpenalty=10000\exhyphenpenalty=10000}},
  bloqueC/.style={bloque, fill=CianUTEC!35},
  bloqueG/.style={bloque, fill=GrisUTEC, text=white},
  bloqueL/.style={bloque, fill=GrisUTEC!10},
  flecha/.style={-{Stealth[length=5pt]}, semithick, GrisUTEC},
  rotulo/.style={font=\scriptsize, inner sep=1.5pt, text=GrisUTEC!80!black},
  cinta/.style={line width=2pt, GrisUTEC},
  salida/.style={draw=GrisUTEC!60, densely dashed, line width=0.5pt},
  barra/.style={line width=2pt, black},
}

% Recorte de una diapositiva de la presentación (../presentacion/main.pdf, 960 x 540 bp):
% \Diapositiva[ancho]{página}{x0}{y0}{x1}{y1}, con la región en bp desde la esquina superior izquierda.
\newcommand{\Diapositiva}[6][\textwidth]{%
  \edef\DiapOpciones{page=#2,trim=#3bp \the\numexpr540-#6\relax bp \the\numexpr960-#5\relax bp #4bp,clip}%
  \expandafter\includegraphics\expandafter[\DiapOpciones,width=#1]{../presentacion/main.pdf}}
