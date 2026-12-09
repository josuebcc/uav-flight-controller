# Memoria del TFM

Fuentes LaTeX de la memoria del Trabajo Fin de Máster del Máster Universitario
en Ingeniería de Telecomunicación (MUIT) de la ETSIT-UPM.

La plantilla parte de la del TFG (`hexapod-ros2/memoria_TFG`) y está adaptada a
la plantilla oficial del MUIT (junio de 2024) y a la normativa de TFT de la
ETSIT.

## Compilación

Se necesita TeX Live con `pdflatex`, `bibtex` y `latexmk`. En Debian o Ubuntu:

```bash
sudo apt install latexmk texlive-latex-extra texlive-lang-spanish \
    texlive-fonts-extra texlive-pictures texlive-science
```

```bash
cd memoria_TFM
latexmk -pdf main.tex
```

La compilación genera el documento `main.pdf`. Cada `.tex` lleva la línea
`% !TEX root`, así que LaTeX Workshop compila `main.tex` desde cualquier
capítulo.

## Por dónde empezar

1. Rellenar `datos.tex`: título (ahora es provisional), tutor, ponente y
   departamento. Portadas, cabecera, pie y metadatos del PDF salen de ahí.
2. Escribir sobre los `\pendiente{...}`, que salen en rojo en el PDF. Antes de
   entregar, comprobar que no queda ninguno:
   `grep -rn '\\pendiente' --include=*.tex .`
3. La estructura de capítulos es orientativa. Si se cambia, actualizar los
   `\chapter` de `main.tex` y la sección «Estructura del documento».

## Requisitos de la ETSIT para el MUIT

- Carátula, hoja de datos (con el tribunal en blanco) y portada interior.
- Resumen y *Summary* de menos de 500 palabras cada uno, con palabras clave.
- Índice completo. Los índices de figuras y tablas son opcionales; la lista de
  acrónimos, recomendada.
- El cuerpo debe incluir introducción, objetivos, desarrollo, resultados y
  conclusiones. En el TFM no hay límite de páginas.
- Anexos obligatorios: **A**, aspectos éticos, económicos, sociales y
  ambientales (apartados A.1 a A.4 fijos), y **B**, presupuesto económico.
- Puede redactarse en español o en inglés. Si es en inglés, el resumen va
  también en español y no se traducen los nombres de la universidad, la escuela
  ni el departamento.
- Se entrega en PDF por la aplicación de TFT.

## Estructura

```text
main.tex      Documento principal (preámbulo, orden de capítulos y anexos)
datos.tex     Título, autor, tutor, ponente, departamento y año
portada/      Carátula, hoja de datos y tribunal, portada interior y logotipos
pre/          Resumen, agradecimientos y lista de acrónimos
capitulos/    Un directorio por capítulo (capN/) con su carpeta figuras/,
              y anexos/ con los dos anexos obligatorios
biblio.bib    Bibliografía en BibTeX (estilo unsrt)
```

Las figuras de cada capítulo van en su `capitulos/capN/figuras/` y se incluyen
con ruta relativa al capítulo, por ejemplo `\includegraphics{figuras/x.png}`.
