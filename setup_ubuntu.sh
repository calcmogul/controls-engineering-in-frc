#!/bin/bash

# apt packages
#   * biber (for generating bibliography)
#   * build-essential (for `make` to run the makefile)
#   * cm-super (for type1ec.sty)
#   * clang-format (to format C++ code snippets)
#   * dvipng (to convert DVIs to PNGs)
#   * inkscape (to convert SVGs to PDFs)
#   * latexmk
#   * python3 >= 3.6 (for generating plots)
#   * python3-venv (for creating the book's Python virtual environment)
#   * texlive-base (for latexmk)
#   * texlive-bibtex-extra (for additional BibTeX styles and bibliography
#     databases)
#   * texlive-generic-extra (for miscellaneous LaTeX .sty files)
#   * texlive-latex-extra (for bibtex and makeglossaries)
#   * texlive-xetex (for xelatex)
sudo apt-get update -y
sudo apt-get install -y \
  biber \
  build-essential \
  cm-super \
  clang-format \
  dvipng \
  inkscape \
  latexmk \
  python3 \
  python3-venv \
  texlive-base \
  texlive-bibtex-extra \
  texlive-latex-extra \
  texlive-xetex

# Install ImageMagick 7 (to compress JPEGs)
sudo apt-get remove imagemagick
git clone https://github.com/SoftCreatR/imei
pushd imei
chmod +x imei.sh
sudo ./imei.sh
popd
