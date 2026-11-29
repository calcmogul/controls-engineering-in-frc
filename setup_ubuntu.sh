#!/bin/bash

# apt packages
#   * biber (for generating bibliography)
#   * clang-format (to format C++ code snippets)
#   * git (for commit metadata on the copyright page)
#   * imagemagick >= 7 (to compress JPEGs)
#   * inkscape (to convert SVGs to PDFs)
#   * latexmk
#   * make (to run the makefile)
#   * pipx (to install uv)
#   * python3 (for CI scripts)
#   * texlive-base (for latexmk)
#   * texlive-bibtex-extra (for additional BibTeX styles and bibliography
#     databases)
#   * texlive-latex-extra (for bibtex and makeglossaries)
#   * texlive-xetex (for xelatex)
sudo apt-get update -y
sudo apt-get install -y \
  biber \
  clang-format \
  git \
  imagemagick \
  inkscape \
  latexmk \
  make \
  pipx \
  python3 \
  texlive-base \
  texlive-bibtex-extra \
  texlive-latex-extra \
  texlive-xetex

# Install uv (for the book's Python virtual environment)
if ! command -v uv > /dev/null; then
  pipx install uv
  pipx ensurepath
fi
