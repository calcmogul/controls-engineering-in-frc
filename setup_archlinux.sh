#!/bin/bash

# pacman packages
#   * biber (for generating bibliography)
#   * clang (for clang-format to format C++ code snippets)
#   * git (for commit metadata on the copyright page)
#   * imagemagick (to compress JPEGs)
#   * inkscape (to convert SVGs to PDFs)
#   * make (to run the makefile)
#   * python (for CI scripts)
#   * texlive-bibtexextra (for LaTeX package biblatex)
#   * texlive-bin (for xelatex)
#   * texlive-binextra (for latexmk)
#   * texlive-fontsrecommended (for fonts needed by LaTeX package amsmath)
#   * texlive-latex (for essential LaTeX packages)
#   * texlive-latexextra (for LaTeX package csquotes)
#   * texlive-latexrecommended (for LaTeX packages amsmath, graphicx, etc.)
#   * texlive-plaingeneric (for plain (La)TeX packages)
#   * texlive-xetex (for XeTeX)
#   * uv (for the book's Python virtual environment)
sudo pacman -Sy --needed --noconfirm \
  biber \
  clang \
  git \
  imagemagick \
  inkscape \
  make \
  python \
  texlive-bibtexextra \
  texlive-bin \
  texlive-binextra \
  texlive-fontsrecommended \
  texlive-latex \
  texlive-latexextra \
  texlive-latexrecommended \
  texlive-plaingeneric \
  texlive-xetex \
  uv
