#!/bin/bash

# brew packages
#  * basictex (for xelatex)
#  * clang-format (to format C++ code snippets)
#  * git (for commit metadata on the copyright page)
#  * imagemagick (to compress JPEGs)
#  * inkscape (to convert SVGs to PDFs)
#  * uv (for the book's Python virtual environment)
brew install \
  basictex \
  clang-format \
  git \
  imagemagick \
  inkscape \
  uv

# tlmgr packages
#  * biber (for generating bibliography)
#  * biblatex (for generating bibliography)
#  * csquotes (used by textcomp package)
#  * datatool (used by xfor package)
#  * datatool-english (english language module for datatool package)
#  * enumitem (customize lists)
#  * footmisc (put footnotes at bottom of the page)
#  * glossaries (for makeglossaries command)
#  * glossaries-english (english language module for glossaries package)
#  * imakeidx (used by listings package)
#  * latexmk
#  * mdframed (for creating the theorem, definition, exercise, and corollary
#    boxes)
#  * mfirstuc (used by glossaries package)
#  * needspace (used by zref package)
#  * placeins (used by subcaption package)
#  * tikzmark (for TikZ library tikzmark)
#  * titlesec (for titletoc package)
#  * tracklang (used by glossaries package)
#  * xfor (used by textcase package)
#  * zref (used by mdframed package)
sudo /Library/TeX/texbin/tlmgr update --self
sudo /Library/TeX/texbin/tlmgr install \
  biber \
  biblatex \
  csquotes \
  datatool \
  datatool-english \
  enumitem \
  footmisc \
  glossaries \
  glossaries-english \
  imakeidx \
  latexmk \
  mdframed \
  mfirstuc \
  needspace \
  placeins \
  tikzmark \
  titlesec \
  tracklang \
  xfor \
  zref
