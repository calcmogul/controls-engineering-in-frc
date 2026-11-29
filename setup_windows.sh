#!/bin/bash

choco install \
  git \
  imagemagick \
  inkscape \
  uv
choco install texlive --version=2025.20250318.0 --params="'/collections:basic /extraPackages:amscls,amsmath,babel-english,biber,biblatex,bookmark,booktabs,caption,colortbl,csquotes,datatool,datatool-english,enumitem,fancyhdr,float,fontname,fontspec,footmisc,geometry,glossaries,glossaries-english,hyperref,imakeidx,infwarerr,kvsetkeys,latex,latexmk,listings,ltxcmds,mathtools,mdframed,microtype,needspace,parskip,pgf,placeins,supertabular,tikzmark,titlesec,tools,tracklang,translator,xetex,xfor,zref'"
