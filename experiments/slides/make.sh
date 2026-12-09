#!/bin/bash
source /usr/share/Modules/init/bash; module load nodejs/22.8.0; cd /fs/gamma-projects/FFD3D/Junhui/vio_slides
export SK=$(ls -d /nfshomes/jlin1219/.claude/skills/synced/*/pptx) NODE_PATH=$PWD/node_modules
node build.js && python3 autoplay.py && venv/bin/python $SK/scripts/office/validate.py VIO_exposure_slides.pptx
venv/bin/python $SK/scripts/office/soffice.py --headless --convert-to pdf VIO_exposure_slides.pptx >/dev/null 2>&1; rm -rf prev; mkdir prev; pdftoppm -r 100 -png VIO_exposure_slides.pdf prev/s; ls prev | wc -l
