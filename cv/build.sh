#!/bin/bash
# Rebuild assets/files/Hyeongjun_Kim_CV.pdf from cv/cv.html (needs google-chrome and the Lato font).
set -e
here="$(cd "$(dirname "$0")" && pwd)"
google-chrome --headless=new --disable-gpu --no-sandbox --no-pdf-header-footer \
  --virtual-time-budget=4000 \
  --print-to-pdf="$here/../assets/files/Hyeongjun_Kim_CV.pdf" "file://$here/cv.html" 2>/dev/null
pdfinfo "$here/../assets/files/Hyeongjun_Kim_CV.pdf" | grep -E "Pages|Page size"
