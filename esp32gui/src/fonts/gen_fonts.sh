#!/bin/sh
# Regenerate the Latin-1 panel fonts (lang-04).  Requires npx lv_font_conv.
# Source fonts are the LVGL built-in generator assets: Montserrat-Medium.ttf
# and the FontAwesome symbol woff.
set -e
cd "$(dirname "$0")"

SRC=/Users/jochen/src/ESP32_projects/ESP32/27_cyd_starter/.pio/libdeps/esp32ota/lvgl/scripts/generators/built_in_font
[ -d "$SRC" ] || SRC="${LVGL_BUILT_IN_FONT_DIR:?set LVGL_BUILT_IN_FONT_DIR to the LVGL scripts/generators/built_in_font dir}"

# The nine FontAwesome symbols the UI draws:
# refresh play left right plus minus up down wifi
SYM_RANGES="61473,61515,61523,61524,61543,61544,61559,61560,61931"

for size in 10 12 14 16 20 24 28 48; do
  npx -y lv_font_conv \
    --no-compress --no-prefilter --bpp 4 --size "$size" \
    --font "$SRC/Montserrat-Medium.ttf" -r 0x20-0xFF \
    --font "$SRC/FontAwesome5-Solid+Brands+Regular.woff" -r "$SYM_RANGES" \
    --format lvgl -o "lv_font_ss_montserrat_$size.c" \
    --force-fast-kern-format
done
echo "generated lv_font_ss_montserrat_{10,12,14,16,20,24,28,48}.c"
