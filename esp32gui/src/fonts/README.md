# Latin-1 panel fonts (lang-04)

`lv_font_montserrat_<size>.c` are generated from the vendored Montserrat-Medium
TTF with the LVGL built-in font generator plus the LVGL symbols this UI uses.
The bundled LVGL Montserrat fonts cover only 0x20..0x7E, so Italian accents
(à è é ò ù) have no glyphs; these generated fonts carry the full Latin-1
range 0x20..0xFF plus the nine FontAwesome symbols the UI draws.

Regenerate with (from esp32gui/src/fonts):

    GEN=1 ./gen_fonts.sh

which runs lv_font_conv (npx) with:

    --font Montserrat-Medium.ttf -r 0x20-0xFF
    --font FontAwesome5-Solid+Brands+Regular.woff \
      -r 61473,61515,61523,61524,61543,61544,61559,61560,61931
    --format lvgl --bpp 4 --no-compress --no-prefilter
    --force-fast-kern-format

Sizes: 10 12 14 16 20 24 28 48. Symbol code points:
0xF021 refresh, 0xF04B play, 0xF053 left, 0xF054 right, 0xF067 plus,
0xF068 minus, 0xF077 up, 0xF078 down, 0xF1EB wifi.
