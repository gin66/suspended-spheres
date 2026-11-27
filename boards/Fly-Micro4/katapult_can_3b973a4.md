# Katapult CAN image — Fly-Micro4

Built bootloader for the Mellow Fly-Micro4 V1.0 (RP2040), installed by copying
the `.uf2` to the `RPI-RP2` USB volume while holding BOOT.

- Upstream: <https://github.com/Arksine/katapult>
- Upstream commit: `3b973a485388b4ef0f9efef46f78152e302aea8e` (`3b973a4`)
- Image: `katapult_can_3b973a4.uf2`
- UF2 SHA-256: `8238341503b578ff059332269eeea00bef6ac08d2fd90ac0f2999b89064becd2`
- Raw `.bin` SHA-256: `7ac8683bc35794f547d2d6e42ebd25890aac563342bffe954f33c6d0c123669e`
- Raw `.bin` size: 6812 bytes

## Build configuration

| Option | Value |
|--------|-------|
| Architecture | Raspberry Pi RP2040 |
| Processor | `rp2040` |
| Communication | CAN bus |
| CAN RX / TX | GPIO 4 / GPIO 5 |
| CAN speed | 1 000 000 bit/s |
| Flash chip | `GENERIC_03H` with CLKDIV 4 |
| Build deployment application | Do not build |
| Bootloader region | 16 KiB at `0x10000000` |
| Application launch | `0x10004000` |
| Flash size | `0x200000` |
| USB / serial / USB-CAN | off |
| Optimisation | `-Os` |

The image was built with the PlatformIO `arm-none-eabi` toolchain. The
application is not included; flash `rp2040/` with the
`fly_micro4_katapult` environment at `0x10004000`. A UF2 linked at
`0x10000000` is the plain application and removes Katapult.

Katapult is GPLv3; the source is the upstream repository at the commit above.
