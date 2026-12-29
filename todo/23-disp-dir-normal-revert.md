# ESP32 display: direction toggles DIR+/DIR-, current state hidden, sticky

Status: open (report 27 Dec; HW observation 29 Dec on v0.1.110: toggling
Normal/Revert reverses that axis's direction for manual UP/DOWN motion —
operator reports it works; awaiting operator confirmation to close)

Group: esp32-disp (ESP32 display / UI)

## Observed

- The GUI displays DIR- and DIR+ (cropped left/right, looking ugly) and the current state is not displayed.
- Touching DIR+ or DIR- highlights and leaves the state sticky.
- The naming should be a Normal/Revert toggle, not left/right DIR+/DIR-.
- Bilingual for sure, too.

## Hypotheses

1. The toggle labels are left/right (DIR+/DIR-) instead of Normal/Revert.
2. The current state is not displayed, so the active state is never shown.
3. The touch highlight stays sticky and does not clear.

## Next step

- Rename the toggles to Normal/Revert and display the current state.
- Ensure the highlight is not sticky; clear after confirm.
- Add bilingual (both languages) for the toggle labels and current state.
