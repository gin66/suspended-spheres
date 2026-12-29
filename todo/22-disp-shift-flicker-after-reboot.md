# ESP32 display: shift + flicker after power cycle

Status: open (report 27 Dec; bench observation 29 Dec: during the v0.1.110
flash one of the panel reboots came up with a distorted GUI, the others
normal; count of bad states before recovery not captured; full repro pending)

Group: esp32-disp (ESP32 display / UI init)

## Observed

- After power cycle the esp32 display is sometimes messed up: shifted to the left and flickering.
- Touch works, but the display never recovers.
- If fine, the display is actually two/three times messed up before it recovers to healthy state.
- There must be an initialization issue.
- 29 Dec bench (during the v0.1.110 flash): one of several panel reboots
  came up with a distorted GUI; the other reboots were normal. Not
  captured whether it passed through bad states first or recovered by
  itself.

## Hypotheses

1. A power-cycle reset leaves the display in a stale/hung state; no full re-init happens on the next wake.
2. The LCD controller does not fully re-init after the panel wakes — the framebuffer is not cleared or reset.
3. The shift + flicker is a second stage: a partially-initialized framebuffer is reused, and 2-3 bad frames occur before a fresh init finally stabilizes it.

## Next step

- Reproduce: power-cycle the panel and count how many bad states the display passes through before returning healthy; log any display reset/init during/after wake.
- Confirm: whether the panel performs a full LCD reset / re-init on power-up / wake.
- Next: add a full display reset/init at the wake point; verify it yields a clean single recovery.
