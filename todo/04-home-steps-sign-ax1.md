# AX1 accept: pos=4686 but ok home_steps=-1528

Status: open
Group: homing-ax1 (AX0/AX1 asymmetry)

## Observed

`home 1`: "accept t=2843 travel=4686 pos=4686", then
"ok home_steps=-1528".

## Question

Is the negative `home_steps` correct? It looks like it records only
the backoff/crawl displacement (-up_sign × crawl/backoff steps), not the
accept position. Check AX0's accept (pos=-5536, home_steps presumably a
positive backoff) for consistency: is `home_steps` meant to be the final,
post-backoff position relative to zero at accept, or a delta?

## Next step

Trace `pollBackoff` / crawl handling in homing_core and confirm
what consumers expect from `(long)phase.home_steps`.
