# AX1 FWD does not work; BACK works (single-homed stepper)

Status: open
Group: homing-ax1

## Observed / reported by user (22 Dec)

On AX1, forward motion does not work while backward works. This is a
single-homed stepper: the only end-stop / home point reachable from its
search direction is on one side.

## Next step

- Confirm FWD failure mode: does the motor run but not move, fault (SG /
  DIAG), or accept early? `status 1`, register dump and the SG trace
  (`home log`) during FWD vs BACK motion.
- Confirm which direction is the homing search and whether it must be
  reversed to use BACK, or only FWD is mechanically jammed/blocked.
- Do not guess up_sign: measure physical direction vs `kAxisUpSign[1] = +1`.
