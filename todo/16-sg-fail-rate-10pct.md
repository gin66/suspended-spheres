# SG read failure rate is nearly 10%

Status: open
Group: sg-diag (SG_RESULT + DIAG observability)

## Observed

- `sg_fail` rate is nearly 10%.
- In the past, much better values were seen.

## Next step

Investigate why SG reads now fail at ~10% where they previously failed
rarely, and restore the previous behaviour.
