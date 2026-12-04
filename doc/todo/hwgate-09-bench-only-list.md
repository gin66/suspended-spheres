# WITHDRAWN

Do not execute this file. The work order is `doc/todo/hostgate-00-rules.md`
and the `hostgate-*.md` files. This item either asks for a new bench capture
or treats a stub as the stop that failed.

# Explicit bench-only list

Gap: `doc/host_testing_lessons.md` §3.6 and §4.3; `doc/rp2040_audit.md` §8. The
list of functions that run only on the board exists only in audit prose, and
the e11 gate was declared closed without touching it.

- [ ] Create `doc/bench_only.md` from audit §8, one row per boundary:
      file/function, why it cannot run on the host yet, and the named gate plus
      operator-visible pass criterion that covers it (a `doc/bench/` trace, a
      `hwgate-02`-style host build, or a named bench check).
- [ ] Every row stays open risk until its named gate has a recorded result.
- [ ] Fold the still-valid `doc/todo/rp2040-e12-bench.md` items into these rows
      and drop its references to the deleted e-files.
- [ ] Reference the list from `doc/RISK.md`.

Done when no hardware-boundary item is covered only by a green
`./tests/run.sh`, and each row points at a gate that can fail.
