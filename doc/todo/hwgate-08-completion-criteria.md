# WITHDRAWN

Do not execute this file. The work order is `doc/todo/hostgate-00-rules.md`
and the `hostgate-*.md` files. This item either asks for a new bench capture
or treats a stub as the stop that failed.

# Completion criteria: coverage is diagnostic, a fix must fail on the parent

Gap: `doc/host_testing_lessons.md` §2.4, §3.3, §3.4, §4.2.

- [ ] Change `tests/fly_coverage.sh` to report per-unit lines/branches without
      failing on a percentage. It may still fail when a required unit is absent
      or uninstrumented. Keep `build/fly_coverage.txt`.
- [ ] Update `doc/host_test_coverage.md`: coverage is diagnostic, not a
      completion gate; missing behavior needs a test, never a deleted branch.
- [ ] Add the parent-failure rule to `AGENTS.md` verification: a test added with
      a hardware-boundary fix must be shown failing on the parent commit, with
      the command and output in the commit message or `doc/bench/`.
- [ ] Do not add a mechanical checker; a test that can only pass by
      construction is the failure being fixed.

Done when neither a script nor a document treats 100% coverage as acceptance,
and the parent-failure evidence is required for the `hwgate` fixes.
