# Coverage does not close a gate

`tests/fly_coverage.sh` going clean was the e11 close condition. The
functions that failed on the bench were not in that gate.

- [ ] `fly_coverage.sh` prints per-unit lines and branches and fails only
      when a required unit is absent from the link. It does not fail on
      a percentage. Keep `build/fly_coverage.txt`.
- [ ] `doc/host_test_coverage.md` says the same. Delete any sentence that
      makes 100% a completion condition, including the one in
      `doc/motion_streaming_whitepaper.md` that points at this gate.
- [ ] For each hostgate item that changes a decision, the commit message
      contains the command that runs the new test on the parent commit
      and the failing output. A test that passes on the parent is not
      the test for that change.

Done when the script's exit code is independent of the coverage
percentage, and `hostgate-05`'s level test is the one shown failing on
the parent.
