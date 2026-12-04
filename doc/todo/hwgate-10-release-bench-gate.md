# WITHDRAWN

Do not execute this file. The work order is `doc/todo/hostgate-00-rules.md`
and the `hostgate-*.md` files. This item either asks for a new bench capture
or treats a stub as the stop that failed.

# Bench evidence before the tag, not after

Gap: `doc/host_testing_lessons.md` §3.6 and §4.3. `.github/workflows/release.yml`
publishes on a tag with the host tests only; `doc/rp2040-e12-bench.md` is a
manual checklist run after the code work, when the tag has already been pushed.

- [ ] Define a release acceptance record, for example
      `doc/bench/release/<version>.md`, keyed to the tagged commit and the
      build ID, with one observed result per `doc/bench_only.md` row.
- [ ] Add a release-workflow step before the build/publish that refuses the tag
      when the record is absent, does not name `GITHUB_SHA`, or has an
      unchecked item.
- [ ] Keep each item operator-visible: the observed result, not "passed".
- [ ] Point `doc/todo/rp2040-e12-bench.md` at this record instead of carrying a
      second checklist.

Done when a tag without a completed record fails the workflow, and the record
is part of the release, before the image is built.
