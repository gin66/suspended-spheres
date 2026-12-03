#!/bin/sh
# Build the host harness and run it. The build must succeed before any test
# binary runs: a stale ./build/motion_core_tests must never report a pass for
# a tree that did not compile.
set -eu
cd "$(dirname "$0")/.."
# Remove the previous binary before building. A failed compile must leave no
# runnable test binary behind, so a stale pass can never be reported.
rm -f build/motion_core_tests
cmake -S tests -B build
cmake --build build
exec ./build/motion_core_tests
