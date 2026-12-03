#pragma once

/* The field Fly image is the release build with no bench console (and thus no
 * embedded-image loader, sine stimulus or bus sweep). Keep the two flags
 * mutually exclusive, as the panel does in esp32gui/include/release_gate.h. */
#if defined(SS_RELEASE) && defined(SS_BENCH_CONSOLE)
#error "release image must not contain the bench console"
#endif
