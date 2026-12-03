#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Bench-only embedded Fly-Micro4 app image.  It is generated from
 * SS_FLY_IMAGE at build time and is empty when that variable is unset. */
const uint8_t *ss_fly_image_data(void);
unsigned ss_fly_image_size(void);
/* Version/build stamped on the embedded payload (SS_FLY_VERSION/SS_FLY_BUILD).
 * Empty/0 when the build did not provide them; such an image is not used for
 * an upgrade decision. */
const char *ss_fly_image_version(void);
unsigned ss_fly_image_build(void);

#ifdef __cplusplus
}
#endif
