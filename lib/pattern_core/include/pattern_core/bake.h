#ifndef PATTERN_CORE_BAKE_H
#define PATTERN_CORE_BAKE_H

#include "pattern_core/types.h"

namespace pc {

Trajectory bake(const AnimFile &file);

/* Evaluate one ball at an arbitrary integer millisecond.  The bake uses
 * this function at every frame boundary, so the preview and the baked
 * samples come from the same integer path. */
int32_t evaluate(const AnimFile &file, int ball, int64_t t_ms);

/* Static pose field value in micrometres on the 2000 mm authoring scale.
 * sigma_q8 is the centre-peak sigma in grid cells (Q8, 256 = 1.0 cell);
 * amplitude_um is the peak depth or sine amplitude (0.20 m default). */
int32_t pose_value_um(int pose, int col, int row, int cols, int rows,
                      int32_t amplitude_um, int32_t sigma_q8);

/* Wire fidelity: full-range 16-bit code decoded back to micrometres.
 * Step fidelity: the same position on the microstep grid. */
int32_t wire_sample_um(int32_t ideal_um);
int32_t step_sample_um(int32_t ideal_um);

}  // namespace pc

#endif /* PATTERN_CORE_BAKE_H */
