#ifndef SENSOR_CORE_H
#define SENSOR_CORE_H

#include "sil_registry.h"

/* ============================================================================
 * Phase 4B — Physical Sensor Layer (Zero-Malloc C99)
 * Registers 6 physical sensor types under SIL_BRANCH_SENSOR:
 *   1. "sensor.ckp_vr"
 *   2. "sensor.cmp_hall"
 *   3. "sensor.map_piezo"
 *   4. "sensor.ntc_temp"
 *   5. "sensor.rail_piezo"
 *   6. "sensor.o2_wideband"
 * ============================================================================ */

void sensor_core_register_all(SilBench *bench);

#endif /* SENSOR_CORE_H */
