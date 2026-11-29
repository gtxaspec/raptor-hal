/*
 * hal_rc.h -- rate-control attributes for a runtime mode switch
 */

#ifndef HAL_RC_H
#define HAL_RC_H

#include "hal_internal.h"

#include <stdbool.h>
#include <stdint.h>

/*
 * Build the attributes for switching a channel to `target` at runtime.
 *
 * The per-mode structs share a union and lay their fields out differently, so
 * the attributes read back for the current mode must never be reinterpreted
 * as the target's. On entry `out` holds the SDK defaults for the target mode:
 * IMP_Encoder_SetDefaultParam's on the new and hybrid SDKs; anything on the
 * old SDK, which has no such call, where the create-time defaults are filled
 * in here. The current mode's QP bounds (and, on the new SDK, its QP deltas,
 * RC options and PSNR cap) are read through its own struct and carried over;
 * the bitrate fields are set the way channel creation sets them.
 *
 * `h265` selects the per-codec struct on the old and hybrid SDKs.
 * Returns 0, or -1 for a mode this SDK has no struct for.
 */
int hal_rc_switch_attrs(IMPEncoderAttrRcMode *out, const IMPEncoderAttrRcMode *cur,
                        IMPEncoderRcMode target, bool h265, uint32_t bitrate_kbps);

#endif /* HAL_RC_H */
