/**
 * BluePilot Ford lateral-control extensions: declarations.
 * See ford.h in this directory for the implementations.
 */

#pragma once

#include "../../safety/declarations.h"
#include "../safety/lateral_declarations.h"
#include "../safety/ford_state.h"

// BluePilot: startup bit 6 (ford_bp_init): the panda runs firmware control's steering check instead of the host's stock
// one (or BluePilot's own, classic/ford.h ford_bpc_lmc_tx): BP_HOST_STATE.firmware (ford_state.h).
// The bound the startup bits 7-11 name (ford_bp_init, ford_bounds.h): its module's own lateral acceleration table for the
// CAN FD cap, BP_HOST_STATE.limit (NULL: comma's cap, a row whose limit was not confirmed, or no bound), and its gain
// curve (path angle on this car's steering module), BP_HOST_STATE.path_check.curve.

// Called from modes/ford.h's tx hook and ford_init -- see bluepilot_lateral/safety/ford.h.
static inline bool ford_bp_lmc_tx(bool canfd, unsigned int raw_curvature, unsigned int raw_curvature_rate,
                                  unsigned int raw_path_offset, unsigned int raw_path_angle, bool steer_control_enabled);
static inline bool ford_bp_init(uint16_t param_sp);
// Called from classic/ford.h's RX hook (ford_bpc_rx_hook), the one the host calls: counts the speed samples.
static inline void ford_bp_rx_hook(const CANPacket_t *msg);
