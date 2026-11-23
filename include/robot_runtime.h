#pragma once

#include <LedBank.h>

#include "p2p_sequence.h"

/// User-editable P2P mission sequence executed while Square is held in JOY mode.
/// Optional LedBank pointer lets runtime steps toggle status LEDs cleanly.
void RobotRuntime(P2PMission& rt, LedBank* leds = nullptr);
