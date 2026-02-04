/*
 * Minimal platform abstraction for sample code
 * Replaces Betaflight's platform-specific macros with portable equivalents
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

// FAST_CODE markers - no-op on desktop, used for placing code in fast RAM on MCU
#define FAST_CODE
#define FAST_CODE_NOINLINE

// Unused parameter marker
#define UNUSED(x) (void)(x)
