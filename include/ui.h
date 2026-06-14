// ui.h  --  Terminal table render for the live tone list.
//
// Redraws a fixed table in place: one row per active tone, sorted by
// frequency, showing decoded text, WPM, lock state and age. Pure presentation;
// reads the tone pool, owns no signal state.
//
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef UI_H
#define UI_H

#include "tones.h"

//
// Draw the current pool state. now_ms is used to show per-tone age.
//

void ui_render(const tone_pool *p, double center_hz, uint64_t now_ms);

#endif // UI_H
