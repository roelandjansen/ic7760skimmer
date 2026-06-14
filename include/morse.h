// morse.h  --  Morse element-string to character lookup.
//
// Standalone and hardware-free: maps a string of '.' and '-' to a single
// character. No state, no DSP -- pure table lookup, unit-testable alone.
//
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef MORSE_H
#define MORSE_H

//
// Decode one element string ('.'/'-', NUL-terminated) to a character.
// Returns the decoded char, or '?' if the pattern is unknown / too long.
//

char morse_decode(const char *elements);

#endif // MORSE_H
