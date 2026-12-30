#pragma once
#include <stdint.h>

/* 5 column bytes (bit 0 = top row) for c; lower case maps to upper case, unknown to blank. */
const uint8_t *font5x7_glyph(char c);
