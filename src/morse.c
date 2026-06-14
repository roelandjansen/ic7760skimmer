// morse.c  --  Morse element-string to character.
//
// SPDX-License-Identifier: GPL-3.0-or-later

#include "morse.h"

#include <string.h>

//
// Binary-tree table: index 1 is the root; a dot goes to 2*i, a dash to 2*i+1.
// Index 0 is unused. Letters/digits/common punctuation up to depth 6.
// A '\0' entry means "no character at this node" (intermediate node).
//

static const char TREE[] = {
	/* 0  */ 0,
	/* 1  */ 0,                       // root
	/* 2  */ 'E',  /* 3  */ 'T',
	/* 4  */ 'I',  /* 5  */ 'A',  /* 6  */ 'N',  /* 7  */ 'M',
	/* 8  */ 'S',  /* 9  */ 'U',  /* 10 */ 'R',  /* 11 */ 'W',
	/* 12 */ 'D',  /* 13 */ 'K',  /* 14 */ 'G',  /* 15 */ 'O',
	/* 16 */ 'H',  /* 17 */ 'V',  /* 18 */ 'F',  /* 19 */ 0,
	/* 20 */ 'L',  /* 21 */ 0,    /* 22 */ 'P',  /* 23 */ 'J',
	/* 24 */ 'B',  /* 25 */ 'X',  /* 26 */ 'C',  /* 27 */ 'Y',
	/* 28 */ 'Z',  /* 29 */ 'Q',  /* 30 */ 0,    /* 31 */ 0,
	/* 32 */ '5',  /* 33 */ '4',  /* 34 */ 0,    /* 35 */ '3',
	/* 36 */ 0,    /* 37 */ 0,    /* 38 */ 0,    /* 39 */ '2',
	/* 40 */ 0,    /* 41 */ 0,    /* 42 */ '+',  /* 43 */ 0,
	/* 44 */ 0,    /* 45 */ 0,    /* 46 */ 0,    /* 47 */ '1',
	/* 48 */ '6',  /* 49 */ '=',  /* 50 */ '/',  /* 51 */ 0,
	/* 52 */ 0,    /* 53 */ 0,    /* 54 */ 0,    /* 55 */ 0,
	/* 56 */ '7',  /* 57 */ 0,    /* 58 */ 0,    /* 59 */ 0,
	/* 60 */ '8',  /* 61 */ 0,    /* 62 */ '9',  /* 63 */ '0',
};

#define TREE_SIZE ((int)(sizeof(TREE) / sizeof(TREE[0])))

char morse_decode(const char *elements)
{
	int idx = 1;
	for (const char *p = elements; *p; p++) {
		if (*p == '.')
			idx = 2 * idx;
		else if (*p == '-')
			idx = 2 * idx + 1;
		else
			return '?';
		if (idx >= TREE_SIZE)
			return '?';
	}
	char c = TREE[idx];
	return c ? c : '?';
}
