/* The files of a model whose source a test includes: in memory. The test defines FILE as Paper around that.
 * SPDX-License-Identifier: MIT
 */
#ifndef STATE_PAPER_H
#define STATE_PAPER_H

#include "part_check.h"

#include <stdio.h>

typedef struct Paper {
	char path[4];		/* first: fopen gets it */
	std_bool written;	/* the output file */
	uint8 data[8];
	unsigned size;
	long at;
} Paper;

static Paper *paper_open(const char *path, const char *mode)
{
	Paper *p = (Paper *)(uintptr_t)path;
	p->at = 0;
	p->written = mode[0] == 'w';
	return p;
}

static int paper_get(Paper *p) { return p->at >= 0 && p->at < (long)p->size ? p->data[p->at++] : EOF; }

static int paper_put(int byte, Paper *p)
{
	(void)p;
	part_output('f', (uint8)byte);
	return byte;
}

static int paper_seek(Paper *p, long at, int from)
{
	(void)from;
	p->at = at < 0 ? p->at : at;
	return at < 0 ? -1 : 0;
}

#define fopen paper_open
#define fclose(p) ((void)(p))
#define fgetc paper_get
#define fputc paper_put
#define ftell(p) ((p)->at)
#define fseek paper_seek
#define rewind(p) ((p)->at = 0)
#define clearerr(p) ((void)(p))

#endif
