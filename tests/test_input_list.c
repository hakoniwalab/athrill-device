/* Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "input_list.h"
#include "state_check.h"
#include "test_check.h"

#include <stdlib.h>
#include <string.h>

static const char *own;
static char refusal[200];

static void own_setting(void *context, const char *setting)
{
	(void)context;
	own = setting;
}

static void refuse(void *context, const char *reason)
{
	(void)context;
	snprintf(refusal, sizeof(refusal), "%s", reason);
}

static void go_through(StateBuffer *b, AthrillStateMode mode, const char *text, uint64 now)
{
	AthrillStateIo io = state_io(b, mode);
	io.own_setting = own_setting;
	io.refuse = refuse;
	own = NULL;
	refusal[0] = '\0';
	input_list_state(&io, "KEYS", text, now);
	TEST_CHECK(own != NULL && !strcmp(own, "KEYS"));
}

/* Saved at usec with before, restored with after */
static void check(const char *before, uint64 usec, const char *after, std_bool same)
{
	StateBuffer b = {0};
	go_through(&b, ATHRILL_STATE_ASK, before, usec);
	TEST_CHECK(!refusal[0]);
	go_through(&b, ATHRILL_STATE_SAVE, before, usec);
	TEST_CHECK(!refusal[0]);
	go_through(&b, ATHRILL_STATE_CHECK, after, 0);
	TEST_CHECK((refusal[0] == '\0') == same);
	if (same) {
		go_through(&b, ATHRILL_STATE_LOAD, after, 0);
		TEST_CHECK(!refusal[0]);
	} else {
		TEST_CHECK(!strcmp(refusal, "KEYS: the entries until 20 ms have to be the same, later ones can differ"));
	}
	free(b.data);
}

int main(void)
{
	static const char list[] = "5:a:down,20:a:up,30:b:down";
	check(list, 20999, list, TRUE);
	check(list, 20999, "5:a:down,20:a:up,21:b:down", TRUE);	/* another one */
	check(list, 20999, "5:a:down,20:a:up", TRUE);		/* removed */
	check(list, 20999, "5:a:down,20:a:up,30:b:down,30:b:up,40:c:down", TRUE);	/* added */
	check("5:a:down,20:a:up", 20999, list, TRUE);		/* all were over */
	check(NULL, 20999, "21:a:down", TRUE);
	check("21:a:down", 20999, NULL, TRUE);
	check(NULL, 20999, NULL, TRUE);

	check(list, 20999, "5:a:down,20:a:down,30:b:down", FALSE);
	check(list, 20999, "5:a:down,19:a:up,30:b:down", FALSE);
	check(list, 20999, "5:a:down,6:b:down,20:a:up,30:b:down", FALSE);	/* too late to be made */
	check(list, 20999, "5:a:down,20:a:up,20:b:down", FALSE);
	check(list, 20999, "20:a:up,30:b:down", FALSE);
	check(list, 20999, "5:a:down,30:b:down", FALSE);
	check(list, 20999, NULL, FALSE);
	check(NULL, 20999, "20:a:down", FALSE);
	check("5:a:down,20:a:up", 20000, "5:a:down", FALSE);
	check("0:a:down", 20000, "0:a:up", FALSE);
	return 0;
}
