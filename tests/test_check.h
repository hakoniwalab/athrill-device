/* SPDX-License-Identifier: MIT */
#ifndef ATHRILL_DEVICE_TEST_CHECK_H
#define ATHRILL_DEVICE_TEST_CHECK_H

#include <stdio.h>
#include <stdlib.h>

/* Directory for the tests' scratch files: /tmp, or the test's working directory on Windows. */
#ifdef _WIN32
#define TEST_TMP_DIR "."
#else
#define TEST_TMP_DIR "/tmp"
#endif

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#include <string.h>
#include <sys/stat.h>
/* The UCRT has no mkstemp(): make the name unique, then create the file exclusively. */
static __inline int test_check_mkstemp(char *path_template)
{
	if (_mktemp_s(path_template, strlen(path_template) + 1U) != 0) {
		return -1;
	}
	return _open(path_template, _O_CREAT | _O_EXCL | _O_RDWR | _O_BINARY, _S_IREAD | _S_IWRITE);
}
#define mkstemp(path_template) test_check_mkstemp(path_template)
#endif

#define TEST_CHECK(expression)                                                \
	do {                                                                   \
		if (!(expression)) {                                             \
			fprintf(stderr, "%s:%d: check failed: %s\n",              \
				__FILE__, __LINE__, #expression);                     \
			exit(EXIT_FAILURE);                                        \
		}                                                              \
	} while (0)

#endif
