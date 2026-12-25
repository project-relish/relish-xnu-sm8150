/*
 * Which phone this is: the ADT's /sweet-board "board" (relish-shim tools/mkadt.py), the codename. The OnePlus 7 Pro
 * (guacamole) has no such node, so its device tree stays as it always was: nothing found means guacamole.
 */
#ifndef SWEET_BOARD_H
#define SWEET_BOARD_H

#include <stdbool.h>
#include <string.h>
#include <pexpert/device_tree.h>

static inline bool
sweet_board_is(const char *codename)
{
	DTEntry board;
	const void *name = NULL;
	unsigned size = 0;
	size_t n = strlen(codename);

	if (SecureDTLookupEntry(NULL, "/sweet-board", &board) != kSuccess ||
	    SecureDTGetProperty(board, "board", &name, &size) != kSuccess || name == NULL) {
		return strcmp(codename, "guacamole") == 0;
	}
	/* the whole name: "hotdog" is not "hotdogg" */
	return size >= n && memcmp(name, codename, n) == 0 && (size == n || ((const char *)name)[n] == '\0');
}

#endif
