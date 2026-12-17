// SPDX-FileCopyrightText: 2026 Mathieu Desnoyers <mathieu.desnoyers@efficios.com>
//
// SPDX-License-Identifier: LGPL-2.1-or-later

#ifndef _URCU_GETENV_H
#define _URCU_GETENV_H

/*
 * Read an environment variable which tunes the library.
 *
 * A program which runs with more privileges than its caller gets its
 * environment from that caller.  This covers setuid, setgid and file
 * capabilities.  Return NULL there, so that the library keeps its defaults.
 *
 * On a system with neither secure_getenv() nor issetugid(), this is getenv().
 * secure_getenv() needs _GNU_SOURCE, which configure defines.
 */

#include <stdlib.h>
#include <unistd.h>

static inline
const char *urcu_secure_getenv(const char *name)
{
#if defined(HAVE_SECURE_GETENV)
	return secure_getenv(name);
#elif defined(HAVE_ISSETUGID)
	return issetugid() ? NULL : getenv(name);
#else
	return getenv(name);
#endif
}

#endif /* _URCU_GETENV_H */
