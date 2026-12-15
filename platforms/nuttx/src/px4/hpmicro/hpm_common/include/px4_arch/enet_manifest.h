// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <errno.h>
#include <string.h>

// Fixed HPMicro boards do not use the FMUv6X baseboard version table.
// rcS queries this entry before running netman update for eth0.
static inline int hpm_query_manifest(const char *sub, const char *val, void *)
{
	if (!sub || !val) {
		return -EINVAL;
	}

	if (strcmp(sub, "MFT_ETHERNET") != 0) {
		return -ENOENT;
	}

	return strcmp(val, "1") == 0 ? 0 : -ENXIO;
}
