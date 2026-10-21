/****************************************************************************
 *
 *   Copyright (C) 2024 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file hpm_mmcsd_spi.c
 *
 * Board-specific glue that wires SPI5 to the NuttX MMC/SD driver so that the
 * SD card is exposed as /dev/mmcsd0 and can be mounted at /fs/microsd by the
 * standard PX4 rcS script.
 *
 * The HPM6E00 SoC does not support SDHC, so the on-board micro-SD slot is
 * driven from SPI5 in software-controlled-CS mode (no DMA).
 */

#include <px4_platform_common/px4_config.h>
#include <px4_log.h>

#include <stdbool.h>
#include <stdio.h>
#include <debug.h>
#include <errno.h>

#include <nuttx/spi/spi.h>
#include <nuttx/mmcsd.h>

#include "hpm_spi_master.h"

#include "board_config.h"

#if defined(CONFIG_MMCSD) && defined(CONFIG_MMCSD_SPI) && defined(CONFIG_HPM_SPI5)

#ifndef SD_SPI_BUS
#  define SD_SPI_BUS 5
#endif

#ifndef CONFIG_NSH_MMCSDMINOR
#  define CONFIG_NSH_MMCSDMINOR 0
#endif

int hpm_mmcsd_spi_initialize(void)
{
	struct spi_dev_s *spi;
	int rv;

	spi = hpm_spibus_initialize(SD_SPI_BUS);

	if (spi == NULL) {
		syslog(LOG_ERR, "ERROR: hpm_spibus_initialize(%d) failed\n", SD_SPI_BUS);
		return -ENODEV;
	}

	rv = mmcsd_spislotinitialize(CONFIG_NSH_MMCSDMINOR, 0, spi);

	if (rv < 0) {
		syslog(LOG_ERR, "ERROR: mmcsd_spislotinitialize failed: %d\n", rv);
		return rv;
	}

	syslog(LOG_INFO, "mmcsd SPI%d bound to /dev/mmcsd%d\n",
	       SD_SPI_BUS, CONFIG_NSH_MMCSDMINOR);

	return OK;
}

#endif /* CONFIG_MMCSD && CONFIG_MMCSD_SPI && CONFIG_HPM_SPI5 */
