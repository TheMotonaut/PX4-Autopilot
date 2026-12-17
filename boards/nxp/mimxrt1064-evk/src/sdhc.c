/****************************************************************************
 *
 *   Copyright (C) 2016-2018 Gregory Nutt. All rights reserved.
 *   Authors: Gregory Nutt <gnutt@nuttx.org>
 *            David Sidrane <david_s5@nscdg.com>
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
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
 * 3. Neither the name NuttX nor the names of its contributors may be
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
/* The microSD card slot J39 is connected to the SD Host Controller (USDHC1)
 * signals of the MCU.
 *
 *    ------------ ------------- --------------
 *    SD Card Slot Board Signal  IMXRT Pin
 *    ------------ ------------- --------------
 *    DAT0         SD1_D0        GPIO_SD_B0_02
 *    DAT1         SD1_D1        GPIO_SD_B0_03
 *    DAT2         SD1_D2        GPIO_SD_B0_04
 *    CD/DAT3      SD1_D3        GPIO_SD_B0_05
 *    CMD          SD1_CMD       GPIO_SD_B0_00
 *    CLK          SD1_CLK       GPIO_SD_B0_01
 *    DETECT       SD_CD_SW      GPIO_B1_12 (GPIO, low = card inserted)
 *    VDD          VSD_3V3       U37, enabled by SD_PWREN GPIO_AD_B1_03
 *    ------------ ------------- --------------
 *
 * There is no Write Protect signal.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <px4_platform_common/px4_config.h>
#include <px4_log.h>

#include <stdbool.h>
#include <errno.h>
#include <syslog.h>
#include <unistd.h>

#include <nuttx/sdio.h>
#include <nuttx/mmcsd.h>

#include "chip.h"
#include "imxrt_gpio.h"
#include "imxrt_usdhc.h"

#include "board_config.h"

#ifdef CONFIG_IMXRT_USDHC

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: imxrt_evk_usdhc_initialize
 *
 * Description:
 *   Power the microSD slot and bind USDHC1 to the MMC/SD block driver
 *
 ****************************************************************************/

int imxrt_evk_usdhc_initialize(void)
{
	/* SD_PWREN has held the card unpowered since imxrt_boardinitialize(),
	 * which resets it after a warm reboot. Power it and let VSD_3V3 settle
	 * before the first command.
	 */

	imxrt_gpio_write(GPIO_SD_PWREN, true);
	usleep(10 * 1000);

	/* First, get an instance of the SDHC interface */

	struct sdio_dev_s *sdhc = imxrt_usdhc_initialize(SDIO_SLOTNO);

	if (!sdhc) {
		PX4_ERR("Failed to initialize SDHC slot %d", SDIO_SLOTNO);
		return -ENODEV;
	}

	/* Now bind the SDHC interface to the MMC/SD driver */

	int ret = mmcsd_slotinitialize(SDIO_MINOR, sdhc);

	if (ret != OK) {
		PX4_ERR("Failed to bind SDHC to the MMC/SD driver: %d", ret);
		return ret;
	}

	syslog(LOG_INFO, "Successfully bound SDHC to the MMC/SD driver\n");

	return OK;
}

#endif /* CONFIG_IMXRT_USDHC */
