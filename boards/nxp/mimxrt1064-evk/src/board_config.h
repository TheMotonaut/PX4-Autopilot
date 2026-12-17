/****************************************************************************
 *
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
 * @file board_config.h
 *
 * NXP MIMXRT1064-EVK internal definitions
 *
 * Pin assignments follow the EVK schematic SCH-32221 rev A2.
 */

#pragma once

/****************************************************************************************************
 * Included Files
 ****************************************************************************************************/

#include <px4_platform_common/px4_config.h>
#include <nuttx/compiler.h>
#include <stdint.h>

#include "imxrt_gpio.h"
#include "imxrt_iomuxc.h"
#include "hardware/imxrt_pinmux.h"
#include "hardware/imxrt_usb_analog.h"

#include <arch/board/board.h>
#include <arm_internal.h>

/****************************************************************************************************
 * Definitions
 ****************************************************************************************************/

/* LEDs *********************************************************************************************/

/* USER_LED D18 (green) is wired between a 220R pull-up to 3V3 and
 * GPIO_AD_B0_09, so it lights when the pin is driven low. The same net goes
 * to the JTAG TDI and Ethernet PHY reset (both unused here; SWD keeps working).
 */

#define LED_IOMUX (IOMUX_CMOS_OUTPUT | IOMUX_PULL_NONE | IOMUX_DRIVE_50OHM | IOMUX_SPEED_LOW | IOMUX_SLEW_SLOW)
#define GPIO_nLED_USER  /* GPIO_AD_B0_09 GPIO1_IO09 */ (GPIO_PORT1 | GPIO_PIN9 | GPIO_OUTPUT | GPIO_OUTPUT_ONE | LED_IOMUX)

/* ADC **********************************************************************************************/

/* One analog input on Arduino header J23 pin 1 (A0): GPIO_AD_B1_10, ADC1_IN15.
 * It is sampled by board_adc and used as the battery voltage input, so an
 * external divider must keep it within 0..3.3 V (set BAT1_V_DIV to match).
 * The pin is shared with the audio codec's SAI1_RX_SYNC, which is idle
 * unless audio is in use.
 */

#define ADC_IOMUX (IOMUX_CMOS_INPUT | IOMUX_PULL_NONE | IOMUX_DRIVE_HIZ)

#define ADC1_CH(n)                  (n)
#define ADC1_GPIO(n, p)             (GPIO_PORT1 | GPIO_PIN##p | GPIO_INPUT | ADC_IOMUX)

/* Define GPIO pins used as ADC N.B. Channel numbers are for reference */

#define PX4_ADC_GPIO  \
	/* ARDUINO_A0  GPIO_AD_B1_10 GPIO1 Pin 26 */  ADC1_GPIO(15, 26)

/* Define Channel numbers must match above GPIO pin IN(n)*/

#define ADC_ARDUINO_A0_CHANNEL      /* GPIO_AD_B1_10 */  ADC1_CH(15)

#define ADC_BATTERY_VOLTAGE_CHANNEL ADC_ARDUINO_A0_CHANNEL
#define ADC_BATTERY_CURRENT_CHANNEL (-1) /* No current sense input */

#define ADC_CHANNELS                (1 << ADC_ARDUINO_A0_CHANNEL)

/* SD card *******************************************************************************************/

/* The microSD slot is powered from VSD_3V3 through load switch U37. Its
 * enable is pulled up and diode-ORed with SD_PWREN (GPIO_AD_B1_03) and
 * POR_B, so driving SD_PWREN low switches the card off. The pin is held low
 * from early boot and released in the SDHC bring-up, which power cycles the
 * card after a warm reset.
 *
 * SD0_VSELECT (GPIO_B1_14) selects 1.8 V signalling for NVCC_SD when high;
 * it is held low for 3.3 V.
 */

#define SD_IOMUX (IOMUX_CMOS_OUTPUT | IOMUX_PULL_NONE | IOMUX_DRIVE_50OHM | IOMUX_SPEED_LOW | IOMUX_SLEW_SLOW)
#define GPIO_SD_PWREN       /* GPIO_AD_B1_03 GPIO1_IO19 */ (GPIO_PORT1 | GPIO_PIN19 | GPIO_OUTPUT | GPIO_OUTPUT_ZERO | SD_IOMUX)
#define GPIO_SD_VSELECT     /* GPIO_B1_14    GPIO2_IO30 */ (GPIO_PORT2 | GPIO_PIN30 | GPIO_OUTPUT | GPIO_OUTPUT_ZERO | SD_IOMUX)

#define SDIO_SLOTNO                    0  /* Only one slot */
#define SDIO_MINOR                     0

/* SD card bringup does not work if performed on the IDLE thread because it
 * will cause waiting.  Use either:
 *
 *  CONFIG_BOARDCTL=y, OR
 *  CONFIG_BOARD_INITIALIZE=y && CONFIG_BOARD_INITTHREAD=y
 */

#if defined(CONFIG_BOARD_INITIALIZE) && !defined(CONFIG_BOARDCTL) && \
   !defined(CONFIG_BOARD_INITTHREAD)
#  warning SDIO initialization cannot be perfomed on the IDLE thread
#endif

/* High-resolution timer ****************************************************************************/

#define HRT_TIMER               1  /* use GPT1 for the HRT */
#define HRT_TIMER_CHANNEL       1  /* use capture/compare channel 1 */

/* Power supply monitoring **************************************************************************/

/* USB OTG1 (J9) VBUS is detected in USB_ANALOG_USB1_VBUS_DETECT_STAT.
 *
 * By Providing BOARD_ADC_USB_CONNECTED (using the px4_arch abstraction)
 * this board support the ADC system_power interface, and therefore
 * provides the true logic GPIO BOARD_ADC_xxxx macros.
 */

#define BOARD_NUMBER_BRICKS     1
#define BOARD_ADC_BRICK_VALID   1
#define BOARD_ADC_USB_CONNECTED (board_read_VBUS_state() == 0)
#define BOARD_ADC_SERVO_VALID   1

/* The EVK has no PWM outputs, buzzer, safety switch or onboard sensors. */

#define BOARD_HAS_NO_CAPTURE

/* This board provides a DMA pool and APIs */

#define BOARD_DMA_ALLOC_POOL_SIZE 5120

#define BOARD_HAS_ISP_BOOTLOADER 1

#define BOARD_ENABLE_CONSOLE_BUFFER

/* Flash instance used by the ROM API: FlexSPI2, the on-chip 4 MB flash */

#define NOR_INSTANCE      1

#if !defined(BOOTLOADER)
#  define PX4_GPIO_INIT_LIST { \
		PX4_ADC_GPIO,                     \
		GPIO_SD_PWREN,                    \
		GPIO_SD_VSELECT,                  \
		PIN_USDHC1_CD_GPIO,               \
	}
#endif

__BEGIN_DECLS

/****************************************************************************************************
 * Public Types
 ****************************************************************************************************/

/****************************************************************************************************
 * Public data
 ****************************************************************************************************/

#ifndef __ASSEMBLY__

/****************************************************************************************************
 * Public Functions
 ****************************************************************************************************/

/****************************************************************************
 * Name: imxrt_evk_usdhc_initialize
 *
 * Description:
 *   Power the microSD slot and bind USDHC1 to the MMC/SD block driver
 *
 ****************************************************************************/

int imxrt_evk_usdhc_initialize(void);

/************************************************************************************
 * Name: imxrt_usb_initialize
 *
 * Description:
 *   Called to configure USB.
 *
 ************************************************************************************/

extern int imxrt_usb_initialize(void);

/************************************************************************************
 * Name: board_read_VBUS_state
 *
 * Description:
 *   Returns 0 if USB VBUS is present.
 *
 ************************************************************************************/

int board_read_VBUS_state(void);

#include <px4_platform_common/board_common.h>

void imxrt_flash_romapi_initialize(void);

#endif /* __ASSEMBLY__ */

__END_DECLS
