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
 * @file hw_config.h
 *
 * PX4 bootloader configuration for the NXP MIMXRT1064-EVK.
 *
 * See boards/nxp/mr-tropic/src/hw_config.h for a description of every
 * constant. Tools locate PX4 bootloaders by the "PX4 BL " prefix of the USB
 * product string, which the bootloader defconfig provides.
 */

#pragma once

/* Boot device selection list*/
#define USB0_DEV       0x01
#define SERIAL0_DEV    0x02
#define SERIAL1_DEV    0x04

/* The bootloader occupies the first 128 KB of the on-chip 4 MB flash
 * (FlexSPI2 at 0x70000000); the application follows it. The application
 * image starts with an 8 KB FlexSPI boot header, so its vector table sits
 * at APP_LOAD_ADDRESS + APP_VECTOR_OFFSET.
 */

#define APP_LOAD_ADDRESS               0x70020000
#define APP_VECTOR_OFFSET              0x2000
#define BOOTLOADER_DELAY               5000
#define INTERFACE_USB                  1
#define INTERFACE_USB_CONFIG           "/dev/ttyACM0"

/* The telemetry port LPUART1 is the only UART in the bootloader build, so
 * it is /dev/ttyS0 there. On the EVK it is the OpenSDA virtual COM port.
 */

#define INTERFACE_USART                1
#define INTERFACE_USART_CONFIG         "/dev/ttyS0,115200"
#define BOARD_TYPE                     38

/* 1024 sectors of 4 KB. BOARD_FLASH_SECTORS is the zero based index of the
 * last sector the bootloader may erase; sectors below
 * BOARD_FIRST_FLASH_SECTOR_TO_ERASE (the 128 KB bootloader) are never erased.
 */

#define BOARD_FLASH_SECTORS            1023
#define BOARD_FIRST_FLASH_SECTOR_TO_ERASE 32
#define BOARD_FLASH_SIZE               (1024 * 4096)

#define OSC_FREQ                       24

/* The EVK has a single user LED (D18, active low). It blinks while the
 * bootloader waits for an upload.
 */

#define BOARD_PIN_LED_BOOTLOADER       GPIO_nLED_USER
#define BOARD_LED_ON                   0
#define BOARD_LED_OFF                  1

#define SERIAL_BREAK_DETECT_DISABLED   1

#if !defined(ARCH_SN_MAX_LENGTH)
# define ARCH_SN_MAX_LENGTH 12
#endif

#if !defined(APP_RESERVATION_SIZE)
#  define APP_RESERVATION_SIZE 0
#endif

#if !defined(BOARD_FIRST_FLASH_SECTOR_TO_ERASE)
#  define BOARD_FIRST_FLASH_SECTOR_TO_ERASE 1
#endif

#if !defined(USB_DATA_ALIGN)
# define USB_DATA_ALIGN
#endif

#ifndef BOOT_DEVICES_SELECTION
#  define BOOT_DEVICES_SELECTION USB0_DEV|SERIAL0_DEV|SERIAL1_DEV
#endif

#ifndef BOOT_DEVICES_FILTER_ONUSB
#  define BOOT_DEVICES_FILTER_ONUSB USB0_DEV|SERIAL0_DEV|SERIAL1_DEV
#endif
