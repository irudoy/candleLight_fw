/*
 * The MIT License (MIT)
 *
 * Copyright (c) 2016 Hubert Denkmair
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 *
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>

#include "board.h"
#include "can.h"
#include "can_common.h"
#include "config.h"
#include "device.h"
#include "dfu.h"
#include "gpio.h"
#include "led.h"
#include "timer.h"
#include "usbd_conf.h"
#include "usbd_core.h"
#include "usbd_def.h"
#include "usbd_desc.h"
#include "usbd_gs_can.h"

void initialise_monitor_handles(void);

static USBD_GS_CAN_HandleTypeDef hGS_CAN;
static USBD_HandleTypeDef hUSB;

static void watchdog_init(void)
{
#if defined(STM32F0) && !defined(CONFIG_SEMIHOSTING)
	RCC->CSR |= RCC_CSR_LSION;
	uint32_t start = timer_get();
	while ((RCC->CSR & RCC_CSR_LSIRDY) == 0U) {
		if ((uint32_t)(timer_get() - start) >= 5000U) {
			break;
		}
	}
	/* ~2..3 s timeout across STM32F0 LSI range (30..60 kHz): prescaler /64, reload 1875. */
	IWDG->KR = 0x0000CCCCU;
	IWDG->KR = 0x00005555U;
	IWDG->PR = 0x00000004U;
	IWDG->RLR = 1875U;
	start = timer_get();
	while ((IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) != 0U) {
		if ((uint32_t)(timer_get() - start) >= 5000U) {
			break;
		}
	}
	IWDG->KR = 0x0000AAAAU;
#endif
}

static inline void watchdog_reload(void)
{
#if defined(STM32F0) && !defined(CONFIG_SEMIHOSTING)
	IWDG->KR = 0x0000AAAAU;
#endif
}

int main(void)
{
	if (IS_ENABLED(CONFIG_SEMIHOSTING))
		initialise_monitor_handles();

	HAL_Init();
	device_sysclock_config();

	gpio_init();
	timer_init();

	INIT_LIST_HEAD(&hGS_CAN.list_frame_pool);
	INIT_LIST_HEAD(&hGS_CAN.list_to_host);

	for (unsigned i = 0; i < ARRAY_SIZE(hGS_CAN.msgbuf); i++) {
		list_add_tail(&hGS_CAN.msgbuf[i].list, &hGS_CAN.list_frame_pool);
	}

	for (unsigned int i = 0; i < ARRAY_SIZE(hGS_CAN.channels); i++) {
		const struct board_channel_config *channel_config = &config.channel[i];
		can_data_t *channel = &hGS_CAN.channels[i];

		can_channel_set_nr(channel, i);

		INIT_LIST_HEAD(&channel->list_from_host);

		led_init(&channel->leds,
				 LEDRX_GPIO_Port, LEDRX_Pin, LEDRX_Active_High,
				 LEDTX_GPIO_Port, LEDTX_Pin, LEDTX_Active_High);

		can_init(channel, channel_config);
		can_disable(&hGS_CAN, channel);
	}

	/* nice wake-up pattern before exposing USB so SET_CONFIGURATION never races HAL_Delay() */
	for (uint8_t j = 0; j < 10; j++) {
		HAL_GPIO_TogglePin(LEDRX_GPIO_Port, LEDRX_Pin);
		HAL_Delay(50);
		HAL_GPIO_TogglePin(LEDTX_GPIO_Port, LEDTX_Pin);
	}

	USBD_Init(&hUSB, (USBD_DescriptorsTypeDef *)&FS_Desc, DEVICE_FS);
	USBD_RegisterClass(&hUSB, &USBD_GS_CAN);
	USBD_GS_CAN_Init(&hGS_CAN, &hUSB);
	USBD_Start(&hUSB);

	watchdog_init();

	while (1) {
		watchdog_reload();
#ifdef CONFIG_ISOTP
		if (hGS_CAN.isotp.enabled) {
			gs_isotp_poll(&hGS_CAN, &hUSB);
			for (unsigned int i = 0; i < ARRAY_SIZE(hGS_CAN.channels); i++) {
				led_update(&hGS_CAN.channels[i].leds);
			}
			if (USBD_GS_CAN_DfuDetachRequested(&hUSB)) {
				dfu_run_bootloader();
			}
			continue;
		}
#endif
		for (unsigned int i = 0; i < ARRAY_SIZE(hGS_CAN.channels); i++) {
			can_data_t *channel = &hGS_CAN.channels[i];

			CAN_SendFrame(&hGS_CAN, channel);
		}

		USBD_GS_CAN_ReceiveFromHost(&hUSB);
		USBD_GS_CAN_SendToHost(&hUSB);

		for (unsigned int i = 0; i < ARRAY_SIZE(hGS_CAN.channels); i++) {
			can_data_t *channel = &hGS_CAN.channels[i];

			CAN_ReceiveFrame(&hGS_CAN, channel);
			CAN_HandleError(&hGS_CAN, channel);

			led_update(&channel->leds);
		}

		if (USBD_GS_CAN_DfuDetachRequested(&hUSB)) {
			dfu_run_bootloader();
		}
	}
}
