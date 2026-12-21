/*
 * The MIT License (MIT)
 *
 * Copyright (c) 2026 Marc Kleine-Budde <kernel@pengutronix.de>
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

#include <stdlib.h>
#include <string.h>

#include "can.h"
#include "can_common.h"
#include "compiler.h"
#include "config.h"
#include "dfu.h"
#include "gpio.h"
#include "gs_usb.h"
#include "host_frame.h"
#include "led.h"
#include "timer.h"
#include "usbd_core.h"
#include "usbd_ctlreq.h"
#include "usbd_def.h"
#include "usbd_desc.h"
#include "usbd_dfu.h"
#include "usbd_gs_can.h"
#include "usbd_ioreq.h"
#include "util.h"

static volatile bool is_usb_suspend_cb;

/* Configuration Descriptor */
static const uint8_t USBD_GS_CAN_CfgDesc[USB_CAN_CONFIG_DESC_SIZ] =
{
	/*---------------------------------------------------------------------------*/
	/* Configuration Descriptor */
	0x09,                             /* bLength */
	USB_DESC_TYPE_CONFIGURATION,      /* bDescriptorType */
	USB_CAN_CONFIG_DESC_SIZ,          /* wTotalLength */
	0x00,
	0x02,                             /* bNumInterfaces */
	0x01,                             /* bConfigurationValue */
	USBD_IDX_CONFIG_STR,              /* iConfiguration */
	0x80,                             /* bmAttributes */
	0x4B,                             /* MaxPower 150 mA */
	/*---------------------------------------------------------------------------*/

	/*---------------------------------------------------------------------------*/
	/* GS_USB Interface Descriptor */
	0x09,                             /* bLength */
	USB_DESC_TYPE_INTERFACE,          /* bDescriptorType */
	0x00,                             /* bInterfaceNumber */
	0x00,                             /* bAlternateSetting */
	0x02,                             /* bNumEndpoints */
	0xFF,                             /* bInterfaceClass: Vendor Specific*/
	0xFF,                             /* bInterfaceSubClass: Vendor Specific */
	0xFF,                             /* bInterfaceProtocol: Vendor Specific */
	0x00,                             /* iInterface */
	/*---------------------------------------------------------------------------*/

	/*---------------------------------------------------------------------------*/
	/* EP1 descriptor */
	0x07,                             /* bLength */
	USB_DESC_TYPE_ENDPOINT,           /* bDescriptorType */
	GSUSB_ENDPOINT_IN,                /* bEndpointAddress */
	0x02,                             /* bmAttributes: bulk */
	LOBYTE(CAN_DATA_MAX_PACKET_SIZE), /* wMaxPacketSize */
	HIBYTE(CAN_DATA_MAX_PACKET_SIZE),
	0x00,                             /* bInterval: */
	/*---------------------------------------------------------------------------*/

	/*---------------------------------------------------------------------------*/
	/* EP2 descriptor */
	0x07,                             /* bLength */
	USB_DESC_TYPE_ENDPOINT,           /* bDescriptorType */
	GSUSB_ENDPOINT_OUT,               /* bEndpointAddress */
	0x02,                             /* bmAttributes: bulk */
	LOBYTE(CAN_DATA_MAX_PACKET_SIZE), /* wMaxPacketSize */
	HIBYTE(CAN_DATA_MAX_PACKET_SIZE),
	0x00,                             /* bInterval: */
	/*---------------------------------------------------------------------------*/

	/*---------------------------------------------------------------------------*/
	/* DFU Interface Descriptor */
	/*---------------------------------------------------------------------------*/
	0x09,                             /* bLength */
	USB_DESC_TYPE_INTERFACE,          /* bDescriptorType */
	DFU_INTERFACE_NUM,                /* bInterfaceNumber */
	0x00,                             /* bAlternateSetting */
	0x00,                             /* bNumEndpoints */
	0xFE,                             /* bInterfaceClass: Vendor Specific*/
	0x01,                             /* bInterfaceSubClass */
	0x01,                             /* bInterfaceProtocol : Runtime mode */
	DFU_INTERFACE_STR_INDEX,          /* iInterface */

	/*---------------------------------------------------------------------------*/
	/* Run-Time DFU Functional Descriptor */
	/*---------------------------------------------------------------------------*/
	0x09,                             /* bLength */
	0x21,                             /* bDescriptorType: DFU FUNCTIONAL */
	0x0B,                             /* bmAttributes: detach, upload, download */
	0xFF, 0x00,                       /* wDetachTimeOut */
	0x00, 0x08,                       /* wTransferSize */
	0x1a, 0x01,                       /* bcdDFUVersion: 1.1a */

};

/* Microsoft OS String Descriptor */
static const uint8_t USBD_GS_CAN_WINUSB_STR[] =
{
	0x12,                    /* length */
	0x03,                    /* descriptor type == string */
	0x4D, 0x00, 0x53, 0x00,  /* signature: "MSFT100" */
	0x46, 0x00, 0x54, 0x00,
	0x31, 0x00, 0x30, 0x00,
	0x30, 0x00,
	USBD_GS_CAN_VENDOR_CODE, /* vendor code */
	0x00                     /* padding */
};

/* Microsoft Compatible ID Feature Descriptor */
static const uint8_t USBD_MS_COMP_ID_FEATURE_DESC[] = {
	0x40, 0x00, 0x00, 0x00, /* length */
	0x00, 0x01,             /* version 1.0 */
	0x04, 0x00,             /* descr index (0x0004) */
	0x02,                   /* number of sections */
	0x00, 0x00, 0x00, 0x00, /* reserved */
	0x00, 0x00, 0x00,
	0x00,                   /* interface number */
	0x01,                   /* reserved */
	0x57, 0x49, 0x4E, 0x55, /* compatible ID ("WINUSB\0\0") */
	0x53, 0x42, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, /* sub-compatible ID */
	0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, /* reserved */
	0x00, 0x00,
	0x01,                   /* interface number */
	0x01,                   /* reserved */
	0x57, 0x49, 0x4E, 0x55, /* compatible ID ("WINUSB\0\0") */
	0x53, 0x42, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, /* sub-compatible ID */
	0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, /* reserved */
	0x00, 0x00
};

/* Microsoft Extended Properties Feature Descriptor */
static const uint8_t USBD_MS_EXT_PROP_FEATURE_DESC[] = {
	0x92, 0x00, 0x00, 0x00, /* length */
	0x00, 0x01,             /* version 1.0 */
	0x05, 0x00,             /* descr index (0x0005) */
	0x01, 0x00,             /* number of sections */
	0x88, 0x00, 0x00, 0x00, /* property section size */
	0x07, 0x00, 0x00, 0x00, /* property data type 7: Unicode REG_MULTI_SZ */
	0x2a, 0x00,             /* property name length */

	0x44, 0x00, 0x65, 0x00, /* property name "DeviceInterfaceGUIDs" */
	0x76, 0x00, 0x69, 0x00,
	0x63, 0x00, 0x65, 0x00,
	0x49, 0x00, 0x6e, 0x00,
	0x74, 0x00, 0x65, 0x00,
	0x72, 0x00, 0x66, 0x00,
	0x61, 0x00, 0x63, 0x00,
	0x65, 0x00, 0x47, 0x00,
	0x55, 0x00, 0x49, 0x00,
	0x44, 0x00, 0x73, 0x00,
	0x00, 0x00,

	0x50, 0x00, 0x00, 0x00, /* property data length */

	0x7b, 0x00, 0x63, 0x00, /* property name: "{c15b4308-04d3-11e6-b3ea-6057189e6443}\0\0" */
	0x31, 0x00, 0x35, 0x00,
	0x62, 0x00, 0x34, 0x00,
	0x33, 0x00, 0x30, 0x00,
	0x38, 0x00, 0x2d, 0x00,
	0x30, 0x00, 0x34, 0x00,
	0x64, 0x00, 0x33, 0x00,
	0x2d, 0x00, 0x31, 0x00,
	0x31, 0x00, 0x65, 0x00,
	0x36, 0x00, 0x2d, 0x00,
	0x62, 0x00, 0x33, 0x00,
	0x65, 0x00, 0x61, 0x00,
	0x2d, 0x00, 0x36, 0x00,
	0x30, 0x00, 0x35, 0x00,
	0x37, 0x00, 0x31, 0x00,
	0x38, 0x00, 0x39, 0x00,
	0x65, 0x00, 0x36, 0x00,
	0x34, 0x00, 0x34, 0x00,
	0x33, 0x00, 0x7d, 0x00,
	0x00, 0x00, 0x00, 0x00
};

// device info
static const struct gs_device_config USBD_GS_CAN_dconf = {
	.icount = NUM_CAN_CHANNEL - 1,
	.sw_version = 2,
	.hw_version = 1,
};

void usbd_gs_can_purge_from_host_list_by_channel(USBD_GS_CAN_HandleTypeDef *hcan,
												 struct can_channel *channel)
{
	list_splice_tail_init_locked(&channel->list_from_host, &hcan->list_frame_pool);
}

void usbd_gs_can_purge_to_host_list_by_channel(USBD_GS_CAN_HandleTypeDef *hcan,
											   const struct can_channel *channel)
{
	/*
	 * If we only have one channel, all object of hcan->list_to_host belong to this one channel.
	 * Move the complete list to the frame pool.
	 */
	if (NUM_CAN_CHANNEL == 1) {
		list_splice_tail_init_locked(&hcan->list_to_host, &hcan->list_frame_pool);

		return;
	}

	/*
	 * For more than one channel, iterate over each object in hcan->list_to_host.
	 */
	struct gs_host_frame_object *iter, *next;
	const uint8_t channel_nr = can_channel_get_nr(channel);
	const bool was_irq_enabled = disable_irq();

	list_for_each_entry_safe(iter, next, &hcan->list_to_host, list) {
		if (gs_host_frame_object_get_channel_nr(iter) == channel_nr) {
			list_move_tail(&iter->list, &hcan->list_frame_pool);
		}
	}

	restore_irq(was_irq_enabled);
}

static void usbd_gs_can_cancel_tx_locked(USBD_GS_CAN_HandleTypeDef *hcan, USBD_HandleTypeDef *pdev)
{
	if (pdev && pdev->pData) {
		PCD_HandleTypeDef *hpcd = (PCD_HandleTypeDef *)pdev->pData;
		uint8_t ep_idx = GSUSB_ENDPOINT_IN & 0x7FU;

		hpcd->IN_ep[ep_idx].xfer_len = 0U;
		hpcd->IN_ep[ep_idx].xfer_count = 0U;
#if defined(USB) || defined(USB_DRD_FS)
		PCD_SET_EP_TX_STATUS(hpcd->Instance, ep_idx, USB_EP_TX_NAK);
		if (PCD_GET_EP_TX_STATUS(hpcd->Instance, ep_idx) != USB_EP_TX_NAK) {
			PCD_SET_EP_TX_STATUS(hpcd->Instance, ep_idx, USB_EP_TX_NAK);
		}
		PCD_CLEAR_TX_EP_CTR(hpcd->Instance, ep_idx);
#else
		USBD_LL_FlushEP(pdev, GSUSB_ENDPOINT_IN);
#endif
	}

	if (hcan->to_host_buf) {
		list_add_tail(&hcan->to_host_buf->list, &hcan->list_frame_pool);
		hcan->to_host_buf = NULL;
	}
	hcan->tx_in_busy = false;
}

static void usbd_gs_can_cancel_rx_locked(USBD_GS_CAN_HandleTypeDef *hcan, USBD_HandleTypeDef *pdev)
{
	if (pdev && pdev->pData) {
		PCD_HandleTypeDef *hpcd = (PCD_HandleTypeDef *)pdev->pData;
		uint8_t ep_idx = GSUSB_ENDPOINT_OUT & 0x7FU;

		hpcd->OUT_ep[ep_idx].xfer_len = 0U;
		hpcd->OUT_ep[ep_idx].xfer_count = 0U;
#if defined(USB) || defined(USB_DRD_FS)
		PCD_SET_EP_RX_STATUS(hpcd->Instance, ep_idx, USB_EP_RX_NAK);
		if (PCD_GET_EP_RX_STATUS(hpcd->Instance, ep_idx) != USB_EP_RX_NAK) {
			PCD_SET_EP_RX_STATUS(hpcd->Instance, ep_idx, USB_EP_RX_NAK);
		}
		PCD_CLEAR_RX_EP_CTR(hpcd->Instance, ep_idx);
#endif
	}
	hcan->rx_ep_armed = false;
}

static bool usbd_gs_can_any_channel_enabled(const USBD_GS_CAN_HandleTypeDef *hcan)
{
	for (unsigned int i = 0; i < ARRAY_SIZE(hcan->channels); i++) {
		if (can_is_enabled(&hcan->channels[i])) {
			return true;
		}
	}
	return false;
}

struct gs_host_frame_object *usbd_gs_can_recycle_to_host_locked(USBD_GS_CAN_HandleTypeDef *hcan,
																bool allow_echo)
{
	struct gs_host_frame_object *iter;
	unsigned int total = 0U;

	/* Prefer dropping the oldest queued CAN RX/error frame so TX echo tracking stays intact. */
	list_for_each_entry(iter, &hcan->list_to_host, list) {
		if (iter->frame.echo_id == GS_HOST_FRAME_ECHO_ID_RX) {
			list_del(&iter->list);
			return iter;
		}
		total++;
	}

	/* If only TX echoes are queued and the host has stopped draining EP1 IN
	 * (Linux gs_usb keeps at most 10 echoes in flight), recycle the oldest echo
	 * so Bulk OUT can never deadlock against an unread Bulk IN endpoint.
	 */
	if (allow_echo && total >= 32U) {
		iter = list_first_entry_or_null(&hcan->list_to_host,
										struct gs_host_frame_object,
										list);
		if (iter) {
			list_del(&iter->list);
			return iter;
		}
	}

	return NULL;
}

/*
 * It's unclear from the documentation, but it appears that the USB library is
 * not safely reentrant. It attempts to signal errors via return values if it is
 * reentered, but that code is not interrupt-safe and the error values are
 * silently ignored within the library in several cases. We'll just disable
 * interrupts at all entry points to be safe. Note that the callbacks are all
 * called from within the library itself, either within the interrupt handler or
 * within other calls, which means the USB interrupt is already disabled and we
 * don't have any other interrupts to worry about.
 */
static inline uint8_t USBD_GS_CAN_PrepareReceive(USBD_HandleTypeDef *pdev)
{
	USBD_GS_CAN_HandleTypeDef *hcan = pdev->pClassData;
	if (!hcan->from_host_buf[0]) {
		hcan->rx_ep_armed = false;
		return USBD_BUSY;
	}
	struct gs_host_frame *frame = &hcan->from_host_buf[0]->frame;
	uint16_t size;

	if (IS_ENABLED(CONFIG_CANFD)) {
		size = struct_size(frame, canfd_ts, 1);
	} else {
		size = struct_size(frame, classic_can_ts, 1);
	}

	hcan->rx_ep_armed = true;
	return USBD_LL_PrepareReceive(pdev, GSUSB_ENDPOINT_OUT, (uint8_t *)frame, size);
}

static uint8_t USBD_GS_CAN_Start(USBD_HandleTypeDef *pdev, uint8_t __maybe_unused cfgidx)
{
	USBD_GS_CAN_HandleTypeDef *hcan = pdev->pClassData;

	assert_basic(hcan);
	hcan->rx_ep_armed = false;
	USBD_LL_OpenEP(pdev, GSUSB_ENDPOINT_IN,	 USBD_EP_TYPE_BULK, CAN_DATA_MAX_PACKET_SIZE);
	pdev->ep_in[GSUSB_ENDPOINT_IN & 0xFU].is_used = 1U;
	USBD_LL_OpenEP(pdev, GSUSB_ENDPOINT_OUT, USBD_EP_TYPE_BULK, CAN_DATA_MAX_PACKET_SIZE);
	pdev->ep_out[GSUSB_ENDPOINT_OUT & 0xFU].is_used = 1U;
	/* Always prefill from_host_buf[] before arming EP2 OUT so SET_CONFIGURATION
	 * during startup or right after USB Reset can never prepare a NULL buffer.
	 */
	usbd_gs_can_rearm_rx(pdev);

	return USBD_OK;
}

static uint8_t USBD_GS_CAN_DeInit(USBD_HandleTypeDef *pdev, uint8_t __maybe_unused cfgidx)
{
	USBD_GS_CAN_HandleTypeDef *hcan = pdev->pClassData;

#ifdef CONFIG_ISOTP
	gs_isotp_disable(hcan, NULL, NULL);
#endif
	for (unsigned int i = 0; i < ARRAY_SIZE(hcan->channels); i++) {
		can_disable(hcan, &hcan->channels[i]);
	}

	bool was_irq_enabled = disable_irq();
	usbd_gs_can_cancel_tx_locked(hcan, pdev);
	usbd_gs_can_cancel_rx_locked(hcan, pdev);
	for (unsigned int i = 0; i < ARRAY_SIZE(hcan->from_host_buf); i++) {
		if (hcan->from_host_buf[i]) {
			list_add_tail(&hcan->from_host_buf[i]->list, &hcan->list_frame_pool);
			hcan->from_host_buf[i] = NULL;
		}
	}
	is_usb_suspend_cb = false;
	restore_irq(was_irq_enabled);

	USBD_LL_CloseEP(pdev, GSUSB_ENDPOINT_IN);
	pdev->ep_in[GSUSB_ENDPOINT_IN & 0xFU].is_used = 0U;
	USBD_LL_CloseEP(pdev, GSUSB_ENDPOINT_OUT);
	pdev->ep_out[GSUSB_ENDPOINT_OUT & 0xFU].is_used = 0U;

	return USBD_OK;
}

static uint8_t USBD_GS_CAN_DFU_Request(USBD_HandleTypeDef *pdev, USBD_SetupReqTypedef *req)
{
	USBD_GS_CAN_HandleTypeDef *hcan = pdev->pClassData;
	union ep0 *ep0 = &hcan->ep0;

	switch (req->bRequest) {
		case USB_DFU_REQ_DETACH:
			hcan->dfu_detach_requested = true;
			break;
		case USB_DFU_REQ_GETSTATUS: {
			struct dfu_status *status = &ep0->dfu_status;

			status->status = ERR_OK;
			status->poll_timeout[0] = 0x0;
			status->poll_timeout[1] = 0x0;
			status->poll_timeout[2] = 0x0;
			status->state = APP_IDLE;
			status->stringidx = 0xff; // status string descriptor index

			USBD_CtlSendData(pdev, ep0->buf, sizeof(ep0->dfu_status));
			break;
		}
		default:
			USBD_CtlError(pdev, req);
	}

	return USBD_OK;
}

static can_data_t *USBD_GS_CAN_GetChannel(USBD_GS_CAN_HandleTypeDef *hcan,
										  const uint16_t ch)
{
	if (ch < ARRAY_SIZE(hcan->channels)) {
		return &hcan->channels[ch];
	}

	return NULL;
}

static uint8_t USBD_GS_CAN_Config_Request(USBD_HandleTypeDef *pdev, USBD_SetupReqTypedef *req)
{
	USBD_GS_CAN_HandleTypeDef *hcan = pdev->pClassData;
	union ep0 *ep0 = &hcan->ep0;
	can_data_t *channel = NULL;
	const void *src = NULL;
	size_t len;

	/*
	 * For all "per device" USB control messages
	 * (GS_USB_BREQ_HOST_FORMAT and GS_USB_BREQ_DEVICE_CONFIG) the
	 * Linux gs_usb driver uses a req->wValue = 1.
	 *
	 * All other control messages are "per channel" and specify the
	 * channel number in req->wValue. So check req->wValue for valid
	 * CAN channel.
	 *
	 */
	if (!(req->bRequest == GS_USB_BREQ_HOST_FORMAT ||
		  req->bRequest == GS_USB_BREQ_DEVICE_CONFIG
#ifdef CONFIG_ISOTP
		  || req->bRequest == GS_USB_BREQ_ISOTP_INFO
#endif
		  )) {
		channel = USBD_GS_CAN_GetChannel(hcan, req->wValue);
		if (!channel) {
			goto out_fail;
		}
	}

	if (!IS_ENABLED(CONFIG_CANFD)) {
		switch (req->bRequest) {
			case GS_USB_BREQ_DATA_BITTIMING:
			case GS_USB_BREQ_BT_CONST_EXT:
			case GS_USB_BREQ_GET_TDC_CONST:
			case GS_USB_BREQ_SET_TDC:
			case GS_USB_BREQ_GET_TDC:
				goto out_fail;
		}
	}

	if (!IS_ENABLED(CONFIG_TERMINATION)) {
		switch (req->bRequest) {
			case GS_USB_BREQ_SET_TERMINATION:
			case GS_USB_BREQ_GET_TERMINATION:
				goto out_fail;
		}
	}

	if (!IS_ENABLED(CONFIG_CAN_FILTER)) {
		switch (req->bRequest) {
			case GS_USB_BREQ_SET_FILTER:
			case GS_USB_BREQ_GET_FILTER:
				goto out_fail;
		}
	}

	switch (req->bRequest) {
		// Host -> Device
		case GS_USB_BREQ_HOST_FORMAT:
			len = sizeof(ep0->config);
			break;
		case GS_USB_BREQ_BITTIMING:
			len = sizeof(ep0->bittiming);
			break;
		case GS_USB_BREQ_MODE:
			len = sizeof(ep0->mode);
			break;
		case GS_USB_BREQ_BT_CONST:
			src = &CAN_btconst;
			len = sizeof(CAN_btconst);
			break;
		case GS_USB_BREQ_DEVICE_CONFIG:
			src = &USBD_GS_CAN_dconf;
			len = sizeof(USBD_GS_CAN_dconf);
			break;
		case GS_USB_BREQ_TIMESTAMP:
			src = &hcan->sof_timestamp_us;
			len = sizeof(hcan->sof_timestamp_us);
			break;
		case GS_USB_BREQ_IDENTIFY:
			len = sizeof(ep0->identify_mode);
			break;
		case GS_USB_BREQ_DATA_BITTIMING:
			len = sizeof(ep0->bittiming);
			break;
		case GS_USB_BREQ_BT_CONST_EXT:
			src = &CAN_btconst_ext;
			len = sizeof(CAN_btconst_ext);
			break;
		case GS_USB_BREQ_SET_TERMINATION:
			len = sizeof(ep0->term_state);
			break;
		case GS_USB_BREQ_GET_TERMINATION:
			ep0->term_state.state = get_term(channel);
			src = &ep0->term_state;
			len = sizeof(ep0->term_state);
			break;
		case GS_USB_BREQ_GET_STATE:
			can_get_device_state(channel, &ep0->state);
			src = &ep0->state;
			len = sizeof(ep0->state);
			break;
		case GS_USB_BREQ_SET_FILTER:
			len = sizeof(ep0->filter);
			break;
		case GS_USB_BREQ_GET_FILTER:
			src = &CAN_filter_info;
			len = sizeof(CAN_filter_info);
			break;
		case GS_USB_BREQ_GET_TDC_CONST:
			src = &CAN_tdc_const;
			len = sizeof(CAN_tdc_const);
			break;
		case GS_USB_BREQ_SET_TDC:
			len = sizeof(ep0->tdc);
			break;
		case GS_USB_BREQ_GET_TDC:
			can_get_device_tdc(channel, &ep0->tdc);
			src = &ep0->tdc;
			len = sizeof(ep0->tdc);
			break;
		case GS_USB_BREQ_BUS_OFF_RECOVERY:
			len = 0;
			break;
#ifdef CONFIG_ISOTP
		case GS_USB_BREQ_ISOTP_INFO:
			if ((req->bmRequest & 0x80U) == 0U) {
				goto out_fail;
			}
			gs_isotp_fill_info(&hcan->isotp, &ep0->isotp_info);
			src = &ep0->isotp_info;
			len = sizeof(ep0->isotp_info);
			break;
		case GS_USB_BREQ_ISOTP_CONFIG:
			if ((req->bmRequest & 0x80U) != 0U) {
				goto out_fail;
			}
			len = sizeof(ep0->isotp_config);
			break;
		case GS_USB_BREQ_ISOTP_RESET:
			if ((req->bmRequest & 0x80U) != 0U) {
				goto out_fail;
			}
			len = sizeof(ep0->isotp_reset);
			break;
#endif
		default:
			goto out_fail;
	}

	if (req->wLength < len) {
		goto out_fail;
	}

	switch (req->bRequest) {
		case GS_USB_BREQ_HOST_FORMAT:
		case GS_USB_BREQ_BITTIMING:
		case GS_USB_BREQ_MODE:
		case GS_USB_BREQ_IDENTIFY:
		case GS_USB_BREQ_DATA_BITTIMING:
		case GS_USB_BREQ_SET_TERMINATION:
		case GS_USB_BREQ_SET_FILTER:
		case GS_USB_BREQ_SET_TDC:
		case GS_USB_BREQ_BUS_OFF_RECOVERY:
#ifdef CONFIG_ISOTP
		case GS_USB_BREQ_ISOTP_CONFIG:
		case GS_USB_BREQ_ISOTP_RESET:
#endif
			if (req->wLength > sizeof(*ep0)) {
				goto out_fail;
			}

			hcan->last_setup_request = *req;
			USBD_CtlPrepareRx(pdev, hcan->ep0.buf, req->wLength);
			break;

		// Device -> Host
		case GS_USB_BREQ_BT_CONST:
		case GS_USB_BREQ_DEVICE_CONFIG:
		case GS_USB_BREQ_TIMESTAMP:
		case GS_USB_BREQ_BT_CONST_EXT:
		case GS_USB_BREQ_GET_TERMINATION:
		case GS_USB_BREQ_GET_STATE:
		case GS_USB_BREQ_GET_FILTER:
		case GS_USB_BREQ_GET_TDC_CONST:
		case GS_USB_BREQ_GET_TDC:
#ifdef CONFIG_ISOTP
		case GS_USB_BREQ_ISOTP_INFO:
#endif
			USBD_CtlSendData(pdev, (uint8_t *)src, len);
			break;
		default:
			goto out_fail;
	}

	return USBD_OK;

out_fail:
	USBD_CtlError(pdev, req);
	return USBD_FAIL;
}

static uint8_t USBD_GS_CAN_Vendor_Request(USBD_HandleTypeDef *pdev, USBD_SetupReqTypedef *req)
{
	uint8_t req_rcpt = req->bmRequest & 0x1F;
	uint8_t req_type = (req->bmRequest >> 5) & 0x03;

	if ((req_type == 0x01) &&   // class request
		(req_rcpt == 0x01) &&   // recipient: interface
		(req->wIndex == DFU_INTERFACE_NUM)) {
		return USBD_GS_CAN_DFU_Request(pdev, req);
	} else {
		return USBD_GS_CAN_Config_Request(pdev, req);
	}
}

static uint8_t USBD_GS_CAN_Setup(USBD_HandleTypeDef *pdev, USBD_SetupReqTypedef *req)
{
	static uint8_t ifalt = 0;

	is_usb_suspend_cb = false;

	switch (req->bmRequest & USB_REQ_TYPE_MASK) {
		case USB_REQ_TYPE_CLASS:
		case USB_REQ_TYPE_VENDOR:
			return USBD_GS_CAN_Vendor_Request(pdev, req);

		case USB_REQ_TYPE_STANDARD:
			switch (req->bRequest) {
				case USB_REQ_GET_INTERFACE:
					USBD_CtlSendData(pdev, &ifalt, 1);
					break;

				case USB_REQ_SET_INTERFACE:
					if (pdev->dev_state != USBD_STATE_CONFIGURED || req->wValue != 0U) {
						USBD_CtlError(pdev, req);
						return USBD_FAIL;
					}
					if (LOBYTE(req->wIndex) == 0U) {
						/* USB 2.0 section 9.4.10: reset interface endpoints and data toggles. */
						USBD_LL_ClearStallEP(pdev, GSUSB_ENDPOINT_IN);
						USBD_LL_ClearStallEP(pdev, GSUSB_ENDPOINT_OUT);
					}
					break;

				default:
					break;
			}
			break;
		default:
			break;
	}

	return USBD_OK;
}

static const led_seq_step_t led_identify_seq[] = {
	{ .state = 0x01, .time_in_10ms = 10 },
	{ .state = 0x02, .time_in_10ms = 10 },
	{ .state = 0x00, .time_in_10ms = 0 }
};

static uint8_t USBD_GS_CAN_EP0_RxReady(USBD_HandleTypeDef *pdev) {

	USBD_GS_CAN_HandleTypeDef *hcan = pdev->pClassData;
	can_data_t *channel = NULL;
	USBD_SetupReqTypedef *req = &hcan->last_setup_request;
	const union ep0 *ep0 = &hcan->ep0;

	/*
	 * The control messages GS_USB_BREQ_HOST_FORMAT and
	 * GS_USB_BREQ_DEVICE_CONFIG are per device, all others are per
	 * channel. The validity of req->wValue has been checked in
	 * USBD_GS_CAN_Config_Request() already.
	 */
	if (!(req->bRequest == GS_USB_BREQ_HOST_FORMAT ||
		  req->bRequest == GS_USB_BREQ_DEVICE_CONFIG))
		channel = USBD_GS_CAN_GetChannel(hcan, req->wValue);

	if (!IS_ENABLED(CONFIG_CANFD)) {
		switch (req->bRequest) {
			case GS_USB_BREQ_DATA_BITTIMING:
			case GS_USB_BREQ_SET_TDC:
				goto out_fail;
		}
	}

	if (!IS_ENABLED(CONFIG_TERMINATION)) {
		switch (req->bRequest) {
			case GS_USB_BREQ_SET_TERMINATION:
				goto out_fail;
		}
	}

	if (!IS_ENABLED(CONFIG_CAN_FILTER)) {
		switch (req->bRequest) {
			case GS_USB_BREQ_SET_FILTER:
				goto out_fail;
		}
	}

	switch (req->bRequest) {
		case GS_USB_BREQ_HOST_FORMAT:
			/*
			 * The firmware on the original USB2CAN by Geschwister Schneider
			 * Technologie Entwicklungs- und Vertriebs UG exchanges all data
			 * between the host and the device in host byte order. This is done
			 * with the struct gs_host_config::byte_order member, which is sent
			 * first to indicate the desired byte order.
			 *
			 * The widely used open source firmware candleLight doesn't support
			 * this feature and exchanges the data in little endian byte order.
			 */
			break;
		case GS_USB_BREQ_BITTIMING: {
			const struct gs_device_bittiming *timing = &ep0->bittiming;

			if (!can_check_bittiming_ok(&CAN_btconst.btc, timing))
				goto out_fail;

			can_set_bittiming(channel, timing);
			break;
		}
		case GS_USB_BREQ_MODE: {
			const struct gs_device_mode *mode = &ep0->mode;

#ifdef CONFIG_ISOTP
			gs_isotp_disable(hcan, pdev, channel);
#endif
			if (mode->mode == GS_CAN_MODE_RESET) {
				can_disable(hcan, channel);
				if (!usbd_gs_can_any_channel_enabled(hcan)) {
					bool was_irq_enabled = disable_irq();
					usbd_gs_can_cancel_tx_locked(hcan, pdev);
					restore_irq(was_irq_enabled);
				}
				usbd_gs_can_rearm_rx(pdev);
			} else if (mode->mode == GS_CAN_MODE_START) {
				if (!can_check_feature_ok(channel, mode->feature))
					goto out_fail;

				if (can_is_enabled(channel)) {
					usbd_gs_can_purge_from_host_list_by_channel(hcan, channel);
				}
				can_enable(channel, mode->feature);
				usbd_gs_can_rearm_rx(pdev);
			}
			break;
		}
		case GS_USB_BREQ_IDENTIFY: {
			const struct gs_identify_mode *imode = &ep0->identify_mode;

			if (imode->mode) {
				led_run_sequence(&channel->leds, led_identify_seq, -1);
			} else {
				led_set_mode(&channel->leds, can_is_enabled(channel) ?
							 LED_MODE_NORMAL : LED_MODE_OFF);
			}
			break;
		}
		case GS_USB_BREQ_DATA_BITTIMING: {
			const struct gs_device_bittiming *timing = &ep0->bittiming;

			if (!can_check_bittiming_ok(&CAN_btconst_ext.dbtc, timing))
				goto out_fail;

			can_set_data_bittiming(channel, timing);
			break;
		}
		case GS_USB_BREQ_SET_TERMINATION: {
			const struct gs_device_termination_state *term_state = &ep0->term_state;

			set_term(channel, term_state->state);
			break;
		}
		case GS_USB_BREQ_SET_FILTER: {
			const struct gs_device_filter *filter = &ep0->filter;

			if (!can_check_filter_ok(filter) || can_is_enabled(channel))
				goto out_fail;

			can_set_filter(channel, filter);
			break;
		}
		case GS_USB_BREQ_SET_TDC: {
			const struct gs_device_tdc *tdc = &ep0->tdc;

			if (can_is_enabled(channel) || !can_check_tdc_ok(&CAN_tdc_const, tdc))
				goto out_fail;

			can_set_tdc(channel, tdc);
			break;
		}
		case GS_USB_BREQ_BUS_OFF_RECOVERY:
			if (!can_is_enabled(channel) || !can_check_bus_off_recovery_ok(channel))
				goto out_fail;

			can_schedule_bus_off_recovery(channel, 0);
			break;

#ifdef CONFIG_ISOTP
		case GS_USB_BREQ_ISOTP_CONFIG:
			if (!gs_isotp_configure(hcan, pdev, channel, &ep0->isotp_config))
				goto out_fail;
			break;
		case GS_USB_BREQ_ISOTP_RESET:
			gs_isotp_request_reset(&hcan->isotp);
			break;
#endif

		default:
			break;
	}

	req->bRequest = 0xFF;
	return USBD_OK;

out_fail:
	req->bRequest = 0xFF;
	return USBD_FAIL;
}

static uint8_t USBD_GS_CAN_DataIn(USBD_HandleTypeDef *pdev, uint8_t __maybe_unused epnum)
{
	USBD_GS_CAN_HandleTypeDef *hcan = pdev->pClassData;

#ifdef CONFIG_ISOTP
	if (gs_isotp_usb_data_in(hcan, pdev)) {
		return USBD_OK;
	}
#endif

	bool was_irq_enabled = disable_irq();
	if (hcan->to_host_buf) {
		list_add_tail(&hcan->to_host_buf->list, &hcan->list_frame_pool);
		hcan->to_host_buf = NULL;
	}
	hcan->tx_in_busy = false;
	restore_irq(was_irq_enabled);

	return USBD_OK;
}

// Prefill the buffers from RX from host.
// Return true if all RX buffers are ready, false otherwise.
// Must be called with IRQ disabled.
static bool USBD_GS_Prefill_RX_Buffers(USBD_GS_CAN_HandleTypeDef *hcan)
{
	unsigned i;

	for (i = 0; i < ARRAY_SIZE(hcan->from_host_buf); ++i) {
		if (hcan->from_host_buf[i])
			continue;

		hcan->from_host_buf[i] = list_first_entry_or_null(&hcan->list_frame_pool,
														  struct gs_host_frame_object,
														  list);
		if (hcan->from_host_buf[i]) {
			list_del(&hcan->from_host_buf[i]->list);
		} else {
			hcan->from_host_buf[i] = usbd_gs_can_recycle_to_host_locked(hcan, true);
			if (!hcan->from_host_buf[i])
				return false;
		}
	}

	return true;
}

// Note that the return value is completely ignored by the stack.
static uint8_t USBD_GS_CAN_DataOut(USBD_HandleTypeDef *pdev, uint8_t epnum) {
	USBD_GS_CAN_HandleTypeDef *hcan = pdev->pClassData;
	can_data_t *channel;

#ifdef CONFIG_ISOTP
	if (gs_isotp_usb_data_out(hcan, pdev, epnum)) {
		return USBD_OK;
	}
#endif

	hcan->rx_ep_armed = false;

	if (!hcan->from_host_buf[0]) {
		return USBD_OK;
	}

	uint32_t rxlen = USBD_LL_GetRxDataSize(pdev, epnum);
	if (rxlen < (struct_size(&hcan->from_host_buf[0]->frame, classic_can, 1))) {
		// Invalid frame length, just ignore it and receive into the same buffer
		// again next time.
		goto out_prepare_receive;
	}

	channel = USBD_GS_CAN_GetChannel(hcan, hcan->from_host_buf[0]->frame.channel);
	if (!channel || !can_is_enabled(channel)) {
		goto out_prepare_receive;
	}

	if (IS_ENABLED(CONFIG_CANFD) &&
		hcan->from_host_buf[0]->frame.flags & GS_CAN_FLAG_FD &&
		rxlen < struct_size(&hcan->from_host_buf[0]->frame, canfd, 1)) {
		goto out_prepare_receive;
	}

	bool was_irq_enabled = disable_irq();
	// Enqueue the frame we just received.
	list_add_tail(&hcan->from_host_buf[0]->list, &channel->list_from_host);

	int last;
	for (last = 0; last < (int)ARRAY_SIZE(hcan->from_host_buf) - 1; ++last)
		hcan->from_host_buf[last] = hcan->from_host_buf[last + 1];
	hcan->from_host_buf[last] = NULL;

	bool rx_ready = USBD_GS_Prefill_RX_Buffers(hcan);
	if (rx_ready) {
		// All RX buffers are ready. Re-enable single-buffered EP2 OUT.
		USBD_GS_CAN_PrepareReceive(pdev);
	}
	restore_irq(was_irq_enabled);
	return USBD_OK;

out_prepare_receive:
	if (hcan->from_host_buf[0]) {
		USBD_GS_CAN_PrepareReceive(pdev);
	}

	return USBD_OK;
}

static uint8_t USBD_GS_CAN_SOF(struct _USBD_HandleTypeDef *pdev)
{
	USBD_GS_CAN_HandleTypeDef *hcan = pdev->pClassData;

	is_usb_suspend_cb = false;
	hcan->sof_timestamp_us = timer_get();

	return USBD_OK;
}

static uint8_t *USBD_GS_CAN_GetCfgDesc(uint16_t *len)
{
	/*
	 * The USB stack writes to the returned buffer, so it cannot live
	 * in ROM.
	 */
	*len = sizeof(USBD_GS_CAN_CfgDesc);
	memcpy(USBD_DescBuf, USBD_GS_CAN_CfgDesc, sizeof(USBD_GS_CAN_CfgDesc));
	BUILD_BUG_ON(sizeof(USBD_GS_CAN_CfgDesc) >= sizeof(USBD_DescBuf));

	return USBD_DescBuf;
}

uint8_t *USBD_GS_CAN_GetStrDesc(USBD_HandleTypeDef *pdev, uint8_t index, uint16_t *length)
{
	switch (index) {
		case DFU_INTERFACE_STR_INDEX:
			USBD_GetString((uint8_t *)DFU_INTERFACE_STRING_FS, USBD_DescBuf, length);
			return USBD_DescBuf;
		case 0xEE:
			*length = sizeof(USBD_GS_CAN_WINUSB_STR);
			memcpy(USBD_DescBuf, USBD_GS_CAN_WINUSB_STR, sizeof(USBD_GS_CAN_WINUSB_STR));
			BUILD_BUG_ON(sizeof(USBD_GS_CAN_WINUSB_STR) >= sizeof(USBD_DescBuf));
			return USBD_DescBuf;
		default:
			*length = 0;
			USBD_CtlError(pdev, 0);
			return 0;
	}
}

/* CAN interface class callbacks structure */
USBD_ClassTypeDef USBD_GS_CAN = {
	.Init = USBD_GS_CAN_Start,
	.DeInit = USBD_GS_CAN_DeInit,
	.Setup = USBD_GS_CAN_Setup,
	.EP0_RxReady = USBD_GS_CAN_EP0_RxReady,
	.DataIn = USBD_GS_CAN_DataIn,
	.DataOut = USBD_GS_CAN_DataOut,
	.SOF = USBD_GS_CAN_SOF,
	.GetHSConfigDescriptor = USBD_GS_CAN_GetCfgDesc,
	.GetFSConfigDescriptor = USBD_GS_CAN_GetCfgDesc,
	.GetOtherSpeedConfigDescriptor = USBD_GS_CAN_GetCfgDesc,
	.GetUsrStrDescriptor = USBD_GS_CAN_GetStrDesc,
};

uint8_t USBD_GS_CAN_Init(USBD_GS_CAN_HandleTypeDef *hcan, USBD_HandleTypeDef *pdev)
{
	pdev->pClassData = hcan;

	return USBD_OK;
}

bool USBD_GS_CAN_CustomDeviceRequest(USBD_HandleTypeDef *pdev, USBD_SetupReqTypedef *req)
{
	if (req->bRequest == USBD_GS_CAN_VENDOR_CODE) {
		switch (req->wIndex) {
			case 0x0004:
				memcpy(USBD_DescBuf, USBD_MS_COMP_ID_FEATURE_DESC, sizeof(USBD_MS_COMP_ID_FEATURE_DESC));
				BUILD_BUG_ON(sizeof(USBD_MS_COMP_ID_FEATURE_DESC) >= sizeof(USBD_DescBuf));
				USBD_CtlSendData(pdev, USBD_DescBuf, MIN(sizeof(USBD_MS_COMP_ID_FEATURE_DESC), req->wLength));
				return true;
			case 0x0005:
				if (req->wValue == 0) { // only return our GUID for interface #0
					memcpy(USBD_DescBuf, USBD_MS_EXT_PROP_FEATURE_DESC, sizeof(USBD_MS_EXT_PROP_FEATURE_DESC));
					BUILD_BUG_ON(sizeof(USBD_MS_EXT_PROP_FEATURE_DESC) >= sizeof(USBD_DescBuf));
					USBD_CtlSendData(pdev, USBD_DescBuf, MIN(sizeof(USBD_MS_EXT_PROP_FEATURE_DESC), req->wLength));
					return true;
				}
				break;
		}
	}

	return false;
}

bool USBD_GS_CAN_CustomInterfaceRequest(USBD_HandleTypeDef *pdev, USBD_SetupReqTypedef *req)
{
	return USBD_GS_CAN_CustomDeviceRequest(pdev, req);
}

static void usbd_gs_can_rearm_rx_locked(USBD_HandleTypeDef *pdev)
{
	USBD_GS_CAN_HandleTypeDef *hcan = pdev->pClassData;

	if (!hcan || pdev->dev_state != USBD_STATE_CONFIGURED || hcan->rx_ep_armed) {
		return;
	}
#ifdef CONFIG_ISOTP
	if (hcan->isotp.enabled) {
		return;
	}
#endif
	if (USBD_GS_Prefill_RX_Buffers(hcan)) {
		USBD_GS_CAN_PrepareReceive(pdev);
	}
}

void usbd_gs_can_rearm_rx(USBD_HandleTypeDef *pdev)
{
	bool was_irq_enabled = disable_irq();
	usbd_gs_can_rearm_rx_locked(pdev);
	restore_irq(was_irq_enabled);
}

void usbd_gs_can_on_clear_stall_ep(USBD_HandleTypeDef *pdev, uint8_t ep_addr)
{
	if (!pdev || !pdev->pClassData) {
		return;
	}
	USBD_GS_CAN_HandleTypeDef *hcan = pdev->pClassData;
	bool was_irq_enabled = disable_irq();

	if (ep_addr == GSUSB_ENDPOINT_IN) {
		usbd_gs_can_cancel_tx_locked(hcan, pdev);
#ifdef CONFIG_ISOTP
		gs_isotp_on_in_ep_reset(&hcan->isotp);
#endif
	} else if (ep_addr == GSUSB_ENDPOINT_OUT) {
		usbd_gs_can_cancel_rx_locked(hcan, pdev);
#ifdef CONFIG_ISOTP
		if (hcan->isotp.enabled) {
			gs_isotp_on_out_ep_reset(hcan, pdev);
			restore_irq(was_irq_enabled);
			return;
		}
#endif
		usbd_gs_can_rearm_rx_locked(pdev);
	}

	restore_irq(was_irq_enabled);
}

void USBD_GS_CAN_ReceiveFromHost(USBD_HandleTypeDef *pdev)
{
	USBD_GS_CAN_HandleTypeDef *hcan = pdev->pClassData;

	bool was_irq_enabled = disable_irq();

#ifdef CONFIG_ISOTP
	if (hcan->isotp.enabled) {
		restore_irq(was_irq_enabled);
		return;
	}
#endif

	if (pdev->dev_state != USBD_STATE_CONFIGURED) {
		restore_irq(was_irq_enabled);
		return;
	}

	if (!hcan->rx_ep_armed && USBD_GS_Prefill_RX_Buffers(hcan)) {
		USBD_GS_CAN_PrepareReceive(pdev);
	}

	restore_irq(was_irq_enabled);
}

static uint8_t USBD_GS_CAN_Transmit(USBD_HandleTypeDef *pdev, uint8_t *buf, uint16_t len)
{
	if (false == is_usb_suspend_cb) {
		USBD_LL_Transmit(pdev, GSUSB_ENDPOINT_IN, buf, len);
		return USBD_OK;
	} else {
		return USBD_BUSY;
	}
}

static size_t usbd_gs_can_frame_wire_len(const can_data_t *channel,
										 const struct gs_host_frame *frame)
{
	if (IS_ENABLED(CONFIG_CANFD) &&
		frame->flags & GS_CAN_FLAG_FD) {
		if (channel->feature & GS_CAN_FEATURE_HW_TIMESTAMP) {
			return struct_size(frame, canfd_ts, 1);
		}
		return struct_size(frame, canfd, 1);
	}
	if (channel->feature & GS_CAN_FEATURE_HW_TIMESTAMP) {
		return struct_size(frame, classic_can_ts, 1);
	}
	return struct_size(frame, classic_can, 1);
}

static bool usbd_gs_can_frame_batchable(const can_data_t *channel,
										const struct gs_host_frame *frame)
{
	if ((channel->feature & GS_CAN_FEATURE_BATCH_RX) == 0U) {
		return false;
	}
	if ((channel->feature & GS_CAN_FEATURE_PAD_PKTS_TO_MAX_PKT_SIZE) != 0U) {
		return false;
	}
	if (IS_ENABLED(CONFIG_CANFD) && (frame->flags & GS_CAN_FLAG_FD)) {
		return false;
	}
	return true;
}

static uint8_t USBD_GS_CAN_SendFrame(USBD_HandleTypeDef *pdev,
									 struct gs_host_frame_object *frame_object)
{
	USBD_GS_CAN_HandleTypeDef *hcan = pdev->pClassData;
	const can_data_t *channel = gs_host_frame_object_get_channel(hcan, frame_object);
	const struct gs_host_frame *frame = &frame_object->frame;
	uint8_t buf[CAN_DATA_MAX_PACKET_SIZE];
	uint8_t *send_addr;
	size_t len = usbd_gs_can_frame_wire_len(channel, frame);

	send_addr = (uint8_t *)frame;

	/*
	 * When talking to WinUSB it seems to help a lot if the size of
	 * packet you send equals the max packet size. In this mode, fill
	 * packets out to max packet size and then send.
	 *
	 * Don't know if the above observation is still true for CAN-FD
	 * (CAN-FD frames don't fit into a single the full speed USB
	 * packet of 64 byte), so don't do any padding for CAN-FD frames
	 * for now.
	 */
	if (channel->feature & GS_CAN_FEATURE_PAD_PKTS_TO_MAX_PKT_SIZE &&
		!((IS_ENABLED(CONFIG_CANFD) && frame->flags & GS_CAN_FLAG_FD))) {
		memcpy(buf, frame, len);

		// zero rest of buffer
		memset(buf + len, 0, sizeof(buf) - len);
		send_addr = buf;
		len = sizeof(buf);
	}

	return USBD_GS_CAN_Transmit(pdev, send_addr, len);
}

void USBD_GS_CAN_SendToHost(USBD_HandleTypeDef *pdev)
{
	USBD_GS_CAN_HandleTypeDef *hcan = pdev->pClassData;

	bool was_irq_enabled = disable_irq();
#ifdef CONFIG_ISOTP
	if (hcan->isotp.enabled) {
		restore_irq(was_irq_enabled);
		return;
	}
#endif
	if (hcan->tx_in_busy || hcan->to_host_buf) {
		restore_irq(was_irq_enabled);
		return;
	}

	struct gs_host_frame_object *first = list_first_entry_or_null(&hcan->list_to_host,
																  struct gs_host_frame_object,
																  list);
	if (!first) {
		restore_irq(was_irq_enabled);
		return;
	}

	const can_data_t *first_ch = gs_host_frame_object_get_channel(hcan, first);
	if (usbd_gs_can_frame_batchable(first_ch, &first->frame)) {
		size_t frame_len = usbd_gs_can_frame_wire_len(first_ch, &first->frame);
		unsigned int max_frames = USBD_GS_CAN_BATCH_TX_BUF_SIZE / (unsigned int)frame_len;
		unsigned int count = 0U;
		struct gs_host_frame_object *iter;

		list_for_each_entry(iter, &hcan->list_to_host, list) {
			if (count >= max_frames) {
				break;
			}
			const can_data_t *ch = gs_host_frame_object_get_channel(hcan, iter);
			if (!usbd_gs_can_frame_batchable(ch, &iter->frame) ||
				usbd_gs_can_frame_wire_len(ch, &iter->frame) != frame_len) {
				break;
			}
			count++;
		}

		/* Never end a batch on an exact wMaxPacketSize multiple so the host
		 * Bulk IN URB always completes immediately on a short packet (no ZLP).
		 */
		if (count > 1U && (((count * frame_len) % CAN_DATA_MAX_PACKET_SIZE) == 0U)) {
			count--;
		}

		size_t offset = 0U;
		for (unsigned int i = 0U; i < count; i++) {
			struct gs_host_frame_object *obj = list_first_entry(&hcan->list_to_host,
																struct gs_host_frame_object,
																list);
			list_del(&obj->list);
			memcpy(hcan->batch_tx_buf + offset, &obj->frame, frame_len);
			offset += frame_len;
			list_add_tail(&obj->list, &hcan->list_frame_pool);
		}

		hcan->tx_in_busy = true;
		uint8_t result = USBD_GS_CAN_Transmit(pdev, hcan->batch_tx_buf, (uint16_t)offset);
		if (result != USBD_OK) {
			hcan->tx_in_busy = false;
		}
		restore_irq(was_irq_enabled);
		return;
	}

	hcan->to_host_buf = first;
	list_del(&hcan->to_host_buf->list);

	hcan->tx_in_busy = true;
	uint8_t result = USBD_GS_CAN_SendFrame(pdev, hcan->to_host_buf);
	if (result != USBD_OK && hcan->to_host_buf) {
		list_add_tail(&hcan->to_host_buf->list, &hcan->list_frame_pool);
		hcan->to_host_buf = NULL;
		hcan->tx_in_busy = false;
	}
	restore_irq(was_irq_enabled);
}

bool USBD_GS_CAN_DfuDetachRequested(USBD_HandleTypeDef *pdev)
{
	USBD_GS_CAN_HandleTypeDef *hcan = pdev->pClassData;

	return hcan->dfu_detach_requested;
}

// Handle USB suspend event
void USBD_GS_CAN_SuspendCallback(USBD_HandleTypeDef *pdev)
{
	// Disable CAN and go off bus on USB suspend
	USBD_GS_CAN_HandleTypeDef *hcan = pdev->pClassData;

#ifdef CONFIG_ISOTP
	gs_isotp_disable(hcan, pdev, NULL);
#endif
	for (unsigned int i = 0; i < ARRAY_SIZE(hcan->channels); i++) {
		can_data_t *channel = &hcan->channels[i];

		can_disable(hcan, channel);
	}

	bool was_irq_enabled = disable_irq();
	usbd_gs_can_cancel_tx_locked(hcan, pdev);
	is_usb_suspend_cb = true;
	restore_irq(was_irq_enabled);
}

void USBD_GS_CAN_ResumeCallback(USBD_HandleTypeDef __maybe_unused *pdev)
{
	is_usb_suspend_cb = false;
}
