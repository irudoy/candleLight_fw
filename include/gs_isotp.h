/*
 * candleLight_fw integration for hardware ISO 15765-2 (ISO-TP) mode.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "can.h"
#include "gs_isotp_proto.h"
#include "isotp_engine.h"
#include "usbd_def.h"

struct usbd_gs_can_handle;

#define GS_ISOTP_USB_BUF_SIZE (sizeof(struct gs_isotp_req_hdr) + GS_ISOTP_MAX_PDU_SIZE)

struct gs_isotp_state {
	volatile bool enabled;
	volatile bool reset_requested;
	volatile bool usb_cmd_ready;
	volatile bool usb_bad_pkt;
	volatile bool usb_tx_busy;
	volatile bool usb_tx_need_zlp;

	uint8_t  channel_nr;
	uint8_t  active_seq;
	uint16_t usb_rx_pos;
	uint16_t usb_rx_expected;
	uint16_t usb_tx_len;

	uint8_t usb_rx_pkt[64] __attribute__((aligned(4)));
	uint8_t usb_rx_buf[GS_ISOTP_USB_BUF_SIZE] __attribute__((aligned(4)));
	uint8_t usb_tx_buf[GS_ISOTP_USB_BUF_SIZE] __attribute__((aligned(4)));

	struct isotp_engine engine;
};

void gs_isotp_fill_info(const struct gs_isotp_state *st, struct gs_isotp_info *out);

bool gs_isotp_configure(struct usbd_gs_can_handle *hcan,
						USBD_HandleTypeDef *pdev,
						can_data_t *channel,
						const struct gs_isotp_config *cfg);

void gs_isotp_disable(struct usbd_gs_can_handle *hcan,
					  USBD_HandleTypeDef *pdev,
					  can_data_t *channel);

void gs_isotp_request_reset(struct gs_isotp_state *st);
void gs_isotp_on_in_ep_reset(struct gs_isotp_state *st);
void gs_isotp_on_out_ep_reset(struct usbd_gs_can_handle *hcan, USBD_HandleTypeDef *pdev);

bool gs_isotp_usb_data_out(struct usbd_gs_can_handle *hcan,
						   USBD_HandleTypeDef *pdev,
						   uint8_t epnum);

bool gs_isotp_usb_data_in(struct usbd_gs_can_handle *hcan,
						  USBD_HandleTypeDef *pdev);

void gs_isotp_poll(struct usbd_gs_can_handle *hcan, USBD_HandleTypeDef *pdev);
