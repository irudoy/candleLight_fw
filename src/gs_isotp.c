/*
 * candleLight_fw integration for hardware ISO 15765-2 (ISO-TP) mode.
 */

#include <string.h>

#include "can.h"
#include "can_common.h"
#include "can_drv.h"
#include "config.h"
#include "gs_isotp.h"
#include "led.h"
#include "timer.h"
#include "usbd_core.h"
#include "usbd_gs_can.h"
#include "util.h"

#ifdef CONFIG_ISOTP

#define GS_ISOTP_BUS_OFF_RESTART_DELAY_MS 100U

struct gs_isotp_hal_ctx {
	can_data_t *channel;
};

static struct gs_isotp_hal_ctx g_isotp_hal_ctx;

static bool hal_send_frame(void *ctx, const struct isotp_can_frame *frame)
{
	struct gs_isotp_hal_ctx *hctx = (struct gs_isotp_hal_ctx *)ctx;
	union {
		uint8_t _buf[GS_HOST_FRAME_SIZE];
		struct gs_host_frame frame;
	} __aligned(4) pkt;

	memset(&pkt, 0, sizeof(pkt));
	pkt.frame.can_id = frame->can_id | (frame->is_extended ? CAN_EFF_FLAG : 0U);
	pkt.frame.can_dlc = frame->dlc;
	pkt.frame.channel = can_channel_get_nr(hctx->channel);
	memcpy(pkt.frame.classic_can->data, frame->data, sizeof(pkt.frame.classic_can->data));

	if (!can_send(hctx->channel, &pkt.frame)) {
		return false;
	}
	led_indicate_trx(&hctx->channel->leds, LED_TX);
	return true;
}

static bool hal_tx_idle(void *ctx)
{
	struct gs_isotp_hal_ctx *hctx = (struct gs_isotp_hal_ctx *)ctx;

	return can_drv_is_tx_idle(hctx->channel);
}

static uint32_t hal_now_us(void __maybe_unused *ctx)
{
	return timer_get();
}

static void drain_can_rx(can_data_t *channel)
{
	union {
		uint8_t _buf[GS_HOST_FRAME_SIZE];
		struct gs_host_frame frame;
	} __aligned(4) pkt;

	for (unsigned int i = 0; i < 64U && can_is_rx_pending(channel); i++) {
		if (!can_receive(channel, &pkt.frame)) {
			break;
		}
	}
}

static void arm_isotp_usb_rx(struct gs_isotp_state *st, USBD_HandleTypeDef *pdev)
{
	USBD_LL_PrepareReceive(pdev, GSUSB_ENDPOINT_OUT, st->usb_rx_pkt, CAN_DATA_MAX_PACKET_SIZE);
}

static void pause_isotp_usb_rx(struct gs_isotp_state *st, USBD_HandleTypeDef *pdev)
{
	if (!pdev || !pdev->pData) {
		return;
	}
	PCD_HandleTypeDef *hpcd = (PCD_HandleTypeDef *)pdev->pData;
	uint8_t ep_idx = GSUSB_ENDPOINT_OUT & 0x7FU;

	/* Reset HAL pointer/counts and keep EP2 OUT NAK until main loop consumes usb_rx_buf. */
	hpcd->OUT_ep[ep_idx].xfer_buff = st->usb_rx_pkt;
	hpcd->OUT_ep[ep_idx].xfer_len = 0U;
	hpcd->OUT_ep[ep_idx].xfer_count = 0U;
#if defined(USB) || defined(USB_DRD_FS)
	PCD_SET_EP_RX_STATUS(hpcd->Instance, ep_idx, USB_EP_RX_NAK);
	if (PCD_GET_EP_RX_STATUS(hpcd->Instance, ep_idx) != USB_EP_RX_NAK) {
		PCD_SET_EP_RX_STATUS(hpcd->Instance, ep_idx, USB_EP_RX_NAK);
	}
#endif
}

static void cancel_usb_in_ep(USBD_HandleTypeDef *pdev)
{
	if (!pdev || !pdev->pData) {
		return;
	}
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

static void gs_isotp_handle_bus_off(struct gs_isotp_state *st, can_data_t *channel)
{
	if (!can_is_enabled(channel) || can_is_rx_pending(channel)) {
		return;
	}

	can_drv_read_reg_status(channel);
	enum gs_can_state new_state = can_drv_get_state(channel);
	if (channel->state != new_state) {
		channel->state = new_state;
		if (new_state == GS_CAN_STATE_BUS_OFF &&
			!(channel->feature & GS_CAN_FEATURE_BUS_OFF_RECOVERY)) {
			can_schedule_bus_off_recovery(channel, GS_ISOTP_BUS_OFF_RESTART_DELAY_MS);
		}
	}

	if (channel->bus_off_restart != CAN_CHANNEL_BUS_OFF_RESTART_DISABLED &&
		time_after(HAL_GetTick(), channel->bus_off_restart)) {
		can_drv_handle_bus_off_recovery(channel);
		channel->bus_off_restart = CAN_CHANNEL_BUS_OFF_RESTART_DISABLED;
		bool was_irq_enabled = disable_irq();
		if (st->enabled && (st->engine.cfg.flags & GS_ISOTP_CFG_HW_FILTER) != 0U) {
			bool is_ext = (st->engine.cfg.flags & GS_ISOTP_CFG_EXTENDED_ID) != 0U;
			can_drv_set_isotp_filter(channel, st->engine.cfg.rx_id, is_ext);
		}
		restore_irq(was_irq_enabled);
	}
}

static void queue_usb_response(struct gs_isotp_state *st,
							   USBD_HandleTypeDef *pdev,
							   uint8_t seq,
							   uint8_t status,
							   uint16_t rx_len,
							   uint16_t elapsed_100us)
{
	struct gs_isotp_resp_hdr hdr;

	hdr.magic[0] = GS_ISOTP_PKT_MAGIC_0;
	hdr.magic[1] = GS_ISOTP_PKT_MAGIC_1;
	hdr.seq = seq;
	hdr.status = status;
	hdr.rx_len = rx_len;
	hdr.elapsed_100us = elapsed_100us;
	memcpy(st->usb_tx_buf, &hdr, sizeof(hdr));

	uint16_t total = (uint16_t)(sizeof(hdr) + rx_len);
	bool was_irq_enabled = disable_irq();
	st->usb_tx_len = total;
	st->usb_tx_busy = true;
	st->usb_tx_need_zlp = ((total % CAN_DATA_MAX_PACKET_SIZE) == 0U);
	USBD_LL_Transmit(pdev, GSUSB_ENDPOINT_IN, st->usb_tx_buf, total);
	restore_irq(was_irq_enabled);
}

void gs_isotp_fill_info(const struct gs_isotp_state *st, struct gs_isotp_info *out)
{
	out->magic[0] = GS_ISOTP_MAGIC_0;
	out->magic[1] = GS_ISOTP_MAGIC_1;
	out->magic[2] = GS_ISOTP_MAGIC_2;
	out->magic[3] = GS_ISOTP_MAGIC_3;
	out->version = GS_ISOTP_PROTOCOL_VER;
	out->max_pdu_size = GS_ISOTP_MAX_PDU_SIZE;
	out->features = GS_ISOTP_FEAT_HW_FILTER |
					GS_ISOTP_FEAT_NRC78 |
					GS_ISOTP_FEAT_EXTENDED |
					GS_ISOTP_FEAT_STMIN_US;
	out->active = st->enabled ? 1U : 0U;
	out->usb_mps = CAN_DATA_MAX_PACKET_SIZE;
	out->reserved = 0U;
}

bool gs_isotp_configure(USBD_GS_CAN_HandleTypeDef *hcan,
						USBD_HandleTypeDef *pdev,
						can_data_t *channel,
						const struct gs_isotp_config *cfg)
{
	struct gs_isotp_state *st = &hcan->isotp;

	if ((cfg->flags & GS_ISOTP_CFG_ENABLE) == 0U) {
		gs_isotp_disable(hcan, pdev, channel);
		return true;
	}

	if (!can_is_enabled(channel)) {
		return false;
	}

	bool was_irq_enabled = disable_irq();

	/* Purge queued gs_usb frames and cancel any pending EP1 IN transfer before taking over EP1/EP2. */
	cancel_usb_in_ep(pdev);
	usbd_gs_can_purge_from_host_list_by_channel(hcan, channel);
	usbd_gs_can_purge_to_host_list_by_channel(hcan, channel);
	if (hcan->to_host_buf) {
		list_add_tail(&hcan->to_host_buf->list, &hcan->list_frame_pool);
		hcan->to_host_buf = NULL;
	}
	hcan->tx_in_busy = false;

	st->channel_nr = can_channel_get_nr(channel);
	st->reset_requested = false;
	st->usb_cmd_ready = false;
	st->usb_bad_pkt = false;
	st->usb_rx_pos = 0U;
	st->usb_rx_expected = 0U;
	st->usb_tx_len = 0U;
	st->usb_tx_busy = false;
	st->usb_tx_need_zlp = false;

	g_isotp_hal_ctx.channel = channel;
	struct isotp_hal hal = {
		.ctx = &g_isotp_hal_ctx,
		.send_frame = hal_send_frame,
		.tx_idle = hal_tx_idle,
		.now_us = hal_now_us,
	};
	isotp_engine_init(&st->engine, &hal, cfg);

	if ((cfg->flags & GS_ISOTP_CFG_HW_FILTER) != 0U) {
		bool is_ext = (cfg->flags & GS_ISOTP_CFG_EXTENDED_ID) != 0U;
		can_drv_set_isotp_filter(channel, cfg->rx_id, is_ext);
	} else {
		can_drv_restore_filter(channel);
	}

	drain_can_rx(channel);
	hcan->rx_ep_armed = false;
	st->enabled = true;
	arm_isotp_usb_rx(st, pdev);

	restore_irq(was_irq_enabled);
	return true;
}

void gs_isotp_disable(USBD_GS_CAN_HandleTypeDef *hcan,
					  USBD_HandleTypeDef *pdev,
					  can_data_t *channel)
{
	struct gs_isotp_state *st = &hcan->isotp;
	bool was_irq_enabled = disable_irq();

	if (!st->enabled) {
		restore_irq(was_irq_enabled);
		return;
	}

	st->enabled = false;
	st->reset_requested = false;
	st->usb_cmd_ready = false;
	st->usb_bad_pkt = false;
	st->usb_rx_pos = 0U;
	st->usb_rx_expected = 0U;
	st->usb_tx_len = 0U;
	st->usb_tx_busy = false;
	st->usb_tx_need_zlp = false;
	isotp_engine_reset(&st->engine);

	if (pdev) {
		cancel_usb_in_ep(pdev);
	}

	if (!channel && st->channel_nr < ARRAY_SIZE(hcan->channels)) {
		channel = &hcan->channels[st->channel_nr];
	}

	if (channel && can_is_enabled(channel)) {
		can_drv_abort_tx(channel);
		can_drv_restore_filter(channel);
		drain_can_rx(channel);
	}

	if (pdev) {
		hcan->rx_ep_armed = false;
		usbd_gs_can_rearm_rx(pdev);
	}

	restore_irq(was_irq_enabled);
}

void gs_isotp_request_reset(struct gs_isotp_state *st)
{
	bool was_irq_enabled = disable_irq();
	if (st->enabled) {
		st->reset_requested = true;
	}
	restore_irq(was_irq_enabled);
}

void gs_isotp_on_in_ep_reset(struct gs_isotp_state *st)
{
	if (!st->enabled) {
		return;
	}
	st->usb_tx_busy = false;
	st->usb_tx_need_zlp = false;
	st->usb_tx_len = 0U;
}

void gs_isotp_on_out_ep_reset(USBD_GS_CAN_HandleTypeDef *hcan, USBD_HandleTypeDef *pdev)
{
	struct gs_isotp_state *st = &hcan->isotp;

	if (!st->enabled) {
		return;
	}
	if (st->usb_cmd_ready || st->usb_bad_pkt) {
		pause_isotp_usb_rx(st, pdev);
		return;
	}
	st->usb_rx_pos = 0U;
	st->usb_rx_expected = 0U;
	arm_isotp_usb_rx(st, pdev);
}

bool gs_isotp_usb_data_out(USBD_GS_CAN_HandleTypeDef *hcan,
						   USBD_HandleTypeDef *pdev,
						   uint8_t epnum)
{
	struct gs_isotp_state *st = &hcan->isotp;
	if (!st->enabled) {
		return false;
	}

	uint32_t rxlen = USBD_LL_GetRxDataSize(pdev, epnum);
	if (rxlen == 0U && st->usb_rx_pos == 0U) {
		/* Ignore standalone ZLP between commands. */
		arm_isotp_usb_rx(st, pdev);
		return true;
	}

	if (st->usb_cmd_ready || st->usb_bad_pkt) {
		/* Host violated request/response framing while previous command is pending. */
		pause_isotp_usb_rx(st, pdev);
		return true;
	}

	if (st->usb_rx_pos == 0U) {
		if (rxlen < sizeof(struct gs_isotp_req_hdr)) {
			st->usb_bad_pkt = true;
			pause_isotp_usb_rx(st, pdev);
			return true;
		}
		struct gs_isotp_req_hdr hdr;
		memcpy(&hdr, st->usb_rx_pkt, sizeof(hdr));
		if (hdr.magic[0] != GS_ISOTP_PKT_MAGIC_0 ||
			hdr.magic[1] != GS_ISOTP_PKT_MAGIC_1 ||
			hdr.tx_len > GS_ISOTP_MAX_PDU_SIZE) {
			st->usb_bad_pkt = true;
			pause_isotp_usb_rx(st, pdev);
			return true;
		}
		st->usb_rx_expected = (uint16_t)(sizeof(hdr) + hdr.tx_len);
	}

	uint16_t copy_len = (rxlen > (uint32_t)(GS_ISOTP_USB_BUF_SIZE - st->usb_rx_pos))
		? (uint16_t)(GS_ISOTP_USB_BUF_SIZE - st->usb_rx_pos)
		: (uint16_t)rxlen;
	for (uint16_t i = 0U; i < copy_len; i++) {
		st->usb_rx_buf[st->usb_rx_pos + i] = st->usb_rx_pkt[i];
	}
	st->usb_rx_pos = (uint16_t)(st->usb_rx_pos + copy_len);

	if (st->usb_rx_pos >= st->usb_rx_expected) {
		st->usb_cmd_ready = true;
		/* Explicitly NAK double-buffered EP2 OUT until main loop finishes consuming usb_rx_buf. */
		pause_isotp_usb_rx(st, pdev);
		return true;
	}

	if (rxlen < CAN_DATA_MAX_PACKET_SIZE) {
		/* USB Bulk short packet or ZLP terminated the transfer before usb_rx_expected bytes. */
		st->usb_bad_pkt = true;
		pause_isotp_usb_rx(st, pdev);
		return true;
	}

	arm_isotp_usb_rx(st, pdev);
	return true;
}

bool gs_isotp_usb_data_in(USBD_GS_CAN_HandleTypeDef *hcan,
						  USBD_HandleTypeDef *pdev)
{
	struct gs_isotp_state *st = &hcan->isotp;
	bool was_irq_enabled = disable_irq();

	if (!st->enabled || !st->usb_tx_busy) {
		restore_irq(was_irq_enabled);
		return false;
	}

	if (st->usb_tx_need_zlp) {
		st->usb_tx_need_zlp = false;
		USBD_LL_Transmit(pdev, GSUSB_ENDPOINT_IN, st->usb_tx_buf, 0U);
		restore_irq(was_irq_enabled);
		return true;
	}

	st->usb_tx_busy = false;
	st->usb_tx_len = 0U;
	restore_irq(was_irq_enabled);
	return true;
}

void gs_isotp_poll(USBD_GS_CAN_HandleTypeDef *hcan, USBD_HandleTypeDef *pdev)
{
	struct gs_isotp_state *st = &hcan->isotp;
	bool was_irq_enabled = disable_irq();

	if (!st->enabled) {
		restore_irq(was_irq_enabled);
		return;
	}

	can_data_t *channel = &hcan->channels[st->channel_nr];

	if (st->reset_requested) {
		st->reset_requested = false;
		st->usb_cmd_ready = false;
		st->usb_bad_pkt = false;
		st->usb_rx_pos = 0U;
		st->usb_rx_expected = 0U;
		cancel_usb_in_ep(pdev);
		st->usb_tx_busy = false;
		st->usb_tx_need_zlp = false;
		st->usb_tx_len = 0U;
		can_drv_abort_tx(channel);
		isotp_engine_reset(&st->engine);
		drain_can_rx(channel);
		arm_isotp_usb_rx(st, pdev);
		restore_irq(was_irq_enabled);
		return;
	}

	/* Handle malformed USB packet cleanly by returning BAD_ARG and re-arming RX. */
	if (st->usb_bad_pkt && !st->usb_tx_busy) {
		st->usb_bad_pkt = false;
		st->usb_rx_pos = 0U;
		st->usb_rx_expected = 0U;
		arm_isotp_usb_rx(st, pdev);
		queue_usb_response(st, pdev, 0U, GS_ISOTP_ERR_BAD_ARG, 0U, 0U);
		restore_irq(was_irq_enabled);
		return;
	}

	/* Start newly arrived host command when engine and USB IN are idle. */
	if (st->usb_cmd_ready &&
		!isotp_engine_is_busy(&st->engine) &&
		!isotp_engine_is_done(&st->engine) &&
		!st->usb_tx_busy) {
		struct gs_isotp_req_hdr hdr;
		memcpy(&hdr, st->usb_rx_buf, sizeof(hdr));
		st->active_seq = hdr.seq;

		if (hdr.cmd == GS_ISOTP_CMD_REQUEST || hdr.cmd == GS_ISOTP_CMD_FLUSH) {
			drain_can_rx(channel);
		}

		isotp_engine_start(&st->engine,
						   hdr.cmd,
						   st->usb_rx_buf + sizeof(hdr),
						   hdr.tx_len,
						   st->usb_tx_buf + sizeof(struct gs_isotp_resp_hdr),
						   GS_ISOTP_MAX_PDU_SIZE,
						   hdr.timeout_ms);
	}

	/* Drain incoming CAN frames directly into the ISO-TP state machine. */
	for (unsigned int rx_budget = 0U; rx_budget < 8U && can_is_rx_pending(channel); rx_budget++) {
		union {
			uint8_t _buf[GS_HOST_FRAME_SIZE];
			struct gs_host_frame frame;
		} __aligned(4) pkt;

		if (!can_receive(channel, &pkt.frame)) {
			break;
		}
		led_indicate_trx(&channel->leds, LED_RX);

		if ((pkt.frame.can_id & (CAN_RTR_FLAG | CAN_ERR_FLAG)) != 0U) {
			continue;
		}

		if (isotp_engine_is_busy(&st->engine)) {
			struct isotp_can_frame frame;
			frame.is_extended = (pkt.frame.can_id & CAN_EFF_FLAG) != 0U;
			frame.can_id = frame.is_extended
				? (pkt.frame.can_id & 0x1FFFFFFFU)
				: (pkt.frame.can_id & 0x7FFU);
			frame.dlc = pkt.frame.can_dlc;
			memcpy(frame.data, pkt.frame.classic_can->data, sizeof(frame.data));
			isotp_engine_on_rx_frame(&st->engine, &frame);
		}
	}

	/* Drive STmin pacing and N_Bs / N_Cr / response timeouts. */
	isotp_engine_poll(&st->engine);

	/* Emit completed response PDU to host and re-arm EP2 OUT for next request. */
	if (isotp_engine_is_done(&st->engine) && !st->usb_tx_busy) {
		uint8_t status = st->engine.status;
		uint16_t rx_len = st->engine.rx_len;
		uint16_t elapsed = isotp_engine_elapsed_100us(&st->engine);
		uint8_t seq = st->active_seq;

		if (status == GS_ISOTP_ERR_CAN_TX ||
			status == GS_ISOTP_ERR_N_BS_TIMEOUT ||
			status == GS_ISOTP_ERR_TIMEOUT) {
			can_drv_abort_tx(channel);
		}

		isotp_engine_reset(&st->engine);
		st->usb_cmd_ready = false;
		st->usb_rx_pos = 0U;
		st->usb_rx_expected = 0U;
		arm_isotp_usb_rx(st, pdev);
		queue_usb_response(st, pdev, seq, status, rx_len, elapsed);
	}

	restore_irq(was_irq_enabled);

	/* Keep CAN error state fresh and recover from Bus-Off with IRQs enabled so USB stays responsive. */
	if (st->enabled) {
		gs_isotp_handle_bus_off(st, channel);
	}
}

#endif /* CONFIG_ISOTP */
