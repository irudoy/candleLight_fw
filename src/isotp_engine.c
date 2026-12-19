/*
 * Portable ISO 15765-2 (ISO-TP) state machine implementation.
 *
 * Follows ISO 15765-2 framing, BS=0 / BS=1 / BS=N flow control, WAIT/OVERFLOW,
 * STmin (0..127 ms and 0xF1..0xF9 100..900 us), optional 8-byte padding,
 * N_Bs / N_Cr / overall timeouts, and optional transparent NRC 0x78 handling.
 */

#include <string.h>

#include "isotp_engine.h"

static void copy_bytes(uint8_t *dst, const uint8_t *src, size_t len)
{
	for (size_t i = 0U; i < len; i++) {
		dst[i] = src[i];
	}
}

#define ISOTP_PCI_SF 0x0U
#define ISOTP_PCI_FF 0x1U
#define ISOTP_PCI_CF 0x2U
#define ISOTP_PCI_FC 0x3U

#define ISOTP_FS_CTS      0x0U
#define ISOTP_FS_WAIT     0x1U
#define ISOTP_FS_OVERFLOW 0x2U

#define UDS_NRC_RESPONSE_PENDING 0x78U

#define DEFAULT_N_BS_MS        1000U
#define DEFAULT_N_CR_MS        1000U
#define DEFAULT_TIMEOUT_MS     2000U
#define DEFAULT_PENDING_MS     5000U
#define DEFAULT_MAX_PENDING_MS 30000U

static uint32_t parse_st_min_us(uint8_t raw)
{
	if (raw <= 0x7FU) {
		return (uint32_t)raw * 1000U;
	}
	if (raw >= 0xF1U && raw <= 0xF9U) {
		return (uint32_t)(raw - 0xF0U) * 100U;
	}
	/* Reserved STmin values use max valid separation time per ISO 15765-2. */
	return 127000U;
}

static uint32_t ms_to_us_or_default(uint16_t ms, uint16_t def_ms)
{
	uint32_t eff = (ms == 0U) ? (uint32_t)def_ms : (uint32_t)ms;
	return eff * 1000U;
}

static void finish(struct isotp_engine *eng, uint8_t status, uint16_t rx_len)
{
	eng->end_us = eng->hal.now_us ? eng->hal.now_us(eng->hal.ctx) : eng->start_us;
	eng->status = status;
	eng->rx_len = rx_len;
	eng->state = ISOTP_STATE_DONE;
	eng->have_result = true;
}

static void build_tx_frame(const struct isotp_engine *eng,
						   struct isotp_can_frame *out,
						   const uint8_t *payload,
						   uint8_t len)
{
	bool is_ext = (eng->cfg.flags & GS_ISOTP_CFG_EXTENDED_ID) != 0U;
	bool pad = (eng->cfg.flags & GS_ISOTP_CFG_PAD_ENABLE) != 0U;

	out->can_id = is_ext ? (eng->cfg.tx_id & 0x1FFFFFFFU) : (eng->cfg.tx_id & 0x7FFU);
	out->is_extended = is_ext;
	memset(out->data, eng->cfg.pad_byte, sizeof(out->data));
	if (len > 8U) {
		len = 8U;
	}
	if (len > 0U) {
		copy_bytes(out->data, payload, len);
	}
	out->dlc = pad ? 8U : len;
}

static bool send_fc(struct isotp_engine *eng, uint8_t fs)
{
	uint8_t raw[3];
	struct isotp_can_frame frame;

	raw[0] = (uint8_t)((ISOTP_PCI_FC << 4) | (fs & 0x0FU));
	raw[1] = eng->cfg.rx_block_size;
	raw[2] = eng->cfg.rx_st_min;
	build_tx_frame(eng, &frame, raw, 3U);
	return eng->hal.send_frame(eng->hal.ctx, &frame);
}

static void enter_rx_wait_start(struct isotp_engine *eng, uint32_t now_us, uint32_t timeout_us)
{
	eng->rx_expected = 0U;
	eng->rx_len = 0U;
	eng->rx_next_sn = 1U;
	eng->rx_frames_since_fc = 0U;
	eng->state = ISOTP_STATE_RX_WAIT_START;
	eng->step_start_us = now_us;
	eng->step_timeout_us = timeout_us;
}

static void complete_rx_pdu(struct isotp_engine *eng, uint32_t now_us)
{
	/* Optional transparent NRC 0x78 (ResponsePending) handling during REQUEST. */
	if (eng->cmd == GS_ISOTP_CMD_REQUEST &&
		(eng->cfg.flags & GS_ISOTP_CFG_HANDLE_NRC78) != 0U &&
		eng->rx_len == 3U &&
		eng->rx_buf[0] == 0x7FU &&
		eng->rx_buf[1] == eng->req_sid &&
		eng->rx_buf[2] == UDS_NRC_RESPONSE_PENDING) {
		uint32_t elapsed = now_us - eng->pending_start_us;
		if (elapsed >= eng->pending_budget_us) {
			finish(eng, GS_ISOTP_ERR_PENDING_MAX, 0U);
			return;
		}
		uint32_t rem = eng->pending_budget_us - elapsed;
		uint32_t next_timeout = ms_to_us_or_default(eng->cfg.pending_ms, DEFAULT_PENDING_MS);
		if (eng->resp_timeout_us > next_timeout) {
			next_timeout = eng->resp_timeout_us;
		}
		if (next_timeout > rem) {
			next_timeout = rem;
		}
		enter_rx_wait_start(eng, now_us, next_timeout);
		return;
	}

	finish(eng, GS_ISOTP_OK, eng->rx_len);
}

static bool try_send_first_or_single(struct isotp_engine *eng, uint32_t now_us)
{
	uint8_t raw[8];
	struct isotp_can_frame frame;

	if (eng->tx_len <= 7U) {
		raw[0] = (uint8_t)((ISOTP_PCI_SF << 4) | (eng->tx_len & 0x0FU));
		copy_bytes(&raw[1], eng->tx_buf, eng->tx_len);
		build_tx_frame(eng, &frame, raw, (uint8_t)(1U + eng->tx_len));
		if (!eng->hal.send_frame(eng->hal.ctx, &frame)) {
			return false;
		}
		eng->tx_off = eng->tx_len;
		eng->tx_ff_pending = false;
		if (eng->cmd == GS_ISOTP_CMD_SEND_ONLY) {
			finish(eng, GS_ISOTP_OK, 0U);
		} else {
			eng->pending_start_us = now_us;
			enter_rx_wait_start(eng, now_us, eng->resp_timeout_us);
		}
		return true;
	}

	/* Multi-frame First Frame (12-bit FF_DL, 8..4095 bytes). */
	raw[0] = (uint8_t)((ISOTP_PCI_FF << 4) | ((eng->tx_len >> 8) & 0x0FU));
	raw[1] = (uint8_t)(eng->tx_len & 0xFFU);
	memcpy(&raw[2], eng->tx_buf, 6U);
	build_tx_frame(eng, &frame, raw, 8U);
	if (!eng->hal.send_frame(eng->hal.ctx, &frame)) {
		return false;
	}

	eng->tx_off = 6U;
	eng->tx_sn = 1U;
	eng->tx_bs = 0U;
	eng->tx_sent_in_block = 0U;
	eng->tx_wft_count = 0U;
	eng->tx_ff_pending = false;
	eng->state = ISOTP_STATE_TX_WAIT_FC;
	eng->step_start_us = now_us;
	eng->step_timeout_us = ms_to_us_or_default(eng->cfg.n_bs_ms, DEFAULT_N_BS_MS);
	return true;
}

static void drive_tx_cf(struct isotp_engine *eng, uint32_t now_us)
{
	while (eng->state == ISOTP_STATE_TX_SEND_CF) {
		if (eng->tx_ff_pending) {
			if (!try_send_first_or_single(eng, now_us)) {
				if ((now_us - eng->step_start_us) >= eng->step_timeout_us) {
					finish(eng, GS_ISOTP_ERR_CAN_TX, 0U);
				}
				return;
			}
			return;
		}

		/* Enforce STmin pacing if peer requested non-zero STmin. */
		if (eng->tx_st_min_us > 0U && eng->tx_sent_in_block > 0U) {
			if (eng->tx_waiting_idle) {
				if (eng->hal.tx_idle && !eng->hal.tx_idle(eng->hal.ctx)) {
					if ((now_us - eng->step_start_us) >= eng->step_timeout_us) {
						finish(eng, GS_ISOTP_ERR_CAN_TX, 0U);
					}
					return;
				}
				eng->tx_waiting_idle = false;
				eng->tx_pace_ref_us = now_us;
				eng->step_start_us = now_us;
				eng->step_timeout_us = ms_to_us_or_default(eng->cfg.n_bs_ms, DEFAULT_N_BS_MS) + eng->tx_st_min_us;
			}
			if ((now_us - eng->tx_pace_ref_us) < eng->tx_st_min_us) {
				return;
			}
		}

		uint16_t rem = (uint16_t)(eng->tx_len - eng->tx_off);
		uint8_t chunk = (rem > 7U) ? 7U : (uint8_t)rem;
		uint8_t raw[8];
		struct isotp_can_frame frame;

		raw[0] = (uint8_t)((ISOTP_PCI_CF << 4) | (eng->tx_sn & 0x0FU));
		copy_bytes(&raw[1], eng->tx_buf + eng->tx_off, chunk);
		build_tx_frame(eng, &frame, raw, (uint8_t)(1U + chunk));

		if (!eng->hal.send_frame(eng->hal.ctx, &frame)) {
			if ((now_us - eng->step_start_us) >= eng->step_timeout_us) {
				finish(eng, GS_ISOTP_ERR_CAN_TX, 0U);
			}
			return;
		}

		eng->tx_off = (uint16_t)(eng->tx_off + chunk);
		eng->tx_sn = (uint8_t)((eng->tx_sn + 1U) & 0x0FU);
		eng->tx_sent_in_block++;
		eng->step_start_us = now_us;

		if (eng->tx_off >= eng->tx_len) {
			if (eng->cmd == GS_ISOTP_CMD_SEND_ONLY) {
				finish(eng, GS_ISOTP_OK, 0U);
			} else {
				eng->pending_start_us = now_us;
				enter_rx_wait_start(eng, now_us, eng->resp_timeout_us);
			}
			return;
		}

		if (eng->tx_bs > 0U && eng->tx_sent_in_block >= eng->tx_bs) {
			eng->state = ISOTP_STATE_TX_WAIT_FC;
			eng->step_start_us = now_us;
			eng->step_timeout_us = ms_to_us_or_default(eng->cfg.n_bs_ms, DEFAULT_N_BS_MS);
			return;
		}

		if (eng->tx_st_min_us > 0U) {
			eng->tx_waiting_idle = true;
			eng->tx_pace_ref_us = now_us;
			return;
		}
	}
}

void isotp_engine_init(struct isotp_engine *eng,
					   const struct isotp_hal *hal,
					   const struct gs_isotp_config *cfg)
{
	memset(eng, 0, sizeof(*eng));
	if (hal) {
		eng->hal = *hal;
	}
	if (cfg) {
		eng->cfg = *cfg;
	}
	eng->state = ISOTP_STATE_IDLE;
}

void isotp_engine_reset(struct isotp_engine *eng)
{
	eng->state = ISOTP_STATE_IDLE;
	eng->cmd = 0U;
	eng->status = GS_ISOTP_OK;
	eng->have_result = false;
	eng->tx_buf = NULL;
	eng->tx_len = 0U;
	eng->tx_off = 0U;
	eng->tx_ff_pending = false;
	eng->rx_buf = NULL;
	eng->rx_cap = 0U;
	eng->rx_expected = 0U;
	eng->rx_len = 0U;
}

bool isotp_engine_start(struct isotp_engine *eng,
						uint8_t cmd,
						const uint8_t *tx_buf,
						uint16_t tx_len,
						uint8_t *rx_buf,
						uint16_t rx_cap,
						uint16_t timeout_ms)
{
	uint32_t now_us = eng->hal.now_us(eng->hal.ctx);

	isotp_engine_reset(eng);
	eng->start_us = now_us;
	eng->cmd = cmd;
	eng->rx_buf = rx_buf;
	eng->rx_cap = (rx_cap > GS_ISOTP_MAX_PDU_SIZE) ? GS_ISOTP_MAX_PDU_SIZE : rx_cap;
	eng->resp_timeout_us = ms_to_us_or_default(timeout_ms, DEFAULT_TIMEOUT_MS);

	uint32_t max_pend = ms_to_us_or_default(eng->cfg.max_pending_ms, DEFAULT_MAX_PENDING_MS);
	eng->pending_budget_us = (eng->resp_timeout_us > max_pend) ? eng->resp_timeout_us : max_pend;

	if (cmd == GS_ISOTP_CMD_FLUSH) {
		finish(eng, GS_ISOTP_OK, 0U);
		return true;
	}

	if (cmd == GS_ISOTP_CMD_RECV_ONLY) {
		if (!rx_buf || eng->rx_cap == 0U) {
			finish(eng, GS_ISOTP_ERR_BAD_ARG, 0U);
			return false;
		}
		eng->pending_start_us = now_us;
		enter_rx_wait_start(eng, now_us, eng->resp_timeout_us);
		return true;
	}

	if (cmd != GS_ISOTP_CMD_REQUEST && cmd != GS_ISOTP_CMD_SEND_ONLY) {
		finish(eng, GS_ISOTP_ERR_BAD_ARG, 0U);
		return false;
	}

	if (!tx_buf || tx_len == 0U || tx_len > GS_ISOTP_MAX_PDU_SIZE) {
		finish(eng, GS_ISOTP_ERR_BAD_ARG, 0U);
		return false;
	}
	if (cmd == GS_ISOTP_CMD_REQUEST && (!rx_buf || eng->rx_cap == 0U)) {
		finish(eng, GS_ISOTP_ERR_BAD_ARG, 0U);
		return false;
	}

	eng->tx_buf = tx_buf;
	eng->tx_len = tx_len;
	eng->req_sid = tx_buf[0];
	eng->tx_ff_pending = true;
	eng->state = ISOTP_STATE_TX_SEND_CF;
	eng->step_start_us = now_us;
	eng->step_timeout_us = ms_to_us_or_default(eng->cfg.n_bs_ms, DEFAULT_N_BS_MS);

	drive_tx_cf(eng, now_us);
	return true;
}

void isotp_engine_on_rx_frame(struct isotp_engine *eng, const struct isotp_can_frame *frame)
{
	if (!frame || !isotp_engine_is_busy(eng)) {
		return;
	}

	bool want_ext = (eng->cfg.flags & GS_ISOTP_CFG_EXTENDED_ID) != 0U;
	uint32_t want_id = want_ext ? (eng->cfg.rx_id & 0x1FFFFFFFU) : (eng->cfg.rx_id & 0x7FFU);
	if (frame->is_extended != want_ext || frame->can_id != want_id) {
		return;
	}
	if (frame->dlc == 0U || frame->dlc > 8U) {
		return;
	}

	uint32_t now_us = eng->hal.now_us(eng->hal.ctx);
	uint8_t pci = (uint8_t)((frame->data[0] >> 4) & 0x0FU);

	if (eng->state == ISOTP_STATE_TX_WAIT_FC) {
		if (pci != ISOTP_PCI_FC) {
			/* ISO 15765-2: ignore stale/non-FC frames while waiting for FC. */
			return;
		}
		if (frame->dlc < 3U) {
			finish(eng, GS_ISOTP_ERR_BAD_FRAME, 0U);
			return;
		}
		uint8_t fs = (uint8_t)(frame->data[0] & 0x0FU);
		if (fs == ISOTP_FS_CTS) {
			eng->tx_bs = frame->data[1];
			eng->tx_st_min_us = parse_st_min_us(frame->data[2]);
			eng->tx_sent_in_block = 0U;
			eng->tx_wft_count = 0U;
			eng->tx_waiting_idle = false;
			eng->state = ISOTP_STATE_TX_SEND_CF;
			eng->step_start_us = now_us;
			eng->step_timeout_us = ms_to_us_or_default(eng->cfg.n_bs_ms, DEFAULT_N_BS_MS);
			drive_tx_cf(eng, now_us);
			return;
		}
		if (fs == ISOTP_FS_WAIT) {
			if (eng->tx_wft_count >= eng->cfg.max_wft) {
				finish(eng, GS_ISOTP_ERR_WFT, 0U);
				return;
			}
			eng->tx_wft_count++;
			eng->step_start_us = now_us;
			return;
		}
		if (fs == ISOTP_FS_OVERFLOW) {
			finish(eng, GS_ISOTP_ERR_OVERFLOW, 0U);
			return;
		}
		finish(eng, GS_ISOTP_ERR_BAD_FRAME, 0U);
		return;
	}

	if (eng->state == ISOTP_STATE_RX_WAIT_START) {
		if (pci == ISOTP_PCI_CF || pci == ISOTP_PCI_FC) {
			/* ISO 15765-2: ignore stale CF/FC frames while waiting for response start. */
			return;
		}
		if (pci == ISOTP_PCI_SF) {
			uint8_t sf_len = (uint8_t)(frame->data[0] & 0x0FU);
			if (sf_len == 0U || sf_len > 7U || sf_len > (uint8_t)(frame->dlc - 1U)) {
				finish(eng, GS_ISOTP_ERR_BAD_FRAME, 0U);
				return;
			}
			if (sf_len > eng->rx_cap) {
				finish(eng, GS_ISOTP_ERR_OVERFLOW, 0U);
				return;
			}
			copy_bytes(eng->rx_buf, &frame->data[1], sf_len);
			eng->rx_len = sf_len;
			complete_rx_pdu(eng, now_us);
			return;
		}
		if (pci != ISOTP_PCI_FF) {
			finish(eng, GS_ISOTP_ERR_BAD_FRAME, 0U);
			return;
		}
		if (frame->dlc < 8U) {
			finish(eng, GS_ISOTP_ERR_BAD_FRAME, 0U);
			return;
		}
		uint16_t ff_len = (uint16_t)(((uint16_t)(frame->data[0] & 0x0FU) << 8) | frame->data[1]);
		if (ff_len < 8U) {
			finish(eng, GS_ISOTP_ERR_BAD_FRAME, 0U);
			return;
		}
		if (ff_len > eng->rx_cap) {
			eng->rx_fc_fs = ISOTP_FS_OVERFLOW;
			eng->rx_fc_abort = true;
			eng->rx_fc_abort_status = GS_ISOTP_ERR_OVERFLOW;
			if (send_fc(eng, ISOTP_FS_OVERFLOW)) {
				finish(eng, GS_ISOTP_ERR_OVERFLOW, 0U);
			} else {
				eng->state = ISOTP_STATE_RX_SEND_FC;
				eng->step_start_us = now_us;
				eng->step_timeout_us = ms_to_us_or_default(eng->cfg.n_cr_ms, DEFAULT_N_CR_MS);
			}
			return;
		}

		memcpy(eng->rx_buf, &frame->data[2], 6U);
		eng->rx_expected = ff_len;
		eng->rx_len = 6U;
		eng->rx_next_sn = 1U;
		eng->rx_frames_since_fc = 0U;
		eng->rx_fc_fs = ISOTP_FS_CTS;
		eng->rx_fc_abort = false;

		if (send_fc(eng, ISOTP_FS_CTS)) {
			eng->state = ISOTP_STATE_RX_WAIT_CF;
			eng->step_start_us = now_us;
			eng->step_timeout_us = ms_to_us_or_default(eng->cfg.n_cr_ms, DEFAULT_N_CR_MS);
		} else {
			eng->state = ISOTP_STATE_RX_SEND_FC;
			eng->step_start_us = now_us;
			eng->step_timeout_us = ms_to_us_or_default(eng->cfg.n_cr_ms, DEFAULT_N_CR_MS);
		}
		return;
	}

	if (eng->state == ISOTP_STATE_RX_WAIT_CF) {
		if (pci == ISOTP_PCI_FC) {
			/* ISO 15765-2 Table 21: ignore unexpected FC during multi-frame RX. */
			return;
		}
		if (pci != ISOTP_PCI_CF) {
			finish(eng, GS_ISOTP_ERR_BAD_FRAME, 0U);
			return;
		}
		uint8_t sn = (uint8_t)(frame->data[0] & 0x0FU);
		if (sn != eng->rx_next_sn) {
			finish(eng, GS_ISOTP_ERR_SEQ, 0U);
			return;
		}
		eng->rx_next_sn = (uint8_t)((eng->rx_next_sn + 1U) & 0x0FU);

		uint16_t rem = (uint16_t)(eng->rx_expected - eng->rx_len);
		uint8_t need = (rem > 7U) ? 7U : (uint8_t)rem;
		uint8_t avail = (uint8_t)(frame->dlc - 1U);
		if (avail < need) {
			finish(eng, GS_ISOTP_ERR_BAD_FRAME, 0U);
			return;
		}

		copy_bytes(eng->rx_buf + eng->rx_len, &frame->data[1], need);
		eng->rx_len = (uint16_t)(eng->rx_len + need);
		eng->step_start_us = now_us;

		if (eng->rx_len >= eng->rx_expected) {
			complete_rx_pdu(eng, now_us);
			return;
		}

		eng->rx_frames_since_fc++;
		if (eng->cfg.rx_block_size > 0U && eng->rx_frames_since_fc >= eng->cfg.rx_block_size) {
			eng->rx_frames_since_fc = 0U;
			eng->rx_fc_fs = ISOTP_FS_CTS;
			eng->rx_fc_abort = false;
			if (!send_fc(eng, ISOTP_FS_CTS)) {
				eng->state = ISOTP_STATE_RX_SEND_FC;
				eng->step_start_us = now_us;
				eng->step_timeout_us = ms_to_us_or_default(eng->cfg.n_cr_ms, DEFAULT_N_CR_MS);
			}
		}
	}
}

void isotp_engine_poll(struct isotp_engine *eng)
{
	if (!isotp_engine_is_busy(eng)) {
		return;
	}

	uint32_t now_us = eng->hal.now_us(eng->hal.ctx);

	if (eng->state == ISOTP_STATE_TX_SEND_CF) {
		drive_tx_cf(eng, now_us);
		return;
	}

	if (eng->state == ISOTP_STATE_RX_SEND_FC) {
		if (send_fc(eng, eng->rx_fc_fs)) {
			if (eng->rx_fc_abort) {
				finish(eng, eng->rx_fc_abort_status, 0U);
			} else {
				eng->state = ISOTP_STATE_RX_WAIT_CF;
				eng->step_start_us = now_us;
				eng->step_timeout_us = ms_to_us_or_default(eng->cfg.n_cr_ms, DEFAULT_N_CR_MS);
			}
			return;
		}
		if ((now_us - eng->step_start_us) >= eng->step_timeout_us) {
			finish(eng, GS_ISOTP_ERR_CAN_TX, 0U);
		}
		return;
	}

	if ((now_us - eng->step_start_us) >= eng->step_timeout_us) {
		if (eng->state == ISOTP_STATE_TX_WAIT_FC) {
			finish(eng, GS_ISOTP_ERR_N_BS_TIMEOUT, 0U);
		} else if (eng->state == ISOTP_STATE_RX_WAIT_CF) {
			finish(eng, GS_ISOTP_ERR_N_CR_TIMEOUT, 0U);
		} else {
			finish(eng, GS_ISOTP_ERR_TIMEOUT, 0U);
		}
	}
}

uint16_t isotp_engine_elapsed_100us(const struct isotp_engine *eng)
{
	uint32_t end_us = eng->have_result ? eng->end_us : eng->hal.now_us(eng->hal.ctx);
	uint32_t elapsed_100us = (end_us - eng->start_us) / 100U;
	if (elapsed_100us > 0xFFFFU) {
		return 0xFFFFU;
	}
	return (uint16_t)elapsed_100us;
}
