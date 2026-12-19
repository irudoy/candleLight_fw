/*
 * Portable, hardware-independent ISO 15765-2 (ISO-TP) state machine for
 * STM32F072 / STM32F4 / STM32G0 candleLight adapters (and host C tests).
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "gs_isotp_proto.h"

struct isotp_can_frame {
	uint32_t can_id;
	bool     is_extended;
	uint8_t  dlc;
	uint8_t  data[8];
};

struct isotp_hal {
	void *ctx;
	/* Enqueue one CAN frame for TX; return false if all TX mailboxes are busy. */
	bool (*send_frame)(void *ctx, const struct isotp_can_frame *frame);
	/* Return true when all hardware TX mailboxes are empty (for STmin pacing). */
	bool (*tx_idle)(void *ctx);
	/* Return monotonic 32-bit microsecond timestamp (wraps naturally). */
	uint32_t (*now_us)(void *ctx);
};

enum isotp_fsm_state {
	ISOTP_STATE_IDLE = 0,
	ISOTP_STATE_TX_SEND_CF,
	ISOTP_STATE_TX_WAIT_FC,
	ISOTP_STATE_RX_WAIT_START,
	ISOTP_STATE_RX_SEND_FC,
	ISOTP_STATE_RX_WAIT_CF,
	ISOTP_STATE_DONE,
};

struct isotp_engine {
	struct gs_isotp_config cfg;
	struct isotp_hal hal;

	enum isotp_fsm_state state;
	uint8_t  cmd;
	uint8_t  status;
	uint8_t  req_sid;
	bool     have_result;

	/* Timing (all in microseconds relative to hal.now_us) */
	uint32_t start_us;
	uint32_t end_us;
	uint32_t step_start_us;
	uint32_t step_timeout_us;
	uint32_t pending_start_us;
	uint32_t pending_budget_us;
	uint32_t resp_timeout_us;
	uint32_t tx_pace_ref_us;
	uint32_t tx_st_min_us;
	bool     tx_waiting_idle;

	/* TX state */
	const uint8_t *tx_buf;
	uint16_t tx_len;
	uint16_t tx_off;
	uint8_t  tx_sn;
	uint8_t  tx_bs;
	uint8_t  tx_sent_in_block;
	uint8_t  tx_wft_count;
	bool     tx_ff_pending;

	/* RX state */
	uint8_t *rx_buf;
	uint16_t rx_cap;
	uint16_t rx_expected;
	uint16_t rx_len;
	uint8_t  rx_next_sn;
	uint8_t  rx_frames_since_fc;
	uint8_t  rx_fc_fs;
	bool     rx_fc_abort;
	uint8_t  rx_fc_abort_status;
};

void isotp_engine_init(struct isotp_engine *eng,
					   const struct isotp_hal *hal,
					   const struct gs_isotp_config *cfg);

void isotp_engine_reset(struct isotp_engine *eng);

/*
 * Start a REQUEST, SEND_ONLY, or RECV_ONLY transaction.
 * tx_buf must remain valid until isotp_engine_is_done(eng) is true.
 * rx_buf must have capacity rx_cap (<= GS_ISOTP_MAX_PDU_SIZE).
 */
bool isotp_engine_start(struct isotp_engine *eng,
						uint8_t cmd,
						const uint8_t *tx_buf,
						uint16_t tx_len,
						uint8_t *rx_buf,
						uint16_t rx_cap,
						uint16_t timeout_ms);

/* Feed one received CAN frame (caller may pass unfiltered frames; engine filters rx_id). */
void isotp_engine_on_rx_frame(struct isotp_engine *eng, const struct isotp_can_frame *frame);

/* Drive TX/FC pacing and timeouts; call frequently in main loop. */
void isotp_engine_poll(struct isotp_engine *eng);

static inline bool isotp_engine_is_busy(const struct isotp_engine *eng)
{
	return eng->state != ISOTP_STATE_IDLE && eng->state != ISOTP_STATE_DONE;
}

static inline bool isotp_engine_is_done(const struct isotp_engine *eng)
{
	return eng->state == ISOTP_STATE_DONE && eng->have_result;
}

/* Compute elapsed time in 0.1 ms units (saturated to uint16_t max). */
uint16_t isotp_engine_elapsed_100us(const struct isotp_engine *eng);
