/*
 * Host unit tests for isotp_engine.c (run with ASan/UBSan).
 */

#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "isotp_engine.h"

struct mock_bus {
	uint32_t now_us;
	bool     tx_idle;
	bool     tx_fail;
	int      tx_fail_countdown;
	struct isotp_can_frame tx_log[64];
	size_t   tx_count;
};

static bool mock_send(void *ctx, const struct isotp_can_frame *frame)
{
	struct mock_bus *bus = (struct mock_bus *)ctx;
	if (bus->tx_fail) {
		return false;
	}
	if (bus->tx_fail_countdown > 0) {
		bus->tx_fail_countdown--;
		return false;
	}
	assert(bus->tx_count < 64U);
	bus->tx_log[bus->tx_count++] = *frame;
	return true;
}

static bool mock_tx_idle(void *ctx)
{
	struct mock_bus *bus = (struct mock_bus *)ctx;
	return bus->tx_idle;
}

static uint32_t mock_now_us(void *ctx)
{
	struct mock_bus *bus = (struct mock_bus *)ctx;
	return bus->now_us;
}

static struct gs_isotp_config default_cfg(void)
{
	struct gs_isotp_config cfg;
	memset(&cfg, 0, sizeof(cfg));
	cfg.tx_id = 0x7E0U;
	cfg.rx_id = 0x7E8U;
	cfg.flags = GS_ISOTP_CFG_ENABLE | GS_ISOTP_CFG_PAD_ENABLE |
				GS_ISOTP_CFG_HW_FILTER | GS_ISOTP_CFG_HANDLE_NRC78;
	cfg.pad_byte = 0x00U;
	cfg.rx_block_size = 0U;
	cfg.rx_st_min = 0U;
	cfg.max_wft = 3U;
	cfg.n_bs_ms = 500U;
	cfg.n_cr_ms = 500U;
	cfg.pending_ms = 2000U;
	cfg.max_pending_ms = 5000U;
	return cfg;
}

static struct isotp_hal make_hal(struct mock_bus *bus)
{
	struct isotp_hal hal = {
		.ctx = bus,
		.send_frame = mock_send,
		.tx_idle = mock_tx_idle,
		.now_us = mock_now_us,
	};
	return hal;
}

static struct isotp_can_frame make_rx(uint32_t id, bool ext, const uint8_t *data, uint8_t dlc)
{
	struct isotp_can_frame f;
	memset(&f, 0, sizeof(f));
	f.can_id = id;
	f.is_extended = ext;
	f.dlc = dlc;
	memcpy(f.data, data, dlc);
	return f;
}

static void test_sf_request_response(void)
{
	struct mock_bus bus = { .now_us = 1000U, .tx_idle = true };
	struct gs_isotp_config cfg = default_cfg();
	struct isotp_hal hal = make_hal(&bus);
	struct isotp_engine eng;
	uint8_t tx[2] = { 0x10, 0x85 };
	uint8_t rx[64];

	isotp_engine_init(&eng, &hal, &cfg);
	assert(isotp_engine_start(&eng, GS_ISOTP_CMD_REQUEST, tx, sizeof(tx), rx, sizeof(rx), 1000U));
	assert(bus.tx_count == 1U);
	assert(bus.tx_log[0].can_id == 0x7E0U);
	assert(bus.tx_log[0].dlc == 8U);
	assert(bus.tx_log[0].data[0] == 0x02U && bus.tx_log[0].data[1] == 0x10U && bus.tx_log[0].data[2] == 0x85U);
	assert(bus.tx_log[0].data[7] == 0x00U);

	/* Foreign ID and stale CF/FC must be ignored. */
	uint8_t foreign[8] = { 0x02, 0x50, 0x85, 0, 0, 0, 0, 0 };
	struct isotp_can_frame f1 = make_rx(0x7E9U, false, foreign, 8);
	isotp_engine_on_rx_frame(&eng, &f1);
	assert(isotp_engine_is_busy(&eng));

	uint8_t stale_cf[8] = { 0x21, 0xAA, 0, 0, 0, 0, 0, 0 };
	struct isotp_can_frame f2 = make_rx(0x7E8U, false, stale_cf, 8);
	isotp_engine_on_rx_frame(&eng, &f2);
	assert(isotp_engine_is_busy(&eng));

	bus.now_us += 1500U;
	uint8_t resp[8] = { 0x02, 0x50, 0x85, 0, 0, 0, 0, 0 };
	struct isotp_can_frame f3 = make_rx(0x7E8U, false, resp, 8);
	isotp_engine_on_rx_frame(&eng, &f3);

	assert(isotp_engine_is_done(&eng));
	assert(eng.status == GS_ISOTP_OK);
	assert(eng.rx_len == 2U);
	assert(rx[0] == 0x50U && rx[1] == 0x85U);
	assert(isotp_engine_elapsed_100us(&eng) == 15U);
}

static void test_hitachi_34_82_bs1_136_bytes(void)
{
	struct mock_bus bus = { .now_us = 0U, .tx_idle = true };
	struct gs_isotp_config cfg = default_cfg();
	struct isotp_hal hal = make_hal(&bus);
	struct isotp_engine eng;

	uint8_t tx[136];
	tx[0] = 0x34; tx[1] = 0x82; tx[2] = 0x00; tx[3] = 0x82; tx[4] = 0x00; tx[5] = 0x80;
	for (size_t i = 6; i < sizeof(tx); i++) {
		tx[i] = (uint8_t)((i * 37U) ^ 0x5AU);
	}
	uint8_t rx[64];

	isotp_engine_init(&eng, &hal, &cfg);
	assert(isotp_engine_start(&eng, GS_ISOTP_CMD_REQUEST, tx, sizeof(tx), rx, sizeof(rx), 2000U));

	/* FF sent immediately; must wait for ECU FC (30 01 00). */
	assert(bus.tx_count == 1U);
	assert(bus.tx_log[0].data[0] == 0x10U && bus.tx_log[0].data[1] == 0x88U);

	uint8_t ecu_reassembled[256];
	size_t ecu_pos = 0U;
	memcpy(ecu_reassembled, &bus.tx_log[0].data[2], 6U);
	ecu_pos = 6U;

	uint8_t fc_bs1[8] = { 0x30, 0x01, 0x00, 0, 0, 0, 0, 0 };
	uint8_t expected_sn = 1U;
	for (int cf = 0; cf < 19; cf++) {
		bus.now_us += 500U;
		struct isotp_can_frame f_fc = make_rx(0x7E8U, false, fc_bs1, 8);
		isotp_engine_on_rx_frame(&eng, &f_fc);
		assert(bus.tx_count == (size_t)(2 + cf));

		const struct isotp_can_frame *sent = &bus.tx_log[1 + cf];
		assert(sent->dlc == 8U);
		assert((sent->data[0] >> 4) == 0x2U);
		assert((sent->data[0] & 0x0FU) == expected_sn);
		expected_sn = (uint8_t)((expected_sn + 1U) & 0x0FU);

		size_t rem = sizeof(tx) - ecu_pos;
		size_t take = (rem > 7U) ? 7U : rem;
		memcpy(ecu_reassembled + ecu_pos, &sent->data[1], take);
		ecu_pos += take;
	}
	assert(ecu_pos == sizeof(tx));
	assert(memcmp(ecu_reassembled, tx, sizeof(tx)) == 0);
	assert(eng.state == ISOTP_STATE_RX_WAIT_START);

	/* ECU replies 02 74 02 after flash write. */
	bus.now_us += 4000U;
	uint8_t ok_sf[8] = { 0x02, 0x74, 0x02, 0, 0, 0, 0, 0 };
	struct isotp_can_frame f_ok = make_rx(0x7E8U, false, ok_sf, 8);
	isotp_engine_on_rx_frame(&eng, &f_ok);

	assert(isotp_engine_is_done(&eng));
	assert(eng.status == GS_ISOTP_OK);
	assert(eng.rx_len == 2U);
	assert(rx[0] == 0x74U && rx[1] == 0x02U);
}

static void test_hitachi_0x23_64byte_rx(void)
{
	struct mock_bus bus = { .now_us = 0U, .tx_idle = true };
	struct gs_isotp_config cfg = default_cfg();
	struct isotp_hal hal = make_hal(&bus);
	struct isotp_engine eng;

	uint8_t req[7] = { 0x23, 0x00, 0x00, 0x82, 0x00, 0x00, 0x3F };
	uint8_t expected[64];
	expected[0] = 0x63;
	for (size_t i = 1; i < sizeof(expected); i++) {
		expected[i] = (uint8_t)(i + 0x10U);
	}
	uint8_t rx[128];

	isotp_engine_init(&eng, &hal, &cfg);
	assert(isotp_engine_start(&eng, GS_ISOTP_CMD_REQUEST, req, sizeof(req), rx, sizeof(rx), 2000U));
	assert(bus.tx_count == 1U);

	/* ECU sends FF (len=64, 6 bytes) */
	uint8_t ff[8] = { 0x10, 64 };
	memcpy(&ff[2], expected, 6U);
	struct isotp_can_frame f_ff = make_rx(0x7E8U, false, ff, 8);
	isotp_engine_on_rx_frame(&eng, &f_ff);

	/* Engine must immediately send FC 30 00 00 padded to 8 bytes. */
	assert(bus.tx_count == 2U);
	assert(bus.tx_log[1].dlc == 8U);
	assert(bus.tx_log[1].data[0] == 0x30U && bus.tx_log[1].data[1] == 0x00U && bus.tx_log[1].data[2] == 0x00U);

	/* ECU streams 9 CFs (58 bytes remaining: 8*7 + 2 = 58) */
	size_t off = 6U;
	uint8_t sn = 1U;
	while (off < sizeof(expected)) {
		uint8_t cf[8];
		memset(cf, 0, sizeof(cf));
		cf[0] = (uint8_t)(0x20U | (sn & 0x0FU));
		size_t rem = sizeof(expected) - off;
		size_t chunk = (rem > 7U) ? 7U : rem;
		memcpy(&cf[1], expected + off, chunk);
		off += chunk;
		sn = (uint8_t)((sn + 1U) & 0x0FU);
		struct isotp_can_frame f_cf = make_rx(0x7E8U, false, cf, 8);
		isotp_engine_on_rx_frame(&eng, &f_cf);
	}

	assert(isotp_engine_is_done(&eng));
	assert(eng.status == GS_ISOTP_OK);
	assert(eng.rx_len == 64U);
	assert(memcmp(rx, expected, 64U) == 0);
}

static void test_stmin_us_and_rx_bs(void)
{
	struct mock_bus bus = { .now_us = 0xFFFFFF00U, .tx_idle = false }; /* test wraparound too! */
	struct gs_isotp_config cfg = default_cfg();
	cfg.rx_block_size = 2U;
	struct isotp_hal hal = make_hal(&bus);
	struct isotp_engine eng;

	uint8_t tx[20];
	memset(tx, 0xAB, sizeof(tx));
	uint8_t rx[64];

	isotp_engine_init(&eng, &hal, &cfg);
	assert(isotp_engine_start(&eng, GS_ISOTP_CMD_SEND_ONLY, tx, sizeof(tx), rx, sizeof(rx), 1000U));
	assert(bus.tx_count == 1U);

	/* Peer sends FC BS=0, STmin=0xF5 (500 us). */
	uint8_t fc[8] = { 0x30, 0x00, 0xF5, 0, 0, 0, 0, 0 };
	struct isotp_can_frame f_fc = make_rx(0x7E8U, false, fc, 8);
	isotp_engine_on_rx_frame(&eng, &f_fc);
	/* CF1 sent immediately, CF2 waits for tx_idle + 500 us. */
	assert(bus.tx_count == 2U);

	bus.now_us += 600U; /* wraps past 0xFFFFFFFF! */
	isotp_engine_poll(&eng);
	assert(bus.tx_count == 2U); /* still waiting for tx_idle */

	bus.tx_idle = true;
	isotp_engine_poll(&eng);
	assert(bus.tx_count == 2U); /* idle reached, now pace 500 us from idle */

	bus.now_us += 499U;
	isotp_engine_poll(&eng);
	assert(bus.tx_count == 2U);

	bus.now_us += 1U;
	isotp_engine_poll(&eng);
	assert(bus.tx_count == 3U);
	assert(isotp_engine_is_done(&eng));
	assert(eng.status == GS_ISOTP_OK);

	/* Also verify RX multi-block with rx_block_size=2 (FF + 4 CFs -> 34 bytes). */
	bus.tx_count = 0U;
	uint8_t req[2] = { 0x22, 0x01 };
	uint8_t expected[34];
	for (unsigned i = 0; i < sizeof(expected); i++) {
		expected[i] = (uint8_t)(0x40U + i);
	}
	assert(isotp_engine_start(&eng, GS_ISOTP_CMD_REQUEST, req, sizeof(req), rx, sizeof(rx), 1000U));
	assert(bus.tx_count == 1U); /* SF request */

	uint8_t ff[8] = { 0x10, 34, expected[0], expected[1], expected[2], expected[3], expected[4], expected[5] };
	struct isotp_can_frame f_ff = make_rx(0x7E8U, false, ff, 8);
	isotp_engine_on_rx_frame(&eng, &f_ff);
	/* FC #1 after FF: BS=2 */
	assert(bus.tx_count == 2U);
	assert(bus.tx_log[1].data[0] == 0x30U && bus.tx_log[1].data[1] == 2U);

	for (unsigned cf_idx = 0; cf_idx < 4U; cf_idx++) {
		uint8_t cf[8] = { (uint8_t)(0x20U | (cf_idx + 1U)) };
		unsigned off = 6U + cf_idx * 7U;
		for (unsigned b = 0; b < 7U && off + b < sizeof(expected); b++) {
			cf[1U + b] = expected[off + b];
		}
		struct isotp_can_frame f_cf = make_rx(0x7E8U, false, cf, 8);
		isotp_engine_on_rx_frame(&eng, &f_cf);
		if (cf_idx == 0U) {
			assert(bus.tx_count == 2U); /* no FC after CF1 */
		} else if (cf_idx == 1U) {
			assert(bus.tx_count == 3U); /* FC #2 after CF2 (BS=2 boundary) */
			assert(bus.tx_log[2].data[0] == 0x30U && bus.tx_log[2].data[1] == 2U);
		} else if (cf_idx == 2U) {
			assert(bus.tx_count == 3U); /* no FC after CF3 */
		} else {
			assert(bus.tx_count == 3U); /* final CF4 on BS=2 boundary must NOT emit extra FC */
		}
	}
	assert(isotp_engine_is_done(&eng));
	assert(eng.status == GS_ISOTP_OK);
	assert(eng.rx_len == sizeof(expected));
	assert(memcmp(rx, expected, sizeof(expected)) == 0);
}

static void test_nrc78_handling(void)
{
	struct mock_bus bus = { .now_us = 0U, .tx_idle = true };
	struct gs_isotp_config cfg = default_cfg();
	struct isotp_hal hal = make_hal(&bus);
	struct isotp_engine eng;
	uint8_t tx[5] = { 0x31, 0x81, 0x82, 0xF0, 0x5A };
	uint8_t rx[64];

	isotp_engine_init(&eng, &hal, &cfg);
	assert(isotp_engine_start(&eng, GS_ISOTP_CMD_REQUEST, tx, sizeof(tx), rx, sizeof(rx), 1000U));

	uint8_t pend[8] = { 0x03, 0x7F, 0x31, 0x78, 0, 0, 0, 0 };
	struct isotp_can_frame f_p = make_rx(0x7E8U, false, pend, 8);
	bus.now_us += 900000U;
	isotp_engine_on_rx_frame(&eng, &f_p);
	assert(isotp_engine_is_busy(&eng));

	bus.now_us += 1500000U;
	isotp_engine_poll(&eng);
	assert(isotp_engine_is_busy(&eng)); /* extended by pending_ms=2000 */

	uint8_t ok[8] = { 0x03, 0x71, 0x81, 0x02, 0, 0, 0, 0 };
	struct isotp_can_frame f_ok = make_rx(0x7E8U, false, ok, 8);
	isotp_engine_on_rx_frame(&eng, &f_ok);
	assert(isotp_engine_is_done(&eng));
	assert(eng.status == GS_ISOTP_OK);
	assert(eng.rx_len == 3U && rx[0] == 0x71U && rx[2] == 0x02U);

	/* 4-byte response starting with 7F <sid> 78 must NOT be swallowed as NRC 0x78. */
	bus.tx_count = 0U;
	assert(isotp_engine_start(&eng, GS_ISOTP_CMD_REQUEST, tx, sizeof(tx), rx, sizeof(rx), 1000U));
	uint8_t non_nrc[8] = { 0x04, 0x7F, 0x31, 0x78, 0x99, 0, 0, 0 };
	struct isotp_can_frame f_non = make_rx(0x7E8U, false, non_nrc, 8);
	isotp_engine_on_rx_frame(&eng, &f_non);
	assert(isotp_engine_is_done(&eng));
	assert(eng.status == GS_ISOTP_OK);
	assert(eng.rx_len == 4U && rx[3] == 0x99U);

	/* Exhausting max_pending_ms returns GS_ISOTP_ERR_PENDING_MAX. */
	cfg.max_pending_ms = 3000U;
	isotp_engine_init(&eng, &hal, &cfg);
	assert(isotp_engine_start(&eng, GS_ISOTP_CMD_REQUEST, tx, sizeof(tx), rx, sizeof(rx), 1000U));
	bus.now_us += 2500000U;
	isotp_engine_on_rx_frame(&eng, &f_p);
	assert(isotp_engine_is_busy(&eng));
	bus.now_us += 600000U;
	isotp_engine_on_rx_frame(&eng, &f_p);
	assert(isotp_engine_is_done(&eng) && eng.status == GS_ISOTP_ERR_PENDING_MAX);
}

static void test_errors_and_timeouts(void)
{
	struct mock_bus bus = { .now_us = 0U, .tx_idle = true };
	struct gs_isotp_config cfg = default_cfg();
	struct isotp_hal hal = make_hal(&bus);
	struct isotp_engine eng;
	uint8_t tx[16];
	uint8_t rx[64];
	memset(tx, 0x11, sizeof(tx));

	/* 1. N_Bs timeout */
	isotp_engine_init(&eng, &hal, &cfg);
	isotp_engine_start(&eng, GS_ISOTP_CMD_REQUEST, tx, sizeof(tx), rx, sizeof(rx), 1000U);
	bus.now_us += 500000U;
	isotp_engine_poll(&eng);
	assert(isotp_engine_is_done(&eng) && eng.status == GS_ISOTP_ERR_N_BS_TIMEOUT);

	/* 2. FC WAIT limit exceeded */
	bus.tx_count = 0U;
	isotp_engine_start(&eng, GS_ISOTP_CMD_REQUEST, tx, sizeof(tx), rx, sizeof(rx), 1000U);
	uint8_t fc_wait[8] = { 0x31, 0, 0, 0, 0, 0, 0, 0 };
	struct isotp_can_frame fw = make_rx(0x7E8U, false, fc_wait, 8);
	for (int i = 0; i < 3; i++) {
		isotp_engine_on_rx_frame(&eng, &fw);
		assert(isotp_engine_is_busy(&eng));
	}
	isotp_engine_on_rx_frame(&eng, &fw);
	assert(isotp_engine_is_done(&eng) && eng.status == GS_ISOTP_ERR_WFT);

	/* 3. RX overflow sends FC 0x32 */
	bus.tx_count = 0U;
	uint8_t small_req[2] = { 0x22, 0x01 };
	isotp_engine_start(&eng, GS_ISOTP_CMD_REQUEST, small_req, 2, rx, 16U, 1000U);
	uint8_t big_ff[8] = { 0x10, 0x40, 1, 2, 3, 4, 5, 6 };
	struct isotp_can_frame fb = make_rx(0x7E8U, false, big_ff, 8);
	isotp_engine_on_rx_frame(&eng, &fb);
	assert(isotp_engine_is_done(&eng) && eng.status == GS_ISOTP_ERR_OVERFLOW);
	assert(bus.tx_count == 2U && bus.tx_log[1].data[0] == 0x32U);

	/* 4. CF sequence mismatch */
	bus.tx_count = 0U;
	isotp_engine_start(&eng, GS_ISOTP_CMD_REQUEST, small_req, 2, rx, sizeof(rx), 1000U);
	uint8_t ff[8] = { 0x10, 14, 1, 2, 3, 4, 5, 6 };
	struct isotp_can_frame f_ff = make_rx(0x7E8U, false, ff, 8);
	isotp_engine_on_rx_frame(&eng, &f_ff);
	uint8_t bad_cf[8] = { 0x22, 7, 8, 9, 10, 11, 12, 13 };
	struct isotp_can_frame f_bad = make_rx(0x7E8U, false, bad_cf, 8);
	isotp_engine_on_rx_frame(&eng, &f_bad);
	assert(isotp_engine_is_done(&eng) && eng.status == GS_ISOTP_ERR_SEQ);

	/* 5. STmin > 0 with dead bus (tx_idle stays false) must time out cleanly */
	bus.tx_count = 0U;
	bus.tx_idle = false;
	isotp_engine_start(&eng, GS_ISOTP_CMD_SEND_ONLY, tx, sizeof(tx), rx, sizeof(rx), 1000U);
	uint8_t fc_st[8] = { 0x30, 0x00, 0x01, 0, 0, 0, 0, 0 }; /* BS=0, STmin=1ms */
	struct isotp_can_frame f_st = make_rx(0x7E8U, false, fc_st, 8);
	isotp_engine_on_rx_frame(&eng, &f_st);
	assert(isotp_engine_is_busy(&eng));
	bus.now_us += 500000U; /* >= n_bs_ms (500 ms) */
	isotp_engine_poll(&eng);
	assert(isotp_engine_is_done(&eng) && eng.status == GS_ISOTP_ERR_CAN_TX);

	/* 6. max_wft == 255 must NOT overflow uint8_t counter */
	cfg.max_wft = 255U;
	bus.tx_count = 0U;
	bus.tx_idle = true;
	isotp_engine_init(&eng, &hal, &cfg);
	isotp_engine_start(&eng, GS_ISOTP_CMD_REQUEST, tx, sizeof(tx), rx, sizeof(rx), 1000U);
	for (int i = 0; i < 255; i++) {
		isotp_engine_on_rx_frame(&eng, &fw);
		assert(isotp_engine_is_busy(&eng));
	}
	isotp_engine_on_rx_frame(&eng, &fw);
	assert(isotp_engine_is_done(&eng) && eng.status == GS_ISOTP_ERR_WFT);

	/* 7. STmin = 127 ms with shorter n_bs_ms = 50 ms must not trip ERR_CAN_TX */
	cfg = default_cfg();
	cfg.n_bs_ms = 50U;
	bus.tx_count = 0U;
	bus.tx_idle = true;
	bus.tx_fail_countdown = 0;
	isotp_engine_init(&eng, &hal, &cfg);
	isotp_engine_start(&eng, GS_ISOTP_CMD_SEND_ONLY, tx, sizeof(tx), rx, sizeof(rx), 1000U);
	uint8_t fc_127[8] = { 0x30, 0x00, 0x7F, 0, 0, 0, 0, 0 }; /* BS=0, STmin=127ms */
	struct isotp_can_frame f_127 = make_rx(0x7E8U, false, fc_127, 8);
	isotp_engine_on_rx_frame(&eng, &f_127);
	assert(bus.tx_count == 2U); /* FF + CF1 */
	isotp_engine_poll(&eng); /* tx_idle=true -> starts 127ms STmin window */
	bus.now_us += 127000U;
	bus.tx_fail_countdown = 1; /* transient mailbox full right after STmin expires */
	isotp_engine_poll(&eng);
	assert(isotp_engine_is_busy(&eng)); /* must NOT fail with ERR_CAN_TX */
	bus.now_us += 1000U;
	isotp_engine_poll(&eng);
	assert(isotp_engine_is_done(&eng) && eng.status == GS_ISOTP_OK);
}

int main(void)
{
	test_sf_request_response();
	test_hitachi_34_82_bs1_136_bytes();
	test_hitachi_0x23_64byte_rx();
	test_stmin_us_and_rx_bs();
	test_nrc78_handling();
	test_errors_and_timeouts();
	printf("ALL isotp_engine host C tests passed!\n");
	return 0;
}
