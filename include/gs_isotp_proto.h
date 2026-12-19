/*
 * Hardware ISO 15765-2 (ISO-TP) USB wire protocol extension for candleLight_fw.
 *
 * Keeps standard gs_usb USB descriptors (VID 0x1D50, PID 0x606F, EP1 IN, EP2 OUT,
 * Interface 1 DFU runtime, WinUSB WCID) 100% unchanged. When disabled (default at
 * boot and after any GS_USB_BREQ_MODE reset/start), the device behaves identically
 * to stock candleLight. When enabled via GS_USB_BREQ_ISOTP_CONFIG, EP2 OUT and
 * EP1 IN carry framed ISO-TP PDU requests/responses while the MCU handles all
 * FF/CF/FC turnarounds locally on CAN.
 */

#pragma once

#include <stdint.h>

#ifdef __GNUC__
#define GS_ISOTP_PACKED __attribute__((packed))
#else
#define GS_ISOTP_PACKED
#endif

/* Vendor control requests on Interface 0 (EP0), chosen above upstream gs_usb (0..32). */
#define GS_USB_BREQ_ISOTP_INFO   0x50U /* IN  16 bytes: struct gs_isotp_info */
#define GS_USB_BREQ_ISOTP_CONFIG 0x51U /* OUT 24 bytes: struct gs_isotp_config */
#define GS_USB_BREQ_ISOTP_RESET  0x52U /* OUT  4 bytes: struct gs_isotp_reset (abort/flush) */

#define GS_ISOTP_MAGIC_0         'I'
#define GS_ISOTP_MAGIC_1         'S'
#define GS_ISOTP_MAGIC_2         'O'
#define GS_ISOTP_MAGIC_3         'T'
#define GS_ISOTP_PROTOCOL_VER    1U
#define GS_ISOTP_MAX_PDU_SIZE    512U

/* Capability bits reported in gs_isotp_info.features */
#define GS_ISOTP_FEAT_HW_FILTER  (1U << 0)
#define GS_ISOTP_FEAT_NRC78      (1U << 1)
#define GS_ISOTP_FEAT_EXTENDED   (1U << 2)
#define GS_ISOTP_FEAT_STMIN_US   (1U << 3)

/* Config flags passed in gs_isotp_config.flags */
#define GS_ISOTP_CFG_ENABLE       (1U << 0)
#define GS_ISOTP_CFG_EXTENDED_ID  (1U << 1)
#define GS_ISOTP_CFG_PAD_ENABLE   (1U << 2)
#define GS_ISOTP_CFG_HW_FILTER    (1U << 3)
#define GS_ISOTP_CFG_HANDLE_NRC78 (1U << 4)

/* Bulk packet header magic ('I', 'T') */
#define GS_ISOTP_PKT_MAGIC_0     0x49U
#define GS_ISOTP_PKT_MAGIC_1     0x54U

/* Bulk commands (gs_isotp_req_hdr.cmd) */
enum gs_isotp_cmd {
	GS_ISOTP_CMD_REQUEST   = 1, /* drain RX, TX PDU, RX response PDU (+ optional NRC 0x78) */
	GS_ISOTP_CMD_SEND_ONLY = 2, /* TX PDU only, return OK when last frame is queued */
	GS_ISOTP_CMD_RECV_ONLY = 3, /* RX one PDU within timeout_ms */
	GS_ISOTP_CMD_FLUSH     = 4, /* drain RX FIFO and reset FSM */
};

/* Bulk response status codes (gs_isotp_resp_hdr.status) */
enum gs_isotp_status {
	GS_ISOTP_OK               = 0,
	GS_ISOTP_ERR_TIMEOUT      = 1,
	GS_ISOTP_ERR_N_BS_TIMEOUT = 2,
	GS_ISOTP_ERR_N_CR_TIMEOUT = 3,
	GS_ISOTP_ERR_OVERFLOW     = 4,
	GS_ISOTP_ERR_SEQ          = 5,
	GS_ISOTP_ERR_WFT          = 6,
	GS_ISOTP_ERR_BAD_FRAME    = 7,
	GS_ISOTP_ERR_CAN_TX       = 8,
	GS_ISOTP_ERR_BAD_ARG      = 9,
	GS_ISOTP_ERR_PENDING_MAX  = 10,
	GS_ISOTP_ERR_CANCELLED    = 11,
};

struct GS_ISOTP_PACKED gs_isotp_info {
	uint8_t  magic[4];
	uint16_t version;
	uint16_t max_pdu_size;
	uint32_t features;
	uint8_t  active;
	uint8_t  usb_mps;
	uint16_t reserved;
};

struct GS_ISOTP_PACKED gs_isotp_config {
	uint32_t tx_id;
	uint32_t rx_id;
	uint32_t flags;
	uint8_t  pad_byte;
	uint8_t  rx_block_size;
	uint8_t  rx_st_min;
	uint8_t  max_wft;
	uint16_t n_bs_ms;
	uint16_t n_cr_ms;
	uint16_t pending_ms;
	uint16_t max_pending_ms;
};

struct GS_ISOTP_PACKED gs_isotp_reset {
	uint32_t flags;
};

struct GS_ISOTP_PACKED gs_isotp_req_hdr {
	uint8_t  magic[2];
	uint8_t  seq;
	uint8_t  cmd;
	uint16_t tx_len;
	uint16_t timeout_ms;
};

struct GS_ISOTP_PACKED gs_isotp_resp_hdr {
	uint8_t  magic[2];
	uint8_t  seq;
	uint8_t  status;
	uint16_t rx_len;
	uint16_t elapsed_100us;
};

typedef char gs_isotp_check_info_size[(sizeof(struct gs_isotp_info) == 16U) ? 1 : -1];
typedef char gs_isotp_check_cfg_size[(sizeof(struct gs_isotp_config) == 24U) ? 1 : -1];
typedef char gs_isotp_check_rst_size[(sizeof(struct gs_isotp_reset) == 4U) ? 1 : -1];
typedef char gs_isotp_check_req_size[(sizeof(struct gs_isotp_req_hdr) == 8U) ? 1 : -1];
typedef char gs_isotp_check_resp_size[(sizeof(struct gs_isotp_resp_hdr) == 8U) ? 1 : -1];
