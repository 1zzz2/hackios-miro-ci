/*
 * boot-arg bt=N: the WCN7861 (Peach, Brahma firmware) Bluetooth half brought up by the kernel alone, over SE14 (annibale_bt_uart.c). It
 * starts from mhi_pcie.c once mhi_pcie_power.c has the chip's supplies on and BT_EN high (pcie=N pcie_power=1
 * pcie_bt_en=1), in a thread of its own, so the Wi-Fi bring-up goes on beside it. Each step is on top of the one
 * before:
 *
 *   bt=1  SE14 checked (UART protocol, FIFO interface), clocked and set up for 115200 baud
 *   bt=2  the ROM answers: Qualcomm's version request (product, ROM and SoC versions); oversampling 16, then 32
 *   bt=3  Linux btqca.c's qca_uart_setup for WCN7850: rampatch hmtbtfw<rom>.tlv, board id, NVM hmtnv<rom>.b<board>
 *         (hmtnv<rom>.bin without a match) from fw/ of the RAM disk (package.py BT_FW=1), SoC logging off, HCI Reset,
 *         the firmware's build string, Read_BD_ADDR, Read_Local_Version, a 10 s LE scan
 *   bt=4  instead of the kernel's LE scan, hand the initialized chip to iOS's bluetoothd (annibale_bt_ios.c)
 *
 * Every line starts with "bt: "; a step that fails says what it read, then "bt: stop: ...", and the thread ends.
 * The ROM starts at 115200. With bt_baud=3000000, select the download rate before the rampatch and
 * carry it into NVM tag 17. Tag 17 and tag 27 keep controller sleep disabled.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <sys/sysctl.h>

#include "annibale_bt_private.h"

extern const uint8_t *annibale_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
extern void AnnibaleBTGetAddress(uint8_t out[6]);
extern kern_return_t thread_terminate(thread_t thread);

#define H4_COMMAND              0x01
#define H4_ACL                  0x02
#define H4_SCO                  0x03
#define H4_EVENT                0x04
/* btqca.c QCA_DEBUG_HANDLE: the SoC's own log comes as ACL packets on this handle */
#define QCA_DEBUG_HANDLE        0x2edc
#define EV_COMMAND_COMPLETE     0x0e
#define EV_COMMAND_STATUS       0x0f
#define EV_LE_META              0x3e
#define LE_ADVERTISING_REPORT   0x02

#define OP_RESET                0x0c03
#define OP_SET_EVENT_MASK       0x0c01
#define OP_READ_LOCAL_VERSION   0x1001
#define OP_READ_BD_ADDR         0x1009
#define OP_LE_SCAN_PARAMETERS   0x200b
#define OP_LE_SCAN_ENABLE       0x200c
#define OP_QCA_LOGGING          0xfc17
#define OP_QCA_SET_BAUDRATE     0xfc48

/* Qualcomm's EDL commands, all behind opcode 0xfc00; WCN3991 and later answer with Command Complete, whose return
 * parameters (ev[6] on) are cresp (0 = done) and the request type again */
#define OP_EDL                  0xfc00
#define EDL_PATCH_TLV           0x1e
#define EDL_VERSION             0x19
#define EDL_BUILD_INFO          0x20
#define EDL_BOARD_ID            0x23
#define EDL_SEGMENT             243

#define NVM_TAG_BD_ADDR         2
#define NVM_TAG_HCI             17
#define NVM_TAG_DEEP_SLEEP      27

#define SCAN_SECONDS            10
#define SCAN_KEPT               32

static struct {
	uint32_t product, soc;
	uint16_t patch, rom, board;
	uint8_t rom_ver;
} chip;

SYSCTL_DECL(_kern_annibale);
static uint32_t bt_piece;
SYSCTL_UINT(_kern_annibale, OID_AUTO, bt_piece, CTLFLAG_RD | CTLFLAG_LOCKED, &bt_piece, 0,
    "Bluetooth firmware pieces sent");

static void
ms(uint32_t n)
{
	delay_for_interval(n, NSEC_PER_MSEC);
}

static uint64_t
hci_deadline(uint32_t wait_ms)
{
	uint64_t span;

	nanoseconds_to_absolutetime((uint64_t)wait_ms * NSEC_PER_MSEC, &span);
	return mach_absolute_time() + span;
}

/*
 * 12-17: after a TX stall recovery the chip can fail to answer the HCI Reset that follows the NVM (the chip is
 * still busy, or a late/partial event in rx_buf, e.g. 4 bytes of a Command Complete, keeps hci_event waiting for
 * the rest while the real answer sits behind it). Retry the Reset after a pause, dropping whatever is stuck in
 * rx_buf first. Commands after the Reset are retried only when a TX recovery happened in this boot.
 * TUNABLE boot args: bt_reset_retries (extra attempts, default 3), bt_reset_timeout_ms (3000),
 * bt_reset_retry_delay_ms (400), bt_followup_retries (extra attempts, default 2).
 */
static uint32_t bt_reset_retries = 3, bt_reset_timeout_ms = 3000, bt_reset_retry_delay_ms = 400;
static uint32_t bt_followup_retries = 2;
/* On a bring-up retry attempt the ROM after the BT_EN cycle answers EDL_VERSION late (y17m1: the 21-byte CC
 * arrived after the 500 ms window, the last byte during the 400 ms retry pause). Give commands this allowance then. */
static uint32_t bt_retry_cmd_timeout_ms = 2500;
/* On a command timeout whose rx_buf holds a partial H4 event (1-3 bytes short), stay quiet this long: the
 * SE14 RX packer then flushes its last partial word (the 21st byte of the EDL_VERSION reply in y17m1/y17q1). */
static uint32_t bt_rx_tail_wait_ms = 400;
/* Partial event held: resend the same command this many times (the TX flushes the RX packer tail, which
 * completes the old event). After the quiet wait fails this is the path that worked in y17t1 for rom_version. */
static uint32_t bt_partial_resends = 2, bt_partial_retry_delay_ms = 400, bt_partial_after_wait_ms = 500;
static uint32_t bt_retry_cfg_loaded;

static void
bt_retry_config(void)
{
	uint32_t v;

	if (bt_retry_cfg_loaded) {
		return;
	}
	bt_retry_cfg_loaded = 1;
	if (PE_parse_boot_argn("bt_reset_retries", &v, sizeof(v))) bt_reset_retries = v;
	if (PE_parse_boot_argn("bt_reset_timeout_ms", &v, sizeof(v)) && v >= 100) bt_reset_timeout_ms = v;
	if (PE_parse_boot_argn("bt_reset_retry_delay_ms", &v, sizeof(v))) bt_reset_retry_delay_ms = v;
	if (PE_parse_boot_argn("bt_followup_retries", &v, sizeof(v))) bt_followup_retries = v;
	if (PE_parse_boot_argn("bt_retry_cmd_timeout_ms", &v, sizeof(v)) && v >= 100) bt_retry_cmd_timeout_ms = v;
	if (PE_parse_boot_argn("bt_rx_tail_wait_ms", &v, sizeof(v))) bt_rx_tail_wait_ms = v;
	if (PE_parse_boot_argn("bt_partial_resends", &v, sizeof(v))) bt_partial_resends = v;
	if (PE_parse_boot_argn("bt_partial_retry_delay_ms", &v, sizeof(v))) bt_partial_retry_delay_ms = v;
	if (PE_parse_boot_argn("bt_partial_after_wait_ms", &v, sizeof(v)) && v >= 50) bt_partial_after_wait_ms = v;
	bt_say("bt: reset retry config: reset_retries=%u timeout=%u ms delay=%u ms followup_retries=%u retry_cmd_timeout=%u ms rx_tail_wait=%u ms partial_resends=%u (after a TX recovery only)\n",
	    bt_reset_retries, bt_reset_timeout_ms, bt_reset_retry_delay_ms, bt_followup_retries, bt_retry_cmd_timeout_ms, bt_rx_tail_wait_ms, bt_partial_resends);
}

/* 1 normally; 1 + bt_followup_retries after a TX recovery happened in this boot, or on a bring-up retry
 * attempt (k >= 2: the ROM after a power cycle may need a moment; the same goes for the commands after reset). */
static bool bt_in_retry_attempt;
static unsigned
bt_followup_attempts(void)
{
	return 1 + ((annibale_bt_uart_tx_recoveries() != 0 || bt_in_retry_attempt) ? bt_followup_retries : 0);
}

/* A command's wait: the usual value, or the larger retry-attempt allowance (bt_retry_cmd_timeout_ms). */
static uint32_t
bt_cmd_timeout(uint32_t normal_ms)
{
	return bt_in_retry_attempt && bt_retry_cmd_timeout_ms > normal_ms ? bt_retry_cmd_timeout_ms : normal_ms;
}

/* Say what was stuck in rx_buf (usually a partial event), drop it, wait before the next attempt. */
static void
bt_retry_pause(const char *what, unsigned retry, unsigned attempts)
{
	uint32_t hv = 0, need = 0;
	const uint8_t *rx = annibale_bt_uart_rx(&hv);
	bool partial = hv >= 3 && rx[0] == H4_EVENT && hv < 3u + rx[2] && 3u + rx[2] - hv <= 8;

	if (partial) {
		need = 3u + rx[2];
		/* Keep a partial H4 event: the next command's TX makes the RX packer flush its tail, which completes
		 * this event before the new answer (y17m1/y17q1). Dropping it as before loses the whole reply. */
		annibale_bt_hex("rx partial event kept before retry", rx, hv);
		bt_say("bt: %s: retry %u/%u in %u ms (keeping partial event %u/%u bytes; tail expected with the next TX)\n",
		    what, retry, attempts - 1, bt_reset_retry_delay_ms, hv, need);
	} else {
		if (hv) annibale_bt_hex("rx dropped before retry", rx, hv);
		bt_say("bt: %s: retry %u/%u in %u ms (rx %u bytes dropped)\n", what, retry, attempts - 1, bt_reset_retry_delay_ms, hv);
		if (hv) annibale_bt_uart_take(hv);
	}
	ms(bt_reset_retry_delay_ms);
}

/*
 * Read the next HCI event into ev before the absolute deadline. Return its length or zero on timeout.
 *
 * ACL and SCO packets ahead of it are skipped whole, by their own length. After the rampatch the SoC sends its log
 * as ACL packets on QCA_DEBUG_HANDLE, and their payload holds 04 bytes: taking such a byte for an event's start
 * reads the wrong length and swallows the real event behind it (an HCI Reset's Command Complete, for one). Bytes
 * outside any packet (in-band sleep FC/FD/FE, line noise) are dropped; the first few runs are shown.
 */
static uint32_t
hci_event(uint8_t *ev, uint32_t max, uint64_t deadline)
{
	static uint32_t log_packets;
	uint32_t shown = 0;

	while (mach_absolute_time() < deadline) {
		uint32_t have, skip = 0, whole = 0;
		const uint8_t *rx = annibale_bt_uart_rx(&have);

		while (skip < have && rx[skip] != H4_EVENT && rx[skip] != H4_ACL && rx[skip] != H4_SCO) {
			if (rx[skip] == 0xfd) {
				uint8_t ack = 0xfc;

				(void)annibale_bt_uart_write(&ack, 1);
			}
			skip++;
		}
		if (skip) {
			if (shown++ < 4) {
				annibale_bt_hex("not an event, dropped", rx, skip);
			}
			annibale_bt_uart_take(skip);
			rx = annibale_bt_uart_rx(&have);
		}
		if (have >= 5 && rx[0] == H4_ACL) {
			whole = 5u + (rx[3] | (uint32_t)rx[4] << 8);
		} else if (have >= 4 && rx[0] == H4_SCO) {
			whole = 4u + rx[3];
		}
		if (whole > BT_UART_RX_BYTES - 4) {
			/* longer than the receive buffer can collect, so not a packet: the type byte was noise */
			annibale_bt_uart_take(1);
			continue;
		}
		if (whole != 0 && have >= whole) {
			if (rx[0] == H4_ACL && (rx[1] | rx[2] << 8) == QCA_DEBUG_HANDLE) {
				if (log_packets++ < 2) {
					annibale_bt_hex("SoC log packet, skipped", rx, whole);
				}
			} else if (shown++ < 4) {
				annibale_bt_hex("not an event, skipped", rx, whole);
			}
			annibale_bt_uart_take(whole);
			continue;
		}
		if (have >= 3 && rx[0] == H4_EVENT && have >= 3u + rx[2]) {
			uint32_t n = 3u + rx[2], kept = n < max ? n : max;

			memcpy(ev, rx, kept);
			annibale_bt_uart_take(n);
			return kept;
		}
		if (annibale_bt_uart_poll() == 0) {
			delay_for_interval(100, NSEC_PER_USEC);
		}
	}
	return 0;
}

static bool
hci_send(uint16_t op, const uint8_t *param, uint32_t n)
{
	uint8_t packet[4 + 255];

	packet[0] = H4_COMMAND;
	packet[1] = (uint8_t)op;
	packet[2] = (uint8_t)(op >> 8);
	packet[3] = (uint8_t)n;
	if (n) {
		memcpy(packet + 4, param, n);
	}
	if (!annibale_bt_uart_write(packet, 4 + n)) {
		bt_say("bt: command %#06x was not sent\n", op);
		return false;
	}
	return true;
}

/* A partial H4 event in rx_buf: the header is complete but the payload is 1-8 bytes short. The SE14 RX packer
 * can hold a trailing partial word back until it is idle (or the next RX activity); a quiet wait then lets
 * it surface (y17q1: 20 of 21 bytes of the EDL_VERSION Command Complete arrived in the window, the last 0x40
 * during the 400 ms pause after the timeout). */
static bool
hci_rx_partial_event(uint32_t *have_out, uint32_t *need_out)
{
	uint32_t have = 0;
	const uint8_t *rx = annibale_bt_uart_rx(&have);
	uint32_t need;

	if (have < 3 || rx[0] != H4_EVENT) {
		return false;
	}
	need = 3u + rx[2];
	if (have >= need || need - have > 8) {
		return false;
	}
	*have_out = have;
	*need_out = need;
	return true;
}

/* An HCI command and the events until its Command Complete or Command Status, which ends in ev: its length, 0 when
 * none came in wait_ms. Other events on the way are shown. */
static uint32_t
hci_cmd(uint16_t op, const uint8_t *param, uint32_t n, uint8_t *ev, uint32_t max, uint32_t wait_ms)
{
	if (!hci_send(op, param, n)) {
		return 0;
	}
	uint64_t deadline = hci_deadline(wait_ms);
	unsigned shown = 0, partial_resends = 0;

	for (;;) {
		uint32_t got = hci_event(ev, max, deadline);

		if (got == 0) {
			uint32_t have = 0, need = 0;

			if (hci_rx_partial_event(&have, &need)) {
				bt_say("bt: command %#06x: partial event %u/%u bytes after %u ms; quiet wait %u ms for its tail\n",
				    op, have, need, wait_ms, bt_rx_tail_wait_ms);
				ms(bt_rx_tail_wait_ms);
				got = hci_event(ev, max, hci_deadline(500));
				if (got != 0) {
					bt_say("bt: command %#06x: tail came after the quiet wait (%u bytes event)\n", op, got);
				}
			}
			/* Still partial: hold those bytes and send the same command again. Its TX makes the RX packer
			 * flush the tail, which completes the old event before the new answer (y17t1: this worked for
			 * rom_version; do it here so board_id and every NVM/rampatch hci_cmd gets it too). */
			while (got == 0 && partial_resends < bt_partial_resends && hci_rx_partial_event(&have, &need)) {
				partial_resends++;
				bt_say("bt: command %#06x: partial event %u/%u bytes held; resending the command (%u/%u) in %u ms\n",
				    op, have, need, partial_resends, bt_partial_resends, bt_partial_retry_delay_ms);
				ms(bt_partial_retry_delay_ms);
				if (!hci_send(op, param, n)) {
					return 0;
				}
				got = hci_event(ev, max, hci_deadline(bt_partial_after_wait_ms));
				if (got != 0) {
					bt_say("bt: command %#06x: event completed with the resend's TX (%u bytes event)\n", op, got);
				}
			}
			if (got == 0) {
				bt_say("bt: command %#06x: no answer in %u ms (after %u partial resend(s))\n", op, wait_ms, partial_resends);
				return 0;
			}
		}
		if (ev[1] == EV_COMMAND_COMPLETE && got >= 6 && (ev[4] | ev[5] << 8) == op) {
			/* All EDL requests use 0xfc00. A late board-ID reply can arrive during NVM download. */
			if (op != OP_EDL || n == 0 || got < 8 || ev[7] == param[0]) {
				return got;
			}
		}
		if (ev[1] == EV_COMMAND_STATUS && got >= 7 && (ev[5] | ev[6] << 8) == op) {
			return got;
		}
		if (shown < 4) {
			bt_say("bt: command %#06x: other event %#x, %u parameter bytes\n", op, ev[1], ev[2]);
			shown++;
		}
	}
}

/* status 0 in a Command Complete of at least `least` bytes */
static bool
hci_ok(const uint8_t *ev, uint32_t got, uint32_t least)
{
	return got >= least && ev[1] == EV_COMMAND_COMPLETE && ev[6] == 0;
}

/* HCI Reset with a pause and a clean rx buffer between attempts (see bt_retry_config). */
static bool
hci_reset_with_retry(void)
{
	uint8_t ev[64];
	uint32_t n = 0;
	unsigned attempts = 1 + bt_reset_retries;

	for (unsigned k = 1; k <= attempts; k++) {
		n = hci_cmd(OP_RESET, NULL, 0, ev, sizeof(ev), bt_reset_timeout_ms);
		if (hci_ok(ev, n, 7)) {
			if (k > 1) bt_say("bt: reset: done on attempt %u/%u\n", k, attempts);
			return true;
		}
		if (k == attempts) break;
		{
			uint32_t hv = 0;
			const uint8_t *rx = annibale_bt_uart_rx(&hv);

			if (hv) annibale_bt_hex("reset: rx stuck before retry", rx, hv);
			bt_say("bt: reset: retry %u/%u in %u ms (rx %u bytes dropped, last answer %u bytes status %#x)\n",
			    k, attempts - 1, bt_reset_retry_delay_ms, hv, n, n >= 7 ? ev[6] : 0xff);
			if (hv) annibale_bt_uart_take(hv);
		}
		ms(bt_reset_retry_delay_ms);
	}
	bt_say("bt: stop: reset: HCI Reset after the firmware failed after %u attempt(s) (%u bytes, status %#x)\n",
	    attempts, n, n >= 7 ? ev[6] : 0xff);
	annibale_bt_uart_status("after reset");
	return false;
}

/* EDL_PATCH_VER_REQ: the file names come from the ROM version (btqca.c: ((soc_ver & 0xf00) >> 4) | (soc_ver & 0xf)) */
static bool
rom_version(const char *when)
{
	uint8_t cmd = EDL_VERSION, ev[64];
	uint32_t n = 0, soc_ver;
	const uint8_t *v = ev + 9;
	unsigned attempts = bt_followup_attempts();

	for (unsigned k = 1; k <= attempts; k++) {
		n = hci_cmd(OP_EDL, &cmd, 1, ev, sizeof(ev), bt_cmd_timeout(500));
		if (n >= 9 + 12 && ev[1] == EV_COMMAND_COMPLETE && ev[6] == 0 && ev[7] == EDL_VERSION) {
			break;
		}
		if (k < attempts) {
			bt_retry_pause("version", k, attempts);
		} else {
			if (n) {
				annibale_bt_hex("version: unexpected answer", ev, n);
			}
			return false;
		}
	}
	chip.product = v[0] | v[1] << 8 | v[2] << 16 | (uint32_t)v[3] << 24;
	chip.patch = (uint16_t)(v[4] | v[5] << 8);
	chip.rom = (uint16_t)(v[6] | v[7] << 8);
	chip.soc = v[8] | v[9] << 8 | v[10] << 16 | (uint32_t)v[11] << 24;
	soc_ver = chip.soc << 16 | chip.rom;
	chip.rom_ver = (uint8_t)(((soc_ver & 0xf00) >> 4) | (soc_ver & 0xf));
	bt_say("bt: version %s: product %#x, SoC %#x, ROM %#x, patch %#x; SoC version %#x, files of ROM %02x\n", when,
	    chip.product, chip.soc, chip.rom, chip.patch, soc_ver, chip.rom_ver);
	return chip.soc != 0 && chip.rom != 0;
}

/* EDL_GET_BID_REQ: the board id, which names the NVM file */
static void
board_id(void)
{
	uint8_t cmd = EDL_BOARD_ID, ev[64];
	uint32_t n = hci_cmd(OP_EDL, &cmd, 1, ev, sizeof(ev), 10000);

	if (n >= 11 && ev[1] == EV_COMMAND_COMPLETE && ev[6] == 0 && ev[7] == EDL_BOARD_ID) {
		chip.board = (uint16_t)(ev[9] << 8 | ev[10]);
		bt_say("bt: board: id %#x\n", chip.board);
	} else {
		chip.board = 0;
		bt_say("bt: board: no id (%u bytes); the default NVM goes\n", n);
		if (n) {
			annibale_bt_hex("board: answer", ev, n);
		}
	}
}

struct edit {
	uint32_t at;
	uint8_t value;
};

/*
 * The NVM's changes, by file offset (the file itself may lie in the RAM disk, read-only): btqca.c's
 * qca_tlv_check_data layout, a type 2 TLV (inside a type 4 header when there is one) holding tags of
 * {u16 id, u16 length, u32, u32, data}. Without tag 17 the chip would take the file's baud rate: refused.
 */
static bool
nvm_edits(const uint8_t *data, uint32_t size, struct edit *edit, unsigned *count)
{
	uint32_t at = 0, tl = data[0] | data[1] << 8 | data[2] << 16 | (uint32_t)data[3] << 24, length, i = 0;
	bool hci = false;

	*count = 0;
	if ((tl & 0xff) == 4 && size > 8) {
		at = 4;
		tl = data[4] | data[5] << 8 | data[6] << 16 | (uint32_t)data[7] << 24;
	}
	length = tl >> 8;
	if ((tl & 0xff) != 2 || at + 4 + length > size) {
		bt_say("bt: nvm: TLV type %u, length %u of a %u-byte file: not an NVM this reads\n", tl & 0xff, length, size);
		return false;
	}
	at += 4;
	while (i + 12 <= length) {
		uint32_t id = data[at + i] | data[at + i + 1] << 8, len = data[at + i + 2] | data[at + i + 3] << 8;
		uint32_t d = at + i + 12;

		if (i + 12 + len > length) {
			break;
		}
		if (id == NVM_TAG_HCI && len >= 2 && *count + 2 <= 12) {
			uint32_t baud = annibale_bt_uart_get_baud();
			uint8_t code = baud == BT_BAUD_HIGH ? QCA_BAUDRATE_3200000 : QCA_BAUDRATE_115200;
			bt_say("bt: nvm: tag 17 (HCI transport) %02x %02x -> %02x %02x: in-band sleep off, %u baud\n", data[d],
			    data[d + 1], data[d] & 0x7f, code, baud);
			edit[(*count)++] = (struct edit){ d, (uint8_t)(data[d] & 0x7f) };
			edit[(*count)++] = (struct edit){ d + 1, code };
			hci = true;
		} else if (id == NVM_TAG_DEEP_SLEEP && len >= 2 && *count + 2 <= 12) {
			bt_say("bt: nvm: tag 27 (deep sleep) %02x %02x -> %02x 00\n", data[d], data[d + 1], data[d] & 0xfe);
			edit[(*count)++] = (struct edit){ d, (uint8_t)(data[d] & 0xfe) };
			edit[(*count)++] = (struct edit){ d + 1, 0 };
		} else if (id == NVM_TAG_BD_ADDR && len == 6 && *count + 6 <= 12) {
			/* 2026-12-16: don't rewrite BD_ADDR for now; the chip refused the last NVM piece after it. */
			uint8_t bd[6];

			AnnibaleBTGetAddress(bd);
			bt_say("bt: nvm: tag 2 (address) %02x:%02x:%02x:%02x:%02x:%02x -> %02x:%02x:%02x:%02x:%02x:%02x\n",
			    data[d + 5], data[d + 4], data[d + 3], data[d + 2], data[d + 1], data[d],
			    bd[0], bd[1], bd[2], bd[3], bd[4], bd[5]);
			for (unsigned b = 0; b < 6; b++) {
				edit[(*count)++] = (struct edit){ d + b, bd[5 - b] };
			}
		}
		i += 12 + len;
	}
	if (!hci) {
		bt_say("bt: stop: nvm: no tag 17; controller transport rate unknown\n");
	}
	return hci;
}

/*
 * One file to the chip in 243-byte EDL_PATCH_TLV pieces (btqca.c qca_download_firmware). The rampatch's header says
 * whether each piece is answered (download mode 0) or none is (1, 3: the chip sends at most a vendor event at the
 * end); the NVM's pieces are always answered.
 */
/* declared here: download() below drops the events each unanswered piece brings */
static void discard_rx(void);

static bool
download(const char *name, bool nvm)
{
	uint64_t size64 = 0;
	const uint8_t *data = annibale_image_file("fw", name, &size64, NULL);
	uint32_t size = (uint32_t)size64, mode = 0, sent = 0, pieces = 0, next = 25;
	uint8_t cmd[2 + EDL_SEGMENT], ev[64];
	struct edit edit[12];
	unsigned edits = 0;

	if (data == NULL || size64 < 16 || size64 > (1u << 20)) {
		bt_say("bt: stop: %s: %s in fw/\n", name, data == NULL ? "not" : "wrong size");
		return false;
	}
	if (nvm) {
		uint32_t raw = 0;

		if (PE_parse_boot_argn("bt_nvm_raw", &raw, sizeof(raw)) && raw != 0) {
			bt_say("bt: %s: sent without the driver's tag edits (bt_nvm_raw)\n", name);
		} else if (!nvm_edits(data, size, edit, &edits)) {
			return false;
		}
	} else {
		if (data[0] != 1) {
			bt_say("bt: stop: %s: TLV type %u, not a patch (1)\n", name, data[0]);
			return false;
		}
		mode = data[14];
	}
	bt_say("bt: %s: sending %u bytes in %u pieces, %s\n", name, size, (size + EDL_SEGMENT - 1) / EDL_SEGMENT,
	    nvm || mode == 0 ? "each answered" : "unanswered");
	cmd[0] = EDL_PATCH_TLV;
	__atomic_store_n(&bt_piece, 0, __ATOMIC_RELAXED);
	while (sent < size) {
		uint32_t piece = size - sent < EDL_SEGMENT ? size - sent : EDL_SEGMENT, n;
		bool answer = nvm || mode == 0;

		cmd[1] = (uint8_t)piece;
		memcpy(cmd + 2, data + sent, piece);
		for (unsigned e = 0; e < edits; e++) {
			if (edit[e].at >= sent && edit[e].at < sent + piece) {
				cmd[2 + edit[e].at - sent] = edit[e].value;
			}
		}
		if (!answer) {
			discard_rx();
			if (!hci_send(OP_EDL, cmd, 2 + piece)) {
				bt_say("bt: stop: %s: piece %u (offset %u) not sent\n", name, pieces, sent);
				return false;
			}
			ms(2); /* brake: let the ROM drain the patch before the next 243-byte TLV piece */
		} else {
			n = hci_cmd(OP_EDL, cmd, 2 + piece, ev, sizeof(ev), 2000);
			bool last_nvm = nvm && sent + piece == size;
			bool tolerated = last_nvm && n >= 8 && ev[1] == EV_COMMAND_COMPLETE && ev[7] == EDL_PATCH_TLV && ev[6] == 6;
			if (n < 8 || ev[1] != EV_COMMAND_COMPLETE || ev[7] != EDL_PATCH_TLV || (ev[6] != 0 && !tolerated)) {
				bt_say("bt: stop: %s: piece %u (offset %u) %s\n", name, pieces, sent, n ? "refused" : "not answered");
				if (n) {
					annibale_bt_hex("its answer", ev, n);
				}
				return false;
			}
			if (tolerated) {
				bt_say("bt: nvm: last piece returned cresp 6; treating it as end-of-NVM and continuing\n");
			}
		}
		sent += piece;
		pieces++;
		__atomic_store_n(&bt_piece, pieces, __ATOMIC_RELAXED);
		if (sent * 100 / size >= next) {
			bt_say("bt: %s: %u%%\n", name, sent * 100 / size);
			next += 25;
		}
	}
	if (!nvm && mode != 0) {
		uint32_t got = hci_event(ev, sizeof(ev), hci_deadline(1000));

		if (got) {
			annibale_bt_hex("after the last piece", ev, got);
		} else {
			bt_say("bt: %s: no event after the last piece (download mode %u)\n", name, mode);
		}
	}
	bt_say("bt: %s: taken, %u pieces\n", name, pieces);
	return true;
}

/* The chip answers each rampatch piece with an event nobody reads in unanswered mode: drop them
 * so rx_buf and the GENI RX FIFO stay empty and the chip keeps CTS released (annibale_bt_uart.c). */
static void
discard_rx(void)
{
	uint32_t have = 0;

	(void)annibale_bt_uart_poll();
	(void)annibale_bt_uart_rx(&have);
	if (have != 0) {
		annibale_bt_uart_take(have);
	}
}

/* btqca.c qca_get_nvm_name_by_board, plus the 4-digit form some files of the partition use (hmtnv20.b0202) */
static bool
nvm(char *used, size_t size)
{
	char names[4][32];
	unsigned count = 0;
	uint32_t opt = 0;
	char forced[32];

	if (PE_parse_boot_argn("bt_skip_nvm", &opt, sizeof(opt)) && opt != 0) {
		bt_say("bt: nvm: skipped (bt_skip_nvm): the chip keeps its own\n");
		strlcpy(used, "(skipped)", size);
		return true;
	}
	if (PE_parse_boot_argn("bt_nvm", forced, sizeof(forced)) && forced[0] != 0) {
		uint64_t length = 0;

		if (annibale_image_file("fw", forced, &length, NULL) == NULL) {
			bt_say("bt: stop: nvm: forced %s is not in fw/\n", forced);
			return false;
		}
		bt_say("bt: nvm: forced %s (bt_nvm)\n", forced);
		strlcpy(used, forced, size);
		return download(forced, true);
	}

	/* WCN7861 (Brahma) boards name the NVM in firmware-name: brhbtnv20.bin */
	snprintf(names[count++], sizeof(names[0]), "brhbtnv%02x.bin", chip.rom_ver);
	if (chip.board != 0) {
		snprintf(names[count++], sizeof(names[0]), "brhbtnv%02x.b%02x", chip.rom_ver, chip.board);
		snprintf(names[count], sizeof(names[0]), "brhbtnv%02x.b%04x", chip.rom_ver, chip.board);
		count += strcmp(names[count], names[0]) != 0 && strcmp(names[count], names[1]) != 0;
	}
	for (unsigned i = 0; i < count; i++) {
		uint64_t length = 0;

		if (annibale_image_file("fw", names[i], &length, NULL) == NULL) {
			bt_say("bt: nvm: %s is not in fw/\n", names[i]);
			continue;
		}
		bt_say("bt: nvm: board %#x -> %s\n", chip.board, names[i]);
		strlcpy(used, names[i], size);
		return download(names[i], true);
	}
	bt_say("bt: stop: nvm: no file for board %#x\n", chip.board);
	return false;
}

/* the firmware's build string (EDL_GET_BUILD_INFO), set against hmtbtfw<rom>.ver when fw/ has it */
static void
build_info(void)
{
	uint8_t cmd = EDL_BUILD_INFO, ev[260];
	uint32_t n = 0, len;
	char build[200], name[32];
	const uint8_t *ver;
	uint64_t ver_size = 0;
	unsigned attempts = bt_followup_attempts();

	for (unsigned k = 1; k <= attempts; k++) {
		n = hci_cmd(OP_EDL, &cmd, 1, ev, sizeof(ev), bt_cmd_timeout(500));
		if (n >= 9 && ev[1] == EV_COMMAND_COMPLETE && ev[6] == 0 && ev[7] == EDL_BUILD_INFO) {
			break;
		}
		if (k < attempts) {
			bt_retry_pause("build info", k, attempts);
		} else {
			bt_say("bt: build: no build string (%u bytes)\n", n);
			return;
		}
	}
	len = ev[8] < n - 9 ? ev[8] : n - 9;
	len = len < sizeof(build) - 1 ? len : sizeof(build) - 1;
	memcpy(build, ev + 9, len);
	build[len] = 0;
	while (len > 0 && (build[len - 1] == '\n' || build[len - 1] == '\r' || build[len - 1] == 0)) {
		build[--len] = 0;
	}
	snprintf(name, sizeof(name), "brhbtfw%02x.ver", chip.rom_ver);
	ver = annibale_image_file("fw", name, &ver_size, NULL);
	if (ver != NULL) {
		uint64_t vlen = ver_size;

		while (vlen > 0 && (ver[vlen - 1] == '\n' || ver[vlen - 1] == '\r')) {
			vlen--;
		}
		bt_say("bt: build: %s (%s %s)\n", build, name, vlen == len && memcmp(ver, build, len) == 0 ? "matches" : "DIFFERS");
	} else {
		bt_say("bt: build: %s (%s not in fw/)\n", build, name);
	}
}

/* LE scanning for SCAN_SECONDS: devices told apart by address; only the first three bytes are shown */
static uint32_t
le_scan(void)
{
	static const uint8_t mask[8] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x3f };     /* LE meta events too */
	static const uint8_t params[7] = { 0x01, 0x30, 0x00, 0x30, 0x00, 0x00, 0x00 };   /* active, 30 ms of 30 ms */
	uint8_t on[2] = { 1, 0 }, ev[260], seen[SCAN_KEPT][6];
	uint32_t n, unique = 0, reports = 0;
	uint64_t end, span;

	n = hci_cmd(OP_SET_EVENT_MASK, mask, sizeof(mask), ev, sizeof(ev), 500);
	if (!hci_ok(ev, n, 7)) {
		bt_say("bt: scan: Set_Event_Mask refused (%u bytes, status %#x)\n", n, n >= 7 ? ev[6] : 0xff);
	}
	n = hci_cmd(OP_LE_SCAN_PARAMETERS, params, sizeof(params), ev, sizeof(ev), 500);
	if (!hci_ok(ev, n, 7)) {
		bt_say("bt: scan: LE_Set_Scan_Parameters refused (%u bytes, status %#x)\n", n, n >= 7 ? ev[6] : 0xff);
	}
	n = hci_cmd(OP_LE_SCAN_ENABLE, on, sizeof(on), ev, sizeof(ev), 500);
	if (!hci_ok(ev, n, 7)) {
		bt_say("bt: stop: scan: LE_Set_Scan_Enable refused (%u bytes, status %#x)\n", n, n >= 7 ? ev[6] : 0xff);
		return 0;
	}
	bt_say("bt: scan: on for %u s\n", SCAN_SECONDS);
	nanoseconds_to_absolutetime((uint64_t)SCAN_SECONDS * NSEC_PER_SEC, &span);
	end = mach_absolute_time() + span;
	while (mach_absolute_time() < end) {
		uint32_t got = hci_event(ev, sizeof(ev), hci_deadline(200)), at = 5;

		if (got < 5 || ev[1] != EV_LE_META || ev[3] != LE_ADVERTISING_REPORT) {
			continue;
		}
		/* per report: event type, address type, address (6), data length, data, RSSI */
		for (uint32_t r = 0; r < ev[4] && at + 9 <= got; r++) {
			const uint8_t *a = ev + at + 2;
			uint32_t len = ev[at + 8];
			int8_t rssi = at + 9 + len < got ? (int8_t)ev[at + 9 + len] : 0;
			bool known = false;

			reports++;
			for (uint32_t i = 0; i < unique && !known; i++) {
				known = memcmp(seen[i], a, 6) == 0;
			}
			if (!known && unique < SCAN_KEPT) {
				memcpy(seen[unique++], a, 6);
				bt_say("bt: scan: device %u: %02x:%02x:%02x:..:..:.. (%s), %d dBm\n", unique, a[5], a[4], a[3],
				    ev[at + 1] ? "random" : "public", rssi);
			}
			at += 10 + len;
		}
	}
	on[0] = 0;
	(void)hci_cmd(OP_LE_SCAN_ENABLE, on, sizeof(on), ev, sizeof(ev), 500);
	bt_say("bt: scan: done: %u reports, %u devices%s\n", reports, unique, unique == SCAN_KEPT ? " (or more)" : "");
	return unique;
}

/* The FIFO may stop in the middle of an H4 startup event. Keep its header with its body. */
static void
discard_startup_rx(void)
{
	uint32_t have, used = 0;
	const uint8_t *rx = annibale_bt_uart_rx(&have);

	while (used < have && rx[used] == H4_EVENT) {
		uint32_t left = have - used;
		if (left < 3 || left < 3u + rx[used + 2]) {
			break;
		}
		used += 3u + rx[used + 2];
	}
	if (used < have && rx[used] != H4_EVENT) {
		used = have;
	}
	if (have != 0) {
		bt_say("bt: before ROM command: %u bytes buffered, %u retained for event reassembly\n", have, have - used);
		annibale_bt_uart_take(used);
	}
}

/* bt=2: the UART up and the ROM answering, at oversampling 16 (QUP 2.5 and later), else 32 */
static bool
rom_answers(void)
{
	static const uint32_t oversampling[2] = { 16, 32 };

	for (unsigned i = 0; i < 2; i++) {
		uint8_t ev[64];
		uint32_t n;

		if (!annibale_bt_uart_config(oversampling[i])) {
			return false;
		}
		ms(50);
		(void)annibale_bt_uart_poll();
		discard_startup_rx();
		if (rom_version("from ROM")) {
			return true;
		}
		/* whether anything at all comes back: an HCI Reset is answered by any HCI controller */
		n = hci_cmd(OP_RESET, NULL, 0, ev, sizeof(ev), bt_cmd_timeout(500));
		if (n) {
			annibale_bt_hex("HCI Reset answer", ev, n);
		}
		annibale_bt_uart_status("after no version");
	}
	bt_say("bt: stop: rom: no version answer at oversampling 16 or 32\n");
	return false;
}

/* WCN7850 changes speed after TX drains. Confirm the link with an EDL version request at the new rate. */
static bool
select_download_rate(void)
{
	uint32_t baud = BT_BAUD;
	uint8_t param = QCA_BAUDRATE_3200000;

	if (!PE_parse_boot_argn("bt_baud", &baud, sizeof(baud)) || baud != BT_BAUD_HIGH) {
		return true;
	}
	uint32_t soc = chip.soc;
	uint16_t rom = chip.rom;
	annibale_bt_uart_flow_control(false);
	bool sent = hci_send(OP_QCA_SET_BAUDRATE, &param, sizeof(param));
	bool switched = false;
	if (sent) {
		ms(5);
		switched = annibale_bt_uart_set_baud(baud);
	}
	annibale_bt_uart_flow_control(true);
	if (!switched) {
		bt_say("bt: stop: could not switch the host to %u baud\n", baud);
		return false;
	}
	ms(20);
	/* WCN7861 does not always answer the first EDL version request at the new rate; Linux does not
	 * verify it either and goes straight on to the rampatch. Try once, then continue regardless. */
	if (!rom_version("at download rate") || soc != chip.soc || rom != chip.rom) {
		bt_say("bt: download rate: no version confirmation; continuing at %u baud\n", baud);
	}
	return true;
}

/* (12-16) After the firmware is up, try the QCA 3.2 Mbaud switch again: the ROM-stage switch never
 * answered, but the patched controller may accept it. Linux sends 0xfc48 / 0x11 at 115200, waits
 * for the 5-byte H4 frame to leave, sleeps 1-10 ms, then switches the host. */
static bool
raise_runtime_baud(void)
{
	uint32_t baud = 0;
	uint8_t ev[64], param = QCA_BAUDRATE_3200000;

	if (!PE_parse_boot_argn("bt_post_baud", &baud, sizeof(baud)) || baud != BT_BAUD_HIGH) {
		return true;
	}
	bt_say("bt: post-baud: single fire 0xFC48 for %u baud (param %#x)\n", baud, param);
	bool sent = hci_send(OP_QCA_SET_BAUDRATE, &param, 1);
	ms(10);
	bool switched = annibale_bt_uart_set_baud(baud);
	bt_say("bt: post-baud: sent=%d host_switched=%d at %u\n", sent, switched, baud);
	if (!switched) {
		(void)annibale_bt_uart_set_baud(BT_BAUD);
		return false;
	}
	ms(20);
	uint32_t n = hci_cmd(OP_READ_LOCAL_VERSION, NULL, 0, ev, sizeof(ev), 800);
	bt_say("bt: post-baud: Read_Local_Version at %u -> %u bytes, status %#x\n", baud, n, n >= 7 ? ev[6] : 0xff);
	if (hci_ok(ev, n, 15)) {
		bt_say("bt: post-baud: verified at %u baud\n", baud);
		return true;
	}
	bt_say("bt: post-baud: no answer at %u; host back to %u, re-checking\n", baud, BT_BAUD);
	bool back = annibale_bt_uart_set_baud(BT_BAUD);
	ms(30);
	n = hci_cmd(OP_READ_LOCAL_VERSION, NULL, 0, ev, sizeof(ev), 800);
	bt_say("bt: post-baud: back115200_host=%d Read_Local_Version -> %u bytes, status %#x\n", back, n, n >= 7 ? ev[6] : 0xff);
	if (hci_ok(ev, n, 15)) bt_say("bt: post-baud: chip stayed at 115200 (command ignored/not supported)\n");
	else bt_say("bt: post-baud: chip is NOT answering at 115200 either (host high-baud config or chip state issue)\n");
	return false;
}

static bool
bring_up(uint32_t steps)
{
	uint8_t ev[64], addr[6] = { 0 };
	char patch[32], nvm_used[32] = "";
	uint32_t n, manufacturer = 0, devices;
	static const uint8_t logging_off[2] = { 0x14, 0x00 };

	memset(&chip, 0, sizeof(chip));
	bt_retry_config();
	if (!annibale_bt_uart_open() || steps < 2) {
		bt_say("bt: end after step 1\n");
		return false;
	}
	if (!rom_answers() || steps < 3) {
		bt_say("bt: end after step 2\n");
		return false;
	}
	if (!select_download_rate()) {
		return false;
	}
	snprintf(patch, sizeof(patch), "brhbtfw%02x.tlv", chip.rom_ver);
	if (!download(patch, false)) {
		return false;
	}
	ms(10);
	board_id();
	if (!nvm(nvm_used, sizeof(nvm_used))) {
		return false;
	}
	{
		unsigned la = bt_followup_attempts(), k;

		for (k = 1; k <= la; k++) {
			n = hci_cmd(OP_QCA_LOGGING, logging_off, sizeof(logging_off), ev, sizeof(ev), bt_cmd_timeout(500));
			if (hci_ok(ev, n, 7)) break;
			if (k < la) bt_retry_pause("SoC logging off", k, la);
		}
	}
	if (!hci_ok(ev, n, 7)) {
		bt_say("bt: SoC logging not turned off (%u bytes, status %#x)\n", n, n >= 7 ? ev[6] : 0xff);
	}
	if (!hci_reset_with_retry()) {
		return false;
	}
	bt_say("bt: reset: done\n");
	build_info();
	(void)rom_version("after patch");
	{
		unsigned ba = bt_followup_attempts(), k;

		for (k = 1; k <= ba; k++) {
			n = hci_cmd(OP_READ_BD_ADDR, NULL, 0, ev, sizeof(ev), bt_cmd_timeout(500));
			if (hci_ok(ev, n, 13)) break;
			if (k < ba) bt_retry_pause("Read_BD_ADDR", k, ba);
		}
	}
	if (hci_ok(ev, n, 13)) {
		for (unsigned i = 0; i < 6; i++) {
			addr[i] = ev[12 - i];
		}
		bt_say("bt: bdaddr: %02x:%02x:%02x:%02x:%02x:%02x\n", addr[0], addr[1], addr[2], addr[3], addr[4], addr[5]);
	} else {
		bt_say("bt: bdaddr: Read_BD_ADDR failed (%u bytes)\n", n);
	}
	{
		unsigned va = bt_followup_attempts(), k;

		for (k = 1; k <= va; k++) {
			n = hci_cmd(OP_READ_LOCAL_VERSION, NULL, 0, ev, sizeof(ev), bt_cmd_timeout(500));
			if (hci_ok(ev, n, 15)) break;
			if (k < va) bt_retry_pause("Read_Local_Version", k, va);
		}
	}
	if (hci_ok(ev, n, 15)) {
		manufacturer = ev[11] | ev[12] << 8;
		bt_say("bt: version: HCI %u rev %#x, LMP %u subversion %#x, manufacturer %#x%s\n", ev[7], ev[8] | ev[9] << 8,
		    ev[10], ev[13] | ev[14] << 8, manufacturer, manufacturer == 0x1d ? " (Qualcomm)" : "");
	} else {
		bt_say("bt: version: Read_Local_Version failed (%u bytes)\n", n);
	}

	(void)raise_runtime_baud();
	if (steps >= 4) {
		annibale_bt_ios_serve(addr);
		bt_say("bt: done: ROM %02x board %#x, %s + %s, address %02x:%02x:%02x:%02x:%02x:%02x, manufacturer %#x, "
		    "handed to bluetoothd\n", chip.rom_ver, chip.board, patch, nvm_used, addr[0], addr[1], addr[2], addr[3],
		    addr[4], addr[5], manufacturer);
		return true;
	}
	devices = le_scan();
	bt_say("bt: done: ROM %02x board %#x, %s + %s, address %02x:%02x:%02x:%02x:%02x:%02x, manufacturer %#x, "
	    "%u LE devices in %u s\n", chip.rom_ver, chip.board, patch, nvm_used, addr[0], addr[1], addr[2], addr[3], addr[4],
	    addr[5], manufacturer, devices, SCAN_SECONDS);
	return true;
}


/* -------------------------------------------------------------------------------------------------
 * 12-17 (option 1, chosen by the user): after a TX stall the whole bring-up is done again from step 1
 * instead of resuming a suffix mid-frame (bt_tx_recover defaults to 0 now). Between attempts the
 * Bluetooth half is reset: BT_EN low 20 ms, high again; buffered RX and the chip record are cleared;
 * annibale_bt_uart_open() is idempotent and rom_answers() reconfigures the engine.
 * TUNABLE boot args: bt_bringup_tries (default 4, at least 1), bt_bringup_retry_delay_ms (default 100),
 * bt_tx_timeout_ms (default 5000; a stalled TX is declared failed after this long).
 * ----------------------------------------------------------------------------------------------- */
static uint32_t bt_bringup_tries = 4, bt_bringup_retry_delay_ms = 250;
static uint32_t bt_bringup_cfg_loaded;

static void
bt_bringup_config(void)
{
	uint32_t v;

	if (bt_bringup_cfg_loaded) {
		return;
	}
	bt_bringup_cfg_loaded = 1;
	if (PE_parse_boot_argn("bt_bringup_tries", &v, sizeof(v))) bt_bringup_tries = v;
	if (PE_parse_boot_argn("bt_bringup_retry_delay_ms", &v, sizeof(v))) bt_bringup_retry_delay_ms = v;
	bt_say("bt: bring-up retry config: tries=%u retry_delay=%u ms (a TX stall fails the attempt: bt_tx_recover default 0)\n",
	    bt_bringup_tries ? bt_bringup_tries : 1, bt_bringup_retry_delay_ms);
}

static void
bt_drop_rx_for_retry(void)
{
	uint32_t hv = 0;
	const uint8_t *rx = annibale_bt_uart_rx(&hv);

	if (hv) annibale_bt_hex("rx dropped before bring-up retry", rx, hv);
	if (hv) annibale_bt_uart_take(hv);
}

/* the whole bring-up from step 1, up to bt_bringup_tries times, power-cycling the chip between attempts */
static void
bring_up_with_retries(uint32_t steps)
{
	unsigned tries = bt_bringup_tries ? bt_bringup_tries : 1;
	unsigned k;

	bt_bringup_config();
	for (k = 1; k <= tries; k++) {
		bt_in_retry_attempt = k > 1;
		bt_say("bt: tx fifo before attempt %u: %#x\n", k, annibale_bt_uart_tx_fifo_status());
		bt_say("bt: bring-up attempt %u/%u\n", k, tries);
		if (bring_up(steps)) {
			bt_say("bt: bring-up attempt %u/%u: connected\n", k, tries);
			return;
		}
		if (k == tries) {
			bt_say("bt: bring-up failed after %u attempt(s) (%u steps requested)\n", tries, steps);
			return;
		}
		if (steps < 3) {    /* configuration only (bt=1/2): another attempt would fail the same way */
			return;
		}
		bt_say("bt: bring-up attempt %u/%u failed: resetting the chip, starting over\n", k, tries);
		bt_drop_rx_for_retry();
		annibale_bt_uart_tx_flush("bring-up retry");
		annibale_bt_power_cycle();
		bt_say("bt: bt_en power cycle done; waiting %u ms for the ROM\n", bt_bringup_retry_delay_ms);
		ms(bt_bringup_retry_delay_ms);
		if (!annibale_bt_uart_open()) {
			bt_say("bt: bring-up attempt %u/%u: uart open failed after the power cycle\n", k + 1, tries);
		}
	}
}

static void
bt_thread(void *parameter, __unused wait_result_t result)
{
	uint32_t steps = (uint32_t)(uintptr_t)parameter;

	bring_up_with_retries(steps);
	if (steps >= 4) {
		annibale_bt_ios_ended();
	}
	thread_terminate(current_thread());
}

void
annibale_bt_start(void)
{
	static int bt_started;
	uint32_t steps = 0, bt_en = 0;
	thread_t thread;

	if (!PE_parse_boot_argn("bt", &steps, sizeof(steps)) || steps == 0) {
		return;
	}
	if (__atomic_exchange_n(&bt_started, 1, __ATOMIC_ACQ_REL)) {
		return;
	}
	if (!PE_parse_boot_argn("pcie_bt_en", &bt_en, sizeof(bt_en)) || bt_en == 0) {
		bt_say("bt: stop: bt=%u needs pcie_bt_en=1, BT_EN stays low without it\n", steps);
		if (steps >= 4) {
			annibale_bt_ios_ended();
		}
		return;
	}
	if (steps > 4) {
		bt_say("bt: bt=%u: this kernel has steps 1 to 4; running 4\n", steps);
		steps = 4;
	}
	bt_say("bt: start: steps 1 to %u on SE14\n", steps);
	kern_return_t error = kernel_thread_start(bt_thread, (void *)(uintptr_t)steps, &thread);
	if (error == KERN_SUCCESS) {
		thread_deallocate(thread);
	} else {
		bt_say("bt: cannot start bring-up thread (%d)\n", error);
		if (steps >= 4) {
			annibale_bt_ios_ended();
		}
	}
}
