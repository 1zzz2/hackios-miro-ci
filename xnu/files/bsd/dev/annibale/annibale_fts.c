/*
 * The touch screen of the Redmi K80 Pro (miro, SM8750): a FocalTech FT3683 (chip id 0x3683)
 * on the SPI bus of the SoC's serial engine 2 ("qup1_se2"), as a source of touches for
 * /dev/annibale-touch (sys/annibale_input.h). Enabled with boot-arg touchscreen=3.
 *
 * The chip's own report format is not decoded; the pointer is taken from the 720-node
 * capacitance image, which is live and stable (ported from the miro first-boot driver,
 * miroboard drivers/PaganiInput/PaganiInput.cpp pollMap): a slow baseline, the per-node
 * deviation, and the centroid of the strongest falling nodes. Finger and glove reports are
 * not distinguishable through it: one pointer, taps and drags.
 *
 * The bus (GENI SPI or, as on this board, the pins by hand), the supplies and the polling
 * thread are the ones of annibale_goodix.c: same serial engine, pins (gpio40-43, reset 161,
 * int 162), I/O supply L12B through RPMh and the analog supply on gpio114.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/annibale_rpmh.h>
#include <sys/annibale_input.h>
#include <sys/systm.h>

extern void annibale_tl(const char *format, ...) __printflike(1, 2);

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);
extern kern_return_t thread_terminate(thread_t thread);

#include "annibale_touch_bus_private.h"

static void
fts_sleep_ms(uint32_t ms)
{
	delay_for_interval(ms, NSEC_PER_MSEC);
}

/* ---- the FocalTech FT3683 chip ------------------------------------------------------------- */

#define FTS_NODES               720
#define FTS_ROWS                18
#define FTS_COLS                40
#define FTS_XSTEP               (1440 / FTS_ROWS)
#define FTS_YSTEP               (3200 / FTS_COLS)
#define FTS_DELTA               400
#define FTS_MAP_BYTES           (64 + 2 * FTS_NODES)
#define FTS_TX_MAX              (4 + 3 + FTS_MAP_BYTES + 16)

static uint8_t fts_tx[FTS_TX_MAX], fts_rx[FTS_TX_MAX];
static uint8_t fts_map[FTS_MAP_BYTES];
static uint32_t fts_base[FTS_NODES];
static bool fts_base_ready;
static uint32_t flip;

/*
 * fts_filter: the capacitance image is a live centroid, so one noisy frame is enough to
 * post a press (a "ghost touch", seen while video plays: touching/none pairs 13-120 ms
 * apart with no finger on the panel). With the filter on:
 *  - a press needs fts_confirm consecutive valid frames whose centroids agree within
 *    fts_jump_px, and whose support is at least fts_min_nodes nodes and fts_min_weight of
 *    negative deviation (single-node spikes are rejected);
 *  - a lift needs fts_release_confirm consecutive idle frames (the UP is not posted on
 *    the first quiet frame);
 *  - while down, a centroid that jumps more than fts_jump_px in one poll is ignored;
 *  - every rejected frame/candidate is counted (fts_rejected, printed in the 60 s line),
 *    and fts_debug=1 logs the reason.
 * fts_filter=0 restores the direct mapping (old behaviour) for an A/B.
 */
static uint32_t fts_filter = 1, fts_confirm = 2, fts_release_confirm = 2;
static uint32_t fts_min_nodes = 2, fts_min_weight = 500, fts_jump_px = 220, fts_debug = 0;
static uint32_t fts_idle_frames;
static uint32_t fts_rejected;

static struct {
	uint32_t polls, reports, frames, touches, bad, last_x, last_y, peak, nodes;
} seen;

#define FTS_MAX_CONTACTS        10
#define FTS_MAX_HOT_NODES       300    /* this many negative nodes is a rebaseline, not fingers */
#define FTS_NODE_FLOOR          ((int)(FTS_DELTA / 2))

struct fts_contact_state {
	bool down;
	bool candidate;
	uint32_t cand_frames, cand_x, cand_y, cand_hx, cand_hy;
	uint32_t x, y, hx, hy;          /* last reported position, pixels and 0..65535 */
	uint32_t missed;
};
static struct fts_contact_state fts_contacts[FTS_MAX_CONTACTS];

struct fts_peak {
	uint32_t x, y, hx, hy;
	uint32_t nodes, weight;
};

/* FocalTech SPI framing: { reg, ctrl, len_hi, len_lo }, three dummy bytes, then the payload;
 * a read of len bytes transfers 4 + 3 + len and takes the payload from rx + 7. */
static bool
fts_read(uint8_t reg, uint8_t ctrl, uint8_t *data, uint32_t length)
{
	uint32_t total = 4 + 3 + length;

	if (total > sizeof(fts_tx)) {
		return false;
	}
	fts_tx[0] = reg;
	fts_tx[1] = ctrl;
	fts_tx[2] = (uint8_t)(length >> 8);
	fts_tx[3] = (uint8_t)length;
	fts_tx[4] = fts_tx[5] = fts_tx[6] = 0;
	memset(fts_tx + 7, 0, length);
	if (!spi_transfer(fts_tx, fts_rx, total)) {
		return false;
	}
	memcpy(data, fts_rx + 7, length);
	return true;
}

static bool
fts_probe(bool verbose)
{
	uint8_t rom[2] = { 0, 0 };
	uint8_t chip = 0;

	if (!fts_read(0x90, 0x80, rom, 2)) {
		if (verbose) {
			printf("fts: the boot ROM id read failed\n");
		}
		return false;
	}
	if (!fts_read(0xA3, 0x80, &chip, 1)) {
		if (verbose) {
			printf("fts: the chip id read failed (boot ROM id %02x %02x)\n", rom[0], rom[1]);
		}
		return false;
	}
	if (verbose) {
		printf("fts: boot ROM id %02x %02x, chip id %02x\n", rom[0], rom[1], chip);
	}
	/* The panel answers; whether the report format is ever decoded is the algorithm's business. */
	return !(rom[0] == 0 && rom[1] == 0 && chip == 0);
}

static uint32_t
fts_absdiff(uint32_t a, uint32_t b)
{
	return a > b ? a - b : b - a;
}

static void
fts_release_contact(uint32_t id)
{
	struct fts_contact_state *c = &fts_contacts[id];

	if (c->down) {
		c->down = false;
		annibale_touch_post(ANNIBALE_TOUCH_UP, id, c->hx, c->hy);
		if (fts_debug) printf("fts: slot %u up at %u,%u\n", id, c->x, c->y);
	}
	c->candidate = false;
	c->cand_frames = 0;
	c->missed = 0;
}

static void
fts_release_all(void)
{
	for (uint32_t id = 0; id < FTS_MAX_CONTACTS; id++) {
		fts_release_contact(id);
	}
}

/* One component's weighted position -> the same pixel and 0..65535 coordinates as the old
 * single-pointer centroid.  Row is x (18 rows, 1440), column is y (40 columns, 3200). */
static void
fts_point_coords(uint64_t wr, uint64_t wc, uint64_t wsum, uint32_t *hx, uint32_t *hy)
{
	uint32_t xi = (uint32_t)((wr + wsum / 2) / wsum), yi = (uint32_t)((wc + wsum / 2) / wsum);
	uint32_t x = (uint32_t)((wr * FTS_XSTEP + wsum * (FTS_XSTEP / 2) + wsum / 2) / wsum);
	uint32_t y = (uint32_t)((wc * FTS_YSTEP + wsum * (FTS_YSTEP / 2) + wsum / 2) / wsum);

	if (xi == 0) x = 0; else if (xi + 1 >= FTS_ROWS) x = 1439;
	if (yi == 0) y = 0; else if (yi + 1 >= FTS_COLS) y = 3199;
	if (x > 1439) x = 1439;
	if (y > 3199) y = 3199;
	*hx = x * 65535 / 1439;
	*hy = y * 65535 / 3199;
	if (flip & 1) *hx = 65535 - *hx;
	if (flip & 2) *hy = 65535 - *hy;
}

/* Split the negative capacitance image into 8-connected components.  A component whose
 * support passes the same node/weight tests as the old single pointer is one finger. */
static uint32_t
fts_find_peaks(const int *delta, struct fts_peak *peaks, uint32_t max_peaks, uint32_t *hot_out)
{
	uint8_t hot[FTS_NODES], seen[FTS_NODES];
	uint16_t stack[FTS_NODES];
	uint32_t np = 0, total = 0;

	memset(hot, 0, sizeof hot);
	memset(seen, 0, sizeof seen);
	for (uint32_t i = 0; i < FTS_NODES; i++) {
		hot[i] = delta[i] <= -FTS_NODE_FLOOR;
	}
	for (uint32_t i = 0; i < FTS_NODES; i++) {
		if (!hot[i] || seen[i]) continue;
		uint32_t sp = 0;
		uint64_t weight = 0, wr = 0, wc = 0;
		uint32_t nodes = 0;

		stack[sp++] = (uint16_t)i;
		seen[i] = 1;
		while (sp) {
			uint32_t j = stack[--sp];
			uint32_t w = (uint32_t)(-delta[j]);
			uint32_t jr = j / FTS_COLS, jc = j % FTS_COLS;

			nodes++;
			total++;
			weight += w;
			wr += (uint64_t)jr * w;
			wc += (uint64_t)jc * w;
			for (int dr = -1; dr <= 1; dr++) {
				for (int dc = -1; dc <= 1; dc++) {
					int nr = (int)jr + dr, nc = (int)jc + dc;
					if ((dr == 0 && dc == 0) || nr < 0 || nr >= FTS_ROWS || nc < 0 || nc >= FTS_COLS) continue;
					uint32_t n = (uint32_t)nr * FTS_COLS + (uint32_t)nc;
					if (hot[n] && !seen[n]) {
						seen[n] = 1;
						stack[sp++] = (uint16_t)n;
					}
				}
			}
		}
		if (np < max_peaks) {
			peaks[np].nodes = nodes;
			peaks[np].weight = (uint32_t)(weight > 0xffffffffu ? 0xffffffffu : weight);
			fts_point_coords(wr, wc, weight, &peaks[np].hx, &peaks[np].hy);
			peaks[np].x = peaks[np].hx * 1439 / 65535;
			peaks[np].y = peaks[np].hy * 3199 / 65535;
			np++;
		}
	}
	/* strongest first: new fingers go to the strongest components and the 10-contact cap keeps them */
	for (uint32_t i = 0; i < np; i++) {
		for (uint32_t k = i + 1; k < np; k++) {
			if (peaks[k].weight > peaks[i].weight) {
				struct fts_peak t = peaks[i]; peaks[i] = peaks[k]; peaks[k] = t;
			}
		}
	}
	*hot_out = total;
	return np;
}

static void
fts_drop_candidates(void)
{
	for (uint32_t id = 0; id < FTS_MAX_CONTACTS; id++) {
		if (!fts_contacts[id].down && fts_contacts[id].candidate) {
			fts_contacts[id].candidate = false;
			fts_contacts[id].cand_frames = 0;
		}
	}
}

/* No finger-shaped component this frame: grow every contact's missed count and let the existing
 * release_confirm rule lift them; candidates must be consecutive to become a contact. */
static void
fts_no_peaks(void)
{
	fts_drop_candidates();
	for (uint32_t id = 0; id < FTS_MAX_CONTACTS; id++) {
		struct fts_contact_state *c = &fts_contacts[id];
		if (c->down && ++c->missed >= (fts_release_confirm ? fts_release_confirm : 1)) {
			fts_release_contact(id);
		}
	}
}

static void
fts_start_down(uint32_t id, const struct fts_peak *p)
{
	struct fts_contact_state *c = &fts_contacts[id];

	c->down = true;
	c->candidate = false;
	c->missed = 0;
	c->x = p->x; c->y = p->y; c->hx = p->hx; c->hy = p->hy;
	annibale_touch_post(ANNIBALE_TOUCH_DOWN, id, p->hx, p->hy);
	seen.touches++;
	seen.last_x = p->x; seen.last_y = p->y;
	if (fts_debug) printf("fts: slot %u down at %u,%u (nodes %u weight %u)\n", id, p->x, p->y, p->nodes, p->weight);
}

static void
fts_poll(void)
{
	int delta[FTS_NODES];

	seen.frames++;
	if (!fts_read(0x01, 0x80, fts_map, FTS_MAP_BYTES)) {
		seen.bad++;
		return;
	}
	for (uint32_t i = 0; i < FTS_NODES; i++) {
		uint32_t sample = ((uint32_t)fts_map[64 + 2 * i] << 8) | fts_map[65 + 2 * i];

		if (sample == 0 || sample == 0xffffu) {
			seen.bad++;
			return;
		}
		delta[i] = (int)sample - (int)(fts_base_ready ? fts_base[i] : sample);
		if (!fts_base_ready) {
			fts_base[i] = sample;
		}
	}
	if (!fts_base_ready) {
		fts_base_ready = true;
		return;
	}
	uint32_t best = 0, best_idx = 0;

	for (uint32_t i = 0; i < FTS_NODES; i++) {
		uint32_t magnitude = (uint32_t)(delta[i] < 0 ? -delta[i] : delta[i]);

		if (magnitude > best) {
			best = magnitude;
			best_idx = i;
		}
	}
	seen.peak = best;
	if (best >= FTS_DELTA && delta[best_idx] > 0) {
		/* a rise cannot be a finger on this panel: the baseline is stale, relearn it at once */
		for (uint32_t i = 0; i < FTS_NODES; i++) {
			fts_base[i] = (uint32_t)(((int)fts_base[i] + (int)fts_base[i] + delta[i]) / 2);
		}
		fts_release_all();
		fts_idle_frames = 0;
		return;
	}
	if (best < FTS_DELTA) {
		/* idle: drift a sixty-fourth of the way towards the live frame */
		for (uint32_t i = 0; i < FTS_NODES; i++) {
			int sample = (int)fts_base[i] + delta[i];

			fts_base[i] = (uint32_t)((int)fts_base[i] + ((sample - (int)fts_base[i]) >> 6));
		}
		fts_no_peaks();
		fts_idle_frames++;
		if (fts_idle_frames >= (fts_release_confirm ? fts_release_confirm : 1)) {
			fts_release_all();
		}
		return;
	}
	struct fts_peak peaks[FTS_MAX_CONTACTS];
	uint32_t hot = 0;
	uint32_t np = fts_find_peaks(delta, peaks, FTS_MAX_CONTACTS, &hot);
	seen.nodes = hot;
	if (hot == 0 || hot > FTS_MAX_HOT_NODES) {
		/* every node fell together: the part re-baselined, follow it half the way */
		if (hot > FTS_MAX_HOT_NODES) {
			for (uint32_t i = 0; i < FTS_NODES; i++) {
				int sample = (int)fts_base[i] + delta[i];

				fts_base[i] = (uint32_t)((int)fts_base[i] + ((sample - (int)fts_base[i]) >> 1));
			}
		}
		fts_release_all();
		fts_idle_frames = 0;
		return;
	}
	/* drop weak components; the same support thresholds as the single pointer apply per finger */
	uint32_t good = 0;
	for (uint32_t p = 0; p < np; p++) {
		if (peaks[p].nodes >= (fts_min_nodes ? fts_min_nodes : 1) &&
		    (fts_min_weight == 0 || peaks[p].weight >= fts_min_weight)) {
			peaks[good++] = peaks[p];
		}
	}
	if (good == 0) {
		fts_no_peaks();
		fts_idle_frames++;
		return;
	}
	fts_idle_frames = 0;
	bool pused[FTS_MAX_CONTACTS], sused[FTS_MAX_CONTACTS];
	memset(pused, 0, sizeof pused);
	memset(sused, 0, sizeof sused);

	/* 1. A finger already down keeps its slot and id: nearest component within the jump limit. */
	for (uint32_t s = 0; s < FTS_MAX_CONTACTS; s++) {
		struct fts_contact_state *c = &fts_contacts[s];
		if (!c->down) continue;
		int bestp = -1;
		uint32_t bestd = 0xffffffffu;
		for (uint32_t p = 0; p < good; p++) {
			if (pused[p]) continue;
			uint32_t dx = fts_absdiff(peaks[p].x, c->x), dy = fts_absdiff(peaks[p].y, c->y);
			if (dx <= fts_jump_px && dy <= fts_jump_px && dx * dx + dy * dy < bestd) {
				bestd = dx * dx + dy * dy; bestp = (int)p;
			}
		}
		if (bestp < 0) continue;
		pused[bestp] = sused[s] = true;
		c->missed = 0;
		if (peaks[bestp].hx != c->hx || peaks[bestp].hy != c->hy) {
			annibale_touch_post(ANNIBALE_TOUCH_MOVE, s, peaks[bestp].hx, peaks[bestp].hy);
			seen.touches++;
			seen.last_x = peaks[bestp].x; seen.last_y = peaks[bestp].y;
		}
		c->x = peaks[bestp].x; c->y = peaks[bestp].y;
		c->hx = peaks[bestp].hx; c->hy = peaks[bestp].hy;
	}

	/* 2. Components that are not an existing down finger: continue a candidate or start one. */
	for (uint32_t p = 0; p < good; p++) {
		if (pused[p]) continue;
		int bests = -1;
		uint32_t bestd = 0xffffffffu;
		for (uint32_t s = 0; s < FTS_MAX_CONTACTS; s++) {
			struct fts_contact_state *c = &fts_contacts[s];
			if (c->down || !c->candidate || sused[s]) continue;
			uint32_t dx = fts_absdiff(peaks[p].x, c->cand_x), dy = fts_absdiff(peaks[p].y, c->cand_y);
			if (dx <= fts_jump_px && dy <= fts_jump_px && dx * dx + dy * dy < bestd) {
				bestd = dx * dx + dy * dy; bests = (int)s;
			}
		}
		if (bests >= 0) {
			struct fts_contact_state *c = &fts_contacts[bests];
			pused[p] = sused[bests] = true;
			c->cand_frames++;
			c->cand_x = peaks[p].x; c->cand_y = peaks[p].y; c->cand_hx = peaks[p].hx; c->cand_hy = peaks[p].hy;
			if (c->cand_frames >= (fts_confirm ? fts_confirm : 1)) {
				fts_start_down((uint32_t)bests, &peaks[p]);
			}
			continue;
		}
		int frees = -1;
		for (uint32_t s = 0; s < FTS_MAX_CONTACTS; s++) {
			if (!fts_contacts[s].down && !fts_contacts[s].candidate && !sused[s]) { frees = (int)s; break; }
		}
		if (frees < 0) continue;
		struct fts_contact_state *c = &fts_contacts[frees];
		pused[p] = sused[frees] = true;
		c->candidate = true;
		c->cand_frames = 1;
		c->cand_x = peaks[p].x; c->cand_y = peaks[p].y; c->cand_hx = peaks[p].hx; c->cand_hy = peaks[p].hy;
		if (fts_confirm <= 1) {
			fts_start_down((uint32_t)frees, &peaks[p]);
		}
	}

	/* 3. A down finger that did not see a component this frame: allow one missed frame, then lift. */
	for (uint32_t s = 0; s < FTS_MAX_CONTACTS; s++) {
		struct fts_contact_state *c = &fts_contacts[s];
		if (c->down && !sused[s]) {
			if (++c->missed >= (fts_release_confirm ? fts_release_confirm : 1)) {
				fts_release_contact(s);
			}
		} else if (c->candidate && !sused[s]) {
			c->candidate = false; c->cand_frames = 0; fts_rejected++;
		}
	}
}

/* ---- all of it together --------------------------------------------------------------------- */
/* ---- all of it together --------------------------------------------------------------------- */

static void
show_state(const char *when)
{
	printf("fts: %s: votes %#x, clocks %#x %#x %#x, rate cfg %#x; pins cs/clk/mosi/miso cfg %#x %#x %#x %#x,"
	    " reset %#x/%u, int %#x/%u, avdd %#x/%u\n", when, rd(GCC_VOTE), rd(GCC_QUP1_M_AHB_CBCR),
	    rd(GCC_QUP1_S_AHB_CBCR), rd(A_SE2_HALT), rd(A_QSPI_REF_CFG), rd(GPIO_CFG(PIN_CS)),
	    rd(GPIO_CFG(PIN_CLK)), rd(GPIO_CFG(PIN_MOSI)), rd(GPIO_CFG(PIN_MISO)), rd(GPIO_CFG(PIN_RESET)),
	    rd(GPIO_IO(PIN_RESET)), rd(GPIO_CFG(PIN_INT)), rd(GPIO_IO(PIN_INT)), rd(GPIO_CFG(PIN_AVDD)), rd(GPIO_IO(PIN_AVDD)));
}

/* Power the chip up from nothing, in the vendor driver's order. */
static void
power_on(void)
{
	gpio_output(PIN_RESET, false, PULL_UP, 8);
	gpio_configure(PIN_INT, 0, PULL_UP, 8, false);
	io_supply_on();
	fts_sleep_ms(3);
	gpio_output(PIN_AVDD, true, PULL_NONE, 2);
	fts_sleep_ms(15);
}

static void
use_engine_pins(void)
{
	gpio_configure(PIN_MISO, PIN_FUNCTION_SPI, PULL_NONE, 6, false);
	gpio_configure(PIN_MOSI, PIN_FUNCTION_SPI, PULL_NONE, 6, false);
	gpio_configure(PIN_CLK, PIN_FUNCTION_SPI, PULL_NONE, 6, false);
	gpio_configure(PIN_CS, PIN_FUNCTION_SPI, PULL_NONE, 6, false);
}

static const char *
chip_name(void)
{
	return "focaltech";
}

static void
touch_reset(void)
{
	gpio_set(PIN_RESET, false);
	fts_sleep_ms(10);
	gpio_set(PIN_RESET, true);
	fts_sleep_ms(120);
}

static bool
chip_probe(bool verbose)
{
	for (int attempt = 0; attempt < 3; attempt++) {
		touch_reset();
		if (fts_probe(verbose)) {
			return true;
		}
		fts_sleep_ms(50);
	}
	return false;
}

static void
chip_poll(void)
{
	fts_poll();
}

static bool
bring_up(void)
{
	const char *problem = "its clocks cannot be turned on";
	uint32_t touch_steps = 5;

	PE_parse_boot_argn("touch_hv_steps", &touch_steps, sizeof(touch_steps));
	if (touch_steps < 1 || touch_steps > 5) {
		touch_steps = 5;
	}
	printf("fts: checking GPIO and clock state\n");
	show_state("as found");
	if (touch_steps < 3) {
		return false;
	}
	printf("fts: enabling panel supplies\n");
	power_on();
	if (touch_steps < 4) {
		return false;
	}
	printf("fts: enabling SPI clocks\n");
	if (clocks_on()) {
		printf("fts: serial engine: firmware %#x, interface %#x, parameters %#x\n", rd(GENI_FW_REVISION_RO),
		    rd(GENI_IF_DISABLE_RO), rd(SE_HW_PARAM_0));
		if (touch_steps < 5) {
			return false;
		}
		uint32_t spi_hz = 1000000;

		PE_parse_boot_argn("touch_spi_hz", &spi_hz, sizeof(spi_hz));
		if (spi_hz < 100000 || spi_hz > 10000000) {
			spi_hz = 1000000;
		}
		printf("fts: the bus at %u Hz\n", spi_hz);
		problem = geni_spi_init(spi_hz);
	}
	if (problem == NULL) {
		use_engine_pins();
		spi_transfer = geni_transfer;
		show_state("powered, on the serial engine");
		if (chip_probe(true)) {
			return true;
		}
		printf("fts: %s did not answer through the serial engine; trying the pins by hand\n", chip_name());
	} else {
		printf("fts: %s; driving the pins by hand\n", problem);
	}
	spi_transfer = bitbang_transfer;
	for (int attempt = 0; attempt < 2; attempt++) {
		bitbang_in = attempt == 0 ? PIN_MISO : PIN_MOSI;
		bitbang_out = attempt == 0 ? PIN_MOSI : PIN_MISO;
		bitbang_init();
		if (chip_probe(true)) {
			printf("fts: answers on pins driven by hand (data in on gpio%u)\n", bitbang_in);
			return true;
		}
	}
	show_state("no answer");
	return false;
}

static uint64_t
micros_now(void)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000;
}

#define GPIO_INTR_CFG(n)        (tlmm + 0x1000UL * (n) + 8 )   /* [0] enable, [1] polarity, [3:2] detection, [4] raw status */
#define GPIO_INTR_STATUS(n)     (tlmm + 0x1000UL * (n) + 0xc)   /* [0] an edge was latched */
static bool int_latched;

static void
int_latch_on(void)
{
	uint32_t before = rd(GPIO_INTR_CFG(PIN_INT));

	wr(GPIO_INTR_CFG(PIN_INT), (before & ~0x1fu) | 1u << 4 | 2u << 2 | 1u << 1);
	wr(GPIO_INTR_STATUS(PIN_INT), 0);
	int_latched = true;
	printf("fts: interrupt pin %u: intr_cfg %#x -> %#x, falling edges latched\n", PIN_INT, before,
	    rd(GPIO_INTR_CFG(PIN_INT)));
}

#define FTS_ACTIVE_POLL_US      4000u   /* active tier: 250 Hz */
#define FTS_IDLE_POLL_US        8000u   /* idle tier */
#define FTS_IDLE_HOLD_US        200000u
#define FTS_FALLBACK_US         16000u

struct fts_poll_sched {
	uint32_t active_us;
	uint32_t idle_us;
	uint32_t hold_us;
	uint64_t last_active_us;
	uint64_t next_deadline_us;
	bool in_active;
};

static void
fts_poll_sched_init(struct fts_poll_sched *s, bool has_boot_arg, uint32_t boot_poll_us)
{
	uint32_t active_us = FTS_ACTIVE_POLL_US;
	uint32_t idle_us = FTS_IDLE_POLL_US;

	if (has_boot_arg && boot_poll_us >= 250u && boot_poll_us <= 100000u) {
		if (boot_poll_us < active_us) {
			active_us = boot_poll_us;
		}
		if (boot_poll_us > idle_us) {
			idle_us = boot_poll_us;
		}
	}
	s->active_us = active_us;
	s->idle_us = idle_us;
	s->hold_us = FTS_IDLE_HOLD_US;
	s->last_active_us = 0;
	s->next_deadline_us = 0;
	s->in_active = false;
}

static uint32_t
fts_poll_next_sleep_us(struct fts_poll_sched *s, uint64_t looked_us, uint64_t done_us, bool got_event, bool any_down)
{
	bool prev_active = s->in_active;

	if (got_event || any_down) {
		s->last_active_us = done_us;
		s->in_active = true;
	} else if (s->in_active && done_us >= s->last_active_us && done_us - s->last_active_us >= s->hold_us) {
		s->in_active = false;
	}
	uint32_t period = s->in_active ? s->active_us : s->idle_us;
	uint64_t desired;

	if (s->next_deadline_us == 0 || s->in_active != prev_active) {
		desired = looked_us + period;
	} else {
		desired = s->next_deadline_us + period;
	}
	if (desired <= done_us) {
		desired = done_us + period;
	} else if (desired - done_us > (uint64_t)period * 2u) {
		desired = done_us + period;
	}
	s->next_deadline_us = desired;
	return (uint32_t)(desired - done_us);
}

static bool
fts_any_contact_down(void)
{
	for (uint32_t i = 0; i < FTS_MAX_CONTACTS; i++) {
		if (fts_contacts[i].down) return true;
	}
	return false;
}

static void
fts_thread(__unused void *parameter, __unused wait_result_t result)
{
	struct fts_poll_sched sched;
	uint32_t boot_poll_us = 0, latency = 0, reads = 0;
	bool has_poll_arg;
	uint64_t before = 0, reading = 0, last_poll_us = 0, last_status_us = 0;

	has_poll_arg = PE_parse_boot_argn("touch_poll_us", &boot_poll_us, sizeof(boot_poll_us));
	PE_parse_boot_argn("touch_lat", &latency, sizeof(latency));
	PE_parse_boot_argn("touch_flip", &flip, sizeof(flip));
	PE_parse_boot_argn("fts_filter", &fts_filter, sizeof(fts_filter));
	PE_parse_boot_argn("fts_confirm", &fts_confirm, sizeof(fts_confirm));
	PE_parse_boot_argn("fts_release", &fts_release_confirm, sizeof(fts_release_confirm));
	PE_parse_boot_argn("fts_min_nodes", &fts_min_nodes, sizeof(fts_min_nodes));
	PE_parse_boot_argn("fts_min_weight", &fts_min_weight, sizeof(fts_min_weight));
	PE_parse_boot_argn("fts_jump_px", &fts_jump_px, sizeof(fts_jump_px));
	PE_parse_boot_argn("fts_debug", &fts_debug, sizeof(fts_debug));
	if (fts_confirm < 1 || fts_confirm > 8) fts_confirm = 2;
	if (fts_release_confirm < 1 || fts_release_confirm > 8) fts_release_confirm = 2;
	if (fts_min_nodes < 1 || fts_min_nodes > 32) fts_min_nodes = 2;
	if (fts_jump_px > 1000) fts_jump_px = 220;
	if (!fts_filter) { fts_confirm = 1; fts_release_confirm = 1; fts_min_nodes = 1; fts_min_weight = 0; }
	fts_poll_sched_init(&sched, has_poll_arg, boot_poll_us);

	tlmm = ml_io_map(TLMM_PHYS, TLMM_SIZE);
	gcc = ml_io_map(GCC_PHYS, GCC_SIZE);
	se = ml_io_map(SE_PHYS, SE_SIZE);
	rsc = ml_io_map(RSC_PHYS, RSC_SIZE);
	rsc_version = (rd(rsc) >> 16) & 0xff;
	cmd_db = ml_io_map_wcomb(CMD_DB_PHYS, CMD_DB_SIZE);
	printf("fts: command database resource %s = %#x\n", supply_name, rpmh_address(supply_name));
	if (!bring_up()) {
		printf("fts: no %s touch screen\n", chip_name());
		thread_terminate(current_thread());
		return;
	}
	int_latch_on();
	printf("fts: %s touch screen ready; polling active=%u us idle=%u us (hold=%u ms); filter=%u confirm=%u/%u nodes=%u weight=%u jump=%u\n",
	    chip_name(), sched.active_us, sched.idle_us, sched.hold_us / 1000u, fts_filter, fts_confirm,
	    fts_release_confirm, fts_min_nodes, fts_min_weight, fts_jump_px);
	last_poll_us = last_status_us = micros_now();
	for (;;) {
		uint64_t looked = micros_now(), read_at = looked;
		bool waiting = !gpio_get(PIN_INT);

		if (int_latched && (rd(GPIO_INTR_STATUS(PIN_INT)) & 1)) {
			wr(GPIO_INTR_STATUS(PIN_INT), 0);
			waiting = true;
		}
		if (waiting) {
			chip_poll();
			read_at = micros_now();
			last_poll_us = read_at;
			reads++;
			reading += read_at - looked;
			if (latency) {
				annibale_tl("tl: c before %llu seen %llu read %llu\n", before, looked, read_at);
			}
		} else if (looked - last_poll_us >= FTS_FALLBACK_US) {
			chip_poll();
			read_at = micros_now();
			last_poll_us = read_at;
			reads++;
			reading += read_at - looked;
		}
		before = looked;
		if (read_at - last_status_us >= 60000000ULL) {
			last_status_us = read_at;
			printf("%s: so far %u reports in %u looks (%u bad), %u finger positions (%u rejected), the last at %u, %u; "
			    "interrupt line %s; a report takes %llu us to read; active=%u us idle=%u us\n",
			    chip_name(), seen.frames, seen.frames, seen.bad, seen.touches, fts_rejected, seen.last_x, seen.last_y,
			    gpio_get(PIN_INT) ? "high" : "low", reads ? reading / reads : 0,
			    sched.active_us, sched.idle_us);
		}
		sleep_us(fts_poll_next_sleep_us(&sched, looked, read_at, waiting, fts_any_contact_down()));
	}
}

void
annibale_fts_init(void)
{
	uint32_t enabled = 0;
	thread_t thread;

	if (!PE_parse_boot_argn("touchscreen", &enabled, sizeof(enabled)) || enabled != 3) {
		return;
	}
	if (kernel_thread_start(fts_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}
