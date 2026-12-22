/*
 * The boot loader's USB channel as the link behind en0 (see sys/annibale_net.h for what a link is).
 *
 * M1 of the USB network: no loader change, no DHCP. The two directions are the two doors the
 * production loader already leaves open while a kernel runs (osfmk/arm64/loader_return.c):
 *
 *   - host -> guest: "oem push" copies the pushed file into the kernel's loader_inbox and then
 *     publishes its length and a sequence number (loader_live_inbox()). The file is a batch of
 *     XNF1 frames; poll() checks each one and hands the Ethernet frames to annibale_net_input().
 *   - guest -> host: transmit() writes each frame into one contiguous ring buffer whose physical
 *     address and length are printed at boot; the host reads it with "oem stage ADDRESS LENGTH"
 *     and "get_staged", and acknowledges what it consumed with an ACK frame in the next push.
 *
 * Ring layout (little-endian, 1 MiB in one physical piece):
 *   0x000  struct xnl_header (256 bytes): magic "XNL1", version, ring_pa/ring_len, data offset and
 *          length, tx_head / tx_acked (monotonic byte counts into the data area), frame/byte/drop
 *          counters, the inbox sequence seen, the interface's MAC.
 *   0x100  data area: records written by transmit(), read by the host:
 *              u32 frame_length, u32 flags (1 = Ethernet frame), frame_length bytes
 *          A record may cross the end of the area; the host reads [tx_acked, tx_head) as a byte
 *          stream, so the wrap is invisible to it.
 *
 * The host -> guest file is a sequence of XNF1 frames (4-byte magic "XNF1", u32 seq, u16 length,
 * u16 flags, payload, u32 crc32 over the first 12+length bytes):
 *   0x0001 DATA  the payload is one Ethernet frame, handed to annibale_net_input()
 *   0x0002 ACK   the payload is a u64: the tx ring byte count the host has consumed
 *   0x0004 CTRL  reserved for M2 (link state, configuration)
 *
 * Only with boot-arg net_loader=1; net_static=1 additionally gives en0 192.168.137.200/24 in the
 * kernel, for the L2 test before configd is asked to run DHCP.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <net/bpf.h>
#include <net/ethernet.h>
#include <net/if.h>
#include <net/if_ether.h>
#include <net/if_media.h>
#include <net/if_types.h>
#include <net/kpi_interface.h>
#include <netinet/in.h>
#include <netinet/in_var.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/kpi_mbuf.h>
#include <sys/proc.h>
#include <sys/sockio.h>
#include <sys/systm.h>
#include <sys/annibale_net.h>
#include <vm/vm_kern.h>

extern uint64_t kvtophys(vm_offset_t va);
extern uint64_t loader_live_inbox(const char **data, uint64_t *len);      /* osfmk/arm64/loader_return.c */
extern uint32_t crc32(uint32_t crc, const void *buf, size_t len);         /* bsd/libkern/crc32.c */

#define XNL_MAGIC               0x314c4e58u     /* "XNL1" */
#define XNL_VERSION             1u
#define XNL_RING_SIZE           (4ULL << 20)    /* four contiguous megabytes: a large pipelined batch of replies */
#define XNL_HDR                 256u            /* the header, then the record stream */
#define XNL_DATA                ((uint32_t)(XNL_RING_SIZE - XNL_HDR))
#define XNL_REC                 8u              /* u32 length, u32 flags */
#define XNL_LINE                64u             /* data cache line, for the cleans below */

#define XNF_MAGIC               0x31464e58u     /* "XNF1" */
#define XNF_HDR                 12u
#define XNF_CRC                 4u
#define XNF_F_DATA              0x0001u
#define XNF_F_ACK               0x0002u
#define XNF_F_CTRL              0x0004u

#define XNL_STATIC_IP           0xc0a889c8u     /* 192.168.137.200, for net_static=1 */

struct xnl_header {
	uint32_t magic;
	uint32_t version;
	uint64_t ring_pa;
	uint64_t ring_len;
	uint32_t hdr_len;
	uint32_t data_off;
	uint32_t data_len;
	uint32_t link_up;
	uint64_t tx_head;              /* bytes written into the data area (monotonic) */
	uint64_t tx_acked;             /* bytes the host has consumed (its ACK frames) */
	uint64_t tx_frames;
	uint64_t tx_bytes;
	uint64_t tx_dropped;           /* the ring was full */
	uint64_t rx_frames;
	uint64_t rx_bytes;
	uint64_t rx_dropped;
	uint64_t inbox_seq;            /* the last loader_live_inbox() sequence processed */
	uint64_t ack_seq;              /* ACK frames applied */
	uint32_t errors;               /* frames in the inbox that were not sound */
	uint32_t reserved;
	uint8_t  mac[6];
	uint16_t mac_pad;
	uint64_t reserved2[15];
};
_Static_assert(sizeof(struct xnl_header) == XNL_HDR, "the loader link header is 256 bytes");
_Static_assert(XNL_RING_SIZE >= (256ULL << 10), "the loader link ring is at least 256 KiB");

static LCK_GRP_DECLARE(xnl_grp, "annibale-loader-net");
static LCK_MTX_DECLARE(xnl_lock, &xnl_grp);

static vm_offset_t xnl_ring;
static uint64_t xnl_ring_len;
static uint64_t xnl_ring_pa;

static inline struct xnl_header *
xnl_header(void)
{
	return (struct xnl_header *)(void *)(uintptr_t)xnl_ring;
}

static inline uint8_t *
xnl_data(void)
{
	return (uint8_t *)(uintptr_t)xnl_ring + XNL_HDR;
}

/* The loader reads the ring through its own mapping of the same memory, so the lines are written
 * back before the header is allowed to say that anything is there (the way the battery cache and
 * the scanout pointer are published). */
static void
xnl_clean(const void *at, uint64_t len)
{
	uintptr_t line = (uintptr_t)at & ~(uintptr_t)(XNL_LINE - 1);
	uintptr_t end = ((uintptr_t)at + len + XNL_LINE - 1) & ~(uintptr_t)(XNL_LINE - 1);

	for (; line < end; line += XNL_LINE) {
		__asm__ volatile ("dc cvac, %0" : : "r" (line) : "memory");
	}
	__asm__ volatile ("dsb ish" ::: "memory");
}

/* Write n bytes at pos in the circular data area, splitting at its end. */
static void
xnl_ring_write(uint32_t pos, const void *source, uint32_t n)
{
	const uint8_t *source_bytes = source;
	uint32_t first = n;

	if ((uint64_t)pos + n > XNL_DATA) {
		first = XNL_DATA - pos;
	}
	memcpy(xnl_data() + pos, source_bytes, first);
	if (n > first) {
		memcpy(xnl_data(), source_bytes + first, n - first);
	}
}

/* A frame to send: one record in the data area, published by moving tx_head. */
static bool
xnl_transmit(mbuf_t packet, size_t length)
{
	struct xnl_header *h = xnl_header();
	uint8_t frame[ANNIBALE_NET_FRAME_MAX];
	uint32_t pos, record, split;
	uint32_t n, flags;

	if (xnl_ring == 0 || length > ANNIBALE_NET_FRAME_MAX) {
		return false;
	}
	if (mbuf_copydata(packet, 0, length, frame) != 0) {
		return false;
	}
	n = (uint32_t)length;
	flags = XNF_F_DATA;
	record = XNL_REC + n;

	lck_mtx_lock(&xnl_lock);
	if (h->tx_head - h->tx_acked + record > XNL_DATA) {
		h->tx_dropped++;
		xnl_clean(h, sizeof(*h));
		lck_mtx_unlock(&xnl_lock);
		return false;
	}
	pos = (uint32_t)(h->tx_head % XNL_DATA);
	xnl_ring_write(pos, &n, sizeof(n));
	xnl_ring_write(pos + sizeof(n), &flags, sizeof(flags));
	xnl_ring_write(pos + XNL_REC, frame, n);
	split = record;
	if ((uint64_t)pos + record > XNL_DATA) {
		split = XNL_DATA - pos;
	}
	xnl_clean(xnl_data() + pos, split);
	if (record > split) {
		xnl_clean(xnl_data(), record - split);
	}
	h->tx_head += record;
	h->tx_frames++;
	h->tx_bytes += n;
	xnl_clean(h, sizeof(*h));
	lck_mtx_unlock(&xnl_lock);
	return true;
}

/* Take the batch the host pushed and hand its frames up; returns how many were handed up. */
static unsigned
xnl_poll(void)
{
	struct xnl_header *h = xnl_header();
	const char *data = NULL;
	uint64_t len = 0, seq, off = 0;
	uint64_t acked = 0;
	unsigned frames = 0, acked_frames = 0, dropped = 0, errors = 0;
	uint64_t bytes = 0;

	if (xnl_ring == 0) {
		return 0;
	}
	seq = loader_live_inbox(&data, &len);
	if (seq == 0 || seq == h->inbox_seq || data == NULL) {
		return 0;
	}
	while (len - off >= XNF_HDR + XNF_CRC) {
		const uint8_t *frame = (const uint8_t *)data + off;
		uint32_t magic, stored, crc;
		uint16_t frame_len, flags;

		memcpy(&magic, frame, sizeof(magic));
		memcpy(&frame_len, frame + 8, sizeof(frame_len));
		memcpy(&flags, frame + 10, sizeof(flags));
		if (magic != XNF_MAGIC) {
			errors++;
			break;
		}
		if ((uint64_t)frame_len + XNF_HDR + XNF_CRC > len - off) {
			errors++;
			break;
		}
		memcpy(&stored, frame + XNF_HDR + frame_len, sizeof(stored));
		crc = crc32(0, frame, XNF_HDR + frame_len);
		if (crc != stored) {
			errors++;
			break;
		}
		if (flags & XNF_F_DATA) {
			if (frame_len >= ETHER_HDR_LEN && frame_len <= ANNIBALE_NET_FRAME_MAX) {
				annibale_net_input(frame + XNF_HDR, frame_len);
				frames++;
				bytes += frame_len;
			} else {
				dropped++;
			}
		} else if (flags & XNF_F_ACK) {
			uint64_t at = 0;

			if (frame_len >= sizeof(at)) {
				memcpy(&at, frame + XNF_HDR, sizeof(at));
				acked = at;
				acked_frames++;
			} else {
				errors++;
			}
		}
		off += XNF_HDR + frame_len + XNF_CRC;
	}

	lck_mtx_lock(&xnl_lock);
	h->inbox_seq = seq;
	h->rx_frames += frames;
	h->rx_bytes += bytes;
	h->rx_dropped += dropped;
	h->errors += (uint32_t)errors;
	if (acked_frames != 0) {
		h->ack_seq += acked_frames;
		if (acked <= h->tx_head && acked > h->tx_acked) {
			h->tx_acked = acked;
		}
	}
	xnl_clean(h, sizeof(*h));
	lck_mtx_unlock(&xnl_lock);
	return frames;
}

/* net_static=1: give en0 the address the L2 test pings, before anything is asked of configd. */
static void
xnl_static_address(void)
{
	ifnet_t ifp = NULL;
	struct ifreq ifr;
	struct sockaddr_in *sin;
	errno_t error;

	if (ifnet_find_by_name("en0", &ifp) != 0 || ifp == NULL) {
		printf("net: loader link: en0 not found for the static address\n");
		return;
	}
	bzero(&ifr, sizeof(ifr));
	strlcpy(ifr.ifr_name, "en0", sizeof(ifr.ifr_name));
	sin = (struct sockaddr_in *)(void *)&ifr.ifr_addr;
	sin->sin_len = sizeof(*sin);
	sin->sin_family = AF_INET;
	sin->sin_addr.s_addr = htonl(XNL_STATIC_IP);
	error = in_control(NULL, SIOCSIFADDR, (caddr_t)(void *)&ifr, ifp, kernproc);
	printf("net: loader link static address 192.168.137.200/24, SIOCSIFADDR error %d\n", error);
	ifnet_release(ifp);
}


/* boot-arg net_up_delay=N (default 15 s): keep the link down for N seconds after en0 is made, so
 * the host bridge is already running when configd sees the link-up event and starts DHCP on it.
 * net_up_delay=0 brings the link up at once (the old behaviour). */
static void
xnl_link_up_later(void *arg, wait_result_t wait __unused)
{
	uint32_t seconds = (uint32_t)(uintptr_t)arg;

	printf("net: loader link stays down for %u s (net_up_delay=%u)\n", seconds, seconds);
	delay_for_interval(seconds, NSEC_PER_SEC);
	printf("net: loader link is up now (net_up_delay=%u)\n", seconds);
	annibale_net_link_state(true);
}

static struct annibale_net_link xnl_link = {
	.name = "the boot loader's USB channel",
	.address = { 0x02, 'l', 'o', 'a', 'd', 'r' },   /* locally administered, no device's own */
	.wireless = false,
	.up = true,                     /* the channel exists once the driver takes the boot argument */
	.transmit = xnl_transmit,
	.poll = xnl_poll,
};

void
annibale_loader_net_init(void)
{
	struct xnl_header *h;
	uint32_t on = 0, stat = 0, up_delay = 15;   /* default: DHCP waits for the host bridge */
	thread_t thread;

	if (!PE_parse_boot_argn("net_loader", &on, sizeof(on)) || !on) {
		return;
	}
	(void)PE_parse_boot_argn("net_up_delay", &up_delay, sizeof(up_delay));
	if (up_delay != 0) {
		xnl_link.up = false;
	}
	if (kmem_alloc_contig(kernel_map, &xnl_ring, XNL_RING_SIZE, PAGE_MASK, 0, 0,
	    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS || xnl_ring == 0) {
		printf("net: loader link: no %llu bytes in one piece\n", (unsigned long long)XNL_RING_SIZE);
		xnl_ring = 0;
		return;
	}
	xnl_ring_len = XNL_RING_SIZE;
	xnl_ring_pa = kvtophys(xnl_ring);
	h = xnl_header();
	h->magic = XNL_MAGIC;
	h->version = XNL_VERSION;
	h->ring_pa = xnl_ring_pa;
	h->ring_len = xnl_ring_len;
	h->hdr_len = XNL_HDR;
	h->data_off = XNL_HDR;
	h->data_len = XNL_DATA;
	h->link_up = xnl_link.up ? 1 : 0;
	memcpy(h->mac, xnl_link.address, sizeof(xnl_link.address));
	xnl_clean(h, sizeof(*h));
	printf("net: loader link ring pa %llx len %llu hdr %u data %u (net_loader=1)\n",
	    (unsigned long long)xnl_ring_pa, (unsigned long long)xnl_ring_len, (unsigned)XNL_HDR,
	    (unsigned)XNL_DATA);
	if (!annibale_net_attach(&xnl_link)) {
		printf("net: loader link: en0 already has a link\n");
		return;
	}
	if (up_delay != 0) {
		if (kernel_thread_start(xnl_link_up_later, (void *)(uintptr_t)up_delay, &thread) == KERN_SUCCESS) {
			thread_deallocate(thread);
		} else {
			printf("net: loader link: no thread for net_up_delay\n");
		}
	}
	if (PE_parse_boot_argn("net_static", &stat, sizeof(stat)) && stat != 0) {
		xnl_static_address();
	}
}