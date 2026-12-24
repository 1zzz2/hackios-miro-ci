/*
 * The Wi-Fi card of the REDMI K90 (annibale, SM8750 "sun") hangs off a PCIe root complex, which
 * is the structural difference from the POCO X5 Pro: there bsd/dev/annibale_wifi.c
 * talks to the WCN6750 over SMEM, SMP2P, IPCC and PIL with no PCI anywhere. On this phone the
 * device tree's pcie0 (qcom,pci-msm, the merged decompile's line 34449 onward, the node
 * pcie@1c00000) is a DesignWare root complex whose endpoint is the WCN7850's wifi function: the
 * endpoint's device tree node wlan_kiwi (line 1005, qcom,cnss-kiwi) names supported-ids 0x1107
 * under vendor 0x17cb, and qcom,wlan-rc-num says root complex 0. A first conversation with the
 * card therefore means: read the link's state, read the card's identification out of its config
 * space, and read what its MHI bus says -- all before any firmware is downloaded. This file is
 * that survey, written blind against the vendor's own driver.
 *
 * The vendor's driver for this exact node is drivers/pci/controller/pci-msm.c of the
 * kernel_oneplus_sm8750 branch "sixteen" (the device tree's compatible names it), and this file
 * takes its facts from it: the root complex's own config space (the DBI) is the dm_core window
 * (line 3650: the config base of the root complex's own bus is dm_core); the link is up when
 * dm_core + 0x80 (its PCIE20_CAP 0x70 plus 0x10 LINKCTRLSTATUS, lines 143-145) has bit 29, the
 * data link layer active (line 3459); the raw state machine reads parf + 0x1b0 masked to 0x3f
 * (lines 92, 3504); a DesignWare root complex reaches an endpoint's config space by programming
 * an iATU outbound window to a config type (its cfg_bdf remaps region 0 to bus 1 as type CFG0,
 * lines 3604-3622, register layout lines 173-180); and it refuses endpoint config access with
 * the link down, because such a request would hang the bus (line 3681). This file refuses too.
 *
 * The MHI part follows Linux 6.6: BAR0 of the card maps its register block (drivers/bus/mhi/
 * common.h lines 17-27: MHIREGLEN 0x00, MHIVER 0x08, MHICFG 0x10, CHDBOFF 0x18, ERDBOFF 0x20,
 * BHIOFF 0x28, BHIEOFF 0x2c, MHICTRL 0x38, MHISTATUS 0x48); MHISTATUS bits [15:8] carry the
 * device state and bit 2 its fatal SYS_ERR (common.h 113-114); the states are RESET 0, READY 1,
 * M0 2, M1 3, M2 4, M3 5, M3_FAST 6, BHI 7 and SYS_ERR 0xff (include/linux/mhi.h 150-159).
 *
 * Writing discipline for a blind first run, same as the phone's other _hv files: the survey
 * steps are pure reads. Only two things are ever written, and both are given back before the
 * run ends: iATU region 0, saved whole and restored the way the vendor programs it (line 3593,
 * window off before touching it, enable written last), and the endpoint's BAR registers for the
 * sizing test, written all-ones and restored, every write read back. Nothing happens at all
 * unless a boot-arg asks:
 *
 *   pcie=N   run steps 1 through N, clamped to 10.
 *
 *   step 1  read-only, the clock controller and the pin controller only: the two PCIe power
 *           domains, the root complex's clocks, and the six pins the device tree wires to the
 *           card (wlan-en 16, sw-ctrl 18 and 19, perst 102, clkreq 103, wake 104) as the boot
 *           firmware left them.
 *   step 2  read-only, the root complex itself, 30 s after step 1 so that the host has step 1's
 *           report if these reads stall the SoC, and only with both domains on and the cfg_ahb,
 *           slv_axi, mstr_axi and aux clocks running: the link state machine and the data link
 *           layer's own answer, the PHY's PHYSTATUS bit, 0 once ready (device tree qcom,phy-status-offset
 *           0x414 bit 6, lines 34483-34484), the root complex's own header read from the DBI,
 *           and the whole iATU window as the boot loader left it. (The first run of the survey
 *           with these reads in step 1, kernel 474d6e9, stopped answering USB 8 s into the boot.)
 *   step 3  the endpoint itself: with the link up (the vendor's rule), region 0 is remapped to
 *           CFG and the card's 64-byte header, capability list and BARs are read, with the
 *           sizing test -- 0x17cb:0x1107 is the WCN7850 the device tree expects.
 *   step 4  MHI: if the card got a BAR0 inside the inbound memory window (device tree ranges,
 *           cpu 0x40300000 for 0x3d00000, unmapped), it is mapped and the device's state read.
 *
 *   step 5  read BHI execution environment, status and errors, BHIe transmit status, and the
 *           PARF RID 0x100 to SID table chain. Requires the known WCN7850 and a live link.
 *
 *   step 6  read only SCR0, IDR0 and IDR1 from apps SMMU after checking that PCIe remains powered
 *           and linked. The SMMU window is read once at its global page; SID and context scans are
 *           a later step after this access succeeds on the device.
 *   step 7  the card's firmware, PBL to mission mode (mhi_pcie_fw.c). Only with pcie_power=1; region 0
 *           goes back to the card's config space for it and stays there.
 *   step 8  once step 7 reached mission mode: QRTR's MHI channels, the router on them (mhi_pcie_fw.c).
 *   step 9  the exchange with the firmware's WLFW service up to FW_READY (mhi_pcie_wlfw.c).
 *   step 10 in place of steps 7 to 9: the Wi-Fi driver (ath12k, tools/mk-ath12k.sh, through annibale_lx.c), which
 *           has steps 7 and 8 run when it powers the card up, and talks to the WLFW service itself.
 *
 * Without pcie_power=1 nothing persists -- everything written is restored -- so there is no quiesce on the
 * way out. pcie_power=1 with pcie=2 or more powers root complex 0 and the card up between steps 1
 * and 2 when step 1 finds them off (mhi_pcie_power.c); that is left on until the reset. Right after that
 * power-up, bt=N starts the chip's Bluetooth half in a thread of its own (annibale_bt_hci.c).
 *
 * pcie= selects the WCN7850 bring-up steps. On K90, wifi=1 enables the
 * userland Wi-Fi setup job and does not select a PCIe bring-up step.
 */
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/annibale_input.h>
#include <sys/annibale_qrtr.h>
#include <sys/systm.h>

#include "mhi_pcie_private.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern const uint8_t *annibale_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
extern kern_return_t thread_terminate(thread_t thread);
extern void loader_log_putc(char c);
extern void loader_log_line(const char *line);
extern bool disable_serial_output;
extern bool disable_kprintf_output;
extern uint64_t mhi_pcie_get_sink_pa(void);
void mhi_pcie_msi_init(uint64_t msi_phys);

static bool leaving;

/* printf already lands in the loader's log through PE_kputc; the explicit write is
   only for when printf cannot run (leaving, interrupts off, kprintf disabled) */
int
mhi_pcie_say(const char *format, ...)
{
	char line[300];
	va_list list;
	int length;

	va_start(list, format);
	length = vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	if (!leaving && ml_get_interrupts_enabled() &&
	    !(disable_serial_output || disable_kprintf_output)) {
		printf("%s", line);
	} else {
		loader_log_line(line);
	}
	return length;
}

#define printf mhi_pcie_say

static inline uint32_t
rd(vm_offset_t address)
{
	return *(volatile uint32_t *)address;
}

static inline void
wr(vm_offset_t address, uint32_t value)
{
	*(volatile uint32_t *)address = value;
}

/* ---- the windows, from the device tree's pcie@1c00000 (lines 34449 ff) and its friends ------ */

#define PARF_PHYS                 0x01c00000UL      /* "parf", 0x3000 */
#define PARF_SIZE                 0x003000UL
#define PHY_PHYS                  0x01c06000UL      /* "phy", 0x2000 */
#define PHY_SIZE                  0x002000UL
#define DM_CORE_PHYS              0x40000000UL      /* "dm_core" 0xf1d, "elbi" 0xa8, "iatu" at +0x1000 for 0x1000 */
#define DM_CORE_SIZE              0x002000UL        /* one mapping covers all three */
#define IATU_OFF                  0x00001000UL
#define CONF_PHYS                 0x40100000UL      /* "conf": the window config accesses go through */
#define CONF_SIZE                 0x0001000UL       /* the vendor's remapped window is 4 KiB (pci-msm.c 3619) */
#define PCIE_SM_PHYS              0x01d07000UL      /* "pcie_sm", 0x7000 */
#define PCIE_SM_SIZE              0x0007000UL
#define GCC_PHYS                  0x00100000UL      /* clock-controller@100000 (device tree line 18520) */
#define GCC_SIZE                  0x006e000UL
/*
 * The pin registers start 0x100000 above the vendor device tree's tlmm reg (0xf000000), as in
 * mainline sm8750.dtsi and annibale_goodix.c's board_setup(). Reading pin 16 at the vendor base
 * plus 0x10000 stopped the SoC (kernel 76c1ad6, pcie_pause=8).
 */
#define TLMM_PHYS                 0x0f100000UL
#define TLMM_SIZE                 0x00102000UL

/* inbound memory, mapped without translation: the device tree's ranges, cpu == pci */
#define PCIE_MEM_BASE             0x40300000UL
#define PCIE_MEM_END              0x44000000UL      /* + 0x3d00000 */

/* DesignWare PCIe Root Complex MSI receiver registers */
#define PCIE_MSI_ADDR_LO          0x0820
#define PCIE_MSI_ADDR_HI          0x0824
#define PCIE_MSI_INTR_ENABLE(g)   (0x0828 + (g) * 12)
#define PCIE_MSI_INTR_MASK(g)     (0x082c + (g) * 12)
#define PCIE_MSI_INTR_STATUS(g)   (0x0830 + (g) * 12)
#define PCIE_MSI_PHYS             0x40200000UL      /* dedicated MSI address outside WCN7850 BAR0 (0x40400000) */

/*
 * The clock controller's power domains for root complex 0: gcc_pcie_0_gdsc at 0x6b004 and
 * gcc_pcie_0_phy_gdsc at 0x6c000, offsets from the platform's clock table (its gdscr fields),
 * read the way Linux' gdsc driver reads a domain: bits [31:30], 0 off and 3 on.
 */
#define GDSC_PCIE0                0x0006b004UL
#define GDSC_PCIE0_PHY            0x0006c000UL
#define GDSC_PWR_ON               (1u << 31)        /* Linux gdsc.c PWR_ON_MASK */

/*
 * The root complex's clock branches (gcc-sm8750.c halt_reg offsets); bit 31 of each CBCR is
 * CLK_OFF (clk-branch.h). The parf, phy and DBI windows answer only with the two domains on and
 * these clocks running: a read of an unclocked block can stall the interconnect and hang the SoC,
 * which USB cannot recover, so step 2 reads none of them otherwise.
 */
#define CBCR_CLK_OFF              (1u << 31)
static const struct { uint32_t offset; const char *name; } pcie0_clocks[] = {
	{ 0x6b040, "cfg_ahb" }, { 0x6b020, "slv_axi" }, { 0x6b030, "mstr_axi" }, { 0x6b044, "aux" },
	{ 0x6b01c, "slv_q2a_axi" }, { 0x6b054, "pipe" },
};
#define PCIE0_CLOCKS_NEEDED       4                 /* cfg_ahb, slv_axi, mstr_axi and aux */

/* the state machine and the vendor's status words (pci-msm.c 92, 143-145, 3459, 3504) */
#define PARF_LTSSM                0x01b0            /* the state is the low 6 bits */
#define PCIE20_DEVCTRLSTATUS      0x0078            /* the express capability at its fixed spot */
#define PCIE20_LINKCTRLSTATUS     0x0080
#define LINK_ACTIVE               (1u << 29)        /* the data link layer: pci-msm.c 3459 */
#define PHY_STATUS                0x0414            /* device tree line 34483... */
#define PHY_NOT_READY             (1u << 6)         /* ... and its bit 6: PHYSTATUS of the QMP PCS, 0 once the PHY is ready */

/* iATU, the vendor's layout (pci-msm.c 173-180); the window holds outbound regions 0 through 7 */
#define IATU_REGION(n)            (0x200UL * (n))
#define IATU_CTRL1(n)             (IATU_REGION(n) + 0x00)   /* [4:0] the type */
#define IATU_CTRL2(n)             (IATU_REGION(n) + 0x04)   /* bit 31 enables the region */
#define IATU_LBAR(n)              (IATU_REGION(n) + 0x08)
#define IATU_UBAR(n)              (IATU_REGION(n) + 0x0c)
#define IATU_LAR(n)               (IATU_REGION(n) + 0x10)   /* the limit, an address not a size */
#define IATU_LTAR(n)              (IATU_REGION(n) + 0x14)
#define IATU_UTAR(n)              (IATU_REGION(n) + 0x18)
#define IATU_ENABLE               (1u << 31)
#define IATU_TYPE_CFG0            0x04              /* type 0 config, the device on the link (line 184) */
#define IATU_TYPE_CFG1            0x05              /* type 1 config, across a bridge (line 185) */
#define BDF(bus, devfn)           ((uint32_t)(bus) << 24 | (uint32_t)(devfn) << 16)     /* pci-msm.c 307 */

/* the endpoint the device tree expects (wlan_kiwi, line 1005: supported-ids <0x1107>) */
#define WCN_VENDOR                0x17cb
#define WCN7850_DEVICE            0x1107
/* miro's card is the same WCN7850 family under another id: mhi_pcie.c's device-tree note says
 * wlan_kiwi's supported-ids is 0x1107, and the Redmi K80 Pro's DT says wlan_peach's is 0x110e
 * (WCN7880 Peach v2). Both answer the same MHI/wlfw interface; the older port saw 0x110e enumerate. */
#define WCN_PEACH_DEVICE          0x110e


/* the card's register block (Linux 6.6 drivers/bus/mhi/common.h 17-27, 111-114) */
#define MHI_REGLEN                0x00
#define MHI_VER                   0x08              /* [31:16] minor, [15:0] major */
#define MHI_CFG                   0x10
#define MHI_CHDBOFF               0x18
#define MHI_ERDBOFF               0x20
#define MHI_BHIOFF                0x28
#define MHI_BHIEOFF               0x2c
#define MHI_DEBUGOFF              0x30
#define MHI_CTRL                  0x38              /* [15:8] what the host asks for, bit 1 its reset */
#define MHI_STATUS                0x48              /* [15:8] what the device is, bit 2 SYS_ERR */

/* SM8750 apps SMMU, device-tree reg 0x15000000+0x100000. */
#define APPS_SMMU_PHYS             0x15000000UL
#define APPS_SMMU_SIZE             0x00100000UL
#define SMMU_SCR0                  0x000
#define SMMU_IDR0                  0x020
#define SMMU_IDR1                  0x024
#define SMMU_SCR0_CLIENTPD         0x00000001        /* set: the SMMU passes SIDs it does not match */
#define SMMU_GBPA                  0x044             /* Qualcomm's global bypass permission register */
#define SMMU_GFSR                  0x048             /* global fault status: which stream ID faulted, why */
#define SMMU_GFSYNR0               0x050
#define SMMU_GFSYNR1               0x054

static vm_offset_t parf, phy, dm_core, conf, pcie_sm, gcc, tlmm;
static uint32_t ep_vendor, ep_device, ep_bar0, ep_bar1;

static inline bool
ep_is_wcn(void)
{
	return ep_vendor == WCN_VENDOR && (ep_device == WCN7850_DEVICE || ep_device == WCN_PEACH_DEVICE);
}
static bool ep_alive, link_up;
static uint32_t power;                       /* pcie_power=1: mhi_pcie_power.c, BAR0 assigned */

static const char *
ltssm_name(uint32_t state)
{
	static const char *const names[] = {
		/* 0x00 */ "DETECT_QUIET", "DETECT_ACTIVE", "POLL_ACTIVE", "POLL_COMPLIANCE",
		/* 0x04 */ "POLL_CONFIG", "PRE_DETECT_QUIET", "DETECT_WAIT", "CFG_LINKWD_START",
		/* 0x08 */ "CFG_LINKWD_ACCEPT", "CFG_LANENUM_WAIT", "CFG_LANENUM_ACCEPT",
		/* 0x0c */ "CFG_COMPLETE", "CFG_IDLE", "RCVRY_LOCK", "RCVRY_SPEED",
		/* 0x10 */ "RCVRY_RCVRCFG", "RCVRY_IDLE", "L0", "L0S",
		/* 0x14 */ "L123_SEND_EIDLE", "L1_IDLE", "L2_IDLE", "L2_WAKE",
		/* 0x18 */ "DISABLED_ENTRY", "DISABLED_IDLE", "DISABLED", "LPBK_ENTRY",
		/* 0x1c */ "LPBK_ACTIVE", "LPBK_EXIT", "LPBK_EXIT_TIMEOUT", "HOT_RESET_ENTRY",
		/* 0x20 */ "RCVRY_EQ0", "RCVRY_EQ1", "RCVRY_EQ2", "RCVRY_EQ3"
	};

	if ((state & 0x3f) >= sizeof(names) / sizeof(names[0])) {
		return "beyond the vendor's table";
	}
	return names[state & 0x3f];
}

static const char *
mhi_state_name(uint32_t state)
{
	switch (state) {
	case 0x00:
		return "RESET";
	case 0x01:
		return "READY";
	case 0x02:
		return "M0, booted and running";
	case 0x03:
		return "M1";
	case 0x04:
		return "M2, asleep";
	case 0x05:
		return "M3";
	case 0x06:
		return "M3_FAST";
	case 0x07:
		return "BHI, ready for its host to load firmware";
	case 0xff:
		return "SYS_ERR";
	default:
		return "a state the specification does not name";
	}
}

/* ---- steps 1 and 2: power, pins, link -- every line a read --------------------------------------------------------------------------------- */

static void
survey_windows(void)
{
	parf = ml_io_map(PARF_PHYS, PARF_SIZE);
	phy = ml_io_map(PHY_PHYS, PHY_SIZE);
	dm_core = ml_io_map(DM_CORE_PHYS, DM_CORE_SIZE);
	conf = ml_io_map(CONF_PHYS, CONF_SIZE);
	pcie_sm = ml_io_map(PCIE_SM_PHYS, PCIE_SM_SIZE);
	gcc = ml_io_map(GCC_PHYS, GCC_SIZE);
	tlmm = ml_io_map(TLMM_PHYS, TLMM_SIZE);
	if (parf == 0 || phy == 0 || dm_core == 0 || conf == 0 || pcie_sm == 0 || gcc == 0 || tlmm == 0) {
		printf("pcie: a window cannot be mapped: the survey stops here\n");
	}
}

static const char *
domain_state(uint32_t value)
{
	switch ((value >> 30) & 3) {
	case 0:
		return "off";
	case 3:
		return "on";
	default:
		return "between -- mid-transition or stuck";
	}
}

/* Whether the root complex's registers may be read: both domains on and the needed clocks running. */
static bool
show_power(void)
{
	uint32_t a = rd(gcc + GDSC_PCIE0), b = rd(gcc + GDSC_PCIE0_PHY);
	bool readable = (a & GDSC_PWR_ON) && (b & GDSC_PWR_ON);

	printf("pcie: the clock controller's PCIe power domains: root complex %#010x is %s, the phy %#010x is %s\n",
	    a, domain_state(a), b, domain_state(b));
	for (unsigned i = 0; i < sizeof(pcie0_clocks) / sizeof(pcie0_clocks[0]); i++) {
		uint32_t cbcr = rd(gcc + pcie0_clocks[i].offset);

		printf("pcie: clock %s (CBCR %#lx) %#010x: %s\n", pcie0_clocks[i].name,
		    (unsigned long)(GCC_PHYS + pcie0_clocks[i].offset), cbcr, (cbcr & CBCR_CLK_OFF) ? "off" : "running");
		if (i < PCIE0_CLOCKS_NEEDED && (cbcr & CBCR_CLK_OFF)) {
			readable = false;
		}
	}
	return readable;
}

/*
 * One pin as Android's firmware left it. Layout from the platform's own pin controller driver
 * (pinctrl-sm8750.c): the per-pin blocks are 0x1000 apart; control at +0 holds pull in [1:0] (0 none, 1 down, 2 keeper, 3 up),
 * function in [5:2], drive in [8:6], output enable at bit 9 (its PINGROUP macro, lines 35-43);
 * io at +4 carries the input's value at bit 0 and the output's at bit 1 (in_bit, out_bit,
 * lines 67-68). The function names of the six pins are that driver's lines 1451-1543.
 */
static void
show_pin(const char *what, unsigned pin, unsigned alt1, const char *alt1_name)
{
	uint32_t ctl = rd(tlmm + 0x1000UL * pin), io = rd(tlmm + 0x1000UL * pin + 0x04);
	static const char *const pulls[] = { "no pull", "pull-down", "keeper", "pull-up" };       /* msm_gpio_set_config */
	unsigned mux = (ctl >> 2) & 0xf;

	printf("pcie: GPIO %3u (%s): mux %u (%s), %s, output enable %u, driven %u, input reads %u\n",
	    pin, what, mux, mux == 0 ? "plain gpio" : (mux == alt1 ? alt1_name : "some other function"),
	    pulls[ctl & 3], (ctl >> 9) & 1, (io >> 1) & 1, io & 1);
}

static void
show_link(void)
{
	uint32_t ltssm = rd(parf + PARF_LTSSM) & 0x3f, status = rd(dm_core + PCIE20_LINKCTRLSTATUS);
	uint32_t physt = rd(phy + PHY_STATUS);

	link_up = (status & LINK_ACTIVE) != 0;
	printf("pcie: link: state machine is in %s (%#x); data link layer %s (link status %#010x, device status %#010x)\n",
	    ltssm_name(ltssm), ltssm, link_up ? "is up, the card answered training" : "is down",
	    status, rd(dm_core + PCIE20_DEVCTRLSTATUS));
	printf("pcie: the phy is %s (PCS status %#010x at %#lx)\n",
	    (physt & PHY_NOT_READY) ? "not ready" : "ready", physt, (unsigned long)(PHY_PHYS + PHY_STATUS));
	printf("pcie: the state manager's debug registers: %#010x %#010x %#010x (the boot-args watch the first two)\n",
	    rd(pcie_sm + 0x1040), rd(pcie_sm + 0x1048), rd(pcie_sm + 0x104c));
}

/* the root complex's own header, read straight from the DBI window as the vendor's driver does */
static void
show_root_complex(void)
{
	uint32_t id = rd(dm_core), hdr = rd(dm_core + 0x0c), buses = rd(dm_core + 0x18), cap;
	unsigned hops = 0;

	printf("pcie: the root complex's own identity: %#06x:%#06x, class %#06x revision %#x, header type %#x\n",
	    id & 0xffff, id >> 16, rd(dm_core + 0x08) >> 8, rd(dm_core + 0x08) & 0xff, (hdr >> 16) & 0x7f);
	printf("pcie: its numbering: bus %u, secondary %u, subordinate %u\n",
	    rd(dm_core + 0x18) & 0xff, (buses >> 8) & 0xff, (buses >> 16) & 0xff);
	printf("pcie: its own express capability:\n");
	for (cap = rd(dm_core + 0x34) & 0xfc; cap != 0 && hops++ < 48; cap = rd(dm_core + cap) >> 8 & 0xfc) {
		uint32_t lnk;

		if ((rd(dm_core + cap) & 0xff) != 0x10) {
			continue;
		}
		lnk = rd(dm_core + cap + 0x10);                /* LNKCTL in the low half, LNKSTA in the high */
		printf("pcie:   at %#x: link status %#06x -- speed %u, width x%u, link trained %s\n",
		    cap, lnk >> 16, (lnk >> 16) & 0xf, (lnk >> 20) & 0x3f, (lnk & (1u << 29)) ? "yes" : "no");
		return;
	}
	printf("pcie:   no express capability found\n");
}

static void
show_iatu(void)
{
	vm_offset_t iatu = dm_core + IATU_OFF;

	printf("pcie: the iATU as the boot loader left it (only the regions it touched):\n");
	for (unsigned n = 0; n < 8; n++) {
		uint32_t ctrl1 = rd(iatu + IATU_CTRL1(n)), ctrl2 = rd(iatu + IATU_CTRL2(n));

		if (ctrl1 == 0 && ctrl2 == 0) {
			continue;
		}
		printf("pcie:   region %u: type %#x, %s, cpu %#010x..%#010x -> %#010x%08x\n", n, ctrl1 & 0x1f,
		    (ctrl2 & IATU_ENABLE) ? "enabled" : "disabled", rd(iatu + IATU_LBAR(n)), rd(iatu + IATU_LAR(n)),
		    rd(iatu + IATU_UTAR(n)), rd(iatu + IATU_LTAR(n)));
	}
}

/* ---- step 3: the endpoint's config space, through the vendor's own remap scheme ------------- */

static uint32_t
ep_conf(unsigned where)
{
	return rd(conf + (where & ~3u));
}

/* Peach native driver (pk.c) endpoint config access */
uint32_t
mhi_pcie_pk_config_read(uint32_t where)
{
	return conf != 0 ? ep_conf(where) : 0xffffffffu;
}

void
mhi_pcie_pk_config_write(uint32_t where, uint32_t value)
{
	if (conf != 0) {
		wr(conf + (where & ~3u), value);
	}
}

static uint32_t region_offset[7] = { 0x00, 0x04, 0x08, 0x0c, 0x10, 0x14, 0x18 };
static const char *const region_name[7] = { "ctrl1", "ctrl2", "lbar", "ubar", "lar", "ltar", "utar" };

static void
region0_read(vm_offset_t iatu, uint32_t save[7])
{
	for (unsigned n = 0; n < 7; n++) {
		save[n] = rd(iatu + region_offset[n]);
	}
}

static void
region0_write(vm_offset_t iatu, const uint32_t want[7])
{
	wr(iatu + IATU_CTRL2(0), 0);                          /* off before anything is touched, pci-msm.c 3593 */
	for (unsigned n = 0; n < 7; n++) {
		if (n == 1) {
			continue;                             /* ctrl2, with its enable bit, goes last */
		}
		wr(iatu + region_offset[n], want[n]);
		if (rd(iatu + region_offset[n]) != want[n]) {
			printf("pcie: region 0's %s did not take: %#010x instead of %#010x\n", region_name[n],
			    rd(iatu + region_offset[n]), want[n]);
		}
	}
	wr(iatu + IATU_CTRL2(0), want[1]);
}

/*
 * The endpoint's BARs, read, sized the ordinary way (all-ones in, size out) and given back
 * exactly as found -- the only device writes this survey makes, and it is undone at once.
 */
static void
show_bars(void)
{
	uint32_t bar1_original, mask, size;
	unsigned io, type;

	ep_bar0 = ep_conf(0x10);
	ep_bar1 = ep_conf(0x14);
	bar1_original = ep_bar1;
	printf("pcie: BAR0 %#010x, BAR1 %#010x, BAR2 %#010x, BAR3 %#010x, BAR4 %#010x, BAR5 %#010x\n",
	    ep_bar0, ep_bar1, ep_conf(0x18), ep_conf(0x1c), ep_conf(0x20), ep_conf(0x24));
	io = ep_bar0 & 1;                             /* bit 0: an IO request rather than memory */
	type = (ep_bar0 >> 1) & 3;                    /* memory: 0 is 32-bit, 2 is 64-bit */
	if (ep_bar0 == 0) {
		printf("pcie: BAR0 reads zero: the boot loader assigned the card no memory, nothing to size\n");
		return;
	}
	wr(conf + 0x10, 0xffffffff);                  /* the ordinary sizing test, given back below */
	if (!io && type == 2) {
		wr(conf + 0x14, 0xffffffff);
	}
	mask = rd(conf + 0x10) & (io ? 0xfffffffcu : 0xfffffff0u);
	size = ~mask + 1u;                            /* 0 means 4 GiB or more */
	printf("pcie: BAR0 sizes to %s%u MiB, type %s%s, %sprefetchable\n", size == 0 ? "at least 4096" : "",
	    size / (1024 * 1024), io ? "IO space" : (type == 2 ? "64-bit memory" : "32-bit memory"),
	    io ? "" : "", (ep_bar0 & (1u << 3)) ? "" : "not ");
	wr(conf + 0x10, ep_bar0);
	if (!io && type == 2) {
		wr(conf + 0x14, bar1_original);
	}
	if (rd(conf + 0x10) != ep_bar0 || (!io && type == 2 && rd(conf + 0x14) != bar1_original)) {
		printf("pcie: the BARs did not come back as found: %#010x %#010x now\n", rd(conf + 0x10),
		    rd(conf + 0x14));
	}
}

/*
 * The card's own ASPM control while the firmware and the driver bring the link up: off, as
 * ath12k does (ath12k_pci_aspm_disable, "MHI M2 problems").  A 32-bit read-modify-write of the
 * express capability's LNKCTL; its upper half is the read-only LNKSTA.  Called from step 3 with
 * the config window still mapped, so the write goes to the card's own config space.
 */
static int
disable_endpoint_aspm(void)
{
	uint32_t express = 0, cap, head = 0, hops = 0;

	for (cap = ep_conf(0x34) & 0xfc; cap != 0 && hops++ < 48; cap = head >> 8 & 0xfc) {
		head = ep_conf(cap);
		if ((head & 0xff) == 0x10) {
			express = cap;
			break;
		}
		if ((head >> 8 & 0xfc) == cap) {
			break;
		}
	}
	if (express == 0) {
		printf("pcie: the card's express capability was not found; its ASPM is left alone\n");
		return 0;
	}
	{
		uint32_t at = (express + 0x10) & ~3u;
		uint32_t before = ep_conf(at);

		wr(conf + at, before & ~0x3u);
		printf("pcie: the card's ASPM disabled: LNKCTL %#06x -> %#06x\n",
		    before & 0xffff, ep_conf(at) & 0xffff);
	}
	return 1;
}

static void
show_capabilities(void)
{
	uint32_t head;
	unsigned cap, hops = 0;

	printf("pcie: capabilities:");
	for (cap = ep_conf(0x34) & 0xfc; cap != 0 && hops++ < 48; cap = head >> 8 & 0xfc) {
		head = ep_conf(cap);
		printf(" %u", head & 0xff);
		if ((head & 0xff) == 0x10) {                  /* the card's own express capability */
			uint32_t lnk = ep_conf(cap + 0x10) >> 16;   /* LNKSTA is the capability's +0x12 word */

			printf("(express at %#x: speed %u width x%u trained %s)", cap, lnk & 0xf,
			    (lnk >> 4) & 0x3f, (lnk & (1u << 13)) ? "yes" : "no");
		}
		if ((head >> 8 & 0xfc) == cap) {
			break;                                /* a capability pointing at itself ends the walk */
		}
	}
	printf("\n");
}

/*
 * pcie_power=1 only: the card's 64-bit BAR0 at the first address of the device tree's inbound memory
 * window (ranges: cpu 0x40300000 = pci 0x40300000) aligned to its size -- 0x40400000; a BAR keeps
 * only the bits above its size, so 0x40300000 read back as 0x40200000 (kernel 91e559d) -- memory
 * decoding and bus mastering on, and the root
 * port's memory window over it -- what Linux' enumeration would assign. Kept until the reset.
 */
#define BAR0_SIZE                 0x200000u         /* sized on the card: 2 MiB */

static void
assign_bar0(void)
{
	uint32_t base = (PCIE_MEM_BASE + BAR0_SIZE - 1) & ~(BAR0_SIZE - 1), last = base + BAR0_SIZE - 1;
	uint32_t win_last = (uint32_t)PCIE_MEM_END - 1;   /* the DT range, as the root port forwards it */

	wr(conf + 0x10, base | (ep_bar0 & 0xf));
	wr(conf + 0x14, 0);
	wr(conf + 0x04, rd(conf + 0x04) | 0x6);               /* memory space, bus master */
	wr(dm_core + 0x20, (win_last & 0xfff00000u) |
	    (((uint32_t)PCIE_MEM_BASE >> 16) & 0xfff0u));   /* the root port's memory window: the whole range */
	ep_bar0 = ep_conf(0x10);
	ep_bar1 = ep_conf(0x14);
	printf("pcie: BAR0 assigned: %#010x %#010x, command %#06x; the root port forwards %#x..%#x "
	    "(BAR0 itself %#x..%#x)\n", ep_bar0, ep_bar1, ep_conf(0x04) & 0xffff,
	    (uint32_t)PCIE_MEM_BASE, win_last, base, last);
}

/* region 0 onto the config space of the device on the link: bus 1 device 0 function 0 (pci-msm.c 3614) */
static void
config_window(void)
{
	uint32_t want[7] = { 0 };
	unsigned secondary = (rd(dm_core + 0x18) >> 8) & 0xff;

	want[0] = secondary <= 1 ? IATU_TYPE_CFG0 : IATU_TYPE_CFG1;
	want[1] = IATU_ENABLE;                                /* the vendor enables what it programs, line 3601 */
	want[2] = CONF_PHYS;
	want[4] = CONF_PHYS + 0xfff;                          /* 4 KiB, pci-msm.c 3619 */
	want[5] = BDF(secondary != 0 ? secondary : 1, 0);
	region0_write(dm_core + IATU_OFF, want);
}

void
mhi_pcie_msi_init(uint64_t msi_phys)
{
	if (dm_core == 0) {
		return;
	}
	wr(dm_core + PCIE_MSI_ADDR_LO, (uint32_t)msi_phys);
	wr(dm_core + PCIE_MSI_ADDR_HI, (uint32_t)(msi_phys >> 32));
	for (unsigned g = 0; g < 4; g++) {
		wr(dm_core + PCIE_MSI_INTR_ENABLE(g), 0xffffffffu);
		wr(dm_core + PCIE_MSI_INTR_MASK(g), 0);
		wr(dm_core + PCIE_MSI_INTR_STATUS(g), 0xffffffffu);
	}
	printf("pcie: RC0 DesignWare MSI receiver initialized at target %#llx (GICv3 edge SPI INTID 181..184)\n",
	    (unsigned long long)msi_phys);
}

uint32_t
mhi_pcie_msi_status(unsigned g)
{
	if (dm_core == 0 || g >= 4) {
		return 0;
	}
	return rd(dm_core + PCIE_MSI_INTR_STATUS(g));
}

void
mhi_pcie_msi_ack(unsigned g, uint32_t mask)
{
	if (dm_core == 0 || g >= 4 || mask == 0) {
		return;
	}
	wr(dm_core + PCIE_MSI_INTR_STATUS(g), mask);
}

static void
enable_ep_msi(void)
{
	uint32_t head;
	unsigned cap, hops = 0;
	uint64_t sink = mhi_pcie_get_sink_pa();
	if (sink == 0) {
		sink = PCIE_MSI_PHYS;
	}

	for (cap = ep_conf(0x34) & 0xfc; cap != 0 && hops++ < 48; cap = head >> 8 & 0xfc) {
		head = ep_conf(cap);
		if ((head & 0xff) == 0x05) { /* PCI_CAP_ID_MSI */
			bool is_64bit = ((head >> 16) & (1u << 7)) != 0;

			wr(conf + cap + 0x04, (uint32_t)sink);
			if (is_64bit) {
				wr(conf + cap + 0x08, (uint32_t)(sink >> 32));
				wr(conf + cap + 0x0c, 0);
			} else {
				wr(conf + cap + 0x08, 0);
			}
			/* Set Multiple Message Enable (MME) to Multiple Message Capable (MMC), and enable MSI */
			uint32_t mctrl = (((head >> 16) & ~0x70u) | ((((head >> 17) & 7u) << 4)) | 1u);
			wr(conf + cap, (head & 0xffff) | (mctrl << 16));

			/* Explicitly enable Memory Space, Bus Master, and INTx Disable in PCI command register */
			uint32_t cmd = ep_conf(0x04);
			wr(conf + 0x04, cmd | 0x0406u);

			unsigned mmc = ((head >> 17) & 7u);
			printf("pcie: endpoint MSI capability enabled at cap offset %#x, target %#llx, MMC %u -> MME %u, command %#06x\n",
			    cap, (unsigned long long)sink, mmc, mmc, ep_conf(0x04) & 0xffff);
			break;
		}
		if ((head >> 8 & 0xfc) == cap) {
			break;
		}
	}
}

static void
probe_endpoint(void)
{
	vm_offset_t iatu = dm_core + IATU_OFF;
	uint32_t save[7];

	if (!link_up) {
		printf("pcie: the link is down, so the endpoint is left untouched: the vendor's driver refuses\n"
		    "pcie: its config space the same way (pci-msm.c 3681), a request without a link hanging the bus.\n"
		    "pcie: the boot loader left it down; waking the card (its power pins, perst, the link itself)\n"
		    "pcie: is the next batch's first task, and step 1's pin and domain lines say where to start.\n");
		return;
	}
	printf("pcie: step 3a: reading iATU region 0 (the boot loader's window)\n");
	region0_read(iatu, save);
	printf("pcie: step 3: region 0 was type %#x %s cpu %#010x..%#010x -> %#010x; remapped to config for the probe\n",
	    save[0] & 0x1f, (save[1] & IATU_ENABLE) ? "enabled" : "disabled", save[2], save[4], save[5]);
	printf("pcie: step 3b: writing iATU region 0 as a config type-0 window to bus %u devfn %#x\n", 1, 0);
	config_window();
	printf("pcie: step 3c: iATU written (readback %#010x); reading the endpoint's vendor/device id\n",
	    rd(iatu + IATU_LTAR(0)));

	ep_vendor = ep_conf(0x00) & 0xffff;
	ep_device = ep_conf(0x00) >> 16;
	printf("pcie: the endpoint answers %#06x:%#06x, class %#08x revision %#x; the device tree expects %#06x:%#06x\n",
	    ep_vendor, ep_device, ep_conf(0x08) >> 8, ep_conf(0x08) & 0xff, WCN_VENDOR, WCN7850_DEVICE);
	if (ep_vendor == 0xffff || ep_vendor == 0) {
		printf("pcie: nobody answers on the link -- trained but silent, or the wrong bus numbering\n");
	} else {
		ep_alive = ep_vendor == WCN_VENDOR;
		if (ep_alive) {
			printf("pcie: vendor %04x is Qualcomm; device %#x is %s\n", ep_vendor, ep_device,
			    (ep_device == WCN7850_DEVICE || ep_device == WCN_PEACH_DEVICE) ?
		    "exactly the WCN7850 family this port knows" :
			    "some other Qualcomm function of this card family");
		}
		show_bars();
		if (power && ep_alive && (ep_bar0 & ~0xfu) == 0 && (ep_bar0 & 0x7) == 4) {
			assign_bar0();
			enable_ep_msi();
		}
		show_capabilities();
		{
			uint32_t aspm = 1;

			if (PE_parse_boot_argn("pcie_aspm", &aspm, sizeof(aspm)) && aspm == 0) {
				printf("pcie: pcie_aspm=0: the card's ASPM is left as the boot firmware left it\n");
			} else {
				disable_endpoint_aspm();
			}
		}
		printf("pcie: command %#010x, interrupt pin %u line %u\n", ep_conf(0x04),
		    (ep_conf(0x3c) >> 16) & 0xff, ep_conf(0x3c) >> 24);
	}
	region0_write(iatu, save);
	printf("pcie: region 0 is given back to the boot loader as it was\n");
}

/* ---- step 4: the card's MHI face ------------------------------------------------------------ */

/* qcom_pcie_config_sid_1_9_0 hashes the big-endian RID with CRC8-MSB, polynomial 0x07. */
static uint8_t
rid_hash(uint16_t rid)
{
	uint8_t crc = 0;

	for (int shift = 8; shift >= 0; shift -= 8) {
		crc ^= (uint8_t)(rid >> shift);
		for (unsigned bit = 0; bit < 8; bit++) {
			crc = (uint8_t)((crc << 1) ^ ((crc & 0x80) ? 0x07 : 0));
		}
	}
	return crc;
}

static void
read_sid_route(void)
{
	const uint16_t rid = 0x100;
	uint32_t cfg, secondary = (rd(dm_core + 0x18) >> 8) & 0xff;
	uint8_t index = rid_hash(rid);
	bool seen[256] = { false };

	if (secondary != 1) {
		printf("pcie: step 5: secondary bus %u; RID 0x100 survey skipped\n", secondary);
		return;
	}
	cfg = rd(parf + 0x2c00);
	printf("pcie: step 5: PARF BDF_TO_SID_CFG %#010x, bypass %u, RID %#x hash %#x\n",
	    cfg, cfg & 1, rid, index);
	if (cfg == 0xffffffffu) {
		printf("pcie: step 5: invalid SID configuration read; table left unread\n");
		return;
	}
	/* Only follow this RID's collision chain. NEXT is an 8-bit index; zero ends the chain. */
	for (unsigned hops = 0; hops < 256; hops++) {
		uint32_t offset = 0x2000 + 4u * index, entry;

		if (seen[index] || offset > PARF_SIZE - sizeof(uint32_t)) {
			printf("pcie: step 5: SID chain loop or invalid offset at index %#x; stopped\n", index);
			return;
		}
		seen[index] = true;
		entry = rd(parf + offset);
		printf("pcie: step 5: SID table[%#x] %#010x, RID %#x relative SID %#x next %#x\n",
		    index, entry, entry >> 16, (entry >> 8) & 0xff, entry & 0xff);
		if (entry == 0xffffffffu) {
			printf("pcie: step 5: invalid SID table read; stopped\n");
			return;
		}
		if ((entry >> 16) == rid) {
			printf("pcie: step 5: RID %#x found, relative SID %#x; DT expects 1 (SID 0x1401), bypass %u\n",
			    rid, (entry >> 8) & 0xff, cfg & 1);
			return;
		}
		if ((entry & 0xff) == 0) {
			printf("pcie: step 5: RID %#x absent from its SID chain\n", rid);
			return;
		}
		index = (uint8_t)entry;
	}
	printf("pcie: step 5: SID chain reached the 256-entry limit\n");
}

/*
 * First apps SMMU access is limited to the global page: the identification and configuration
 * registers, and the two that answer whether an unmatched stream is passed through (GBPA) or
 * has faulted (GFSR and the stream ID it recorded). No stream matching or context register is
 * read: answering that question needs neither.
 */
static void
read_apps_smmu_header(void)
{
	vm_offset_t smmu;
	uint32_t scr0, gbpa, gfsr, gfsynr0, gfsynr1, idr0, idr1;

	mhi_pcie_pause("step 6: map apps SMMU global registers");
	if (!show_power() || !(rd(dm_core + PCIE20_LINKCTRLSTATUS) & LINK_ACTIVE) ||
	    !ep_is_wcn()) {
		printf("pcie: step 6: PCIe power, link or endpoint check failed; apps SMMU left unread\n");
		return;
	}
	printf("pcie: step 6: map apps SMMU global page at %#lx (window %#lx); next read SCR0/IDR0/IDR1\n",
	    (unsigned long)APPS_SMMU_PHYS, (unsigned long)APPS_SMMU_SIZE);
	mhi_pcie_pause("step 6: read apps SMMU SCR0, IDR0 and IDR1");
	smmu = ml_io_map(APPS_SMMU_PHYS, 0x1000);
	if (smmu == 0) {
		printf("pcie: step 6: apps SMMU global page mapping failed\n");
		return;
	}
	printf("pcie: step 6: apps SMMU global page mapped; reading SCR0 at offset %#x\n", SMMU_SCR0);
	scr0 = rd(smmu + SMMU_SCR0);
	idr0 = rd(smmu + SMMU_IDR0);
	idr1 = rd(smmu + SMMU_IDR1);
	if (scr0 == UINT32_MAX || idr0 == UINT32_MAX || idr1 == UINT32_MAX) {
		printf("pcie: step 6: invalid apps SMMU global read: SCR0 %#010x IDR0 %#010x IDR1 %#010x\n",
		    scr0, idr0, idr1);
		return;
	}
	printf("pcie: step 6: apps SMMU SCR0 %#010x (client port %s) IDR0 %#010x IDR1 %#010x\n", scr0,
	    (scr0 & SMMU_SCR0_CLIENTPD) ? "disabled, all SIDs pass through" : "enabled", idr0, idr1);
	mhi_pcie_pause("step 6: read apps SMMU GBPA and global fault status");
	gbpa = rd(smmu + SMMU_GBPA);
	gfsr = rd(smmu + SMMU_GFSR);
	gfsynr0 = rd(smmu + SMMU_GFSYNR0);
	gfsynr1 = rd(smmu + SMMU_GFSYNR1);
	if (gbpa == UINT32_MAX || gfsr == UINT32_MAX) {
		printf("pcie: step 6: invalid apps SMMU bypass/fault read: GBPA %#010x GFSR %#010x\n",
		    gbpa, gfsr);
		return;
	}
	/*
	 * GBPA's bit layout is Qualcomm's, so the value is printed as read; GFSR records the last
	 * fault and GFSYNR0/1 the stream ID and the reason, which is what says whether traffic this
	 * host will send with physical addresses is being translated, passed through or faulted.
	 */
	printf("pcie: step 6: apps SMMU GBPA %#010x GFSR %#010x GFSYNR0 %#010x GFSYNR1 %#010x\n",
	    gbpa, gfsr, gfsynr0, gfsynr1);
}

/* BHI/BHIe offsets are device supplied. Keep every read in the already mapped first 4 KiB. */
static bool
boot_registers_fit(uint32_t offset, uint32_t last)
{
	return offset >= 0x100 && (offset & 3) == 0 && offset <= 0x1000 - last - sizeof(uint32_t);
}

static void
read_mhi_boot(vm_offset_t mhi, uint32_t where)
{
	uint32_t bhi, bhie;

	mhi_pcie_pause("step 5: BHI, BHIe and RID-to-SID registers");
	if (!show_power()) {
		printf("pcie: step 5: power or clocks unavailable; stopped\n");
		return;
	}
	if (!(rd(dm_core + PCIE20_LINKCTRLSTATUS) & LINK_ACTIVE) ||
	    !ep_is_wcn() ||
	    (where & (BAR0_SIZE - 1)) != 0 || where > PCIE_MEM_END - BAR0_SIZE) {
		printf("pcie: step 5: link, endpoint or BAR0 range check failed; stopped\n");
		return;
	}
	printf("pcie: step 5: read BHI and BHIe status\n");
	bhi = rd(mhi + MHI_BHIOFF);
	bhie = rd(mhi + MHI_BHIEOFF);
	if (boot_registers_fit(bhi, 0x3c)) {
		uint32_t ee = rd(mhi + bhi + 0x28), status = rd(mhi + bhi + 0x2c);
		static const char *const names[] = { "PBL", "SBL", "AMSS", "RDDM", "WFW", "PTHRU", "EDL", "FP" };

		printf("pcie: step 5: BHI offset %#x EXECENV %#x (%s) STATUS %#010x (transfer %u)\n",
		    bhi, ee, ee < sizeof(names) / sizeof(names[0]) ? names[ee] : "unknown", status, status >> 30);
		printf("pcie: step 5: BHI ERRCODE %#010x ERRDBG1 %#010x ERRDBG2 %#010x ERRDBG3 %#010x\n",
		    rd(mhi + bhi + 0x30), rd(mhi + bhi + 0x34), rd(mhi + bhi + 0x38), rd(mhi + bhi + 0x3c));
	} else {
		printf("pcie: step 5: BHI offset %#x outside aligned first-page range; skipped\n", bhi);
	}
	if (boot_registers_fit(bhie, 0x44)) {
		uint32_t status = rd(mhi + bhie + 0x44);

		printf("pcie: step 5: BHIe offset %#x TXVECSTATUS %#010x (transfer %u sequence %#x)\n",
		    bhie, status, status >> 30, status & 0x3fffffffu);
	} else {
		printf("pcie: step 5: BHIe offset %#x outside aligned first-page range; skipped\n", bhie);
	}
	printf("pcie: step 5: read PARF RID-to-SID configuration\n");
	read_sid_route();
}

/* A spin on the ARM generic timer's counter: the delay devices of this build (assert_wait_timeout,
 * delay_for_interval) did not wake a thread started this early, while CNTVCT_EL0 runs from boot. */
static inline uint64_t
mhi_pcie_rdtime(void)
{
	uint64_t value;

	__asm__ volatile("isb; mrs %0, cntvct_el0" : "=r"(value));
	return value;
}

static inline uint64_t
mhi_pcie_timebase(void)
{
	uint64_t value;

	__asm__ volatile("mrs %0, cntfrq_el0" : "=r"(value));
	return value;
}

static void
mhi_pcie_wait_seconds(uint32_t seconds)
{
	uint64_t deadline = 0, now = 0;

	/* CNTFRQ_EL0 reads 0 under this firmware, so the counter cannot be turned into seconds: use the
	 * kernel's uptime, which the rest of the kernel already times its waits with. */
	clock_interval_to_deadline(seconds, NSEC_PER_SEC, &deadline);
	do {
		clock_get_uptime(&now);
	} while (now < deadline);
}

static void
read_mhi(bool boot_status)
{
	vm_offset_t mhi;
	uint32_t ctrl, status, state, where = ep_bar0 & ~0xfu;

	if (!ep_alive) {
		return;
	}
	if (where == 0 || (ep_bar0 & 1) != 0) {
		printf("pcie: no memory window at BAR0 (%#010x as found): the boot loader assigned nothing to\n"
		    "pcie: the card (or gave it IO space), so its register block cannot be read yet. Assigning\n"
		    "pcie: BAR0 from the inbound window comes before any MHI conversation.\n", ep_bar0);
		return;
	}
	if ((ep_bar0 & 0x6) == 4 && ep_bar1 != 0) {
		printf("pcie: BAR0 is 64-bit memory above 4 GiB (upper half %#x): outside what ml_io_map is\n"
		    "pcie: asked to reach in this batch\n", ep_bar1);
		return;
	}
	if (where < PCIE_MEM_BASE || where >= PCIE_MEM_END) {
		printf("pcie: BAR0 (%#x) is outside the device tree's unmapped window (%#lx..%#lx); this batch\n"
		    "pcie: reads only what the firmware's ranges map one to one, so the MHI face waits\n", where,
		    (unsigned long)PCIE_MEM_BASE, (unsigned long)PCIE_MEM_END);
		return;
	}
	if (power) {
		vm_offset_t iatu = dm_core + IATU_OFF;

		/* outbound region 1, memory: cpu == pci over the BAR (dw_pcie_prog_outbound_atu's layout) */
		wr(iatu + IATU_CTRL2(1), 0);
		wr(iatu + IATU_CTRL1(1), 0);
		wr(iatu + IATU_LBAR(1), (uint32_t)PCIE_MEM_BASE);
		wr(iatu + IATU_UBAR(1), 0);
		wr(iatu + IATU_LAR(1), (uint32_t)PCIE_MEM_END - 1);
		wr(iatu + IATU_LTAR(1), (uint32_t)PCIE_MEM_BASE);
		wr(iatu + IATU_UTAR(1), 0);
		wr(iatu + IATU_CTRL2(1), IATU_ENABLE);
		printf("pcie: outbound region 1 maps %#x..%#x to the same PCI addresses (ctrl2 %#010x)\n", where,
		    where + BAR0_SIZE - 1, rd(iatu + IATU_CTRL2(1)));
		printf("pcie: region 1 readback: ctrl1 %#010x ctrl2 %#010x lbar %#010x ubar %#010x lar %#010x ltar %#010x utar %#010x\n",
		    rd(iatu + IATU_CTRL1(1)), rd(iatu + IATU_CTRL2(1)), rd(iatu + IATU_LBAR(1)),
		    rd(iatu + IATU_UBAR(1)), rd(iatu + IATU_LAR(1)), rd(iatu + IATU_LTAR(1)),
		    rd(iatu + IATU_UTAR(1)));
		printf("pcie: link before the BAR0 read: linkctrlstatus %#010x (active %u) parf ltssm %#010x\n",
		    rd(dm_core + PCIE20_LINKCTRLSTATUS), !!(rd(dm_core + PCIE20_LINKCTRLSTATUS) & LINK_ACTIVE),
		    rd(parf + PARF_LTSSM));
	}
	mhi_pcie_pause("step 4: read the card's BAR0 registers (region 1 is set, the first memory access)");
	mhi = ml_io_map(where & ~0xfffUL, 0x1000 + (where & 0xfff));
	if (mhi == 0) {
		printf("pcie: the card's BAR0 at %#x cannot be mapped\n", where);
		return;
	}
	mhi += where & 0xfff;
	printf("pcie: step 4: the card's register block at %#x:\n", where);
	printf("pcie:   register length %#010x, version %#010x (major %u minor %u), config %#010x\n",
	    rd(mhi + MHI_REGLEN), rd(mhi + MHI_VER), rd(mhi + MHI_VER) & 0xffff, rd(mhi + MHI_VER) >> 16,
	    rd(mhi + MHI_CFG));
	printf("pcie:   channel doorbell %#010x, event doorbell %#010x, BHI %#010x, BHIe %#010x, debug %#010x\n",
	    rd(mhi + MHI_CHDBOFF), rd(mhi + MHI_ERDBOFF), rd(mhi + MHI_BHIOFF), rd(mhi + MHI_BHIEOFF),
	    rd(mhi + MHI_DEBUGOFF));
	ctrl = rd(mhi + MHI_CTRL);
	status = rd(mhi + MHI_STATUS);
	state = (status >> 8) & 0xff;
	printf("pcie:   host control %#010x (asks for %#x, reset %u), device status %#010x\n", ctrl,
	    (ctrl >> 8) & 0xff, (ctrl >> 1) & 1, status);
	printf("pcie: the card's MHI is in state %s%s: %s\n", mhi_state_name(state),
	    (status & (1u << 2)) ? " and cries SYS_ERR" : "",
	    state == 0x07 ? "exactly the state a host takes over from, firmware load next -- which this batch does not do" :
	    state == 0x02 ? "the firmware is already running, loaded by the boot loader or by Android's last breath" :
	    state == 0x00 ? "the device is held in reset: nobody powered its bus up" :
	    (status & (1u << 2)) || state == 0xff ? "the card hit an internal error before we got here" :
	    "readable, which is all this batch came for");
	if (boot_status) {
		read_mhi_boot(mhi, where);
	}
}

/* ---- the run -------------------------------------------------------------------------------- */

/*
 * pcie_pause=N: N seconds before each part of step 1 (mapping, the clock controller, each pin), each
 * announced first. With pcie=1 and pcie=2 the kernel stopped answering USB within 8 s of the boot
 * (kernels 474d6e9 and 32bbef4) and the log the host had held no line of this file; the pauses let
 * the host's log name the part that stops it. With them (7e54fac) the mapping and the clock
 * controller's reads passed and the stop came with the pin reads.
 */
static uint32_t pause_s;

/* the wlan_kiwi node's pins (device tree line 1005: wlan-en 16, sw-ctrl 18/19) and pcie0's (line 34490) */
static const struct { const char *what; unsigned pin; const char *alt1; } card_pins[] = {
	{ "the card's power enable", 16, "qup2_se4" },
	{ "a control pin", 18, "wcn_sw_ctrl" },
	{ "a control pin", 19, "wcn_sw" },
	{ "PERST, the card's reset", 102, "phase_flag" },
	{ "CLKREQ -- mux 1 means the phy owns it", 103, "pcie0_clk_req_n" },
	{ "WAKE", 104, "pll_bist_sync" },
};

void
mhi_pcie_pause(const char *what)
{
	if (pause_s == 0) {
		return;
	}
	printf("pcie: next, in %u s: %s\n", pause_s, what);
	mhi_pcie_wait_seconds(pause_s);
}

/* ---- step 10: the card, for the driver (annibale_lx.c) ------------------------------------------------- */

static struct mhi_pcie_card radio_card;         /* set when the driver is started on it */

bool
mhi_pcie_radio(void)
{
	return radio_card.bar0 != 0;
}


/* miro MRRS (2026-12-09): UniXNU/Ath12kWifi's board layer forces the WCN7850
 * endpoint's PCIe Device Control MRRS to 128 B because the endpoint reads
 * host memory in the largest pieces that register allows. Our survey keeps
 * iATU region 0 on the endpoint's config space after step 7, so conf+off
 * still addresses its DEVCTL here. Default off; pcie_mrrs=1 prints and sets. */
static void
pcie_mrrs_128(void)
{
	uint32_t en = 0, head = 0, v, after;
	unsigned cap, hops = 0, off;

	if (!PE_parse_boot_argn("pcie_mrrs", &en, sizeof(en)) || en == 0 || conf == 0)
		return;
	for (cap = ep_conf(0x34) & 0xfc; cap != 0 && hops++ < 48; cap = head >> 8 & 0xfc) {
		head = ep_conf(cap);
		if ((head & 0xff) == 0x10)
			break;
		if ((head >> 8 & 0xfc) == cap)
			break;
	}
	if ((head & 0xff) != 0x10) {
		printf("pcie: mrrs: endpoint express capability not found\n");
		return;
	}
	off = (cap + 8) & ~3u;
	v = rd(conf + off);
	printf("pcie: mrrs: express cap %#x DEVCTL %#06x, MRRS field %u = %u B\n",
	    cap, v & 0xffff, (v >> 12) & 7, 128u << ((v >> 12) & 7));
	if (en == 1 && (v & 0x7000u)) {
		wr(conf + off, v & ~0x7000u);
		after = rd(conf + off);
		printf("pcie: mrrs: forced to 128 B, readback %#010x (field %u)\n",
		    after, (after >> 12) & 7);
	} else {
		printf("pcie: mrrs: left as is (boot arg %u, field %u)\n",
		    en, (v >> 12) & 7);
	}
}

/* the driver's power-up: the firmware to mission mode (step 7), QRTR on the IPCR channels (step 8), the card kept awake */
int
mhi_pcie_radio_boot(void)
{
	if (!mhi_pcie_radio() || !mhi_pcie_firmware(&radio_card))
		return EIO;
	pcie_mrrs_128();
	if (!mhi_pcie_ipcr())
		return EIO;
	mhi_pcie_wake();
	return 0;
}

/*
 * handoff 14.76: phase 2 of the cold-boot calibration. Android's cnss2 does not just reset the MHI
 * after CAL_DONE: cnss_cold_boot_cal_done_hdlr turns WLAN_EN off and the card's seven regulators
 * off, then the REGISTER_DRIVER path turns them on again and re-runs the whole firmware boot
 * (cnss2 log 14.945..15.79: mode OFF, WLAN_EN 0, vregs off, vregs on, WLAN_EN 1, MISSION_MODE,
 * WLFW server arrives). This repeats the step 7/8 bring-up after a real power cycle.
 */
bool
mhi_pcie_cold_boot_cycle(void)
{
	struct mhi_pcie_windows windows = { parf, phy, dm_core, gcc, tlmm };
	struct mhi_pcie_card card;

	printf("pcie: cbc: phase 2: the WLAN power cycle (not just the MHI reset)\n");
	mhi_pcie_ipcr_pause(true);
	mhi_pcie_power_down();
	if (!mhi_pcie_power_up(&windows)) {
		printf("pcie: cbc: the second power-up failed\n");
		return false;
	}
	link_up = (rd(dm_core + PCIE20_LINKCTRLSTATUS) & LINK_ACTIVE) != 0;
	printf("pcie: cbc: after the power cycle the link is %s\n", link_up ? "up" : "down");
	/* the card's config space and BAR0 reset with its power: wait until the endpoint answers, then redo
	 * the step 3 probe and the config window the boot path does before step 7 (kernel-cep42). */
	for (unsigned i = 0; i < 500 && (rd(conf) & 0xffffu) == 0xffffu; i++) {
		delay_for_interval(2, NSEC_PER_MSEC);
	}
	printf("pcie: cbc: endpoint vendor id after the power cycle: %#x\n", rd(conf) & 0xffffu);
	probe_endpoint();
	config_window();
	card = (struct mhi_pcie_card){ parf, dm_core, conf, ep_bar0 & ~0xfu };
	if (!mhi_pcie_firmware(&card)) {
		printf("pcie: cbc: the second firmware boot failed\n");
		return false;
	}
	if (!mhi_pcie_ipcr()) {
		printf("pcie: cbc: the IPCR channels did not come up after the second boot\n");
		return false;
	}
	mhi_pcie_ipcr_pause(false);
	printf("pcie: cbc: the second boot is up (firmware mission mode, IPCR up); waiting for WLFW\n");
	return true;
}

/*
 * handoff 14.84: the in-place handoff. Android's second boot of the cold-boot calibration is the
 * mission boot itself (host_cap cal_done=1, HTC ready 61 ms later); the kernel has already reached
 * exactly that state. The driver therefore attaches to the running firmware: no power cycle, no
 * second boot, no driver WLFW/QMI request (the kernel's WLFW client is the session owner). The
 * driver only connects HTC/WMI and registers the radio.
 */
bool
mhi_pcie_attach_driver_inplace(void)
{
	struct mhi_pcie_card card = { parf, dm_core, conf, ep_bar0 & ~0xfu };
	int started;

	printf("pcie: attach: the firmware stays in mission; the driver attaches in place (no power cycle, no third boot)\n");
	radio_card = card;
	started = annibale_lx_start();
	printf("pcie: attach: annibale_lx_start returned %d\n", started);
	return started == 0;
}

/*
 * handoff 14.83 (Route B): the kernel's cold-boot calibration finished in phase 2 (mode mission,
 * calibration data in the chip's NVMEM). The driver path is then booted for real: a WLAN power
 * cycle, the step 7 image boot and IPCR as the driver expects (pcie=10's radio_boot), then
 * annibale_lx_start(). The kernel WLFW client has been released by the caller first. The next
 * boot's host_cap says cal_done=1 (pcie_cal_done=1), so the firmware skips calibration and is
 * expected to start HTC/WMI.
 */
bool
mhi_pcie_handoff_to_driver(void)
{
	struct mhi_pcie_windows windows = { parf, phy, dm_core, gcc, tlmm };
	struct mhi_pcie_card card;
	int started;

	printf("pcie: handoff: the kernel calibration is done; the driver gets the card (power cycle + its own boot)\n");
	mhi_pcie_ipcr_offline_set(true);        /* no QRTR datagram may go out while the MHI is rebuilt */
	mhi_pcie_ipcr_pause(true);
	mhi_pcie_power_down();
	if (!mhi_pcie_power_up(&windows)) {
		printf("pcie: handoff: the power-up for the driver failed\n");
		mhi_pcie_ipcr_pause(false);
		return false;
	}
	link_up = (rd(dm_core + PCIE20_LINKCTRLSTATUS) & LINK_ACTIVE) != 0;
	printf("pcie: handoff: after the power cycle the link is %s\n", link_up ? "up" : "down");
	/* the endpoint's config space and BAR0 reset with the card: wait for it and redo step 3 before step 7 */
	for (unsigned i = 0; i < 500 && (rd(conf) & 0xffffu) == 0xffffu; i++) {
		delay_for_interval(2, NSEC_PER_MSEC);
	}
	printf("pcie: handoff: endpoint vendor id: %#x\n", rd(conf) & 0xffffu);
	probe_endpoint();
	config_window();
	mhi_pcie_dma_reset_for_handoff();
	card = (struct mhi_pcie_card){ parf, dm_core, conf, ep_bar0 & ~0xfu };
	radio_card = card;
	/*
	 * The driver's own lx_start() gives the radio its 72 MB first (mhi_pcie_radio_memory only hands
	 * memory out while the firmware DMA window is untouched) and then calls lx_os_rproc_boot() to
	 * boot the firmware (lx_os_rproc_boot pauses the kernel reader around it). So the kernel must
	 * not boot the firmware here; it only keeps the QRTR senders quiet until that boot is done.
	 */
	printf("pcie: handoff: starting the driver (annibale_lx); it boots the firmware itself\n");
	started = annibale_lx_start();
	mhi_pcie_ipcr_pause(false);
	mhi_pcie_ipcr_offline_set(false);
	printf("pcie: handoff: annibale_lx_start returned %d\n", started);
	return started == 0;
}

/* Peach native driver (pk.c): the calibration reset's power cycle, with SMMU/DMA kept. */
extern bool mhi_pcie_pk_prepare(const struct mhi_pcie_card *card);
bool
mhi_pcie_pk_cycle(void)
{
	struct mhi_pcie_windows windows = { parf, phy, dm_core, gcc, tlmm };
	struct mhi_pcie_card card;

	printf("pk: platform: power cycle for the calibration reset\n");
	mhi_pcie_power_down();
	if (!mhi_pcie_power_up(&windows)) {
		printf("pk: platform: power-up failed\n");
		return false;
	}
	link_up = (rd(dm_core + PCIE20_LINKCTRLSTATUS) & LINK_ACTIVE) != 0;
	printf("pk: platform: link after cycle: %s\n", link_up ? "up" : "down");
	for (unsigned i = 0; i < 500 && (rd(conf) & 0xffffu) == 0xffffu; i++) {
		delay_for_interval(2, NSEC_PER_MSEC);
	}
	probe_endpoint();
	config_window();
	card = (struct mhi_pcie_card){ parf, dm_core, conf, ep_bar0 & ~0xfu };
	radio_card = card;
	if (!mhi_pcie_pk_prepare(&card)) {
		return false;
	}
	printf("pk: platform: power cycle done; SMMU/DMA kept\n");
	return true;
}

bool
mhi_pcie_radio_registers(uint64_t *pa, uint64_t *size)
{
	*pa = radio_card.bar0;
	/* The driver reads TCSR_SOC_HW_VERSION at +0x1b00000 (bar at +0x1000000 in the DT range), so the
	 * window it maps has to reach the end of the range, not just the two megabytes BAR0 sizes to. */
	*size = (uint64_t)(PCIE_MEM_END - radio_card.bar0);
	return mhi_pcie_radio();
}

/*
 * The files ath12k asks for, by the names of Linux's firmware tree ("ath12k/WCN7850/hw2.0/board.bin"), from what
 * Android's driver loads (fw/ of the RAM disk, package.py WIFI_FW=1): the board's data as cnss2 picks it when the
 * firmware gives no board id (pcie_bdf=NAME picks another), the regulatory database, and the M3 image (linux-firmware's
 * with pcie_fw=3, mhi_pcie_fw.c). Those that ath12k can do without (board-2.bin, firmware-2.bin, calibration) are not
 * there.
 */
const uint8_t *
mhi_pcie_radio_file(const char *name, uint64_t *size)
{
	static char board[32] = "bdwlan.elf";
	const char *last = strrchr(name, '/'), *file = NULL;
	uint32_t firmware = 0;
	int disk = 0;

	last = last == NULL ? name : last + 1;
	if (strcmp(last, "board.bin") == 0) {
		(void)PE_parse_boot_argn("pcie_bdf", board, sizeof(board));
		file = board;
	} else if (strcmp(last, "regdb.bin") == 0) {
		file = "regdb.bin";
	} else if (strcmp(last, "m3.bin") == 0) {
		(void)PE_parse_boot_argn("pcie_fw", &firmware, sizeof(firmware));
		file = firmware == 3 ? "lfw-m3.bin" : "phy_ucode20.elf";
	} else if (strcmp(last, "aux_ucode.bin") == 0) {
		/* miro: ath12k's ATH12K_AUX_UC_FILE is the vendor's aux_ucode20.elf */
		file = "aux_ucode20.elf";
	} else if (strcmp(last, "qdss_trace_config_v2.cfg") == 0) {
		/* pcie_qdss_cfg=NAME picks an alternate trace configuration without rebuilding the
		 * RAM disk: the firmware may only require that message 0x44 arrived at all. */
		static char qdss[48] = "qdss_trace_config_v2.cfg";

		(void)PE_parse_boot_argn("pcie_qdss_cfg", qdss, sizeof(qdss));
		file = qdss;
	}
	printf("pcie: the driver asks for %s: %s\n", last, file == NULL ? "not there" : file);
	return file == NULL ? NULL : annibale_image_file("fw", file, size, &disk);
}

static void
pcie_thread(void *parameter, __unused wait_result_t result)
{
	uint32_t steps = (uint32_t)(uintptr_t)parameter;
	uint32_t delay_s = 0;
	bool readable = false;

	/* pcie_delay=N: touch the card N seconds after the kernel starts, so that the desktop comes
	 * up first and a card that fails takes only itself down (the move the earlier K80 Pro port
	 * asked for: bring WiFi up after the display handoff). */
	PE_parse_boot_argn("pcie_delay", &delay_s, sizeof(delay_s));
	if (delay_s != 0) {
		printf("pcie: pcie_delay=%u: the card is left alone for %u s (desktop first)\n", delay_s, delay_s);
		/* a busy wait: on this kernel an assert_wait_timeout from this thread was seen to never wake
		 * (the state manager thread stayed asleep for the whole run), so wait in 100 ms steps. */
		mhi_pcie_wait_seconds(delay_s);
		printf("pcie: pcie_delay=%u: the wait is over, the card is next\n", delay_s);
	}

	mhi_pcie_pause("map the windows");
	printf("pcie: step 1: map root complex 0 (%#lx, %#lx, %#lx) and read what the boot loader left\n",
	    (unsigned long)PARF_PHYS, (unsigned long)DM_CORE_PHYS, (unsigned long)CONF_PHYS);
	survey_windows();
	if (parf == 0 || phy == 0 || dm_core == 0 || conf == 0 || pcie_sm == 0 || gcc == 0 || tlmm == 0) {
		goto out;
	}
	mhi_pcie_pause("read the clock controller");
	readable = show_power();
	for (unsigned i = 0; i < sizeof(card_pins) / sizeof(card_pins[0]); i++) {
		char what[48];

		snprintf(what, sizeof(what), "read GPIO %u in the pin controller", card_pins[i].pin);
		mhi_pcie_pause(what);
		show_pin(card_pins[i].what, card_pins[i].pin, 1, card_pins[i].alt1);
	}
	if (steps < 2) {
		goto out;
	}
	if (!readable && power) {
		struct mhi_pcie_windows windows = { parf, phy, dm_core, gcc, tlmm };

		printf("pcie: root complex 0 is off; pcie_power=1: powering it and the card up (mhi_pcie_power.c)\n");
		if (!mhi_pcie_power_up(&windows)) {
			printf("pcie: the power-up stopped; nothing more is read\n");
			goto out;
		}
		readable = show_power();
	}
	if (!readable) {
		printf("pcie: root complex 0 is powered down or unclocked, so its registers are left unread;\n"
		    "pcie: pcie_power=1 powers it up (mhi_pcie_power.c)\n");
		goto out;
	}
	printf("pcie: step 2: the root complex's own registers\n");
	show_link();
	show_root_complex();
	show_iatu();
	uint64_t msi_sink = mhi_pcie_get_sink_pa();
	if (msi_sink == 0) {
		msi_sink = PCIE_MSI_PHYS;
	}
	mhi_pcie_msi_init(msi_sink);
	if (steps < 3) {
		goto out;
	}
	printf("pcie: step 3: look at the endpoint through the vendor's config window\n");
	probe_endpoint();
	if (steps < 4 || !link_up) {
		goto out;
	}
	printf("pcie: step 4: read the MHI face of the card, if it has one yet\n");
	read_mhi(steps >= 5);
	if (steps >= 6) {
		read_apps_smmu_header();
	}
	if (steps >= 7 && power && ep_is_wcn()) {
		struct mhi_pcie_card card = { parf, dm_core, conf, ep_bar0 & ~0xfu };

		config_window();
		{
			uint32_t nw_pk = 0;

			PE_parse_boot_argn("nw_pk", &nw_pk, sizeof(nw_pk));
			if (steps >= 11 && nw_pk != 0) {
				extern bool mhi_pcie_pk_prepare(const struct mhi_pcie_card *card);
				extern void hakios_pk_ios_init(void);
				extern int hakios_pk_start(void);

				radio_card = card;
				printf("pcie: step 7: Peach native core (pk.c): platform setup; no kernel MHI/QRTR/CBC\n");
				if (!mhi_pcie_pk_prepare(&card)) {
					printf("pcie: step 7: Peach platform preparation failed\n");
					goto out;
				}
				hakios_pk_ios_init();
				printf("pcie: step 7: starting the Peach native driver (pk.c)\n");
				(void)hakios_pk_start();
				goto out;
			}
		}
		if (steps >= 10) {
			/* (the driver asks for the WLFW service before it powers the card up and the router has a link) */
			radio_card = card;
			annibale_qmi_set_transport(&annibale_qrtr);
			printf("pcie: step 10: the driver starts (annibale_lx.c): %d\n", annibale_lx_start());
		} else if (mhi_pcie_firmware(&card) && steps >= 8 && mhi_pcie_ipcr() && steps >= 9) {
			mhi_pcie_wlfw();
		}
	}

out:
	if (power && readable) {
		annibale_bt_start();
	}
	printf("pcie: the survey is over: %s%s; %s\n",
	    link_up ? "the link is up" : "the link is down", ep_alive ? " and the card identified itself" : "",
	    power ? "the power-up and BAR0 stay until the reset" : "everything written was given back");
	thread_terminate(current_thread());
}

void
mhi_pcie_init(void)
{
	uint32_t steps, bt = 0;
	thread_t thread;

	/* pcie=N runs steps 1 through N; wifi= stays the old phone's driver, see the header */
	if (!PE_parse_boot_argn("pcie", &steps, sizeof(steps)) || steps == 0) {
		return;
	}
	PE_parse_boot_argn("pcie_pause", &pause_s, sizeof(pause_s));
	PE_parse_boot_argn("pcie_power", &power, sizeof(power));
	if (PE_parse_boot_argn("bt", &bt, sizeof(bt)) && bt >= 4) {
		annibale_bt_ios_early();
	}
	if (steps > 11) {
		steps = 11;
	}
	if (kernel_thread_start(pcie_thread, (void *)(uintptr_t)steps, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}
