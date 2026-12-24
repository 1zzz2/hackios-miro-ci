/*
 * Step 7 of the PCIe survey (pcie=7 with pcie_power=1): the WCN7850's firmware, from the primary boot
 * loader the card waits in (step 5 read execution environment 0, PBL) to mission mode. The order and
 * the register work are those of hakios-arm64e-dada's bsd/dev/hakios_dada_wifi.c (HakiOS, APSL 2.0),
 * which booted the Xiaomi 15's card on PCIe 0 of the same SoC; the card's own registers are ath12k's
 * for WCN7850 (Linux drivers/net/wireless/ath/ath12k pci.c and hw.c: the hot reset at 0x1e40304).
 *
 *   - The controller's BDF-to-SID table on, the card (RID 0x100) at the slot its CRC-8 names, 0x15
 *     (step 5 computed the same), as stream 0x1401 (the device tree's iommu-map). Left in its bypass,
 *     the controller tags the card's DMA with a stream the SMMU does not let through; on dada the
 *     card's first write after its boot loader started stopped the SoC a second later.
 *   - The apps SMMU: streams 0x1400 and 0x1401 matched to the last context bank, which is set to not
 *     translate (stage 1 off). dada routes its sound and Wi-Fi streams the same way: the hypervisor
 *     gives no translating context. A stream already matched is left as found, and a last bank
 *     already in use stops the step.
 *   - DMA memory: the card takes 32-bit addresses and the kernel's RAM is above 4 GB, so all the card
 *     reads or writes lies in the 128 MB the loader keeps below 4 GB (lowdma=, lowdma_mb=; loader v14).
 *   - The card's own power-up (ath12k_pci_power_up's register work), MSI pointed at a page of that
 *     memory nobody reads, ASPM off; then mhi_boot.c (UniXNU's MhiBoot): the secondary boot loader
 *     (the image's first 512 KiB) through BHI, the MHI contexts at READY, M0, the whole image through
 *     BHIe, mission mode. Everything is polled.
 *
 * The image is fw/amss20.bin of the RAM disk (annibale_image.c; package.py WIFI_FW=1) when the SoC
 * version register says hardware 2.0, the only WCN7850 ath12k knows, else fw/amss.bin; pcie_fw=1 or 2
 * picks one. pcie_fw=3 takes fw/lfw-amss.bin, linux-firmware's ath12k/WCN7850/hw2.0/amss.bin (the build
 * made for ath12k; with its m3.bin as fw/lfw-m3.bin, mhi_pcie.c), copied there by hand. Nothing is undone: the card keeps running, the streams stay matched and the memory stays
 * the card's until the phone resets. Step 8, at the end of this file, starts QRTR's channels on top.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/annibale_qrtr.h>
#include <vm/vm_kern.h>
#include <vm/memory_types.h>
#include "mhi_boot.h"
#include "mhi_pcie_private.h"
#include "../annibale/annibale_apps_smmu_private.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);
/* v0.2.8 (hackios-k90, 6d823338): a permanent io_map for the resident lowdma window. */
extern vm_offset_t io_map(vm_map_offset_t phys_addr, vm_size_t size, unsigned int flags,
    vm_prot_t prot, bool unmappable);
extern uint64_t kvtophys(vm_offset_t va);
extern const uint8_t *annibale_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);

#define printf mhi_pcie_say
#define rd mhi_pcie_rd
#define wr mhi_pcie_wr

/* PARF (pcie-qcom.c qcom_pcie_config_sid_1_9_0) */
#define PARF_BDF_TO_SID_TABLE     0x2000
#define PARF_BDF_TO_SID_CFG       0x2c00            /* bit 0: bypass */
#define CARD_SID_SLOT             0x15              /* CRC-8 of RID 0x100 */

/* apps SMMU (ARM SMMUv2 global space 0; device tree reg 0x15000000 + 0x100000) */
#define APPS_SMMU_PHYS            0x15000000UL
#define APPS_SMMU_SIZE            0x100000UL
#define SMMU_SMR(n)               (0x800 + 4 * (n))
#define SMMU_S2CR(n)              (0xc00 + 4 * (n))
#define SMMU_CBAR(n)              (0x1000 + 4 * (n))
#define SMMU_CBA2R(n)             (0x1800 + 4 * (n))
#define SMR_VALID                 (1u << 31)
#define CBAR_S1_BYPASS_S2         0x10000u          /* type 1: stage 1 context, stage 2 bypassed */
#define CBA2R_VA64                1u

/* the card's registers above the first 512 KiB of BAR0 go through a window (ath12k_pci_select_window) */
#define WINDOW_REG                0x310c
#define WINDOW_REG_QCC2072        0x3278           /* wifi7/pci.c: WINDOW_REG_ADDRESS_QCC2072 */
#define WINDOW_ENABLE             0x40000000u
#define WINDOW_START              0x80000u
#define BAR_MAP                   0x100000u

/* ath12k pci.h / pci.c, WCN7850 */
#define TCSR_SOC_HW_VERSION       0x1b00000
#define PCIE_PARF_LTSSM           0x1e081b0
#define PARM_LTSSM_VALUE          0x111
#define GCC_PCIE_HOT_RST          0x1e40304
#define PCIE_INT_ALL_CLEAR        0x1e08228
#define WLAON_QFPROM_PWR_CTRL     0x1f8031c
#define PCIE_Q6_COOKIE            0x1f80500
#define WLAON_WARM_SW_ENTRY       0x1f80504
#define WLAON_SOC_RESET_CAUSE     0x1f8060c
#define PCIE_SOC_GLOBAL_RESET     0x3008

static vm_offset_t bar, conf, smmu;
static vm_offset_t dbi_win;      /* the root complex's own config space (card->dm_core), for link state */
static uint32_t window = UINT32_MAX;
static uint32_t window_reg = WINDOW_REG;        /* the register that selects the window (chip specific) */

static void
ms(unsigned n)
{
	/*
	 * assert_wait_timeout from this thread was seen never to wake (the run loop stopped at the phase
	 * it had reached and sat there), and CNTFRQ_EL0 reads 0 under this firmware, so spin on the
	 * kernel's own uptime until the deadline.
	 */
	uint64_t deadline = 0, now = 0;

	clock_interval_to_deadline(n, NSEC_PER_MSEC, &deadline);
	do {
		clock_get_uptime(&now);
	} while (now < deadline);
}

static uint64_t
uptime_ms(void)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / NSEC_PER_MSEC;
}

static uint32_t
card_rd_at(uint32_t off, uint32_t wreg)
{
	if (off < WINDOW_START) {
		return rd(bar + off);
	}
	wr(bar + wreg, WINDOW_ENABLE | ((off >> 19) & 0x3f));
	(void)rd(bar + wreg);
	return rd(bar + WINDOW_START + (off & 0x7ffff));
}

/*
 * miro's card answers 0x17cb:0x110e (the Peach v2), which ath12k's table does not carry: the WCN7850's
 * window register (0x310c) and QCC2072's (0x3278) are both candidates. The one that reads
 * TCSR_SOC_HW_VERSION is the one the card's boot loader and firmware answer through.
 */
static void
window_choose(void)
{
	uint32_t through_wcn = card_rd_at(TCSR_SOC_HW_VERSION, WINDOW_REG);
	uint32_t through_qcc = card_rd_at(TCSR_SOC_HW_VERSION, WINDOW_REG_QCC2072);

	printf("pcie: step 7: SoC version through window %#x: %#x; through %#x: %#x\n", WINDOW_REG,
	    through_wcn, WINDOW_REG_QCC2072, through_qcc);
	window_reg = through_wcn != 0xffffffffu ? WINDOW_REG :
	    through_qcc != 0xffffffffu ? WINDOW_REG_QCC2072 : WINDOW_REG;
	printf("pcie: step 7: the card's window register is %#x\n", window_reg);
	window = UINT32_MAX;
}

static uint32_t
card_rd(uint32_t off)
{
	if (off < WINDOW_START) {
		return rd(bar + off);
	}
	if (((off >> 19) & 0x3f) != window) {
		window = (off >> 19) & 0x3f;
		wr(bar + window_reg, WINDOW_ENABLE | window);
		(void)rd(bar + window_reg);
	}
	return rd(bar + WINDOW_START + (off & 0x7ffff));
}

static void
card_wr(uint32_t off, uint32_t value)
{
	if (off < WINDOW_START) {
		wr(bar + off, value);
		return;
	}
	if (((off >> 19) & 0x3f) != window) {
		window = (off >> 19) & 0x3f;
		wr(bar + window_reg, WINDOW_ENABLE | window);
		(void)rd(bar + window_reg);
	}
	wr(bar + WINDOW_START + (off & 0x7ffff), value);
}

/* ---- DMA memory: the loader's below 4 GB, write-combined (Normal non-cacheable, pmap.c) ------------------- */

static struct {
	vm_offset_t va;
	uint64_t pa, size, used, budget, step7_used, mapped;
} dma;

/* ---- pcie_iova: the WCN's own stage-1 translation on the apps SMMU -------------------------------------- *
 *
 * The card's streams (0x1400 and 0x1401) are matched by the boot path to the apps SMMU's last context bank
 * with stage 1 off, so the card is given the physical addresses of its DMA memory.  Android instead lets the
 * card's DMA through a stage-1 translation, inside a host iova window it declares to the firmware
 * (0x18000000..0xb0010000).  Without that view the firmware's copy engines fault on the bus once the driver
 * starts them (WORK-HANDOFF 14.45: NOC error, RDDM ERRDBG2 0x1324289).  pcie_iova=1 builds the same 3-level
 * 39-bit stage-1 tables the Iris VPU uses (annibale_iris_hw.c) for a context bank of its own, maps the
 * loader's low-DMA window into the iova window, and points the card's streams at it.  Everything the
 * allocators hand the card (MHI contexts, the BHIe tables, RDDM, the driver's rings) is converted by
 * wcn_dev_addr(); without pcie_iova=1 none of this runs and the addresses stay physical.
 */
#define WCN_IOVA_BASE            0x18000000ULL   /* cnss2's host iova window (sm8750-cnss.dtsi) */
#define WCN_IOVA_WINDOW          0x98010000ULL   /* its size: 0x18000000..0xb0010000 */
#define WCN_IOVA_SECOND_BASE     0x28000000ULL   /* the firmware's own window, when the loader gives one */
#define WCN_SMMU_MAX_TABLES      192u
#define WCN_SMMU_MAX_WINDOWS     4u
#define WCN_PTE_TABLE            3ULL
#define WCN_PTE_ADDR_MASK        0x0000fffffffff000ULL
/* MAIR0 0xf404ff44: index 0 is Normal non-cacheable, which is how the low-DMA window is mapped for the CPU */
#define WCN_PTE_NORMAL_NC        (3ULL | (1ULL << 6) | (3ULL << 8) | (1ULL << 10) | (1ULL << 11))
#define WCN_PTE_NORMAL_WB        (3ULL | (1ULL << 6) | (1ULL << 2) | (3ULL << 8) | (1ULL << 10) | (1ULL << 11))

/* the context bank's own registers (same offsets as annibale_iris_private.h) */
#define WCN_CB_SCTLR             0x0000u
#define WCN_CB_TCR2              0x0010u
#define WCN_CB_TTBR0             0x0020u
#define WCN_CB_TTBR1             0x0028u
#define WCN_CB_TCR               0x0030u
#define WCN_CB_MAIR0             0x0038u
#define WCN_CB_MAIR1             0x003cu
#define WCN_CB_FSR               0x0058u
#define WCN_CB_TLBIASID          0x0610u
#define WCN_CB_TLBSYNC           0x07f0u
#define WCN_CB_TLBSTATUS         0x07f4u

struct wcn_smmu_table {
	vm_offset_t kva;
	uint64_t    pa;
	uint32_t    key;
	uint8_t     level;
};

struct wcn_iova_window {
	uint64_t pa, iova, size;
};

static struct {
	bool     armed;                 /* the context bank translates and the card's streams point at it */
	bool     shape;                 /* the SMMU's identity was read */
	uint32_t cb, streams, banks, pages, table_count, window_count;
	struct wcn_smmu_table tables[WCN_SMMU_MAX_TABLES];
	struct wcn_iova_window window[WCN_SMMU_MAX_WINDOWS];
} wcn_s1;

static uint64_t wcn_iova_delta;     /* pa - iova, the first window's */
static bool wcn_iova_on;            /* the allocators convert the addresses they hand the card */

static bool dma_open(void);         /* (defined below the DMA memory section) */

/* handoff 14.85: the in-place driver attach (wifi_driver_after_cbc=1) needs the bottom of the
 * Wi-Fi window for the driver's 72 MiB of radio memory, while the kernel's MHI allocations live
 * above it. The window is therefore mapped larger and the bottom 80 MiB reserved, from the very
 * first allocation of the boot (the kernel calibration runs before the attach). */
static bool
handoff_attach(void)
{
	static int checked, on;
	uint32_t v = 0;

	if (!checked) {
		checked = 1;
		on = (PE_parse_boot_argn("wifi_driver_after_cbc", &v, sizeof(v)) && v != 0) ||
		    (PE_parse_boot_argn("wifi_driver_attach_inplace", &v, sizeof(v)) && v != 0) ||
		    (PE_parse_boot_argn("nw_pk", &v, sizeof(v)) && v != 0) ||
		    (PE_parse_boot_argn("wifi_driver_pk", &v, sizeof(v)) && v != 0);
	}
	return (on != 0);
}

static bool
wcn_iova_wanted(void)
{
	static uint32_t checked, wanted;

	if (checked == 0) {
		checked = 1;
		wanted = 0;
		(void)PE_parse_boot_argn("pcie_iova", &wanted, sizeof(wanted));
		printf("pcie: iova: pcie_iova=%u: the card's streams %s\n", wanted,
		    wanted != 0 ? "translate through the apps SMMU (stage 1)" : "keep the stage-1 bypass");
	}
	return wanted != 0;
}

/* the pages' attributes: Normal non-cacheable, as the loader's low-DMA window is mapped for the CPU (pcie_iova_wb=1
 * selects write-back instead, for a comparison) */
static uint64_t
wcn_iova_pte_attrs(void)
{
	static uint32_t checked, wb;

	if (checked == 0) {
		checked = 1;
		wb = 0;
		(void)PE_parse_boot_argn("pcie_iova_wb", &wb, sizeof(wb));
	}
	return wb != 0 ? WCN_PTE_NORMAL_WB : WCN_PTE_NORMAL_NC;
}

/* the address the card sees for one of our physical addresses: iova inside a mapped window, else itself */
static uint64_t
wcn_dev_addr(uint64_t pa)
{
	uint32_t i;

	if (!wcn_iova_on) {
		return pa;
	}
	for (i = 0; i < wcn_s1.window_count; i++) {
		if (pa >= wcn_s1.window[i].pa && pa - wcn_s1.window[i].pa < wcn_s1.window[i].size) {
			return wcn_s1.window[i].iova + (pa - wcn_s1.window[i].pa);
		}
	}
	printf("pcie: iova: %#llx is outside every mapped window: the card would see a physical address\n",
	    (unsigned long long)pa);
	return pa;
}

/* iter386b: the physical alias of an IOVA in the radio window (for an identity mapped device address). */
uint64_t
lx_os_alias_addr(uint64_t iova)
{
	return iova + wcn_iova_delta;
}

static void
wcn_cache_clean(const void *address, size_t length)
{
	uintptr_t at = (uintptr_t)address & ~(uintptr_t)63;
	uintptr_t end = ((uintptr_t)address + length + 63) & ~(uintptr_t)63;

	__asm__ volatile("dsb sy" ::: "memory");
	for (; at < end; at += 64) {
		__asm__ volatile("dc civac, %0" :: "r"(at) : "memory");
	}
	__asm__ volatile("dsb sy\nisb" ::: "memory");
}

static void
wcn_sleep_us(uint32_t us)
{
	delay_for_interval(us, NSEC_PER_USEC);
}

/* a page-table page: kmem_alloc'ed, zeroed, physically contiguous by the page, and cleaned for the SMMU's walker */
static vm_offset_t
wcn_smmu_table(uint8_t level, uint32_t key, uint64_t *pa_out)
{
	uint32_t i;
	vm_offset_t kva = 0;
	uint64_t pa;
	struct wcn_smmu_table *t;

	for (i = 0; i < wcn_s1.table_count; i++) {
		if (wcn_s1.tables[i].level == level && wcn_s1.tables[i].key == key) {
			*pa_out = wcn_s1.tables[i].pa;
			return wcn_s1.tables[i].kva;
		}
	}
	if (wcn_s1.table_count >= WCN_SMMU_MAX_TABLES) {
		return 0;
	}
	if (kmem_alloc(kernel_map, &kva, 4096, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_BSD) !=
	    KERN_SUCCESS) {
		return 0;
	}
	pa = kvtophys(kva);
	if (pa == 0 || (pa & 0xfffULL) != 0 || (pa & ~WCN_PTE_ADDR_MASK) != 0) {
		kmem_free(kernel_map, kva, 4096);
		return 0;
	}
	wcn_cache_clean((const void *)kva, 4096);
	t = &wcn_s1.tables[wcn_s1.table_count++];
	t->kva = kva;
	t->pa = pa;
	t->key = key;
	t->level = level;
	*pa_out = pa;
	return kva;
}

static bool
wcn_smmu_map_page(uint64_t iova, uint64_t pa, uint64_t attrs)
{
	uint64_t root_pa = 0, l2_pa = 0, l3_pa = 0;
	vm_offset_t l1, l2, l3;
	uint32_t i1 = (uint32_t)((iova >> 30) & 0x1ffu);
	uint32_t i2 = (uint32_t)((iova >> 21) & 0x1ffu);
	uint32_t i3 = (uint32_t)((iova >> 12) & 0x1ffu);
	uint64_t *p1, *p2, *p3;

	if ((pa & 0xfffULL) != 0 || (pa & ~WCN_PTE_ADDR_MASK) != 0) {
		return false;
	}
	l1 = wcn_smmu_table(0, 0, &root_pa);
	l2 = wcn_smmu_table(1, i1, &l2_pa);
	l3 = wcn_smmu_table(2, (i1 << 9) | i2, &l3_pa);
	if (l1 == 0 || l2 == 0 || l3 == 0) {
		return false;
	}
	p1 = (uint64_t *)l1;
	p2 = (uint64_t *)l2;
	p3 = (uint64_t *)l3;
	if (p1[i1] == 0) {
		p1[i1] = (l2_pa & WCN_PTE_ADDR_MASK) | WCN_PTE_TABLE;
		wcn_cache_clean(&p1[i1], sizeof(p1[i1]));
	}
	if (p2[i2] == 0) {
		p2[i2] = (l3_pa & WCN_PTE_ADDR_MASK) | WCN_PTE_TABLE;
		wcn_cache_clean(&p2[i2], sizeof(p2[i2]));
	}
	p3[i3] = (pa & WCN_PTE_ADDR_MASK) | attrs;
	wcn_cache_clean(&p3[i3], sizeof(p3[i3]));
	return true;
}

static bool
wcn_smmu_map_range(uint64_t iova, uint64_t pa, uint64_t size, uint64_t attrs)
{
	uint64_t off;

	for (off = 0; off < size; off += 4096) {
		if (!wcn_smmu_map_page(iova + off, pa + off, attrs)) {
			return false;
		}
	}
	return true;
}

static bool
wcn_smmu_tlb_sync(void)
{
	uint32_t cb_off, i;

	if (!wcn_s1.armed || smmu == 0) {
		return false;
	}
	cb_off = (wcn_s1.pages + wcn_s1.cb) * 0x1000u;
	wr(smmu + cb_off + WCN_CB_TLBIASID, wcn_s1.cb);
	wr(smmu + cb_off + WCN_CB_TLBSYNC, 0);
	for (i = 0; i < 2000u; i++) {
		if ((rd(smmu + cb_off + WCN_CB_TLBSTATUS) & 1u) == 0) {
			return true;
		}
		wcn_sleep_us(2);
	}
	return false;
}

/* the leaf PTE a mapped iova has, for the log (0 when it has none) */
static uint64_t
wcn_smmu_pte(uint64_t iova)
{
	uint32_t key = (uint32_t)(((iova >> 30) & 0x1ffu) << 9) | (uint32_t)((iova >> 21) & 0x1ffu);
	uint32_t idx = (uint32_t)((iova >> 12) & 0x1ffu);
	uint32_t i;

	for (i = 0; i < wcn_s1.table_count; i++) {
		if (wcn_s1.tables[i].level == 2 && wcn_s1.tables[i].key == key) {
			return ((uint64_t *)wcn_s1.tables[i].kva)[idx];
		}
	}
	return 0;
}

/* a host-physical range the card reaches, and the iova it reaches it at */
static bool
wcn_iova_window_set(uint64_t pa, uint64_t size, uint64_t iova_base)
{
	uint32_t i;

	if (!wcn_iova_wanted() || size == 0) {
		return false;
	}
	if ((pa & 0xfffULL) != 0 || (size & 0xfffULL) != 0) {
		printf("pcie: iova: window %#llx + %#llx is not page aligned\n", (unsigned long long)pa,
		    (unsigned long long)size);
		return false;
	}
	for (i = 0; i < wcn_s1.window_count; i++) {
		if (pa >= wcn_s1.window[i].pa && pa - wcn_s1.window[i].pa < wcn_s1.window[i].size) {
			return true;            /* already inside a mapped window */
		}
	}
	if (wcn_s1.window_count >= WCN_SMMU_MAX_WINDOWS) {
		printf("pcie: iova: too many windows\n");
		return false;
	}
	if (wcn_s1.window_count == 0) {
		wcn_iova_delta = pa - iova_base;
		wcn_iova_on = true;
	}
	i = wcn_s1.window_count++;
	wcn_s1.window[i].pa = pa;
	wcn_s1.window[i].iova = iova_base;
	wcn_s1.window[i].size = size;
	printf("pcie: iova: window %u: pa %#llx..%#llx -> iova %#llx..%#llx (delta %#llx)\n", i,
	    (unsigned long long)pa, (unsigned long long)(pa + size), (unsigned long long)iova_base,
	    (unsigned long long)(iova_base + size), (unsigned long long)(pa - iova_base));
	if (wcn_s1.armed) {
		if (!wcn_smmu_map_range(iova_base, pa, size, wcn_iova_pte_attrs()) || !wcn_smmu_tlb_sync()) {
			printf("pcie: iova: the page tables for window %u could not be added\n", i);
			return false;
		}
	}
	return true;
}

static bool
wcn_smmu_shape(void)
{
	uint32_t idr0, idr1;

	if (wcn_s1.shape) {
		return true;
	}
	if (smmu == 0) {
		smmu = ml_io_map(APPS_SMMU_PHYS, APPS_SMMU_SIZE);
		if (smmu == 0) {
			printf("pcie: iova: the apps SMMU cannot be mapped\n");
			return false;
		}
	}
	idr0 = rd(smmu + 0x20);
	idr1 = rd(smmu + 0x24);
	wcn_s1.streams = MIN(idr0 & 0xff, ANNIBALE_APPS_SMMU_MAX_SMRS);
	wcn_s1.banks = idr1 & 0xff;
	wcn_s1.pages = 1u << (((idr1 >> 28) & 7) + 1);
	if ((idr1 >> 31) != 0 || wcn_s1.banks < 2 || wcn_s1.pages > 128 || wcn_s1.streams == 0) {
		printf("pcie: iova: the apps SMMU is not the shape this maps (banks %u, pages %u)\n", wcn_s1.banks,
		    wcn_s1.pages);
		return false;
	}
	wcn_s1.shape = true;
	return true;
}

static int
wcn_smmu_find_slot(uint32_t stream)
{
	uint32_t i;

	for (i = 0; i < wcn_s1.streams; i++) {
		uint32_t smr = rd(smmu + SMMU_SMR(i));
		uint32_t mask = (smr >> 16) & 0x7fffu;

		if ((smr & SMR_VALID) != 0 && ((smr ^ stream) & 0x7fff & ~mask) == 0) {
			return (int)i;
		}
	}
	for (i = 0; i < wcn_s1.streams; i++) {
		if ((rd(smmu + SMMU_SMR(i)) & SMR_VALID) == 0) {
			return (int)i;
		}
	}
	return -1;
}

/* the context bank's registers: the sequence annibale_iris_hw.c arms the GPU's bank with */
static bool
wcn_smmu_s1_arm(void)
{
	static const uint16_t streams[2] = { 0x1400, 0x1401 };
	uint64_t used[2] = { 0, 0 }, root_pa = 0, ttbr0;
	uint32_t cbar_s1 = (1u << 16) | (0xfu << 12) | (3u << 8);
	uint32_t i, cb = UINT32_MAX, cb_off, cbar, sctlr;
	int slot[2] = { -1, -1 };
	vm_offset_t root;

	if (!wcn_iova_wanted() || wcn_s1.armed) {
		return true;
	}
	if (!wcn_iova_on && !dma_open()) {
		return false;
	}
	if (!wcn_smmu_shape()) {
		return false;
	}
	root = wcn_smmu_table(0, 0, &root_pa);
	if (root == 0) {
		printf("pcie: iova: no memory for the stage-1 root table\n");
		return false;
	}
	for (i = 0; i < wcn_s1.window_count; i++) {
		if (!wcn_smmu_map_range(wcn_s1.window[i].iova, wcn_s1.window[i].pa, wcn_s1.window[i].size,
		    wcn_iova_pte_attrs())) {
			printf("pcie: iova: no memory for the page tables of window %u\n", i);
			return false;
		}
	}
	{
		uint32_t alias = 0;

		if (PE_parse_boot_argn("pcie_iova_alias", &alias, sizeof(alias)) && alias != 0 && wcn_s1.window_count > 0) {
			uint64_t pa = wcn_s1.window[0].pa, size = wcn_s1.window[0].size;

			if (size > (16ull << 20))
				size = 16ull << 20;
			if (!wcn_smmu_map_range(pa, pa, size, wcn_iova_pte_attrs())) {
				printf("pcie: iova: no memory for the identity alias page tables\n");
				return false;
			}
			printf("pcie: iova: identity alias pa %#llx..%#llx -> iova same (%llu KiB)\n",
			    (unsigned long long)pa, (unsigned long long)(pa + size), size >> 10);
		}
	}
	/* the banks the matches already point at */
	for (i = 0; i < wcn_s1.streams; i++) {
		uint32_t smr = rd(smmu + SMMU_SMR(i));

		if ((smr & SMR_VALID) != 0) {
			uint32_t at = rd(smmu + SMMU_S2CR(i)) & 0x7fu;

			used[at >> 6] |= 1ULL << (at & 63u);
		}
	}
	/* a Stage-1 context bank of our own: downward from the one before the bypass bank, skipping the banks
	 * someone else translates with (Iris, the camera, the hypervisor's stage 2, the boot path's matches) */
	for (i = wcn_s1.banks - 1u; i > 1u && cb == UINT32_MAX; i--) {
		uint32_t at = i - 1u, old_cbar;

		if ((used[at >> 6] & (1ULL << (at & 63u))) != 0 ||
		    annibale_camera_smmu_bank_retained(at) ||
		    (wcn_s1.pages + at + 1u) * 0x1000u > APPS_SMMU_SIZE) {
			continue;
		}
		old_cbar = rd(smmu + SMMU_CBAR(at));
		if ((old_cbar & 0x20000u) != 0) {
			continue;               /* a stage 2 the hypervisor set up */
		}
		/* CBAR first: the context bank's page is only reachable once a bank is assigned to it */
		wr(smmu + SMMU_CBAR(at), cbar_s1);
		cbar = rd(smmu + SMMU_CBAR(at));
		if ((cbar & 0x30000u) != 0x10000u) {
			wr(smmu + SMMU_CBAR(at), old_cbar);
			printf("pcie: iova: context bank %u refused stage 1 (CBAR %#x)\n", at, cbar);
			continue;
		}
		cb_off = (wcn_s1.pages + at) * 0x1000u;
		sctlr = rd(smmu + cb_off + WCN_CB_SCTLR);
		if ((sctlr & 1u) != 0) {
			wr(smmu + SMMU_CBAR(at), old_cbar);   /* translating already: someone's */
			continue;
		}
		cb = at;
	}
	if (cb == UINT32_MAX) {
		printf("pcie: iova: no free apps SMMU context bank for the card\n");
		return false;
	}
	wcn_s1.cb = cb;
	cb_off = (wcn_s1.pages + cb) * 0x1000u;
	wr(smmu + cb_off + WCN_CB_SCTLR, 0);
	wr(smmu + SMMU_CBA2R(cb), CBA2R_VA64);
	wr(smmu + SMMU_CBAR(cb), cbar_s1);
	wr(smmu + cb_off + WCN_CB_TCR2, 0x00038011u);
	wr(smmu + cb_off + WCN_CB_TCR, 0x00803519u);
	ttbr0 = (root_pa & WCN_PTE_ADDR_MASK) | ((uint64_t)cb << 48);
	wr(smmu + cb_off + WCN_CB_TTBR0, (uint32_t)ttbr0);
	wr(smmu + cb_off + WCN_CB_TTBR0 + 4u, (uint32_t)(ttbr0 >> 32));
	wr(smmu + cb_off + WCN_CB_TTBR1, 0);
	wr(smmu + cb_off + WCN_CB_TTBR1 + 4u, 0);
	wr(smmu + cb_off + WCN_CB_MAIR0, 0xf404ff44u);
	wr(smmu + cb_off + WCN_CB_MAIR1, 0);
	wr(smmu + cb_off + WCN_CB_FSR, 0xc00001feu);
	wr(smmu + cb_off + WCN_CB_TLBIASID, cb);
	wr(smmu + cb_off + WCN_CB_TLBSYNC, 0);
	wcn_s1.armed = true;
	if (!wcn_smmu_tlb_sync()) {
		wcn_s1.armed = false;
		printf("pcie: iova: context bank %u's TLB did not synchronise\n", cb);
		return false;
	}
	wr(smmu + cb_off + WCN_CB_SCTLR, 0x27u);
	/* the card's streams: the matches the boot path left on the bypass bank are pointed here */
	for (i = 0; i < sizeof(streams) / sizeof(streams[0]); i++) {
		slot[i] = wcn_smmu_find_slot(streams[i]);
		if (slot[i] < 0) {
			printf("pcie: iova: no match slot for stream %#x\n", streams[i]);
			return false;
		}
		wr(smmu + SMMU_S2CR(slot[i]), (3u << 8) | cb);
		wr(smmu + SMMU_SMR(slot[i]), SMR_VALID | streams[i]);
	}
	{
		uint32_t smr0 = rd(smmu + SMMU_SMR(slot[0]));
		uint32_t s2cr0 = rd(smmu + SMMU_S2CR(slot[0]));
		uint32_t smr1 = rd(smmu + SMMU_SMR(slot[1]));
		uint32_t s2cr1 = rd(smmu + SMMU_S2CR(slot[1]));
		uint64_t iova = wcn_s1.window_count != 0 ? wcn_s1.window[0].iova : 0;
		uint64_t pa = wcn_s1.window_count != 0 ? wcn_s1.window[0].pa : 0;
		uint64_t size = wcn_s1.window_count != 0 ? wcn_s1.window[0].size : 0;
		uint64_t pte = wcn_smmu_pte(iova);

		if (smr0 != (SMR_VALID | streams[0]) || smr1 != (SMR_VALID | streams[1]) ||
		    (s2cr0 & 0xffu) != cb || (s2cr1 & 0xffu) != cb) {
			printf("pcie: iova: the SMMU did not take the streams' matches (SMR %#x/%#x S2CR %#x/%#x)\n",
			    smr0, smr1, s2cr0, s2cr1);
			return false;
		}
		printf("pcie: step 7: SMMU S1 mapping: iova %#llx..%#llx -> pa %#llx..%#llx (%llu KiB, 4 KiB pages, "
		    "%s), context bank %u, streams 0x1400/0x1401 at SMR %d/%d; the firmware is told iova %#llx "
		    "%#llx\n", iova, iova + size, pa, pa + size, size >> 10,
		    (wcn_iova_pte_attrs() == WCN_PTE_NORMAL_WB) ? "normal WB" : "normal NC", cb, slot[0], slot[1],
		    (unsigned long long)WCN_IOVA_BASE, (unsigned long long)WCN_IOVA_WINDOW);
		printf("pcie: step 7: SMMU S1 state: CBAR %#x CBA2R %#x SCTLR %#x TTBR0 %#llx TCR %#x TCR2 %#x MAIR0 %#x, "
		    "FAR %#x%08x FSR %#x; %u tables, PTE(%#llx) %#llx (%s)\n",
		    rd(smmu + SMMU_CBAR(cb)), rd(smmu + SMMU_CBA2R(cb)), rd(smmu + cb_off),
		    (unsigned long long)((uint64_t)rd(smmu + cb_off + WCN_CB_TTBR0) |
		    ((uint64_t)rd(smmu + cb_off + WCN_CB_TTBR0 + 4u) << 32)), rd(smmu + cb_off + WCN_CB_TCR),
		    rd(smmu + cb_off + WCN_CB_TCR2), rd(smmu + cb_off + WCN_CB_MAIR0), rd(smmu + cb_off + 0x64u),
		    rd(smmu + cb_off + 0x60u), rd(smmu + cb_off + WCN_CB_FSR), wcn_s1.table_count,
		    (unsigned long long)iova, (unsigned long long)pte,
		    (pte & WCN_PTE_ADDR_MASK) == (pa & WCN_PTE_ADDR_MASK) ? "ok" : "WRONG");
	}
	return true;
}


/* The loader's low-DMA window is NOT ours alone.  annibale_adsp_fastrpc_rpc.inc's
 * adsp_fastrpc_lowdma_pick() reserves everything below low + 96 MiB ("wifi_ceiling") for
 * Wi-Fi, then puts a 12 MiB FastRPC heap at low + 98 MiB (on a 128 MiB window) and hands
 * it to VMID_LPASS / VMID_ADSP_HEAP through hyp_assign().  An APPS access to that heap
 * afterwards is a synchronous external abort (esr 0x96000010) -- exactly the bzero panic
 * at +0x61c8000 on pcie=10.  Map the Wi-Fi-owned part only, in segments whose virtual
 * addresses are verified contiguous, and never allocate past what was actually mapped. */
#define DMA_WIFI_CEILING        (96ull << 20)
#define DMA_MAP_SEGMENT         (16ull << 20)

/* the Wi-Fi part of the loader's memory, mapped in verified segments */
static bool
dma_open(void)
{
	uint64_t low = 0, mb = 0;

	if (dma.va != 0) {
		return true;
	}
	if (!PE_parse_boot_argn("lowdma", &low, sizeof(low)) || !PE_parse_boot_argn("lowdma_mb", &mb, sizeof(mb)) ||
	    mb < 32 || low == 0 || low + (mb << 20) > 0x100000000ULL) {
		/* The loader's own line at boot says what it reserved: "low DMA memory c9238000 size
		 * 8000000". Its boot args do reach the kernel (the cmdline earlier in this log shows
		 * lowdma=0x...c9238000 lowdma_mb=128), so the parse is what comes up empty here; use the
		 * value the loader announced and say so. */
		low = 0xC9238000ULL;
		mb = 128;
		printf("pcie: lowdma= did not parse; using the loader's announced window %#llx, %llu MiB\n",
		    (unsigned long long)low, (unsigned long long)mb);
	}
	{
		uint64_t window = mb << 20;
		uint64_t low_end = low + window;
		uint64_t top_limit = (low_end - 0x0012c000ULL) & ~0xfffffULL;
		uint64_t modem_safe = (low + 0x070c0000ULL + 0xfffffULL) & ~0xfffffULL;
		uint64_t modem_min = top_limit > 0x00e00000ULL ? top_limit - 0x00e00000ULL : 0ULL;
		uint64_t adsp_heap, adsp_off, limit, off;
		vm_offset_t base = 0;

		/* The same arithmetic the ADSP FastRPC driver uses to place its heap. */
		if (modem_safe < modem_min) {
			modem_safe = modem_min;
		}
		if (modem_safe < top_limit) {
			top_limit = modem_safe;
		}
		adsp_heap = (top_limit - 0x00c00000ULL) & ~0x3fffffULL;
		adsp_off = adsp_heap > low ? adsp_heap - low : 0;
		limit = MIN(window, DMA_WIFI_CEILING);
		if (handoff_attach()) {
			/* the in-place attach: the driver's 72 MiB radio memory + the kernel's MHI
			 * allocations have to fit, so map 192 MiB of the loader's window when it is there */
			uint64_t want = 192ull << 20;

			if (want > window) {
				want = window & ~0xfffffULL;
			}
			limit = want;
		}
		if (adsp_off != 0 && adsp_off < limit) {
			limit = adsp_off;
		}

		dma.pa = low;
		dma.size = limit;                /* never map the ADSP heap or the modem/IPA slots */
		dma.budget = limit;
		{
			uint32_t budget_mb = 0;

			if (PE_parse_boot_argn("pcie_dma_budget_mb", &budget_mb, sizeof(budget_mb)) &&
			    budget_mb >= 32 && ((uint64_t)budget_mb << 20) <= window) {
				dma.budget = MIN((uint64_t)budget_mb << 20, limit);
			}
		}
		if (handoff_attach()) {
			/* the boot's 96 MiB boot-arg must not shrink the attach window */
			dma.budget = limit;
			dma.used = 80ull << 20;          /* the bottom stays the driver's radio memory */
		}
		/* v0.2.8: ONE permanent mapping for the whole Wi-Fi-owned window.  Passing
		 * unmappable=false adds KMA_PERMANENT, so the resident lowdma mapping no
		 * longer leaves a large guard object in kmem_io.  Mapping it in several
		 * kmem_allocs would do the opposite of that fix, so the segments below are
		 * verification units, not separate allocations. */
		base = io_map((vm_map_offset_t)dma.pa, (vm_size_t)limit, VM_WIMG_DEFAULT,
		    VM_PROT_READ | VM_PROT_WRITE, false);
		if (base == 0) {
			printf("pcie: dma: permanent io_map of %#llx bytes failed\n", limit);
		} else {
			for (off = 0; off < limit; off += DMA_MAP_SEGMENT) {
				uint64_t seg = MIN(DMA_MAP_SEGMENT, limit - off);
				volatile uint64_t *head = (volatile uint64_t *)(base + off);
				volatile uint64_t *tail = (volatile uint64_t *)(base + off + seg - sizeof(uint64_t));

				*head = 0x5a5a5a5a5a5a5a5aULL;
				*tail = 0xa5a5a5a5a5a5a5a5ULL;
				if (*head != 0x5a5a5a5a5a5a5a5aULL || *tail != 0xa5a5a5a5a5a5a5a5ULL) {
					printf("pcie: dma: segment +%#llx (%#llx bytes) is not usable\n", off, seg);
					break;
				}
				*head = 0;
				*tail = 0;
				printf("pcie: dma: segment +%#llx, %#llx bytes verified\n", off, seg);
			}
		}
		dma.va = base;
		dma.mapped = off;
		if (dma.budget > dma.mapped) {
			dma.budget = dma.mapped;
		}
		if (wcn_iova_wanted()) {
			(void)wcn_iova_window_set(dma.pa, dma.mapped, WCN_IOVA_BASE);
		}
		printf("pcie: dma: window pa %#llx loader %#llx, WiFi ceiling %#llx, ADSP heap at +%#llx, "
		    "verified %#llx in %llu segments, permanent mapping, budget %#llx, va %#llx\n", dma.pa,
		    window, limit, adsp_off, dma.mapped,
		    (dma.mapped + DMA_MAP_SEGMENT - 1) / DMA_MAP_SEGMENT, dma.budget, (uint64_t)dma.va);
		if (handoff_attach()) {
			printf("pcie: dma: attach layout: radio memory reserved pa %#llx..%#llx (iova %#llx..%#llx), "
			    "kernel allocations from +0x8000000; mapped window %#llx\n", dma.pa, dma.pa + (80ull << 20),
			    wcn_dev_addr(dma.pa), wcn_dev_addr(dma.pa + (80ull << 20)), dma.mapped);
		}
	}
	return dma.va != 0 && dma.mapped != 0;
}

static void *
dma_alloc_aligned(uint64_t bytes, uint64_t align, uint64_t *pa)
{
	uint64_t at;

	if (!dma_open()) {
		return NULL;
	}
	bytes = (bytes + 4095) & ~4095ull;
	at = ((dma.pa + dma.used + align - 1) & ~(align - 1)) - dma.pa;
	/* Overflow-safe, and against the BUDGET rather than the advertised size: this is
	 * the check that must fail before bzero ever touches an unmapped page. */
	if (at > dma.budget || bytes > dma.budget - at) {
		printf("pcie: dma: REFUSED %#llx bytes at +%#llx (budget %#llx, used %#llx)\n",
		    bytes, at, dma.budget, dma.used);
		return NULL;
	}
	if (dma.va == 0 || (uint64_t)dma.va + at + bytes < (uint64_t)dma.va) {
		printf("pcie: dma: REFUSED %#llx bytes at +%#llx: no virtual mapping\n", bytes, at);
		return NULL;
	}
	dma.used = at + bytes;
	*pa = wcn_dev_addr(dma.pa + at);
	printf("pcie: dma: %#llx bytes at +%#llx, used %#llx / %#llx\n", bytes, at, dma.used, dma.budget);
	bzero((void *)(dma.va + at), (size_t)bytes);
	return (void *)(dma.va + at);
}

/* aligned to its own size rounded up to a power of two, as the boot loader wants its image (UniXNU arenaAlloc) */
static void *
dma_alloc(uint64_t bytes, uint64_t *pa)
{
	uint64_t align;

	for (align = 4096; align < bytes; align <<= 1) {
	}
	return dma_alloc_aligned(bytes, align, pa);
}

/* Step 7's RDDM and BHIe image: compact 4 KiB alignment and its own cursor.
 * dma_alloc() aligns to the allocation's own size rounded up to a power of two,
 * which used to push a 7.5 MiB RDDM to 92 MiB and the 512 KiB firmware segments
 * to 117 MiB of a 128 MiB window.  Keeping these tight and separate from the
 * driver's low pool is what stops the two from ever meeting at the tail. */
static void *
dma_alloc_step7(uint64_t bytes, uint64_t *pa)
{
	uint64_t at;

	if (!dma_open()) {
		return NULL;
	}
	bytes = (bytes + 4095) & ~4095ull;
	at = dma.used;
	if (at > dma.budget || bytes > dma.budget - at) {
		printf("pcie: dma: step7 REFUSED %#llx bytes at +%#llx (budget %#llx)\n",
		    bytes, at, dma.budget);
		return NULL;
	}
	if (dma.va == 0 || (uint64_t)dma.va + at + bytes < (uint64_t)dma.va) {
		printf("pcie: dma: step7 REFUSED: no virtual mapping\n");
		return NULL;
	}
	dma.used = at + bytes;
	dma.step7_used += bytes;
	*pa = wcn_dev_addr(dma.pa + at);
	printf("pcie: dma: step7 %#llx bytes at +%#llx (driver %#llx, step7 %#llx)\n",
	    bytes, at, dma.used, dma.step7_used);
	bzero((void *)(dma.va + at), (size_t)bytes);
	return (void *)(dma.va + at);
}

/* for step 9 (mhi_pcie_wlfw.c): what the firmware asks for, and the M3 image */
/*
 * The firmware's own window: a second, small block the loader reserves below cnss2's host window
 * (0x18000000..0xb0010000), so the segments the firmware asks for -- and the calibration data it writes
 * back into the CALDB segment -- lie where its host-DDR window can reach them. The loader passes the
 * block's address as fwlowdma=; it is FW_DMA_SIZE bytes long.
 */
static struct {
	vm_offset_t va;
	uint64_t pa, size, used;
} fwdma;

#define FW_DMA_SIZE (0x2000000ULL)

static bool
fwdma_open(void)
{
	uint64_t pa = 0;
	vm_offset_t base;

	if (fwdma.va != 0) {
		return true;
	}
	if (!PE_parse_boot_argn("fwlowdma", &pa, sizeof(pa)) || pa == 0) {
		return false;
	}
	base = io_map((vm_map_offset_t)pa, (vm_size_t)FW_DMA_SIZE, VM_WIMG_DEFAULT, VM_PROT_READ | VM_PROT_WRITE, false);
	if (base == 0) {
		printf("pcie: fwdma: io_map of %#llx at %#llx failed\n", FW_DMA_SIZE, pa);
		return false;
	}
	*(volatile uint64_t *)base = 0x5a5a5a5a5a5a5a5aULL;
	if (*(volatile uint64_t *)base != 0x5a5a5a5a5a5a5a5aULL) {
		printf("pcie: fwdma: %#llx is not usable\n", pa);
		return false;
	}
	*(volatile uint64_t *)base = 0;
	fwdma.va = base;
	fwdma.pa = pa;
	fwdma.size = FW_DMA_SIZE;
	if (wcn_iova_wanted()) {
		(void)wcn_iova_window_set(fwdma.pa, FW_DMA_SIZE, WCN_IOVA_SECOND_BASE);
	}
	printf("pcie: fwdma: %#llx, %#llx bytes, for the firmware's own memory\n", pa, FW_DMA_SIZE);
	return true;
}

/* handoff 14.83: the driver boot after the kernel calibration is the third boot of the card in this
 * kernel run; the step 7 allocator has been advancing across the earlier ones and must start over
 * (the old firmware instance is gone with the power cycle). */
void
mhi_pcie_dma_reset_for_handoff(void)
{
	if (dma.va != 0) {
		dma.used = 0;
		dma.step7_used = 0;
		printf("pcie: handoff: the firmware DMA window is reset (%#llx bytes for the driver's boot)\n",
		    dma.budget);
	}
}

/* the firmware's segments and copies: from the small window when the loader gave one, else NULL */
void *
mhi_pcie_fw_dma_alloc(uint64_t bytes, uint64_t *pa)
{
	uint64_t at;

	if (!fwdma_open()) {
		return NULL;
	}
	bytes = (bytes + 4095) & ~4095ull;
	if (bytes == 0 || fwdma.used + bytes > fwdma.size) {
		return NULL;
	}
	at = fwdma.used;
	fwdma.used += bytes;
	if (pa != NULL) {
		*pa = wcn_dev_addr(fwdma.pa + at);
	}
	return (void *)(fwdma.va + at);
}

bool
mhi_pcie_fw_dma_window(uint64_t *pa, uint64_t *size)
{
	if (!fwdma_open()) {
		return false;
	}
	if (pa != NULL) {
		*pa = wcn_dev_addr(fwdma.pa);
	}
	if (size != NULL) {
		*size = fwdma.size;
	}
	return true;
}

void *
mhi_pcie_dma_alloc(uint64_t bytes, uint64_t *pa)
{
	return dma_alloc(bytes, pa);
}

/* for the driver (annibale_lx.c): its memory for the card, in pages; the card sees it at its
 * device (iova) address. In the in-place attach the bottom 80 MiB of the window was reserved for
 * it at dma_open(), so the kernel's MHI allocations above can stay live. */
static uint64_t radio_used;
/* On a firmware restart the old mission is gone; its DMA can be reused, but the cold-calibration
 * block (kept across endpoint reset) must not be overwritten. */
static uint64_t radio_keep_start, radio_keep_end;

void
mhi_pcie_radio_dma_reset(uint64_t keep_iova, uint64_t keep_bytes)
{
	radio_used = 0;
	radio_keep_start = keep_bytes ? keep_iova : 0;
	radio_keep_end = keep_bytes ? keep_iova + ((keep_bytes + 4095ull) & ~4095ull) : 0;
	printf("pcie: dma: radio window reset for firmware restart (keep %#llx..%#llx)\n",
	    radio_keep_start, radio_keep_end);
}

void *
mhi_pcie_radio_memory(uint64_t bytes, uint64_t *pa)
{
	if (handoff_attach()) {
		uint64_t reserve = 80ull << 20;
		uint64_t at;

		if (!dma_open()) {
			return NULL;
		}
		bytes = (bytes + 4095) & ~4095ull;
		at = radio_used;
		if (radio_keep_end > radio_keep_start && at < radio_keep_end && at + bytes > radio_keep_start) {
			at = radio_keep_end;
		}
		if (bytes > reserve || at > reserve - bytes) {
			printf("pcie: dma: REFUSED radio memory %#llx bytes at +%#llx (reserved %#llx)\n", bytes,
			    at, reserve);
			return NULL;
		}
		radio_used = at + bytes;
		*pa = wcn_dev_addr(dma.pa + at);
		bzero((void *)(dma.va + at), (size_t)bytes);
		printf("pcie: dma: attach radio memory %#llx bytes at +%#llx (pa %#llx, device %#llx), reserved %#llx\n",
		    bytes, at, dma.pa + at, *pa, reserve);
		return (void *)(dma.va + at);
	}
	/* the driver's 80 MiB stays at the bottom; RDDM/firmware live above it */
	if (bytes > (80u << 20) || dma.used > 4096) {
		return NULL;
	}
	return dma_alloc_aligned(bytes, 4096, pa);
}

extern void mhi_pcie_msi_init(uint64_t msi_phys);
uint64_t mhi_pcie_get_sink_pa(void);

static uint64_t mhi_pcie_sink_pa;

uint64_t
mhi_pcie_get_sink_pa(void)
{
	if (mhi_pcie_sink_pa == 0) {
		(void)dma_alloc(4096, &mhi_pcie_sink_pa);
	}
	return mhi_pcie_sink_pa;
}

/* ---- streams: the controller's table, then the SMMU ---------------------------------------------------------- */

static void
sid_table(vm_offset_t parf)
{
	uint32_t before = rd(parf + PARF_BDF_TO_SID_CFG);

	for (uint32_t i = 0; i < 256; i++) {
		wr(parf + PARF_BDF_TO_SID_TABLE + 4 * i, 0);
	}
	wr(parf + PARF_BDF_TO_SID_CFG, before & ~1u);
	wr(parf + PARF_BDF_TO_SID_TABLE + 4 * CARD_SID_SLOT, 0x100u << 16 | 1u << 8);
	printf("pcie: step 7: BDF-to-SID config %#x -> %#x, slot %#x %#x (RID 0x100, SID 0x1400 + 1)\n", before,
	    rd(parf + PARF_BDF_TO_SID_CFG), CARD_SID_SLOT, rd(parf + PARF_BDF_TO_SID_TABLE + 4 * CARD_SID_SLOT));
}

static uint32_t smmu_streams, smmu_bank, smmu_cb;

/* the SMMU's shape, the matches already in place for PCIe 0's streams, and the last bank's state */
static bool
smmu_open(void)
{
	uint32_t idr0, idr1, banks, pages, used = 0;
	uint32_t smrs[ANNIBALE_APPS_SMMU_MAX_SMRS];

	if (smmu == 0) {
		smmu = ml_io_map(APPS_SMMU_PHYS, APPS_SMMU_SIZE);
		if (smmu == 0) {
			return false;
		}
	}
	idr0 = rd(smmu + 0x20);
	idr1 = rd(smmu + 0x24);
	smmu_streams = MIN(idr0 & 0xff, ANNIBALE_APPS_SMMU_MAX_SMRS);
	banks = idr1 & 0xff;
	pages = 1u << (((idr1 >> 28) & 7) + 1);
	printf("pcie: step 7: apps SMMU SCR0 %#x IDR0 %#x IDR1 %#x: %u stream matches, %u context banks, %u pages\n",
	    rd(smmu), idr0, idr1, smmu_streams, banks, pages);
	if ((idr1 >> 31) != 0 || banks < 2 || pages > 128 || smmu_streams == 0) {
		printf("pcie: step 7: 64 KiB pages or a shape the offsets here do not cover\n");
		return false;
	}
	smmu_bank = banks - 1;
	smmu_cb = (pages + smmu_bank) * 0x1000;
	for (uint32_t i = 0; i < smmu_streams; i++) {
		uint32_t smr = rd(smmu + SMMU_SMR(i));

		smrs[i] = smr;
		if (!(smr & SMR_VALID)) {
			continue;
		}
		used++;
		if ((smr & 0x7fff) >= 0x1400 && (smr & 0x7fff) < 0x1800) {
			printf("pcie: step 7: match %u: SMR %#x S2CR %#x\n", i, smr, rd(smmu + SMMU_S2CR(i)));
		}
	}
	annibale_dpa_record_smrs(smrs, smmu_streams);
	printf("pcie: step 7: %u of %u matches in use; bank %u: CBAR %#x CBA2R %#x SCTLR %#x\n", used, smmu_streams,
	    smmu_bank, rd(smmu + SMMU_CBAR(smmu_bank)), rd(smmu + SMMU_CBA2R(smmu_bank)), rd(smmu + smmu_cb));
	if (wcn_s1.armed) {
		printf("pcie: step 7: the WCN's streams are translated by context bank %u (pcie_iova=1)\n", wcn_s1.cb);
	}
	return true;
}

/* STREAM to the last bank without translation, in the first free match; true when it passes through */
static bool
smmu_pass(uint16_t stream)
{
	uint32_t slot = UINT32_MAX, route = smmu_bank;

	if (wcn_s1.armed) {
		route = wcn_s1.cb;
	}

	for (uint32_t i = 0; i < smmu_streams; i++) {
		uint32_t smr = rd(smmu + SMMU_SMR(i)), mask = (smr >> 16) & 0x7fff, s2cr;

		if (!(smr & SMR_VALID)) {
			slot = MIN(slot, i);
			continue;
		}
		if (((smr ^ stream) & 0x7fff & ~mask) == 0) {
			s2cr = rd(smmu + SMMU_S2CR(i));
			printf("pcie: step 7: stream %#x is matched already (%u: %#x -> %#x)\n", stream, i, smr, s2cr);
			if (((s2cr >> 16) & 3) == 1) {
				return true;
			}
			if (wcn_s1.armed && (s2cr & 0xffu) == wcn_s1.cb) {
				printf("pcie: step 7: stream %#x is translated by context bank %u\n", stream, wcn_s1.cb);
				return true;
			}
			return (s2cr & 0xff) == smmu_bank && !(rd(smmu + smmu_cb) & 1);
		}
	}
	if (slot == UINT32_MAX || (route == smmu_bank && (rd(smmu + smmu_cb) & 1))) {
		printf("pcie: step 7: stream %#x: no free match, or bank %u translates for somebody\n", stream, smmu_bank);
		return false;
	}
	if (route == smmu_bank && (rd(smmu + SMMU_CBAR(smmu_bank)) != CBAR_S1_BYPASS_S2 ||
	    rd(smmu + SMMU_CBA2R(smmu_bank)) != CBA2R_VA64)) {
		wr(smmu + smmu_cb, 0);
		wr(smmu + SMMU_CBA2R(smmu_bank), CBA2R_VA64);
		wr(smmu + SMMU_CBAR(smmu_bank), CBAR_S1_BYPASS_S2);
	}
	wr(smmu + SMMU_S2CR(slot), route);
	wr(smmu + SMMU_SMR(slot), SMR_VALID | stream);
	printf("pcie: step 7: stream %#x passes through: match %u -> bank %u\n", stream, slot, smmu_bank);
	return rd(smmu + SMMU_SMR(slot)) == (SMR_VALID | stream);
}

/* ---- the card ----------------------------------------------------------------------------------------------- */

/* ath12k_pci_power_up's register work: LTSSM, hot reset, interrupts left over, BHIe doorbells cleared, the warm
 * boot marker cleared, the SoC's global reset pulsed, MHI reset */
static void
card_power_up(void)
{
	uint32_t v = card_rd(PCIE_PARF_LTSSM);

	for (unsigned i = 0; v != PARM_LTSSM_VALUE && i < 5; i++) {
		if (v == UINT32_MAX) {
			ms(5);
		}
		card_wr(PCIE_PARF_LTSSM, PARM_LTSSM_VALUE);
		v = card_rd(PCIE_PARF_LTSSM);
	}
	card_wr(GCC_PCIE_HOT_RST, card_rd(GCC_PCIE_HOT_RST) | 0x10);
	ms(5);
	card_wr(PCIE_INT_ALL_CLEAR, UINT32_MAX);
	card_wr(WLAON_QFPROM_PWR_CTRL, card_rd(WLAON_QFPROM_PWR_CTRL) & ~4u);
	card_wr(0x360, 0);                              /* BHIe TX and RX vector doorbells and status */
	card_wr(0x368, 0);
	card_wr(0x394, 0);
	card_wr(0x39c, 0);
	printf("pcie: step 7: card LTSSM %#x, Q6 cookie %#x, warm entry %#x, reset cause %#x\n", v,
	    card_rd(PCIE_Q6_COOKIE), card_rd(WLAON_WARM_SW_ENTRY), card_rd(WLAON_SOC_RESET_CAUSE));
	ms(10);
	card_wr(WLAON_WARM_SW_ENTRY, 0);
	ms(10);
	v = card_rd(PCIE_SOC_GLOBAL_RESET);
	card_wr(PCIE_SOC_GLOBAL_RESET, v | 1);
	(void)card_rd(PCIE_SOC_GLOBAL_RESET);
	ms(10);
	card_wr(PCIE_SOC_GLOBAL_RESET, v & ~1u);
	(void)card_rd(PCIE_SOC_GLOBAL_RESET);
	ms(10);
	window = UINT32_MAX;                            /* the reset took the window register with it */
	printf("pcie: step 7: card global reset pulsed (%#x); MHI status %#x\n", v, rd(bar + 0x48));
	wr(bar + 0x38, 2);                              /* MHI reset: clears the SYS_ERR the global reset leaves */
	ms(10);
	printf("pcie: step 7: after the MHI reset: status %#x, execution environment %u\n", rd(bar + 0x48),
	    rd(bar + rd(bar + 0x28) + 0x28));
	annibale_bt_start();
}

/* ASPM off while it loads; MSI on, its writes landing in SINK (UniXNU endpointLinkSetup) */
static void
card_link_setup(uint64_t sink)
{
	uint8_t cap = (uint8_t)(rd(conf + 0x34) & 0xfc);

	for (unsigned guard = 0; cap >= 0x40 && guard < 48; guard++) {
		uint32_t w = rd(conf + cap);
		uint8_t id = (uint8_t)w, next = (uint8_t)(w >> 8) & 0xfc;

		if (id == 0x10) {
			wr(conf + cap + 0x10, rd(conf + cap + 0x10) & ~3u);
		} else if (id == 0x05) {
			bool is64 = (w >> 16) & 0x80;

			wr(conf + cap + 4, (uint32_t)sink);
			if (is64) {
				wr(conf + cap + 8, (uint32_t)(sink >> 32));
				wr(conf + cap + 0xc, 0);
			} else {
				wr(conf + cap + 8, 0);
			}
			uint32_t mctrl = (((w >> 16) & ~0x70u) | ((((w >> 17) & 7u) << 4)) | 1u);
			wr(conf + cap, (w & 0xffff) | (mctrl << 16));
			printf("pcie: step 7: MSI at %#x: control %#x, address %#llx\n", cap, rd(conf + cap) >> 16, (unsigned long long)sink);
		}
		if (next == cap) {
			break;
		}
		cap = next;
	}
	mhi_pcie_msi_init(sink);
}

/* the device's context arrays (mhi_init_dev_ctxt; UniXNU programContexts): 128 channels off, two event rings, the
 * command ring, and the registers that point at them */
#define CTX                     44u
#define CHANNELS                128u
#define EVENT_RINGS             4u     /* cnss2 cnss_mhi_events: four event rings, 32/256/32/256 elements with
                                       * IRQ 1/2/1/2; with two miro's firmware asserted on the first START_CHAN,
                                       * its host-notification ring (2) having no context (2026-12-09) */
#define ELEMENT                 16u
#define CMD_ELEMENTS            128u  /* Linux mhi internal.h CMD_EL_PER_RING */
static const uint32_t ev_len[EVENT_RINGS] = { 32 * ELEMENT, 256 * ELEMENT, 32 * ELEMENT, 256 * ELEMENT };
static const uint32_t ev_msi[EVENT_RINGS] = { 1, 2, 1, 2 };
static uint8_t *ctx_va;
static uint64_t ctx_pa, ev_pa[EVENT_RINGS], cmd_pa;

/*
 * The QCOM MHI extensions (android_kernel_qcom_sm8650 drivers/bus/mhi/host/misc.c,
 * mhi_misc_init_mmio): dynamic bandwidth scaling and host notification are advertised through the
 * MHI capability list - the first capability's offset in the MISC register (0x24), each entry's
 * id in bits 31:24 and its next offset in bits 23:12. The Android host answers the BW scale on
 * event ring 2 and the host notification on doorbell 124; miro's firmware asserted on the first
 * START_CHAN with neither advertised (2026-12-09).
 */
#define MISC_OFFSET             0x24u
#define MHI_BW_SCALE_SETUP(er)  (((126u << 25) & 0xfe000000u) | (1u << 24) | (((er) << 19) & 0x00f80000u))
#define MHI_HOST_NOTIFY_SETUP   ((1u << 31) | 124u)

static void
misc_init_mmio(void)
{
	uint32_t cap = rd(bar + MISC_OFFSET);

	printf("pcie: mhi: capability list at %#x (%#x)\n", MISC_OFFSET, cap);
	for (unsigned guard = 0; cap != 0 && cap < 0x1000 && guard < 32; guard++) {
		uint32_t word = rd(bar + cap);
		uint32_t id = word >> 24;
		uint32_t next = (word & 0x00fff000u) >> 12;

		printf("pcie: mhi: capability %u at %#x, next %#x (word %#x)\n", id, cap, next, word);
		if (id == 3) {
			wr(bar + cap + 4, MHI_BW_SCALE_SETUP(2));
			printf("pcie: mhi: bandwidth scaling advertised on event ring 2\n");
		} else if (id == 6) {
			wr(bar + cap + 4, MHI_HOST_NOTIFY_SETUP);
			printf("pcie: mhi: host notification advertised on doorbell 124\n");
		}
		cap = next;
	}
}

static void
contexts(uint64_t pa)
{
	uint32_t ev_off = CHANNELS * CTX, cmd_off = ev_off + EVENT_RINGS * CTX, cur = (cmd_off + CTX + 4095) & ~4095u;
	uint64_t ev_base[EVENT_RINGS], cmd_base, v64;
	uint32_t erdb, v32;

#define W32(at, v) do { v32 = (v); memcpy(ctx_va + (at), &v32, 4); } while (0)
#define W64(at, v) do { v64 = (v); memcpy(ctx_va + (at), &v64, 8); } while (0)
	for (uint32_t i = 0; i < EVENT_RINGS; i++) {
		uint32_t at = ev_off + i * CTX;

		ev_base[i] = ev_pa[i] = pa + cur;
		W32(at, 0);                                 /* no interrupt moderation, as cnss2 configures */
		W32(at + 4, 1);                             /* a valid event ring */
		W32(at + 8, ev_msi[i]);                     /* its MSI vector (cnss2: irq 1, 2, 1, 2) */
		W64(at + 12, ev_base[i]);
		W64(at + 20, ev_len[i]);
		W64(at + 28, ev_base[i]);
		W64(at + 36, ev_base[i] + ev_len[i] - ELEMENT);
		cur += ev_len[i];
	}
	cmd_base = cmd_pa = pa + cur;
	W64(cmd_off + 12, cmd_base);
	W64(cmd_off + 20, CMD_ELEMENTS * ELEMENT);
	W64(cmd_off + 28, cmd_base);
	W64(cmd_off + 36, cmd_base);
#undef W32
#undef W64
	__builtin_arm_dsb(0xf);
	wr(bar + 0x58, (uint32_t)pa);                   /* channel, event and command context arrays */
	wr(bar + 0x5c, (uint32_t)(pa >> 32));
	wr(bar + 0x60, (uint32_t)(pa + ev_off));
	wr(bar + 0x64, (uint32_t)((pa + ev_off) >> 32));
	wr(bar + 0x68, (uint32_t)(pa + cmd_off));
	wr(bar + 0x6c, (uint32_t)((pa + cmd_off) >> 32));
	wr(bar + 0x80, 0);                              /* control and data address ranges: all of 32 bits */
	wr(bar + 0x84, 0);
	wr(bar + 0x88, UINT32_MAX);
	wr(bar + 0x8c, 0);
	wr(bar + 0x98, 0);
	wr(bar + 0x9c, 0);
	wr(bar + 0xa0, UINT32_MAX);
	wr(bar + 0xa4, 0);
	wr(bar + 0x10, (rd(bar + 0x10) & ~0xffff0000u) | EVENT_RINGS << 16);
	erdb = rd(bar + 0x20);
	for (uint32_t i = 0; erdb + 8 * EVENT_RINGS <= BAR_MAP && i < EVENT_RINGS; i++) {
		wr(bar + erdb + 8 * i, (uint32_t)(ev_base[i] + ev_len[i] - ELEMENT));
		wr(bar + erdb + 8 * i + 4, (uint32_t)((ev_base[i] + ev_len[i] - ELEMENT) >> 32));
	}
	misc_init_mmio();
}

/* the host's half of the event rings: what the device posted is taken, the ring given back (UniXNU eventAck) */
static unsigned
events_ack(void)
{
	static uint64_t acked[EVENT_RINGS];
	uint32_t erdb = rd(bar + 0x20);
	unsigned moved = 0;

	for (unsigned r = 0; r < EVENT_RINGS; r++) {
		uint8_t *c = ctx_va + CHANNELS * CTX + r * CTX;
		uint64_t base, len, rp, wp;

		memcpy(&base, c + 12, 8);
		memcpy(&len, c + 20, 8);
		memcpy(&rp, c + 28, 8);
		if (rp == acked[r] || rp < base || rp >= base + len) {
			continue;
		}
		acked[r] = rp;
		wp = rp == base ? base + len - ELEMENT : rp - ELEMENT;
		memcpy(c + 36, &wp, 8);
		__builtin_arm_dsb(0xf);
		wr(bar + erdb + 8 * r, (uint32_t)wp);
		wr(bar + erdb + 8 * r + 4, (uint32_t)(wp >> 32));
		moved++;
	}
	return moved;
}

static uint32_t
mhi_read(void *c __unused, uint32_t reg)
{
	return rd(bar + reg);
}

static void
mhi_write(void *c __unused, uint32_t reg, uint32_t value)
{
	wr(bar + reg, value);
}

/* ---- the run ------------------------------------------------------------------------------------------------ */

#define SEGMENT                 (512u << 10)        /* ath12k WCN7850: sbl_size and seg_len, 512 KiB */
#define MAX_SEGMENTS            32u
#define PHASE_LIMIT_MS          90000u  /* miro's firmware boot: a phase may need longer than the K90's */
#define RUN_LIMIT_MS            60000u

static const char *const phases[] = { "idle", "resetting", "loading the boot loader", "waiting for READY", "contexts",
	                              "waiting for the boot loader", "loading the image", "waiting for mission mode",
	                              "done", "failed" };

/* miro 2026-12-09: linux-firmware's WCN7850 amss.bin is ONE ELF, not the
 * SBL + AMSS pair the Android GNG image is.  Linux drivers/bus/mhi/host/boot.c
 * sends such an image whole through BHI (size = firmware->size, no sbl_size
 * split, no BHIe vector table).  Give the PBL one contiguous DMA buffer and
 * let it parse the ELF itself.  Default off; pcie_mhi_whole=1 selects it. */
static bool
mhi_load_whole_image(const uint8_t *image, uint32_t bytes, uint64_t *out_pa)
{
	uint64_t pa = 0;
	void *va;

	if (image == NULL || bytes == 0 || bytes > MAX_SEGMENTS * SEGMENT) {
		printf("pcie: step 7: whole BHI: no image or %u bytes out of range\n", bytes);
		return false;
	}
	va = dma_alloc_step7(bytes, &pa);
	if (va == NULL) {
		printf("pcie: step 7: whole BHI: no contiguous DMA buffer for %u bytes\n", bytes);
		return false;
	}
	memcpy(va, image, bytes);
	__builtin_arm_dsb(0xf);
	*out_pa = pa;
	printf("pcie: step 7: whole BHI image %u bytes at %#llx, one contiguous buffer, no SBL split\n",
	    bytes, pa);
	return true;
}

/* the card's DMA memory and image, laid out; false (said why) when something is missing */
static bool
stage_image(uint64_t *seg_pa, uint32_t *size, uint32_t *segments)
{
	static const char *const names[] = { NULL, "amss.bin", "amss20.bin", "lfw-amss.bin" };
	uint64_t soc_version, disk_size = 0;
	uint32_t which = 0;
	const uint8_t *image;
	int disk = 0;

	if (!dma_open()) {
		return false;
	}
	soc_version = card_rd(TCSR_SOC_HW_VERSION);
	(void)PE_parse_boot_argn("pcie_fw", &which, sizeof(which));
	if (which == 0 || which >= sizeof(names) / sizeof(names[0])) {
		which = ((soc_version >> 8) & 0xf) == 2 ? 2 : 1;
	}
	image = annibale_image_file("fw", names[which], &disk_size, &disk);
	printf("pcie: step 7: SoC version %#llx (major %llu minor %llu): %s, %llu bytes from md%d\n", soc_version,
	    (soc_version >> 8) & 0xf, (soc_version >> 4) & 0xf, names[which], disk_size, disk);
	if (image == NULL || disk_size == 0 || disk_size > MAX_SEGMENTS * SEGMENT) {
		printf("pcie: step 7: no image in fw/ of the RAM disk (package.py WIFI_FW=1)\n");
		return false;
	}
	*size = (uint32_t)disk_size;
	/* miro 2026-12-09: pcie_mhi_whole=1 hands the whole image to BHI in one buffer. */
	{
		uint32_t whole = 0;

		(void)PE_parse_boot_argn("pcie_mhi_whole", &whole, sizeof(whole));
		if (whole == 1) {
			uint64_t pa = 0;

			if (!mhi_load_whole_image(image, *size, &pa)) {
				return false;
			}
			seg_pa[0] = pa;
			*segments = 1;
			return true;
		}
	}
	*segments = (*size + SEGMENT - 1) / SEGMENT;
	for (uint32_t i = 0; i < *segments; i++) {
		uint8_t *seg = dma_alloc_step7(SEGMENT, &seg_pa[i]);

		if (seg == NULL) {
			printf("pcie: step 7: no DMA memory for segment %u\n", i);
			return false;
		}
		memcpy(seg, image + i * SEGMENT, MIN(SEGMENT, *size - i * SEGMENT));
	}
	return true;
}

/*
 * pcie_rddm=1: room for the card's RAM dump. A card that faults goes to execution environment 3 (RDDM)
 * and writes its memory into the buffers of the BHIe receive vector the host left it (Linux
 * drivers/bus/mhi/host/boot.c, mhi_rddm_prepare and mhi_download_rddm_image); 0x780000 bytes is the
 * vendor device tree's qcom,wlan-ramdump-dynamic. The loader stages only the kernel's own window, so the
 * dump is copied into a contiguous block of it, and run-auto.py saves the block a "fetch:" line names
 * before it resets the phone.
 */
#define BHIE_RXVECADDR_LOW      0x60
#define BHIE_RXVECADDR_HIGH     0x64
#define BHIE_RXVECSIZE          0x68
#define BHIE_RXVECDB            0x70
#define BHIE_RXVECSTATUS        0x78
#define RDDM_SIZE               0x780000u

static struct {
	uint32_t bhie, seq, entries;
	uint64_t pa, table_pa;
	uint8_t *va;
} rddm;

static void
rddm_arm(uint32_t seq)
{
	rddm.seq = seq;
	wr(bar + rddm.bhie + BHIE_RXVECADDR_HIGH, (uint32_t)(rddm.table_pa >> 32));
	wr(bar + rddm.bhie + BHIE_RXVECADDR_LOW, (uint32_t)rddm.table_pa);
	wr(bar + rddm.bhie + BHIE_RXVECSIZE, rddm.entries * (uint32_t)sizeof(MhiBhieEntry));
	wr(bar + rddm.bhie + BHIE_RXVECDB, seq & MHI_SEQ_MASK);
}

static void
rddm_prepare(uint32_t bhie)
{
	uint64_t seg_pa[RDDM_SIZE / SEGMENT];
	MhiBhieEntry *table;
	uint32_t on = 0;

	if (!PE_parse_boot_argn("pcie_rddm", &on, sizeof(on)) || on == 0) {
		return;
	}
	rddm.va = dma_alloc_step7(RDDM_SIZE, &rddm.pa);
	table = dma_alloc_step7(4096, &rddm.table_pa);
	if (rddm.va == NULL || table == NULL) {
		printf("pcie: rddm: no DMA memory for the card's RAM dump\n");
		rddm.va = NULL;
		return;
	}
	for (uint32_t i = 0; i < RDDM_SIZE / SEGMENT; i++) {
		seg_pa[i] = rddm.pa + (uint64_t)i * SEGMENT;
	}
	rddm.entries = mhi_bhie_table(table, 4096 / sizeof(MhiBhieEntry), seg_pa, RDDM_SIZE, SEGMENT);
	rddm.bhie = bhie;
	__builtin_arm_dsb(0xf);
	rddm_arm(0x2dd3);
	printf("pcie: rddm: %u bytes at %#llx in %u segments, table %#llx, left with the card\n", RDDM_SIZE, rddm.pa,
	    rddm.entries, rddm.table_pa);
}

/* pcie_noc_dump=1: at SYS_ERR, before the card's RAM dump is copied, read the bus-level
 * fault registers (2026-12-09). The apps SMMU's global fault state and the endpoint's
 * context bank are CPU-side MMIO and safe to read; a non-zero GFSR / CB FSR with FAR
 * names the address the endpoint tried to reach. All clean means the fault was inside
 * the WCN, not a missing host mapping. The WCN reads go through the existing BAR0
 * window and can be turned off with pcie_noc_wcn=0. Nothing here writes to the card
 * except the window selector, which the boot path already does. */
static void
noc_fault_dump(void)
{
	uint32_t on = 0, wcn = 1;
	unsigned printed = 0, i;

	if (!PE_parse_boot_argn("pcie_noc_dump", &on, sizeof(on)) || on == 0) {
		return;
	}
	(void)PE_parse_boot_argn("pcie_noc_wcn", &wcn, sizeof(wcn));
	if (smmu == 0) {
		printf("pcie: noc: no apps SMMU mapping to read\n");
		return;
	}
	printf("pcie: noc: apps SMMU SCR0 %#x SCR1 %#x CR0 %#x GFSR %#x GFSYNR0 %#x GFSYNR1 %#x GFSYNR2 %#x\n",
	    rd(smmu), rd(smmu + 4), rd(smmu + 8), rd(smmu + 0x48), rd(smmu + 0x4c),
	    rd(smmu + 0x50), rd(smmu + 0x54));
	printf("pcie: noc: bank %u SCTLR %#x FSR %#x FAR %#x%08x FSYNR0 %#x FSYNR1 %#x\n",
	    smmu_bank, rd(smmu + smmu_cb), rd(smmu + smmu_cb + 0x58),
	    rd(smmu + smmu_cb + 0x64), rd(smmu + smmu_cb + 0x60),
	    rd(smmu + smmu_cb + 0x68), rd(smmu + smmu_cb + 0x6c));
	printf("pcie: noc: bank %u CBAR %#x CBA2R %#x TTBR0 %#x%08x TCR %#x TCR2 %#x MAIR0 %#x\n",
	    smmu_bank, rd(smmu + SMMU_CBAR(smmu_bank)), rd(smmu + SMMU_CBA2R(smmu_bank)),
	    rd(smmu + smmu_cb + 0x24), rd(smmu + smmu_cb + 0x20), rd(smmu + smmu_cb + 0x30),
	    rd(smmu + smmu_cb + 0x10), rd(smmu + smmu_cb + 0x38));
	if (wcn_s1.armed) {
		uint32_t off = (wcn_s1.pages + wcn_s1.cb) * 0x1000u;

		printf("pcie: noc: iova bank %u SCTLR %#x FSR %#x FAR %#x%08x TTBR0 %#x%08x CBAR %#x CBA2R %#x\n",
		    wcn_s1.cb, rd(smmu + off), rd(smmu + off + 0x58u), rd(smmu + off + 0x64u), rd(smmu + off + 0x60u),
		    rd(smmu + off + 0x24u), rd(smmu + off + 0x20u), rd(smmu + SMMU_CBAR(wcn_s1.cb)),
		    rd(smmu + SMMU_CBA2R(wcn_s1.cb)));
	}
	for (i = 0; i < smmu_streams && printed < 16; i++) {
		uint32_t s = rd(smmu + SMMU_SMR(i));

		if ((s & SMR_VALID) && (s & 0x7fff) >= 0x1400 && (s & 0x7fff) < 0x1800) {
			printf("pcie: noc: match %u SMR %#x S2CR %#x\n", i, s, rd(smmu + SMMU_S2CR(i)));
			printed++;
		}
	}
	if (bar == 0) {
		return;
	}
	printf("pcie: noc: MHI status %#x ctrl %#x BHI off %#x\n",
	    rd(bar + 0x48), rd(bar + 0x38), rd(bar + 0x28));
	if (wcn == 0) {
		return;
	}
	/* UMAC NoC error-logger candidates. QCOM's ERL block holds ERRLOG0..3 as
	 * LOW/HIGH pairs; whichever of these answers with a non-zero, non-ones set
	 * is the block to read in full on the next round. */
	static const uint32_t erl[] = {
		0x00a00000, 0x00a00080, 0x00a00100, 0x00a01000, 0x00a07000,
		0x00a08000, 0x00a09000, 0x00a0a000, 0x00a0b000, 0x00a0c000,
		0x00a0f000, 0x00a44000, 0x01b80000, 0x01b81000,
	};
	for (uint32_t i = 0; i < sizeof(erl) / sizeof(erl[0]); i++) {
		uint32_t a = erl[i], v[8];

		for (uint32_t k = 0; k < 8; k++) {
			v[k] = card_rd(a + 4 * k);
		}
		printf("pcie: noc: wcn %#08x: %#x %#x %#x %#x %#x %#x %#x %#x\n", a,
		    v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7]);
	}
}

/* at SYS_ERR, from step 8's thread: the dump awaited (armed once more if the card ignores the first), then kept */
/* iter389: read-only keyword scan of the RDDM buffer for the fatal reason / assert strings. */
static bool
rddm_string_hit(const char *s, uint32_t len)
{
	static const char *const keys[] = { "assert", "Asserted", "fatal", "FATAL", "PCSS", "cmnos", "Exception", "crash", "WLAN" };
	for (unsigned k = 0; k < sizeof(keys) / sizeof(keys[0]); k++) {
		uint32_t kl = (uint32_t)strlen(keys[k]);
		for (uint32_t i = 0; i + kl <= len; i++) {
			uint32_t j = 0;
			while (j < kl && s[i + j] == keys[k][j]) j++;
			if (j == kl) return true;
		}
	}
	return false;
}

static void
rddm_collect(void)
{
	uint32_t status = 0, used = RDDM_SIZE;
	vm_offset_t copy = 0;

	noc_fault_dump();	/* pcie_noc_dump=1: fault registers before the dump */

	if (rddm.va == NULL) {
		return;
	}
	/*
	 * pcie_rddm=3: the card's BHIe receive-vector status reads while it dumps are what took the host
	 * down in the earlier tries (2026-12-09); give it half a second and show what landed without
	 * touching the card.
	 */
	int quiet = 0;

	(void)PE_parse_boot_argn("pcie_rddm", &quiet, sizeof(quiet));
	if (quiet == 3) {
		ms(500);
		used = RDDM_SIZE;
		while (used > 0 && rddm.va[used - 1] == 0) {
			used--;
		}
		printf("pcie: rddm: quiet mode, %u bytes up to the last one not 0, the head follows\n", used);
		for (uint32_t at = 0; at < 0x600 && at < used; at += 16) {
			const uint8_t *b = rddm.va + at;

			printf("pcie: rddm: %04x: %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x\n", at, b[0],
			    b[1], b[2], b[3], b[4], b[5], b[6], b[7], b[8], b[9], b[10], b[11], b[12], b[13], b[14], b[15]);
		}
		return;
	}
	/*
	 * pcie_rddm=4: the quiet wait of =3 (no reads of the card's BHIe receive-vector status, which
	 * took the host down in the earlier tries) with the copy of =1, but in pieces: one contiguous
	 * block of the whole dump was seen to take the host down as well, so the dump is copied in
	 * pcie_rddm_chunk= pieces (1 MB by default), each with its own "fetch:" line. Every piece is
	 * kept allocated, the loader reads them one after the other once the kernel has gone quiet.
	 * pcie_rddm_from= / pcie_rddm_len= take a window of the dump instead of all of it.
	 */
	/*
	 * pcie_rddm=5: the memory respond_memory() handed the firmware, not the RDDM buffer. The card's
	 * trace sinks etr_ddr and etr_sram are not in the RDDM directory, so the RDDM never carries
	 * them; if the QDSS trace reached DDR at all it reached one of these segments. Copied in
	 * pcie_rddm_chunk= pieces like =4, with the offset running on across the segments so the host
	 * assembles them one after another.
	 */
	if (quiet == 5) {
		struct mhi_fw_segment segs[MHI_FW_SEGS];
		unsigned count = mhi_pcie_fw_segments(segs, MHI_FW_SEGS);
		uint32_t chunk = 0x100000u, base = 0;
		unsigned n = 0;
		vm_offset_t pieces[16];

		(void)PE_parse_boot_argn("pcie_rddm_chunk", &chunk, sizeof(chunk));
		if (chunk == 0) {
			chunk = 0x100000u;
		}
		ms(500);
		/* the RDDM buffer first, exactly as =4 does, then the firmware's own segments after it */
		used = RDDM_SIZE;
		while (used > 0 && rddm.va[used - 1] == 0) {
			used--;
		}
		printf("pcie: rddm: RDDM and firmware memory mode: RDDM %#x bytes, %u segments\n", used, count);
		{
			uint32_t done;

			for (done = 0; done < used && n < sizeof(pieces) / sizeof(pieces[0]); n++) {
				uint32_t take = used - done;

				if (take > chunk) {
					take = chunk;
				}
				if (kmem_alloc_contig(kernel_map, &pieces[n], round_page(take), PAGE_MASK, 0, 0,
				    KMA_KOBJECT | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
					printf("pcie: rddm: no contiguous memory for piece %u at %#x\n", n, base + done);
					break;
				}
				memcpy((void *)pieces[n], rddm.va + done, take);
				printf("pcie: rddm: piece %u at %#x, %u bytes; fetch: rddm %#llx %#x\n", n, base + done, take,
				    kvtophys(pieces[n]), take);
				done += take;
			}
			base += used;
		}
		for (unsigned s = 0; s < count && n < sizeof(pieces) / sizeof(pieces[0]); s++) {
			uint32_t size = segs[s].size, done;

			printf("pcie: rddm: segment %u: type %u, %u bytes at %#llx (va %#lx)\n", s, segs[s].type,
			    size, segs[s].pa, (unsigned long)segs[s].va);
			if (segs[s].va == 0 || size == 0) {
				base += size;
				continue;
			}
			for (done = 0; done < size && n < sizeof(pieces) / sizeof(pieces[0]); n++) {
				uint32_t take = size - done;

				if (take > chunk) {
					take = chunk;
				}
				if (kmem_alloc_contig(kernel_map, &pieces[n], round_page(take), PAGE_MASK, 0, 0,
				    KMA_KOBJECT | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
					printf("pcie: rddm: no contiguous memory for piece %u at %#x\n", n, base + done);
					break;
				}
				memcpy((void *)pieces[n], (const void *)(segs[s].va + done), take);
				printf("pcie: rddm: piece %u at %#x, %u bytes; fetch: rddm %#llx %#x\n", n, base + done, take,
				    kvtophys(pieces[n]), take);
				done += take;
			}
			base += size;
		}
		printf("pcie: rddm: RDDM and firmware memory copied in %u pieces\n", n);
		return;
	}
	if (quiet == 4) {
		uint32_t chunk = 0x100000u;
		uint32_t from = 0, len = 0;
		uint32_t done, end;
		unsigned n = 0;
		vm_offset_t pieces[16];

		(void)PE_parse_boot_argn("pcie_rddm_chunk", &chunk, sizeof(chunk));
		(void)PE_parse_boot_argn("pcie_rddm_from", &from, sizeof(from));
		(void)PE_parse_boot_argn("pcie_rddm_len", &len, sizeof(len));
		if (chunk == 0) {
			chunk = 0x100000u;
		}
		ms(500);
		used = RDDM_SIZE;
		while (used > 0 && rddm.va[used - 1] == 0) {
			used--;
		}
		if (used == 0) {
			printf("pcie: rddm: quiet mode, nothing in the dump\n");
			return;
		}
		{
			uint32_t scan = 0;

			(void)PE_parse_boot_argn("pcie_rddm_scan", &scan, sizeof(scan));
			if (scan != 0) {
				uint32_t at, start = 0;

				printf("pcie: rddm: scan of %u bytes:\n", used);
				for (at = 0x308; at < 0x358 && at < used; at += 16) {
					const uint8_t *b = rddm.va + at;

					printf("pcie: rddm: q6sfr %04x: %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x\n",
					    at, b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7], b[8], b[9], b[10], b[11], b[12],
					    b[13], b[14], b[15]);
				}
				for (at = 0; at <= used; at++) {
					uint8_t c = at < used ? rddm.va[at] : 0;

					if (c >= 0x20 && c < 0x7f) {
						if (start == 0) start = at + 1;
					} else if (start != 0) {
						uint32_t s0 = start - 1, len = at - s0;

						if (len >= 8 && len <= 160 && rddm_string_hit((const char *)(rddm.va + s0), len))
							printf("pcie: rddm: str @%#x: %.*s\n", s0, (int)len, (const char *)(rddm.va + s0));
						start = 0;
					}
				}
				printf("pcie: rddm: stack candidate @0x4fed8:\n");
				for (at = 0x4fed8; at + 8 <= used && at < 0x50038; at += 16) {
					uint64_t a = 0, b = 0;

					memcpy(&a, rddm.va + at, 8);
					if (at + 16 <= used) memcpy(&b, rddm.va + at + 8, 8);
					printf("pcie: rddm: frame %#x: %#llx %#llx\n", at, (unsigned long long)a, (unsigned long long)b);
				}
			}
		}
		if (from >= used) {
			printf("pcie: rddm: pcie_rddm_from %#x is past the %u bytes dumped\n", from, used);
			return;
		}
		end = used;
		if (len != 0 && len < used - from) {
			end = from + len;
		}
		printf("pcie: rddm: quiet mode, %u bytes up to the last one not 0, copying %#x..%#x in %#x pieces\n",
		    used, from, end, chunk);
		for (done = from; done < end && n < sizeof(pieces) / sizeof(pieces[0]); n++) {
			uint32_t take = end - done;

			if (take > chunk) {
				take = chunk;
			}
			if (kmem_alloc_contig(kernel_map, &pieces[n], round_page(take), PAGE_MASK, 0, 0,
			    KMA_KOBJECT | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
				printf("pcie: rddm: no contiguous memory for piece %u at %#x\n", n, done);
				break;
			}
			memcpy((void *)pieces[n], rddm.va + done, take);
			printf("pcie: rddm: piece %u at %#x, %u bytes; fetch: rddm %#llx %#x\n", n, done, take,
			    kvtophys(pieces[n]), take);
			done += take;
		}
		printf("pcie: rddm: %#x..%#x copied in %u pieces\n", from, done, n);
		return;
	}
	for (unsigned attempt = 0; attempt < 2 && status >> 30 != MHI_XFER_SUCCESS; attempt++) {
		if (attempt == 1) {
			printf("pcie: rddm: nothing after 2 s (receive status %#x); the vector armed again\n", status);
			rddm_arm(rddm.seq + 1);
		}
		for (unsigned i = 0; i < (attempt == 0 ? 400u : 600u); i++) {
			status = rd(bar + rddm.bhie + BHIE_RXVECSTATUS);
			if (status >> 30 != 0) {
				break;
			}
			ms(5);
		}
	}
	while (used > 0 && rddm.va[used - 1] == 0) {
		used--;
	}
	printf("pcie: rddm: receive status %#x (sequence %#x), %u bytes up to the last one not 0\n", status, rddm.seq, used);
	for (uint32_t at = 0; at < 64 && at < used; at += 16) {
		const uint8_t *b = rddm.va + at;

		printf("pcie: rddm: %04x: %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x\n", at, b[0], b[1], b[2],
		    b[3], b[4], b[5], b[6], b[7], b[8], b[9], b[10], b[11], b[12], b[13], b[14], b[15]);
	}
	if (used == 0) {
		return;
	}
	/*
	 * pcie_rddm=2: the head of the dump only. The 7.8 MB contiguous copy below was seen to take the
	 * host down (2026-12-09), and the fault reason is in the dump's first bytes anyway.
	 */
	int head_only = 0;

	(void)PE_parse_boot_argn("pcie_rddm", &head_only, sizeof(head_only));
	if (head_only == 2) {
		/* 0x600: the directory is 0x208 + 8 * 0x40, and the Q6-SFR fault reason is its first datum */
		for (uint32_t at = 0; at < 0x600 && at < used; at += 16) {
			const uint8_t *b = rddm.va + at;

			printf("pcie: rddm: %04x: %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x\n", at, b[0],
			    b[1], b[2], b[3], b[4], b[5], b[6], b[7], b[8], b[9], b[10], b[11], b[12], b[13], b[14], b[15]);
		}
		return;
	}
	if (kmem_alloc_contig(kernel_map, &copy, round_page(used), PAGE_MASK, 0, 0, KMA_KOBJECT | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		printf("pcie: rddm: no contiguous memory for a copy the loader can stage\n");
		return;
	}
	memcpy((void *)copy, rddm.va, used);
	printf("pcie: rddm: copied for the host; fetch: rddm %#llx %#x\n", kvtophys(copy), used);
}

/* iter380: read MHI status and BHI ERRDBG registers for the observation window (bar mapped in mhi_pcie_firmware). */
void
lx_os_mhi_diag(void)
{
	uint32_t status, bhi, bhie;

	if (bar == 0) {
		printf("lx: obs: mhi diag: BAR0 is not mapped\n");
		return;
	}
	status = rd(bar + 0x48);
	bhi = rd(bar + 0x28);
	bhie = rd(bar + 0x2c);
	if (bhi >= 0x100 && (bhi & 3) == 0 && bhi <= 0x1000 - 0x40) {
		printf("lx: obs: mhi status %#x ee %u; BHI %#x EXECENV %u STATUS %#x ERRCODE %#x ERRDBG1 %#x ERRDBG2 %#x ERRDBG3 %#x\n",
		    status, (status >> 8) & 0xff, bhi, rd(bar + bhi + 0x28), rd(bar + bhi + 0x2c),
		    rd(bar + bhi + 0x30), rd(bar + bhi + 0x34), rd(bar + bhi + 0x38), rd(bar + bhi + 0x3c));
	} else {
		printf("lx: obs: mhi status %#x ee %u; BHI %#x BHIe %#x (unusable)\n",
		    status, (status >> 8) & 0xff, bhi, bhie);
	}
}

/* Peach native driver (pk.c) platform preparation: power/PCIe/SMMU/DMA only; no kernel MHI, QRTR or CBC. */
bool
mhi_pcie_pk_prepare(const struct mhi_pcie_card *card)
{
	bool streams_ready = false;

	if (card == NULL || card->bar0 == 0) {
		printf("pcie: pk: no BAR0 for the Peach platform\n");
		return false;
	}
	conf = card->conf;
	dbi_win = card->dm_core;
	bar = bar != 0 ? bar : ml_io_map(card->bar0, BAR_MAP);
	window = UINT32_MAX;
	if (bar == 0) {
		printf("pcie: pk: BAR0 mapping failed\n");
		return false;
	}
	printf("pcie: pk: platform prepare (Peach core; no kernel MHI/QRTR/CBC)\n");
	sid_table(card->parf);
	if (smmu_open()) {
		annibale_apps_smmu_lock();
		streams_ready = smmu_pass(0x1400) && smmu_pass(0x1401);
		annibale_apps_smmu_unlock();
	}
	if (!streams_ready) {
		printf("pcie: pk: the card's streams cannot be passed through\n");
		return false;
	}
	if (wcn_iova_wanted()) {
		annibale_apps_smmu_lock();
		bool s1_ready = wcn_smmu_s1_arm();
		annibale_apps_smmu_unlock();
		if (!s1_ready) {
			printf("pcie: pk: SMMU stage-1 setup failed\n");
			return false;
		}
	}
	if (!dma_open()) {
		printf("pcie: pk: DMA window open failed\n");
		return false;
	}
	card_power_up();
	return true;
}

bool
mhi_pcie_firmware(const struct mhi_pcie_card *card)
{
	uint64_t seg_pa[MAX_SEGMENTS], table_pa, sink_pa, start, since;
	uint32_t size = 0, segments = 0, entries, phase, last;
	unsigned acks = 0;
	MhiBhieEntry *table;
	MhiBoot boot;
	MhiIo io = { mhi_read, mhi_write, NULL, BAR_MAP };

	conf = card->conf;
	dbi_win = card->dm_core;
	bar = bar != 0 ? bar : card->bar0 != 0 ? ml_io_map(card->bar0, BAR_MAP) : 0;
	window = UINT32_MAX;                            /* (the driver moves it too, pcie=10) */
	if (bar == 0) {
		printf("pcie: step 7: no BAR0 to map\n");
		return false;
	}
	window_choose();
	/*
	 * The Android MHI arms the RDDM receive vector at probe (mhi_rddm_prepare before power-up,
	 * mhi_110e log 6.178); arming it after mission mode took the host down here (2026-12-09).
	 */
	rddm_prepare(card->bar0 != 0 ? (uint32_t)(bar == 0 ? 0 : rd(bar + 0x2c)) : 0);
	if (!stage_image(seg_pa, &size, &segments)) {
		return false;
	}
	table = dma_alloc(4096, &table_pa);
	ctx_va = dma_alloc(32 << 10, &ctx_pa);
	if (table == NULL || ctx_va == NULL || (mhi_pcie_sink_pa == 0 && dma_alloc(4096, &mhi_pcie_sink_pa) == NULL)) {
		return false;
	}
	sink_pa = mhi_pcie_sink_pa;
	/*
	 * The BHIe image is the AMSS part of the file, not the whole file: the SBL came in through BHI
	 * already, and the Linux MHI host loads the firmware the same way (mhi_init.c: fw_data +
	 * sbl_size, fw_sz - sbl_size). The whole file here left miro's SBL in its SBL phase for the
	 * 20 s the loop waited (2026-12-09); pcie_image=1 passes the whole file, which is what this
	 * code did first and what the K90's amss20.bin as a single image took.
	 */
	uint32_t bhie_offset = SEGMENT;
	int whole = 0;
	uint32_t whole_mode = 0;

	(void)PE_parse_boot_argn("pcie_image", &whole, sizeof(whole));
	(void)PE_parse_boot_argn("pcie_mhi_whole", &whole_mode, sizeof(whole_mode));
	if (whole == 1 || size <= SEGMENT || whole_mode == 1) {
		bhie_offset = 0;
	}
	if (whole_mode == 1) {
		entries = 0;                /* no BHIe vector table: BHI already owns the whole ELF */
		printf("pcie: step 7: whole BHI mode: BHIe table disabled, IMGSIZE = %u bytes\n", size);
	} else {
		entries = mhi_bhie_table(table, 4096 / sizeof(MhiBhieEntry), seg_pa + (bhie_offset ? 1 : 0),
		    size - bhie_offset, SEGMENT);
	}
	__builtin_arm_dsb(0xf);
	printf("pcie: step 7: image %u bytes in %u segments from %#llx; the BHIe image %u bytes from %#llx "
	    "(the SBL part %u bytes skipped), table %#llx (%u entries), contexts %#llx\n",
	    size, segments, seg_pa[0], size - bhie_offset, seg_pa[bhie_offset ? 1 : 0], bhie_offset, table_pa,
	    entries, ctx_pa);

	mhi_pcie_pause("step 7: the controller's BDF-to-SID table");
	sid_table(card->parf);
	mhi_pcie_pause("step 7: the apps SMMU's matches for streams 0x1400 and 0x1401");
	bool streams_ready = false;
	if (smmu_open()) {
		annibale_apps_smmu_lock();
		streams_ready = smmu_pass(0x1400) && smmu_pass(0x1401);
		annibale_apps_smmu_unlock();
	}
	if (!streams_ready) {
		printf("pcie: step 7: the card's streams cannot be passed through; stopped before its power-up\n");
		return false;
	}
	if (wcn_iova_wanted()) {
		mhi_pcie_pause("step 7: the apps SMMU's stage-1 translation");
		annibale_apps_smmu_lock();
		bool s1_ready = wcn_smmu_s1_arm();
		annibale_apps_smmu_unlock();
		if (!s1_ready) {
			printf("pcie: step 7: the card's stage-1 translation cannot be set up; stopped before its power-up\n");
			return false;
		}
	}
	mhi_pcie_pause("step 7: the card's power-up");
	card_power_up();
	card_link_setup(sink_pa);
	if (mhi_boot_open(&boot, &io) != 0) {
		printf("pcie: step 7: MHI registers out of shape (BHI %#x, BHIe %#x)\n", rd(bar + 0x28), rd(bar + 0x2c));
		return false;
	}
	contexts(ctx_pa);
	mhi_pcie_pause("step 7: the boot loader through BHI");
	if (whole_mode == 1) {
		mhi_boot_set_whole(&boot, 1);
	}
	phase = mhi_boot_begin(&boot, 0, seg_pa[0], whole_mode == 1 ? size : MIN(SEGMENT, size), table_pa,
	    entries * (uint32_t)sizeof(MhiBhieEntry), 0x5eed);
	printf("pcie: step 7: boot loader asked for (execution environment %u, state %u): %s\n", boot.ee, boot.state,
	    phases[phase]);
	last = phase;
	start = since = uptime_ms();
	while (phase != MhiDone && phase != MhiFailed && uptime_ms() - start < RUN_LIMIT_MS) {
		if (phase == MhiNeedContexts) {
			contexts(ctx_pa);               /* the boot loader clears the MHI registers when it starts */
			phase = mhi_boot_contexts_done(&boot);
		} else {
			phase = mhi_boot_step(&boot);
		}
		if (phase != MhiNeedContexts && phase != MhiDone && phase != MhiFailed) {
			acks += events_ack();
		}
		if (phase != last) {
			printf("pcie: step 7: %s after %llu ms (execution environment %u, state %u, status %#x)\n",
			    phases[phase], uptime_ms() - start, boot.ee, boot.state, boot.last_status);
			last = phase;
			since = uptime_ms();
		} else if (uptime_ms() - since > PHASE_LIMIT_MS) {
			phase = mhi_boot_timeout(&boot);
		} else if (phase == MhiWaitMission && (uptime_ms() - since) % 2000ull < 6ull) {
			/* a heartbeat while the SBL hands over to AMSS: where it stops says why it did not */
			printf("pcie: step 7: waiting for mission mode, %llu ms (execution environment %u, state %u, MHI status %#x, BHI status %#x)\n",
			    uptime_ms() - since, boot.ee, boot.state, rd(bar + 0x48), rd(bar + boot.bhi + 0x2c));
		}
		ms(5);
	}
	printf("pcie: step 7: the end after %llu ms: %s (error %u in %s; execution environment %u, state %u, BHI status "
	    "%#x error %#x; %u event ring moves)\n", uptime_ms() - start, phases[MIN(phase, 9u)], boot.error,
	    phases[MIN(boot.failed_phase, 9u)], mhi_boot_ee(&boot), mhi_boot_state(&boot),
	    rd(bar + boot.bhi + 0x2c), rd(bar + boot.bhi + 0x30), acks);
	return phase == MhiDone;
}

/*
 * ---- step 8 (pcie=8): channels 20 and 21, "IPCR", under QRTR ------------------------------------------------------
 *
 * QRTR runs over the MHI channel pair IPCR (ath12k mhi.c: channel 20 to the card, 21 from it, both reporting on event
 * ring 1). Their contexts are filled and each is started with a command (MHI_CMD_START_CHAN, completed on event ring
 * 0); receive buffers wait on 21. The router (annibale_qrtr.c) is attached to channel 20 and becomes the QMI helpers'
 * transport; a thread of ours then reads both event rings for as long as the phone runs, handing what arrives on 21
 * to the router: the card's HELLO is answered there, and its name service tells of the Wi-Fi firmware's service
 * (WLFW, 69). Ring elements and events after Linux drivers/bus/mhi/common.h and internal.h.
 */
#define MHI_CRDB                0x70
#define MHI_CHDB(n)             (rd(bar + 0x18) + 8 * (n))
#define MHI_ERDB(n)             (rd(bar + 0x20) + 8 * (n))
#define IPCR_UL                 20u
#define IPCR_DL                 21u
#define IPCR_ELEMENTS           64u  /* ath12k wifi7/mhi.c: the WCN7850 IPCR channels carry 64 elements; miro's
                                       * firmware went SYS_ERR at the first START_CHAN with 16 (2026-12-09) */
#define IPCR_BUFFER             0x8000u
#define PKT_TRANSFER            0x02u
#define PKT_START_CHAN          0x12u
#define EV_CMD_COMPLETION       0x21u
#define EV_TRANSFER             0x22u
#define EV_STATE_CHANGE         0x20u
#define MHI_SYS_ERR             0xffu
#define TRE_IEOT                (1u << 9)

struct ring {
	uint8_t *va;
	uint64_t pa, wp;
	uint32_t elements;
};

static LCK_GRP_DECLARE(ipcr_lock_group, "mhi-ipcr");
static LCK_MTX_DECLARE(ul_lock, &ipcr_lock_group);      /* channel 20's ring and buffers, written by any sender */
static struct ring cmd, ul, dl;
static uint64_t ev_local[EVENT_RINGS];
static bool ipcr_thread_started;     /* one reader: phase 2 brings the IPCR up a second time */
static volatile bool ipcr_paused;    /* phase 2 re-inits the context arrays under the reader */
static volatile bool ipcr_offline;   /* the handoff tears the MHI down under the QRTR senders */
bool mhi_pcie_ipcr_trace;            /* ipcr_trace=1: the event and data path, handoff 14.77 */
static uint8_t *dl_buffer[IPCR_ELEMENTS], *ul_buffer[IPCR_ELEMENTS];
static uint64_t dl_buffer_pa[IPCR_ELEMENTS], ul_buffer_pa[IPCR_ELEMENTS];
static uint8_t dl_at[IPCR_ELEMENTS];            /* which buffer each element of channel 21's ring holds */
static unsigned commands_done, ul_pending;

static void
put64(uint8_t *at, uint64_t v)
{
	memcpy(at, &v, 8);
}

static uint64_t
get64(const uint8_t *at)
{
	uint64_t v;

	memcpy(&v, at, 8);
	return v;
}
/* Observe the firmware producer without advancing ring 2 or acknowledging a request. */
static uint64_t cal_trace_start_ms;

void
mhi_pcie_trace_calibration_start(void)
{
	uint64_t start = uptime_ms();
	uint64_t rp = get64(ctx_va + (CHANNELS + 2) * CTX + 28);

	printf("CALTRACE start t=%llu ring2_host=%#llx ring2_device=%#llx\n",
	    start, ev_local[2], rp);
	__atomic_store_n(&cal_trace_start_ms, start, __ATOMIC_RELEASE);
}

static void
trace_cal_ring(void)
{
	static uint64_t generation, cursor;
	static unsigned polls;
	static bool reported;
	uint64_t start = __atomic_load_n(&cal_trace_start_ms, __ATOMIC_ACQUIRE);
	if (start == 0) {
		return;
	}
	uint64_t elapsed = uptime_ms() - start;
	if (elapsed > 10500) {
		return;
	}
	if (start != generation) {
		generation = start;
		cursor = ev_local[2];
		polls = 0;
		reported = false;
	}
	polls++;
	const uint64_t base = ev_pa[2], end = base + ev_len[2];
	uint64_t rp = get64(ctx_va + (CHANNELS + 2) * CTX + 28);
	if (cursor < base || cursor >= end || rp < base || rp >= end ||
	    (cursor - base) % ELEMENT != 0 || (rp - base) % ELEMENT != 0) {
		return;
	}
	__builtin_arm_dsb(0xf);
	while (cursor != rp) {
		const uint8_t *el = ctx_va + (cursor - ctx_pa);
		uint32_t d0, d1;
		memcpy(&d0, el + 8, 4);
		memcpy(&d1, el + 12, 4);
		printf("CALTRACE ring2 +%llu ms type=%#x d0=%#x d1=%#x\n",
		    elapsed, (d1 >> 16) & 0xff, d0, d1);
		cursor += ELEMENT;
		if (cursor == end) {
			cursor = base;
		}
	}
	if (!reported && elapsed >= 200) {
		printf("CALTRACE window +%llu ms polls=%u ring2_device=%#llx\n", elapsed, polls, rp);
		reported = true;
	}
}


static void
doorbell(uint32_t reg, uint64_t value)
{
	__builtin_arm_dsb(0xf);
	wr(bar + reg + 4, (uint32_t)(value >> 32));
	wr(bar + reg, (uint32_t)value);
}

/* one element at the ring's write pointer; the pointer moves on, in the context too */
static void
ring_put(struct ring *r, uint8_t *context_wp, uint64_t pointer, uint32_t dword0, uint32_t dword1)
{
	uint8_t *el = r->va + (r->wp - r->pa);

	put64(el, pointer);
	memcpy(el + 8, &dword0, 4);
	memcpy(el + 12, &dword1, 4);
	r->wp += ELEMENT;
	if (r->wp == r->pa + (uint64_t)r->elements * ELEMENT) {
		r->wp = r->pa;
	}
	put64(context_wp, r->wp);
}

static void
dl_queue(uint8_t buffer)
{
	if (mhi_pcie_ipcr_trace) {
		printf("IPCRDQ slot=%u bufpa=%#llx dlwp=%#llx\n", buffer, dl_buffer_pa[buffer], dl.wp);
	}
	dl_at[(dl.wp - dl.pa) / ELEMENT] = buffer;
	ring_put(&dl, ctx_va + IPCR_DL * CTX + 36, dl_buffer_pa[buffer], IPCR_BUFFER, PKT_TRANSFER << 16 | TRE_IEOT);
}

/* the router's link: one datagram onto channel 20, in the buffer of the ring element it goes into */
static int
ipcr_send(const void *data, uint32_t length)
{
	uint32_t slot;

	if (length > IPCR_BUFFER) {
		return EMSGSIZE;
	}
	if (ipcr_offline) {
		return EIO;
	}
	lck_mtx_lock(&ul_lock);
	if (ul_pending >= IPCR_ELEMENTS - 1) {
		lck_mtx_unlock(&ul_lock);
		return ENOBUFS;
	}
	slot = (uint32_t)((ul.wp - ul.pa) / ELEMENT);
	memcpy(ul_buffer[slot], data, length);
	ring_put(&ul, ctx_va + IPCR_UL * CTX + 36, ul_buffer_pa[slot], length, PKT_TRANSFER << 16 | TRE_IEOT);
	if (mhi_pcie_ipcr_trace) {
		printf("IPCRULSEND t=%llu len=%u first=%02x\n", uptime_ms(), length,
		    length != 0 ? *(const uint8_t *)data : 0);
	}
	ul_pending++;
	doorbell(MHI_CHDB(IPCR_UL), ul.wp);
	lck_mtx_unlock(&ul_lock);
	thread_wakeup((event_t)&dl);
	return 0;
}

/*
 * handoff 14.75: the firmware's bandwidth request (MHI event type 0x50, event ring 2). After the
 * mode-7 request miro posts {width 1, seq 1} (d0 0x101) and {type 0x50, speed 1} (d1 0x1500000),
 * exactly what cnss2 answers on Android (cnss_mhi_bw_scale: Setting link speed:0x1, width:0x1,
 * then pin_result 175 ms later). Android's callback calls msm_pcie_set_target_link_speed and
 * msm_pcie_set_link_bandwidth (both in the QCOM PCIe driver, not in cnss2); this port has no such
 * helper, so the link is measured and the request acknowledged only when the link already carries
 * at least the asked speed and width. The response is the 32-bit MHI_BW_SCALE_RESULT(status, seq)
 * = (status << 8) | seq written to the advertised doorbell (126): status 0 ack, 0xf nack.
 */
#define PKT_BW_REQ 0x50u
#define BW_RESPONSE_DB 126u
static struct {
	bool pending;
	uint32_t d0, d1, seq, speed, width;
} bw_req;

static void
pcie_link_state(const char *what, vm_offset_t at, uint32_t *speed, uint32_t *width)
{
	uint32_t cap = (at != 0) ? (rd(at + 0x34) & 0xfc) : 0;

	*speed = 0;
	*width = 0;
	for (unsigned hops = 0; at != 0 && cap != 0 && hops < 48; hops++) {
		uint32_t word = rd(at + cap);
		uint32_t next = (word >> 8) & 0xfc;

		if ((word & 0xff) == 0x10) {
			uint32_t lnk = rd(at + cap + 0x10);

			*speed = (lnk >> 16) & 0xf;
			*width = (lnk >> 20) & 0x3f;
			printf("pcie: bw: %s link at cap %#x: status %#06x speed %u width x%u trained %s\n", what, cap,
			    lnk >> 16, *speed, *width, (lnk & (1u << 29)) ? "yes" : "no");
			return;
		}
		cap = next;
	}
	printf("pcie: bw: %s link: no express capability (window %#lx)\n", what, (unsigned long)at);
}

static void
bw_answer(void)
{
	uint32_t ep_s, ep_w, rc_s, rc_w, ep_s2, ep_w2, rc_s2, rc_w2, status, value;

	printf("pcie: bw: request seq %u target speed %u width x%u (d0 %#x d1 %#x)\n", bw_req.seq, bw_req.speed,
	    bw_req.width, bw_req.d0, bw_req.d1);
	pcie_link_state("endpoint", conf, &ep_s, &ep_w);
	pcie_link_state("root complex", dbi_win, &rc_s, &rc_w);
	printf("PCIe_LINK_BEFORE endpoint speed %u width x%u, root complex speed %u width x%u\n", ep_s, ep_w, rc_s, rc_w);
	if (ep_s != 0 && ep_w != 0 && ep_s >= bw_req.speed && ep_w >= bw_req.width && rc_s >= bw_req.speed &&
	    rc_w >= bw_req.width) {
		status = 0;
		printf("pcie: bw: the link already carries the asked speed and width; acknowledging without a retrain\n");
	} else {
		status = 0xf;
		printf("pcie: bw: the link does not carry the asked speed/width and this port has no evidence for the "
		    "retrain registers (Android delegates to msm_pcie_set_target_link_speed/set_link_bandwidth); "
		    "nacking, no register written\n");
	}
	value = ((status & 0xf) << 8) | (bw_req.seq & 0xff);
	__builtin_arm_dsb(0xf);
	wr(bar + MHI_CHDB(BW_RESPONSE_DB), value);
	printf("BANDWIDTH_RESPONSE doorbell %u value %#x (status %u seq %u)\n", BW_RESPONSE_DB, value, status,
	    bw_req.seq & 0xff);
	pcie_link_state("endpoint", conf, &ep_s2, &ep_w2);
	pcie_link_state("root complex", dbi_win, &rc_s2, &rc_w2);
	printf("PCIe_LINK_AFTER endpoint speed %u width x%u, root complex speed %u width x%u\n", ep_s2, ep_w2, rc_s2,
	    rc_w2);
	printf("RING2_RP_AFTER host=%#llx device=%#llx\n", ev_local[2],
	    get64(ctx_va + (CHANNELS + 2) * CTX + 28));
	bw_req.pending = false;
}

static void
event(unsigned r, const uint8_t *el)
{
	uint64_t pointer = get64(el);
	uint32_t d0, d1, type, code;

	memcpy(&d0, el + 8, 4);
	memcpy(&d1, el + 12, 4);
	type = (d1 >> 16) & 0xff;
	code = d0 >> 24;
	if (mhi_pcie_ipcr_trace) {
		printf("IPCREV t=%llu ring=%u type=%#x code=%u ptr=%#llx d0=%#x d1=%#x ch=%u len=%u\n", uptime_ms(), r,
		    type, code, pointer, d0, d1, (d1 >> 24) & 0xff, d0 & 0xffff);
	}
	if (type == EV_CMD_COMPLETION) {
		commands_done += code == 1;
		printf("pcie: step 8: command at %#llx completed with code %u\n", pointer, code);
	} else if (type == EV_TRANSFER && (d1 >> 24) == IPCR_DL && pointer >= dl.pa &&
	    pointer < dl.pa + IPCR_ELEMENTS * ELEMENT) {
		uint8_t i = dl_at[(pointer - dl.pa) / ELEMENT];

		if (mhi_pcie_ipcr_trace) {
			uint32_t len = MIN(d0 & 0xffff, IPCR_BUFFER);
			uint32_t n = MIN(len, 48u);

			printf("IPCRDL len=%u slot=%u bufpa=%#llx d0=%#x d1=%#x hex=", len, i, dl_buffer_pa[i], d0, d1);
			for (uint32_t k = 0; k < n; k++) {
				printf("%02x", dl_buffer[i][k]);
			}
			printf("\n");
		}
		annibale_qrtr_input(dl_buffer[i], MIN(d0 & 0xffff, IPCR_BUFFER));
		dl_queue(i);
		doorbell(MHI_CHDB(IPCR_DL), dl.wp);
	} else if (type == EV_TRANSFER && (d1 >> 24) == IPCR_UL) {
		lck_mtx_lock(&ul_lock);
		ul_pending -= ul_pending != 0;
		lck_mtx_unlock(&ul_lock);
	} else {
		printf("pcie: step 8: at %llu ms, event ring %u: type %#x code %u pointer %#llx (%#x %#x)\n", uptime_ms(), r, type,
		    code, pointer, d0, d1);
	}
	if (type == PKT_BW_REQ) {
		if (r == 2) {
			printf("RING2_EVENT_ARRIVAL host=%#llx device=%#llx\n", ev_local[2],
			    get64(ctx_va + (CHANNELS + 2) * CTX + 28));
			printf("EVENT_TYPE %#x EVENT_D0 %#x EVENT_D1 %#x\n", type, d0, d1);
			bw_req.d0 = d0;
			bw_req.d1 = d1;
			bw_req.seq = (d0 >> 8) & 0xff;
			bw_req.width = d0 & 0xff;
			bw_req.speed = (d1 >> 24) & 0xff;
			bw_req.pending = true;
		} else {
			printf("pcie: at %llu ms, event ring %u carried a bandwidth request (d0 %#x d1 %#x); only ring 2 is handled\n",
			    uptime_ms(), r, d0, d1);
		}
	}
	if (type == EV_STATE_CHANGE && code == MHI_SYS_ERR) {
		uint32_t bhi = rd(bar + 0x28);

		/* the firmware's own account of its fault, as step 5 reads the BHI block (Linux drivers/bus/mhi: BHI_ERRCODE..) */
		printf("pcie: step 8: SYS_ERR: MHI status %#x, execution environment %u; BHI ERRCODE %#x ERRDBG1 %#x ERRDBG2 %#x "
		    "ERRDBG3 %#x\n", rd(bar + 0x48), rd(bar + bhi + 0x28), rd(bar + bhi + 0x30), rd(bar + bhi + 0x34),
		    rd(bar + bhi + 0x38), rd(bar + bhi + 0x3c));
		if (wcn_s1.armed && smmu != 0) {
			uint32_t cb = wcn_s1.cb, coff = (wcn_s1.pages + cb) * 0x1000u;
			uint32_t fsr = rd(smmu + coff + 0x58u), far_lo = rd(smmu + coff + 0x60u), far_hi = rd(smmu + coff + 0x64u);

			printf("pcie: step 8: SMMU at SYS_ERR: CB %u FSR %#x FAR %#x%08x SCTLR %#x; GFSR %#x GFSYNR0 %#x GFSYNR1 %#x; SMR4 %#x S2CR4 %#x SMR5 %#x S2CR5 %#x\n",
			    cb, fsr, far_hi, far_lo, rd(smmu + coff + 0x0), rd(smmu + 0x48), rd(smmu + 0x50), rd(smmu + 0x54),
			    rd(smmu + 0x800 + 4 * 4), rd(smmu + 0xc00 + 4 * 4), rd(smmu + 0x800 + 4 * 5), rd(smmu + 0xc00 + 4 * 5));
			printf("pcie: step 8: SMMU PTE check: 0x18000000 %#llx, 0x18001000 %#llx, 0x18d7a000 %#llx, 0x18d7c000 %#llx, 0x18d7d000 %#llx\n",
			    (unsigned long long)wcn_smmu_pte(0x18000000), (unsigned long long)wcn_smmu_pte(0x18001000),
			    (unsigned long long)wcn_smmu_pte(0x18d7a000), (unsigned long long)wcn_smmu_pte(0x18d7c000),
			    (unsigned long long)wcn_smmu_pte(0x18d7d000));
		}
		rddm_collect();
	}
}

/* what the card posted since the last look, handled, and the ring given back */
static unsigned
events(unsigned r)
{
	uint8_t *c = ctx_va + CHANNELS * CTX + r * CTX;
	uint64_t device = get64(c + 28), end = ev_pa[r] + ev_len[r];
	uint8_t *ring = ctx_va + (ev_pa[r] - ctx_pa);
	unsigned moved = 0;

	if (device < ev_pa[r] || device >= end) {
		return 0;
	}
	while (ev_local[r] != device && moved < ev_len[r] / ELEMENT) {
		event(r, ring + (ev_local[r] - ev_pa[r]));
		ev_local[r] += ELEMENT;
		if (ev_local[r] == end) {
			ev_local[r] = ev_pa[r];
		}
		moved++;
	}
	if (moved != 0) {
		uint64_t wp = ev_local[r] == ev_pa[r] ? end - ELEMENT : ev_local[r] - ELEMENT;

		put64(c + 36, wp);
		doorbell(MHI_ERDB(r), wp);
	}
	if (moved != 0 && r == 2 && bw_req.pending) {
		/* the event is recycled before the link is measured and answered, as upstream does */
		bw_answer();
	}
	return moved;
}

static bool
channel(struct ring *r, uint32_t number, uint32_t type)
{
	uint8_t *c = ctx_va + number * CTX;
	/*
	 * The Linux framework leaves the channel state DISABLED (0) - bits 7:0 of chcfg - and lets the
	 * firmware transition it to RUNNING on START_CHAN (mhi_init_dev_ctxt writes
	 * MHI_CH_STATE_DISABLED). Writing ENABLED here is what the K90's firmware took; miro's asserted
	 * on the first START_CHAN (2026-12-09).
	 */
	uint32_t chcfg = 2u << 8, erindex = 1, before = commands_done;
	uint64_t start;

	r->elements = IPCR_ELEMENTS;
	r->va = dma_alloc(IPCR_ELEMENTS * ELEMENT, &r->pa);
	if (r->va == NULL) {
		return false;
	}
	r->wp = r->pa;
	memcpy(c, &chcfg, 4);                           /* enabled, doorbell burst mode off */
	memcpy(c + 4, &type, 4);                        /* 1 to the card, 2 from it */
	memcpy(c + 8, &erindex, 4);
	put64(c + 12, r->pa);
	put64(c + 20, IPCR_ELEMENTS * ELEMENT);
	put64(c + 28, r->pa);
	put64(c + 36, r->pa);
	ring_put(&cmd, ctx_va + CHANNELS * CTX + EVENT_RINGS * CTX + 36, 0, 0, number << 24 | PKT_START_CHAN << 16);
	doorbell(MHI_CRDB, cmd.wp);
	for (start = uptime_ms(); commands_done == before && uptime_ms() - start < 2000;) {
		events(0);
		ms(5);
	}
	printf("pcie: step 8: channel %u setup: chcfg %#x type %#x erindex %#x ring %#llx wp %#llx, doorbell %#x; %s, "
	    "context state %#x\n", number, chcfg, type, erindex, r->pa, r->wp, MHI_CHDB(number),
	    commands_done != before ? "started" : "no answer", rd((vm_offset_t)c) & 0xff);
	return commands_done != before;
}

/*
 * The host's vote that keeps the card awake (Linux drivers/bus/mhi: the doorbell of channel 127, MHI_DEV_WAKE_DB):
 * ath12k holds it around every access to the card's registers past the first 4 KiB, and here it is held from mission
 * mode on, for the driver (pcie=10), which touches those registers without asking.
 */
void
mhi_pcie_wake(void)
{
	doorbell(MHI_CHDB(127), 1);
	printf("pcie: the card is asked to stay awake (the wake doorbell)\n");
}

/* the link's thread: event-driven via assert_wait on both event rings */
static void
ipcr_thread(__unused void *parameter, __unused wait_result_t result)
{
	for (;;) {
		if (ipcr_paused) {
			ms(5);
			continue;
		}
		unsigned moved = events(0) + events(1) + events(2);
		if (mhi_pcie_ipcr_trace && moved != 0) {
			printf("IPCRMOVED t=%llu moved=%u thread=%p\n", uptime_ms(), moved, (void *)current_thread());
		}
		trace_cal_ring();
		annibale_qrtr_fresh();
		uint32_t to_ms = (moved != 0) ? 2 : 10;
		assert_wait_timeout((event_t)&dl, THREAD_UNINT, to_ms, NSEC_PER_MSEC);
		thread_block(THREAD_CONTINUE_NULL);
	}
}

/* miro MHI PM monitor (2026-12-09): the Linux MHI core holds the device-wake
 * vote (wake_db 127 = 1) for as long as the device is in use and, on leaving
 * M0, re-requests M0 via MHICTRL. We can monitor that state with the same
 * registers step 8 already uses: MHISTATUS at bar+0x48, MHICTRL at bar+0x38,
 * device state in bits 15:8 (M0 2, M1 3, M2 4, M3 5, SYS_ERR 0xff). */
static void
mhi_pm_thread(__unused void *parameter, __unused wait_result_t result)
{
	uint32_t last = 0xffffffff, ticks = 0, recoveries = 0, wake = 0;

	for (;;) {
		uint32_t status = rd(bar + 0x48);
		uint32_t state = (status >> 8) & 0xff;
		uint32_t ctrl = rd(bar + 0x38);

		/* Keep the vote alive (Linux never de-asserts while dev_wake > 0). */
		if ((ticks % 50) == 0 || state != 2) {
			doorbell(MHI_CHDB(127), 1);
			wake++;
		}
		if (state != 2 && state != 0xff) {
			/* mhi_pm_m0_transition's register part: ask for M0 again. */
			wr(bar + 0x38, (ctrl & ~0xff00u) | (2u << 8));
			recoveries++;
		}
		if (state != last || (ticks % 500) == 0) {
			printf("pcie: mhi pm: t=%u ms state=%u ctrl=%#x status=%#x wake=%u recover=%u\n",
			    ticks * 2, state, ctrl, status, wake, recoveries);
			last = state;
		}
		if (state == 0xff) {
			printf("pcie: mhi pm: SYS_ERR after %u ms, %u recoveries\n",
			    ticks * 2, recoveries);
			break;
		}
		ms(2);
		ticks++;
	}
}

void
mhi_pcie_ipcr_offline_set(bool offline)
{
	ipcr_offline = offline;
	if (offline) {
		ms(20);         /* let a sender that is already inside finish */
	}
	printf("pcie: ipcr: the datagram path is %s\n", offline ? "offline" : "online");
}

void
mhi_pcie_ipcr_pause(bool pause)
{
	ipcr_paused = pause;
	if (pause) {
		ms(20);         /* let the reader leave events() before the contexts are rebuilt */
	}
	printf("pcie: ipcr: the event reader is %s\n", pause ? "paused" : "running");
}

bool
mhi_pcie_ipcr(void)
{
	thread_t thread;
	{
		uint32_t tr = 0;

		if (!mhi_pcie_ipcr_trace && PE_parse_boot_argn("wifi_driver_after_cbc", &tr, sizeof(tr)) && tr != 0) {
			mhi_pcie_ipcr_trace = true;
			printf("pcie: ipcr: trace on (handoff requested)\012");
		}
		if (!mhi_pcie_ipcr_trace && PE_parse_boot_argn("ipcr_trace", &tr, sizeof(tr)) && tr != 0) {
			mhi_pcie_ipcr_trace = true;
			annibale_qrtr_trace(true);
			printf("pcie: ipcr: trace on (ipcr_trace=1)\n");
		}
	}

	cmd.va = ctx_va + (cmd_pa - ctx_pa);
	cmd.pa = cmd_pa;
	cmd.elements = CMD_ELEMENTS;
	cmd.wp = get64(ctx_va + CHANNELS * CTX + EVENT_RINGS * CTX + 36);
	for (unsigned r = 0; r < EVENT_RINGS; r++) {
		uint64_t device = get64(ctx_va + CHANNELS * CTX + r * CTX + 28);

		ev_local[r] = device;
		put64(ctx_va + CHANNELS * CTX + r * CTX + 36, device == ev_pa[r] ? ev_pa[r] + ev_len[r] - ELEMENT :
		    device - ELEMENT);
		doorbell(MHI_ERDB(r), get64(ctx_va + CHANNELS * CTX + r * CTX + 36));
	}
	printf("pcie: step 8: MHI state %u, execution environment %u; MHI version %#x config %#x; event rings at %#llx "
	    "%#llx, command ring %#llx\n", (rd(bar + 0x48) >> 8) & 0xff, rd(bar + rd(bar + 0x28) + 0x28), rd(bar + 0x08),
	    rd(bar + 0x10), ev_local[0], ev_local[1], cmd.wp);
	if (mhi_pcie_ipcr_trace) {
		for (unsigned ch = 20; ch <= 21; ch++) {
			uint8_t *ce = ctx_va + ch * CTX;

			printf("IPCRCTX ch=%u chcfg=%#x type=%#x erindex=%#x ring=%#llx size=%#llx wp=%#llx rp=%#llx state=%u\n",
			    ch, rd((vm_offset_t)ce), rd((vm_offset_t)ce + 4), rd((vm_offset_t)ce + 8), get64(ce + 12),
			    get64(ce + 20), get64(ce + 28), get64(ce + 36), rd((vm_offset_t)ce) & 0xff);
		}
		printf("IPCRQ dlwp=%#llx disp=%u ulpending=%u evlocal0=%#llx evlocal1=%#llx evlocal2=%#llx\n", dl.wp,
		    (uint32_t)((dl.wp - dl.pa) / ELEMENT), ul_pending, ev_local[0], ev_local[1], ev_local[2]);
	}
	/*
	 * The K90's step 8 debug rounds re-requested M0 and waited for it ("MHI state 0, control 0 ->
	 * 0x200 (M0)", kernel-12377-cmd4x); their released code left it to step 7. Do it here for
	 * miro: the first START_CHAN asserted the firmware with the MHI only read, not requested
	 * (2026-12-09).
	 */
	{
		uint32_t ctrl = rd(bar + 0x38);
		uint32_t state = (rd(bar + 0x48) >> 8) & 0xff;
		uint64_t start;

		if (state != 2) {
			wr(bar + 0x38, (ctrl & ~0xff00u) | (2u << 8));
			for (start = uptime_ms(); uptime_ms() - start < 2000; ms(5)) {
				state = (rd(bar + 0x48) >> 8) & 0xff;
				if (state == 2) {
					break;
				}
			}
		}
		printf("pcie: step 8: MHI control %#x state %u after the M0 request; CRDB %#llx\n", rd(bar + 0x38),
		    (rd(bar + 0x48) >> 8) & 0xff, cmd.wp);
	}
	for (unsigned i = 0; i < IPCR_ELEMENTS; i++) {
		dl_buffer[i] = dma_alloc(IPCR_BUFFER, &dl_buffer_pa[i]);
		ul_buffer[i] = dma_alloc(IPCR_BUFFER, &ul_buffer_pa[i]);
		if (dl_buffer[i] == NULL || ul_buffer[i] == NULL) {
			printf("pcie: step 8: no DMA memory for the IPCR buffers\n");
			return false;
		}
	}
	if (!channel(&ul, IPCR_UL, 1) || !channel(&dl, IPCR_DL, 2)) {
		printf("pcie: step 8: the IPCR channels did not start\n");
		return false;
	}
	annibale_qrtr_attach(ipcr_send);
	annibale_qmi_set_transport(&annibale_qrtr);
	for (uint8_t i = 0; i < IPCR_ELEMENTS - 1; i++) {
		dl_queue(i);
	}
	doorbell(MHI_CHDB(IPCR_DL), dl.wp);
	if (!ipcr_thread_started) {
		if (kernel_thread_start(ipcr_thread, NULL, &thread) != KERN_SUCCESS) {
			return false;
		}
		ipcr_thread_started = true;
		thread_deallocate(thread);
	}



	/* miro MHI PM monitor (2026-12-09): start the state watcher for pcie=10. */
	{
		uint32_t pm = 0;
		if (PE_parse_boot_argn("pcie_mhi_pm", &pm, sizeof(pm)) && pm != 0) {
			thread_t pm_thread;
			if (kernel_thread_start(mhi_pm_thread, NULL, &pm_thread) == KERN_SUCCESS) {
				thread_deallocate(pm_thread);
				printf("pcie: mhi pm: monitor started (wake db 127, M0 tracking)\n");
			} else {
				printf("pcie: mhi pm: monitor thread failed to start\n");
			}
		}
	}
	return true;
}

/*
 * miro: the second MHI session of Android cnss2 cold-boot calibration. The cnss_pci_set_mhi_state
 * sequence POWER_OFF, DEINIT, INIT, POWER_ON is expressed here with the MHI registers this file already
 * drives: the device is reset, the contexts are programmed again, M0 is requested and awaited, then the
 * IPCR channels are started again so the firmware WLFW service can re-announce itself on QRTR.
 */
static bool
mhi_restart(void)
{
	uint64_t start, began;
	uint32_t state, ee;

	if (bar == 0) {
		return false;
	}
	began = uptime_ms();
	wr(bar + 0x38, rd(bar + 0x38) | MHI_CTRL_RESET);
	for (start = uptime_ms(); uptime_ms() - start < 1000; ms(5)) {
		if (!(rd(bar + 0x38) & MHI_CTRL_RESET)) {
			break;
		}
	}
	ms(20);
	contexts(ctx_pa);
	wr(bar + 0x38, (rd(bar + 0x38) & ~0xff00u & ~MHI_CTRL_RESET) | (2u << 8));
	state = (rd(bar + 0x48) >> 8) & 0xff;
	for (start = uptime_ms(); uptime_ms() - start < 3000; ms(5)) {
		state = (rd(bar + 0x48) >> 8) & 0xff;
		ee = rd(bar + rd(bar + 0x28) + 0x28);
		if (state == 2 && (ee == 2 || ee == 4)) {
			break;
		}
	}
	ee = rd(bar + rd(bar + 0x28) + 0x28);
	printf("pcie: mhi restart: state %u execution environment %u after %llu ms\n", state, ee, uptime_ms() - began);
	return state == 2;
}

static bool
ipcr_restart(void)
{
	cmd.va = ctx_va + (cmd_pa - ctx_pa);
	cmd.pa = cmd_pa;
	cmd.elements = CMD_ELEMENTS;
	cmd.wp = get64(ctx_va + CHANNELS * CTX + EVENT_RINGS * CTX + 36);
	for (unsigned r = 0; r < EVENT_RINGS; r++) {
		uint64_t device = get64(ctx_va + CHANNELS * CTX + r * CTX + 28);

		ev_local[r] = device;
		put64(ctx_va + CHANNELS * CTX + r * CTX + 36, device == ev_pa[r] ? ev_pa[r] + ev_len[r] - ELEMENT :
		    device - ELEMENT);
		doorbell(MHI_ERDB(r), get64(ctx_va + CHANNELS * CTX + r * CTX + 36));
	}
	if (!channel(&ul, IPCR_UL, 1) || !channel(&dl, IPCR_DL, 2)) {
		printf("pcie: mhi restart: the IPCR channels did not start again\n");
		return false;
	}
	for (uint8_t i = 0; i < IPCR_ELEMENTS - 1; i++) {
		dl_queue(i);
	}
	doorbell(MHI_CHDB(IPCR_DL), dl.wp);
	printf("pcie: mhi restart: the IPCR channels are up again (command ring %#llx)\n", cmd.wp);
	return true;
}

/* the WLFW step calls this between its two sessions (the Android cnss_pci power cycle) */
bool
mhi_pcie_mhi_restart(void)
{
	if (!mhi_restart()) {
		return false;
	}
	return ipcr_restart();
}

/* handoff 14.61: post-timeout state dump, called by the cbc calibration path when CAL_DONE does not come */
void
mhi_pcie_state_dump(void)
{
	uint32_t mhistatus, mhictrl, bhi, bhie, ee, status, on = 0;
	unsigned i;

	if (bar == 0) {
		printf("pcie: cbc dump: no BAR0\n");
		return;
	}
	mhistatus = rd(bar + 0x48);
	mhictrl = rd(bar + 0x38);
	bhi = rd(bar + 0x28);
	bhie = rd(bar + 0x2c);
	if (bhi == 0 || bhi > 0x1f0000 || (bhi & 0x3) != 0) {
		printf("pcie: cbc dump: BHI offset %#x unusable, using 0x1000\n", bhi);
		bhi = 0x1000;
	} else {
		printf("pcie: cbc dump: BHI offset %#x (read as is)\n", bhi);
	}
	if (bhie == 0 || bhie > 0x1f0000 || (bhie & 0x3) != 0) {
		printf("pcie: cbc dump: BHIe offset %#x unusable, using 0x2000\n", bhie);
		bhie = 0x2000;
	} else {
		printf("pcie: cbc dump: BHIe offset %#x (read as is)\n", bhie);
	}
	ee = rd(bar + bhi + 0x28);
	status = rd(bar + bhi + 0x2c);
	printf("pcie: cbc dump: MHI ctrl %#010x status %#010x (mhi state %u ee %u) mhiver %#x mhicfg %#x\n",
	    mhictrl, mhistatus, (mhistatus >> 8) & 0xff, mhistatus & 0xff, rd(bar + 0x08), rd(bar + 0x10));
	printf("pcie: cbc dump: BHI off %#x EXECENV %#x STATUS %#010x ERRCODE %#010x ERRDBG1 %#010x ERRDBG2 %#010x ERRDBG3 %#010x\n",
	    bhi, ee, status, rd(bar + bhi + 0x30), rd(bar + bhi + 0x34), rd(bar + bhi + 0x38), rd(bar + bhi + 0x3c));
	printf("pcie: cbc dump: BHI IMGADDR %#x:%#x IMGSIZE %#x IMGTXDB %#x INTVEC %#x; BHIe off %#x TXVECSTATUS %#010x TXVECDB %#x\n",
	    rd(bar + bhi + 0x0c), rd(bar + bhi + 0x08), rd(bar + bhi + 0x10), rd(bar + bhi + 0x18), rd(bar + bhi + 0x20),
	    bhie, rd(bar + bhie + 0x44), rd(bar + bhie + 0x3c));
	printf("pcie: cbc dump: rings CHDBOFF %#x ERDBOFF %#x CRDB %#010x ERDB %#010x\n",
	    rd(bar + 0x18), rd(bar + 0x20), rd(bar + 0x40), rd(bar + 0x44));
	if (PE_parse_boot_argn("pcie_cbc_dump_reset", &on, sizeof(on)) && on != 0) {
		printf("pcie: cbc dump: forcing MHI reset (pcie_cbc_dump_reset=1) to watch the card state change\n");
		wr(bar + 0x38, mhictrl | MHI_CTRL_RESET);
		for (i = 0; i < 200; i++) {
			ms(5);
			ee = rd(bar + bhi + 0x28);
			if (!(rd(bar + 0x38) & MHI_CTRL_RESET) || ee == 3) {
				break;
			}
		}
		printf("pcie: cbc dump: after reset attempt: MHI ctrl %#010x status %#010x EXECENV %#x STATUS %#010x ERRCODE %#010x ERRDBG2 %#010x\n",
		    rd(bar + 0x38), rd(bar + 0x48), rd(bar + bhi + 0x28), rd(bar + bhi + 0x2c), rd(bar + bhi + 0x30), rd(bar + bhi + 0x38));
	}
}

/* handoff 14.67: after a silent calibration-mode timeout, run the dump collector the SYS_ERR
 * path uses (pcie_rddm=4/5: the firmware's QDSS trace lands in the RAM respond_memory gave it). */
/* handoff 14.71: pcie_cbc_blocks=0x270000,0x280000 dumps those 64K blocks (segment-relative
 * offsets) as tagged hex in the kernel log; four 128-byte lines per KiB keeps the log inside
 * the loader buffer. Blocks are matched in every respond_memory segment. */
static unsigned
block_list(const char *s, uint32_t *out, unsigned max)
{
	unsigned n = 0;

	while (s != NULL && *s != 0 && n < max) {
		uint32_t v = 0;

		while (*s == ' ' || *s == ',') {
			s++;
		}
		if (*s == 0) {
			break;
		}
		if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
			for (s += 2; *s != 0 && *s != ','; s++) {
				uint32_t d;

				if (*s >= '0' && *s <= '9') {
					d = (uint32_t)(*s - '0');
				} else if (*s >= 'a' && *s <= 'f') {
					d = (uint32_t)(*s - 'a' + 10);
				} else if (*s >= 'A' && *s <= 'F') {
					d = (uint32_t)(*s - 'A' + 10);
				} else {
					break;
				}
				v = (v << 4) | d;
			}
		} else {
			while (*s >= '0' && *s <= '9') {
				v = v * 10 + (uint32_t)(*s - '0');
				s++;
			}
		}
		out[n++] = v & ~0xfff;
	}
	return n;
}

/* handoff 14.72 (Phase 1): export the firmware segments through the loader's oem stage window.
 * The window is the XNU physical window [physBase, physBase+memSize) of boot_args; kernel heap
 * pages from kmem_alloc_contig lie inside it, so a contiguous kernel buffer can be staged by the
 * loader while the kernel runs.  pcie_cbc_export=<segtype> copies that segment into the buffer and
 * prints "DBGBUF <pa> <len>"; the host stages exactly that range. */
static vm_offset_t dbg_va;
static uint64_t dbg_pa;
static uint32_t dbg_len;

/* handoff 14.73: marker version, stage 1 - static pattern buffer, no alloc, no FW read.
 * The loader oem stage window is the XNU physical window; a static kernel array lies inside it. */
static uint8_t dbg_pat[0x10000] __attribute__((aligned(0x1000)));

void
mhi_pcie_rddm_after_hang(void)
{
	uint64_t pa;
	unsigned i;

	printf("pcie: dbg: ENTER (mhi_pcie_rddm_after_hang)\n");
	for (i = 0; i < sizeof(dbg_pat); i++) {
		dbg_pat[i] = (uint8_t)(0xa5 ^ (i & 0xff));
	}
	pa = (uint64_t)kvtophys((vm_offset_t)(uintptr_t)dbg_pat);
	printf("pcie: dbg: FILL_OK pattern 0xa5^lowbyte, buffer va %#lx pa %#llx len %u\n",
	    (unsigned long)(uintptr_t)dbg_pat, pa, (unsigned)sizeof(dbg_pat));
	printf("DBGBUF %#llx %u\n", pa, (unsigned)sizeof(dbg_pat));
	printf("pcie: dbg: EXIT\n");
}
