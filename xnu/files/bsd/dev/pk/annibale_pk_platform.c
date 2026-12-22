/*
 * annibale_pk_platform.c: HakiOS board/platform shims that pk.c + Peach core expect,
 * backed by the miro kernel (mhi_pcie power/link/BAR/SMMU/radio pool, Annibale net/sta).
 * Phase 0: first make the Peach native stack compile and link; platform functions are
 * filled in from the existing mhi_pcie/annibale code afterwards.
 */
#include <kern/clock.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/annibale_input.h>
#include <sys/annibale_net.h>
#include <sys/annibale_sta.h>
#include <sys/errno.h>
#include <sys/systm.h>
#include <vm/vm_kern.h>
#include <stdbool.h>
#include <stdint.h>

#include "cache.h"
#include "kernel.h"

extern const uint8_t *annibale_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
extern bool annibale_wifi_radio_address(uint8_t *address);

bool
hakios_nw_bootarg(const char *name, void *value, int size)
{
	return PE_parse_boot_argn(name, value, size) != 0;
}

const uint8_t *
hakios_nw_fw_file(const char *dir, const char *name, uint64_t *size, int *disk_out)
{
	const char *base = name;

	/* miro Peach files: bd_p2.elf is popsicle; miro uses bd_o11u.elf */
	if (base != NULL && (strcmp(base, "bd_p1.elf") == 0 || strcmp(base, "bd_p2.elf") == 0)) {
		base = "bd_o11u.elf";
	}
	return annibale_image_file(dir != NULL ? dir : "fw", base, size, disk_out);
}

bool
hakios_sm8850_aop_send(const char *text)
{
	(void)text;
	return false; /* popsicle PDC list: not used on miro; miro PDC runs in mhi_pcie_power.c */
}

void
hakios_pcie_gpio_set(unsigned pin, bool high)
{
	(void)pin;
	(void)high;
}

void
annibale_sta_cycle_power(void)
{
	annibale_apple80211_event(ANNIBALE_STA_POWER, 0);
	annibale_apple80211_event(ANNIBALE_STA_POWER, 1);
}

/* ---- miro platform: existing mhi_pcie power/link/BAR/SMMU/radio pool ---- */
extern bool mhi_pcie_radio(void);
extern bool mhi_pcie_radio_registers(uint64_t *pa, uint64_t *size);
extern void *mhi_pcie_radio_memory(uint64_t bytes, uint64_t *pa);
extern uint32_t mhi_pcie_pk_config_read(uint32_t where);
extern void mhi_pcie_pk_config_write(uint32_t where, uint32_t value);
extern bool mhi_pcie_pk_cycle(void);

bool
hakios_pcie_radio_start(void)
{
	return mhi_pcie_radio();
}

bool
hakios_pcie_radio_cycle(void)
{
	return mhi_pcie_pk_cycle();
}

void
hakios_pcie_bar0(uint64_t *physical, uint64_t *size)
{
	uint64_t pa = 0, sz = 0;

	if (mhi_pcie_radio_registers(&pa, &sz)) {
		if (physical) *physical = pa;
		if (size) *size = sz;
		return;
	}
	if (physical) *physical = 0;
	if (size) *size = 0;
}

uint32_t
hakios_pcie_config_read(uint32_t offset, uint32_t size)
{
	(void)size;
	return mhi_pcie_pk_config_read(offset);
}

void
hakios_pcie_config_write(uint32_t offset, uint32_t size, uint32_t value)
{
	(void)size;
	mhi_pcie_pk_config_write(offset, value);
}

uint64_t
hakios_pcie_dma_map(vm_offset_t va, uint64_t size)
{
	(void)va;
	(void)size;
	return 0;
}

static uint64_t pk_dma_next = 0x18000000ull;

/* miro WLFW wants naturally aligned segments; 1 MiB alignment reproduces the working driver's
 * 0x19000000 / 0x19800000 / 0x19bf4000 layout. */
int
hakios_pcie_alloc_dma(size_t bytes, void **va, uint64_t *iova)
{
	uint64_t rounded = ((uint64_t)bytes + 4095ull) & ~4095ull;
	uint64_t align = 1ull << 20;
	uint64_t pad = (align - (pk_dma_next & (align - 1))) & (align - 1);
	void *p;

	if (pad != 0) {
		uint64_t dummy = 0;
		if (mhi_pcie_radio_memory(pad, &dummy) == NULL) {
			return ENOMEM;
		}
		pk_dma_next += pad;
	}
	p = mhi_pcie_radio_memory((uint64_t)bytes, iova);
	if (p == NULL || iova == NULL || *iova == 0) {
		return ENOMEM;
	}
	if (*iova != pk_dma_next) {
		pk_dma_next = *iova;
	}
	if (va != NULL) {
		*va = p;
	}
	pk_dma_next += rounded;
	return 0;
}

extern void mhi_pcie_radio_dma_reset(uint64_t keep_iova, uint64_t keep_bytes);

/* Firmware restart: reuse the 80 MiB radio DMA window from the bottom, keeping the cold
 * calibration block intact (it is handed to the new firmware instance again). */
void
hakios_pcie_dma_reset(uint64_t keep_iova, uint64_t keep_bytes)
{
	pk_dma_next = 0x18000000ull;
	mhi_pcie_radio_dma_reset(keep_iova, keep_bytes);
}

void
hakios_pcie_dma_fault_record(uint32_t *fsr, uint64_t *far, uint32_t *fsynr0)
{
	if (fsr) *fsr = 0;
	if (far) *far = 0;
	if (fsynr0) *fsynr0 = 0;
}
