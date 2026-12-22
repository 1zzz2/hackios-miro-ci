#ifndef _ANNIBALE_BOOT_DEFAULTS_H
#define _ANNIBALE_BOOT_DEFAULTS_H

/*
 * miro (Redmi K80 Pro) minimal boot-default table.
 *
 * K90's v0.3.3 table is deliberately NOT copied: its display, GPU and other
 * defaults belong to K90.  Put here only arguments that nothing but the kernel
 * reads and that are safe defaults for miro.  A value on the command line
 * always wins; boot_defaults=0 turns this table off.
 */
#define ANNIBALE_BOOT_DEFAULTS \
	"ufs_native_auto_hibern8=2 "

#endif /* _ANNIBALE_BOOT_DEFAULTS_H */
