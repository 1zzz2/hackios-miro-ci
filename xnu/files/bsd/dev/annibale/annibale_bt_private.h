/*
 * What the Bluetooth files share. annibale_bt_uart.c drives SE14, the 4-wire UART to the WCN7850's Bluetooth
 * half; annibale_bt_hci.c brings the chip up over it (boot-arg bt=N). The UART side moves H4 bytes and knows
 * nothing of HCI, so a later consumer (bluetoothd's channel) can take the chip over through the same calls.
 */
#ifndef ANNIBALE_BT_PRIVATE_H
#define ANNIBALE_BT_PRIVATE_H

#include <stdbool.h>
#include <stdint.h>

#include "../mhi/mhi_pcie_private.h"   /* mhi_pcie_say: the line goes to the loader's log as well */

#define bt_say mhi_pcie_say

#define BT_BAUD                 115200u
#define BT_UART_RX_BYTES        4096u   /* annibale_bt_uart.c's receive buffer */
#define BT_BAUD_HIGH            3200000u
#define QCA_BAUDRATE_115200     0x00
#define QCA_BAUDRATE_3000000    0x0e
#define QCA_BAUDRATE_3200000    0x11

/* clocks, pins and the engine's own checks (protocol, FIFO interface); false after saying why */
bool annibale_bt_uart_open(void);
/* 8N1, RTS/CTS flow control, BT_BAUD at that oversampling (16 or 32); the receiver started, the buffer emptied */
bool annibale_bt_uart_config(uint32_t oversampling);
/* dynamic baud rate switch (115200 <-> 3200000): reconfigures S6 RCG clock & GENI dividers */
bool annibale_bt_uart_set_baud(uint32_t baud);
uint32_t annibale_bt_uart_get_baud(void);
/* waits until the engine has sent every byte (the chip's CTS may hold it); the RX FIFO is drained meanwhile */
bool annibale_bt_uart_write(const uint8_t *data, uint32_t length);
/* how many TX stall recoveries happened in this boot (0: no recovery; follow-up command retries stay off) */
uint32_t annibale_bt_uart_tx_recoveries(void);
/* the RX FIFO into the receive buffer, whole words while there is room; how many bytes came */
uint32_t annibale_bt_uart_poll(void);
void annibale_bt_uart_irq_clear(void);
void annibale_bt_uart_enable_irq(void);
/* the received bytes nobody has taken yet, oldest first; valid until the next poll or take */
const uint8_t *annibale_bt_uart_rx(uint32_t *length);
void annibale_bt_uart_take(uint32_t length);
void annibale_bt_uart_status(const char *when);
void annibale_bt_hex(const char *what, const uint8_t *data, uint32_t length);

/* Hold RFR inactive during a controller baud transition, then restore automatic flow control. */
void annibale_bt_uart_flow_control(bool enabled);

/* mhi_pcie_power.c: BT_EN (PM8550VE-F GPIO3) low 20 ms, then high: resets the WCN7850 BT half to its ROM */
void annibale_bt_power_cycle(void);

/* annibale_bt_uart.c: TX FIFO status / drain it before a bring-up retry (FORCE_DEFAULT does not clear it) */
uint32_t annibale_bt_uart_tx_fifo_status(void);
uint32_t annibale_bt_uart_tx_flush(const char *why);

/* bt=4 (annibale_bt_ios.c): /dev/uart.bluetooth, com.apple.uart.sk.bluetooth and the Skywalk nexus for bluetoothd */
void annibale_bt_ios_early(void);
void annibale_bt_ios_serve(const uint8_t addr[6]);
/* the bring-up thread is done; without annibale_bt_ios_serve() before it, opens and connects fail at once with ENXIO */
void annibale_bt_ios_ended(void);
void annibale_bt_uart_isr(void *ctx, uint32_t intid);

#endif

