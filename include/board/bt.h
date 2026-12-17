/*
 * Bluetooth: a controller's driver (board/bt_uart.c, board/bt_wcn6750.c: a controller on a UART of the SoC) hands it to the
 * side Darwin talks to (bsd/dev/board/bt_host.c), which makes what bluetoothd opens -- the IORegistry service
 * "bluetooth" (iokit/Kernel/BoardBluetooth.cpp), /dev/btwake and its fellows, a Skywalk pipe and the kernel control
 * com.apple.uart.sk.bluetooth -- and carries H4 packets between the two.
 */
#ifndef _SYS_BOARD_BT_H
#define _SYS_BOARD_BT_H

#include <stdint.h>

struct board_bt_controller {
	const char *name;
	/* one whole H4 packet to the controller: 0, or an errno */
	int (*send)(const uint8_t *h4, unsigned length);
	/*
	 * one whole H4 packet from it, waiting WAIT_MS at most for its first byte: its length; 0 when none came (or the
	 * wait was cut short by kick); < 0 when what came was not one, and was thrown away (or when it failed)
	 */
	int (*receive)(uint8_t *h4, unsigned room, unsigned wait_ms);
	/* a receive that waits is to come back at once: bluetoothd has written something (NULL: receive is a poll) */
	void (*kick)(void);
};

/* kern.hakios.bt_state (board/bt_host.c), what the board's Bluetooth driver has done with the controller: 0 nothing
 * (bt=0, or another board), 1 its bring-up under way, 2 it is Darwin's (bluetoothd may open it), 3 identified only
 * (bt=1), -1 its bring-up failed and it is powered down. Read by BlueTool's stand-in
 * (darwin/userland/inject_bluetool.c). */
extern int hakios_bt_state;

/* The Darwin side made, and a thread carrying packets for good: 0, or an errno (nothing is made then) */
int board_bt_start(const struct board_bt_controller *controller);

/* The service bluetoothd finds the controller by (iokit/Kernel/BoardBluetooth.cpp): 0, or an errno; and taken away */
int board_bt_publish(void);
void board_bt_unpublish(void);

/* boot-arg bt=N: a WCN6750 wired as the board's feature "bluetooth-wcn6750" says (board/bt_wcn6750.c); and at the run's
 * end, the controller powered down */
void hakios_bt_wcn6750_init(void);
void hakios_bt_wcn6750_quiesce(void);

/* boot-arg bt=N: the QCA6390 wired as the board's feature "bluetooth-qca6390" says (board/bt_qca6390.c); quiesce at the
 * run's end */
void hakios_bt_qca6390_init(void);
void hakios_bt_qca6390_quiesce(void);

#endif /* _SYS_BOARD_BT_H */
