/*
 * A model of the NFC controller's NCI side (an NXP SN100U) on the I2C device model
 * (i2c_device_model.h): it takes the packets the driver writes, answers as the chip does
 * (CORE_RESET_RSP and _NTF, CORE_INIT_RSP, RF_DISCOVER_MAP_RSP, RF_DISCOVER_RSP and, with a
 * card in the field, RF_INTF_ACTIVATED_NTF, the card's data answered 90 00), and holds the IRQ
 * line high while it has bytes to be read.
 *
 *   #define I2C_DEVICE_SDA / _SCL / _ADDRESS   before i2c_device_model.h
 *   #include "i2c_device_model.h"
 *   #include "sn100u_model.h"
 *   sn100u_attach(hakios_board()->nfc.interrupt);
 *
 * The model is one chip's state in statics, as the tests are one process a scenario.
 */
#ifndef SN100U_MODEL_H
#define SN100U_MODEL_H

struct sn100u {
	uint8_t request[300];           /* the packet being written */
	unsigned request_length;
	uint8_t answer[2048];           /* what the chip has to say, in order */
	unsigned answer_at, answer_length;
	unsigned commands, resets, inits, maps, discovers, activations, exchanges;
	bool card;                      /* a card in the field: RF_DISCOVER activates it */
	bool deactivated;               /* RF_DEACTIVATE was taken */
	unsigned irq;                   /* the pin whose level says there is an answer to read */
};

static struct sn100u sn100u;

static void
sn100u_irq(void)
{
	model.input[sn100u.irq] = sn100u.answer_at < sn100u.answer_length;
	lines();
}

static void
sn100u_queue(const uint8_t *bytes, unsigned count)
{
	for (unsigned i = 0; i < count && sn100u.answer_length < sizeof(sn100u.answer); i++) {
		sn100u.answer[sn100u.answer_length++] = bytes[i];
	}
	sn100u_irq();
}

/* one packet from the chip: its header, then the payload */
static void
sn100u_send(uint8_t mt, uint8_t gid, uint8_t oid, const uint8_t *payload, unsigned length)
{
	uint8_t packet[300];

	packet[0] = (uint8_t)(mt << 5 | gid);
	packet[1] = oid;
	packet[2] = (uint8_t)length;
	memcpy(packet + 3, payload, length);
	sn100u_queue(packet, 3 + length);
}

/* a card activated: NFC-A poll, ISO-DEP, with an ATS */
static void
sn100u_activate(void)
{
	uint8_t payload[64];
	unsigned n = 0;
	static const uint8_t params[] = { 0x44, 0x00, 4, 0x08, 0x11, 0x22, 0x33, 1, 0x20 };
	static const uint8_t ats[] = { 2, 0x78, 0x80 };

	payload[n++] = 0x01;             /* connection id */
	payload[n++] = 0x02;             /* interface: ISO-DEP */
	payload[n++] = 0x04;             /* protocol: ISO-DEP */
	payload[n++] = 0x00;             /* NFC-A poll */
	payload[n++] = 0xff;             /* the most one data packet carries */
	payload[n++] = 0x01;             /* credits */
	payload[n++] = sizeof(params);
	memcpy(payload + n, params, sizeof(params)); n += sizeof(params);
	payload[n++] = 0x00;             /* data exchange mode */
	payload[n++] = 0x00;             /* transmit bit rate */
	payload[n++] = 0x00;             /* receive bit rate */
	payload[n++] = sizeof(ats);      /* activation parameters */
	memcpy(payload + n, ats, sizeof(ats)); n += sizeof(ats);
	sn100u.activations++;
	sn100u_send(3, 1, 5, payload, n);
}

/* a whole packet written: what the chip answers */
static void
sn100u_handle(void)
{
	uint8_t *p = sn100u.request;
	unsigned n = sn100u.request_length;

	sn100u.request_length = 0;
	if (n < 3) {
		return;
	}
	sn100u.commands++;
	if ((p[0] >> 5) == 0) {                  /* a data packet: the card's answer, on its connection */
		static const uint8_t answer[] = { 0x90, 0x00 };
		uint8_t packet[8] = { 0x00, (uint8_t)(p[1] & 0x0f), sizeof(answer) };

		memcpy(packet + 3, answer, sizeof(answer));
		sn100u.exchanges++;
		sn100u_queue(packet, 3 + sizeof(answer));
		return;
	}
	if (p[0] == 0x20 && p[1] == 0x00) {       /* CORE_RESET */
		static const uint8_t rsp[] = { 0x00 };
		/* trigger CORE_RESET_CMD, configuration kept, NCI 2.0, NXP, then the chip's information whose
		 * last four bytes are the chip type, the ROM and the firmware, as Xiaomi's driver reads them */
		static const uint8_t ntf[] = { 0x02, 0x00, 0x20, 0x04, 0x02, 0x00, 0x00, 0x00, 0xa4, 0x01, 0x0a, 0x24 };

		sn100u.resets++;
		sn100u_send(2, 0, 0, rsp, sizeof(rsp));
		sn100u_send(3, 0, 0, ntf, sizeof(ntf));
		return;
	}
	if (p[0] == 0x20 && p[1] == 0x01) {       /* CORE_INIT: NCI 2.0's answer, four RF interfaces */
		static const uint8_t rsp[] = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0xff, 0x00, 0x00, 0x00, 0x00,
			0x04, 0x01, 0x00, 0x02, 0x00, 0x03, 0x00, 0x80, 0x00 };

		sn100u.inits++;
		sn100u_send(2, 0, 1, rsp, sizeof(rsp));
		return;
	}
	if (p[0] == 0x21 && p[1] == 0x00) {       /* RF_DISCOVER_MAP */
		static const uint8_t rsp[] = { 0x00 };

		sn100u.maps++;
		sn100u_send(2, 1, 0, rsp, sizeof(rsp));
		return;
	}
	if (p[0] == 0x21 && p[1] == 0x03) {       /* RF_DISCOVER */
		static const uint8_t rsp[] = { 0x00 };

		sn100u.discovers++;
		sn100u_send(2, 1, 3, rsp, sizeof(rsp));
		if (sn100u.card) {
			sn100u_activate();
		}
		return;
	}
	if (p[0] == 0x21 && p[1] == 0x06) {       /* RF_DEACTIVATE */
		static const uint8_t rsp[] = { 0x00 };
		static const uint8_t ntf[] = { 0x00 };

		sn100u.deactivated = true;
		sn100u_send(2, 1, 6, rsp, sizeof(rsp));
		sn100u_send(3, 1, 6, ntf, sizeof(ntf));
		return;
	}
}

/* the first byte of a write is the model's "register": here the packet's first byte, which the chip takes too */
static void
sn100u_written(uint8_t reg, uint8_t value)
{
	if (sn100u.request_length == 0) {
		sn100u.request[sn100u.request_length++] = reg;
	}
	if (sn100u.request_length < sizeof(sn100u.request)) {
		sn100u.request[sn100u.request_length++] = value;
	}
	if (sn100u.request_length >= 3 && sn100u.request_length == 3u + sn100u.request[2]) {
		sn100u_handle();
	}
}

static uint8_t
sn100u_read(uint8_t reg)
{
	uint8_t byte = sn100u.answer_at < sn100u.answer_length ? sn100u.answer[sn100u.answer_at++] : 0xff;

	(void)reg;
	if (sn100u.answer_at >= sn100u.answer_length) {
		sn100u.answer_at = sn100u.answer_length = 0;
		sn100u_irq();
	}
	return byte;
}

/* the chip on the bus, answering at I2C_DEVICE_ADDRESS, its IRQ on PIN */
static void
sn100u_attach(unsigned pin)
{
	sn100u.irq = pin;
	device.written = sn100u_written;
	device.read = sn100u_read;
	device.absent = false;
	sn100u_irq();
}

#endif /* SN100U_MODEL_H */
