/*
 * I2C by hand on two of the SoC's pins: for a part on a bus whose serial engine nobody here drives,
 * or that is to be talked to before anything else is up. What the drivers of such parts each had a
 * copy of.
 *
 * The two lines are open drain: a pin is let go (an input with its pull-up) for a one and driven
 * low for a zero, never driven high. A transaction takes the two pins from whoever has them (the
 * serial engine's function, as the boot loader left them) and gives them back as found; if the bus
 * is not at rest when it is taken, nothing is driven. 100 kHz at most; a device may hold the clock
 * low until it is ready.
 *
 * The file that includes this one has rd() and wr() (board/mmio.h) and the pins (board/tlmm.h).
 */
#ifndef HAKIOS_I2C_GPIO_H
#define HAKIOS_I2C_GPIO_H

#include "time.h"

struct i2c_gpio {
	unsigned sda, scl;              /* the two pins, by number */
	uint32_t found_cfg[2], found_io[2];     /* as they were when the bus was taken */
	bool careful;                   /* a change of a line read back, the data line held past the clock's fall, and a
	                                 * START only once the data line is seen high (a part with strict timing) */
	unsigned half_bit_us;           /* 0: 5 us (100 kHz); more for a bus whose rise time needs it */
};

static inline void
i2c_gpio_half_bit(const struct i2c_gpio *bus)
{
	spin_us(bus->half_bit_us ? bus->half_bit_us : 5);       /* 100 kHz at most */
}

/* a line let go (high, unless the other side holds it) or driven low */
static inline void
i2c_gpio_line(const struct i2c_gpio *bus, unsigned pin, bool high)
{
	wr(GPIO_IO(pin), 0);
	wr(GPIO_CFG(pin), CFG_PULL_UP | (high ? 0 : CFG_OUTPUT));
	if (bus->careful) {
		(void) rd(GPIO_CFG(pin));       /* (the write has reached the pin once this read is back) */
	}
}

static inline bool
i2c_gpio_level(unsigned pin)
{
	return rd(GPIO_IO(pin)) & 1;
}

static inline void
i2c_gpio_start(const struct i2c_gpio *bus)
{
	i2c_gpio_line(bus, bus->sda, true);
	for (unsigned waited = 0; bus->careful && !i2c_gpio_level(bus->sda) && waited < 20; waited++) {
		i2c_gpio_half_bit(bus);    /* (the data line high before the clock: a repeated START, not one set off by its rise) */
	}
	i2c_gpio_line(bus, bus->scl, true);
	i2c_gpio_half_bit(bus);
	i2c_gpio_line(bus, bus->sda, false);
	i2c_gpio_half_bit(bus);
	i2c_gpio_line(bus, bus->scl, false);
	i2c_gpio_half_bit(bus);
}

static inline void
i2c_gpio_stop(const struct i2c_gpio *bus)
{
	i2c_gpio_line(bus, bus->sda, false);
	i2c_gpio_half_bit(bus);
	i2c_gpio_line(bus, bus->scl, true);
	i2c_gpio_half_bit(bus);
	i2c_gpio_line(bus, bus->sda, true);
	i2c_gpio_half_bit(bus);
}

/* One bit out (the other side's bit in, if we let the data line go): the clock goes up and down once. */
static inline bool
i2c_gpio_bit(const struct i2c_gpio *bus, bool out)
{
	bool in;

	i2c_gpio_line(bus, bus->sda, out);
	i2c_gpio_half_bit(bus);
	i2c_gpio_line(bus, bus->scl, true);
	for (unsigned stretched = 0; !i2c_gpio_level(bus->scl) && stretched < 100; stretched++) {
		i2c_gpio_half_bit(bus);    /* (a device may hold the clock low until it is ready) */
	}
	i2c_gpio_half_bit(bus);
	in = i2c_gpio_level(bus->sda);
	i2c_gpio_line(bus, bus->scl, false);
	if (bus->careful) {
		spin_us(1);                     /* (the data line held past the clock's fall before it changes) */
	}
	return in;
}

/* A byte out. True if it was acknowledged. */
static inline bool
i2c_gpio_write(const struct i2c_gpio *bus, uint8_t byte)
{
	for (int bit = 7; bit >= 0; bit--) {
		i2c_gpio_bit(bus, (byte >> bit) & 1);
	}
	return !i2c_gpio_bit(bus, true);
}

/* A byte in; `more': another is wanted after it (it is acknowledged). */
static inline uint8_t
i2c_gpio_read(const struct i2c_gpio *bus, bool more)
{
	uint8_t byte = 0;

	for (int bit = 7; bit >= 0; bit--) {
		byte = (uint8_t)(byte << 1 | i2c_gpio_bit(bus, true));
	}
	i2c_gpio_bit(bus, !more);       /* acknowledge all but the last byte */
	return byte;
}

/* The two pins back as they were found. */
static inline void
i2c_gpio_give_back(const struct i2c_gpio *bus)
{
	wr(GPIO_IO(bus->sda), bus->found_io[0] & 2);
	wr(GPIO_IO(bus->scl), bus->found_io[1] & 2);
	wr(GPIO_CFG(bus->sda), bus->found_cfg[0]);
	wr(GPIO_CFG(bus->scl), bus->found_cfg[1]);
}

/*
 * The two pins taken for one transaction. False if the bus is not at rest (a line is held low):
 * then the pins are as they were and nothing was driven.
 */
static inline bool
i2c_gpio_take(struct i2c_gpio *bus)
{
	bus->found_cfg[0] = rd(GPIO_CFG(bus->sda));
	bus->found_cfg[1] = rd(GPIO_CFG(bus->scl));
	bus->found_io[0] = rd(GPIO_IO(bus->sda));
	bus->found_io[1] = rd(GPIO_IO(bus->scl));
	i2c_gpio_line(bus, bus->sda, true);
	i2c_gpio_line(bus, bus->scl, true);
	i2c_gpio_half_bit(bus);
	if (!i2c_gpio_level(bus->sda) || !i2c_gpio_level(bus->scl)) {
		i2c_gpio_give_back(bus);
		return false;
	}
	return true;
}

/*
 * A device stopped in the middle of a byte -- its master went away while it was answering -- goes on
 * holding the data line down, and the bus never comes to rest again however long one waits. The way
 * out is the one Linux's bit-banged master takes (i2c_generic_scl_recovery): clock the line that is
 * free until the device has finished that byte and lets the data line go, then a stop. Nine clocks
 * are a byte and the acknowledgement after it.
 *
 * For a bus i2c_gpio_take() refused: true if the data line alone was held and came back, and then
 * the bus is taken, `clocks' saying after how many; else the pins are as they were.
 */
static inline bool
i2c_gpio_unwedge(struct i2c_gpio *bus, unsigned *clocks)
{
	bus->found_cfg[0] = rd(GPIO_CFG(bus->sda));
	bus->found_cfg[1] = rd(GPIO_CFG(bus->scl));
	bus->found_io[0] = rd(GPIO_IO(bus->sda));
	bus->found_io[1] = rd(GPIO_IO(bus->scl));
	i2c_gpio_line(bus, bus->sda, true);
	i2c_gpio_line(bus, bus->scl, true);
	i2c_gpio_half_bit(bus);
	for (*clocks = 1; i2c_gpio_level(bus->scl) && !i2c_gpio_level(bus->sda) && *clocks <= 9; (*clocks)++) {
		i2c_gpio_line(bus, bus->scl, false);
		i2c_gpio_half_bit(bus);
		i2c_gpio_line(bus, bus->scl, true);
		i2c_gpio_half_bit(bus);
		if (i2c_gpio_level(bus->sda)) {
			i2c_gpio_stop(bus);
			if (i2c_gpio_level(bus->scl) && i2c_gpio_level(bus->sda)) {
				return true;
			}
			break;
		}
	}
	i2c_gpio_give_back(bus);
	return false;
}

/*
 * `count' registers of the device at `addr' (7 bits) read from `reg' on, on a bus taken: a start, the
 * address, the register, a second start, the bytes (all but the last acknowledged), a stop -- the
 * transaction each part driver on such a bus wrote out. True if the device acknowledged its address
 * both times and the register; else `values' are left as they were. The stop is made either way.
 */
static inline bool __attribute__((unused))
i2c_gpio_read_regs(const struct i2c_gpio *bus, uint8_t addr, uint8_t reg, uint8_t *values, unsigned count)
{
	bool answered;

	i2c_gpio_start(bus);
	answered = i2c_gpio_write(bus, (uint8_t)(addr << 1)) && i2c_gpio_write(bus, reg);
	if (answered) {
		i2c_gpio_start(bus);
		answered = i2c_gpio_write(bus, (uint8_t)(addr << 1 | 1));
	}
	for (unsigned i = 0; answered && i < count; i++) {
		values[i] = i2c_gpio_read(bus, i + 1 < count);
	}
	i2c_gpio_stop(bus);
	return answered;
}

/* `count' registers written from `reg' on, on a bus taken: true if every byte was acknowledged; no byte after one that was not */
static inline bool __attribute__((unused))
i2c_gpio_write_regs(const struct i2c_gpio *bus, uint8_t addr, uint8_t reg, const uint8_t *values, unsigned count)
{
	bool answered;

	i2c_gpio_start(bus);
	answered = i2c_gpio_write(bus, (uint8_t)(addr << 1)) && i2c_gpio_write(bus, reg);
	for (unsigned i = 0; answered && i < count; i++) {
		answered = i2c_gpio_write(bus, values[i]);
	}
	i2c_gpio_stop(bus);
	return answered;
}

#endif /* HAKIOS_I2C_GPIO_H */
