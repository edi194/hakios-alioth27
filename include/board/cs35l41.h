/*
 * Cirrus CS35L41 smart amplifier: the chip's own numbers, as the alioth tree and
 * the 16.5 port have them (Documentation/alioth-speaker.md).
 *
 * The register interface is 32-bit: a big-endian register address is written,
 * then 32-bit big-endian data. The chip ID is at register 0, the revision at 4.
 * The digital volume at 0x6000 is an 11-bit field in eighths of a dB, centred
 * at 0 dB in code 2048; only attenuation up to 102 dB is a level, the rest is
 * reserved or mute.
 */
#ifndef _SYS_BOARD_CS35L41_H_
#define _SYS_BOARD_CS35L41_H_

#include <stdint.h>

#define CS35L41_DEVID_REG              0x00000000u
#define CS35L41_REVID_REG              0x00000004u
#define CS35L41_CHIP_ID                0x00035a40u
#define CS35L41_REVISION_B2            0xb2u

#define CS35L41_VOLUME_REG             0x6000u
#define CS35L41_VOLUME_MAX_ATTENUATION 816u      /* -102 dB: lower codes are reserved or mute */

/* The volume register's value for an attenuation in eighths of a dB (clamped to what is a level). */
static inline uint32_t
cs35l41_volume_code(uint32_t attenuation)
{
	if (attenuation > CS35L41_VOLUME_MAX_ATTENUATION) {
		attenuation = CS35L41_VOLUME_MAX_ATTENUATION;
	}
	return (((2048u - attenuation) & 0x7ffu) << 3) | 4u;
}

/* ... and back: the attenuation the register encodes (check it against the maximum). */
static inline uint32_t
cs35l41_volume_attenuation(uint32_t code)
{
	return (2048u - ((code >> 3) & 0x7ffu)) & 0x7ffu;
}

#endif /* _SYS_BOARD_CS35L41_H_ */
