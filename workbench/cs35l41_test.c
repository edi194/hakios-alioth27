/*
 * The CS35L41's volume encoding (include/board/cs35l41.h): the 11-bit field,
 * its clamp, and the round trip over every level that is one.
 */
#include <stdio.h>

#include <sys/board/cs35l41.h>

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)

int
main(int argc, char **argv)
{
	if (argc < 2) {
		/* the workbench's convention: no argument lists the scenarios, one runs it */
		printf("volume_encoding\n");
		return 0;
	}
	CHECK(cs35l41_volume_code(0) == 0x0004u, "0 dB: %#x", cs35l41_volume_code(0));
	CHECK(cs35l41_volume_code(CS35L41_VOLUME_MAX_ATTENUATION) == 0x2684u, "the lowest level: %#x",
	    cs35l41_volume_code(CS35L41_VOLUME_MAX_ATTENUATION));
	CHECK(cs35l41_volume_code(1000) == cs35l41_volume_code(CS35L41_VOLUME_MAX_ATTENUATION), "past it: clamped");
	for (uint32_t attenuation = 0; attenuation <= CS35L41_VOLUME_MAX_ATTENUATION; attenuation++) {
		uint32_t code = cs35l41_volume_code(attenuation);

		CHECK((code & 7u) == 4u, "%u: the register's format bits: %#x", attenuation, code);
		CHECK(cs35l41_volume_attenuation(code) == attenuation, "%u: back as %u", attenuation,
		    cs35l41_volume_attenuation(code));
	}
	fprintf(stderr, "cs35l41_test: %d checks, %d failed\n", 3 + (CS35L41_VOLUME_MAX_ATTENUATION + 1) * 2, failures);
	return failures != 0;
}
