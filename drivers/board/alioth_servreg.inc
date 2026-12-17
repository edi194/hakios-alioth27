/* QMI service locator (64), GET_DOMAIN_LIST (0x21). Domains from the phone's *.jsn. */
#include "coachz_bb_data.h"

uint32_t
hakios_servreg_build_reply(const uint8_t *req, uint32_t size, uint8_t *answer, uint32_t room,
    char *wanted_out, uint32_t wanted_room, uint32_t *found_out)
{
	static const struct {
		const char *service, *domain;
		uint32_t instance;
	} domains[] = {
		{ "tms/servreg", "mdm/modem/root_pd", 165 },
		{ "tms/pdr_enabled", "mdm/modem/root_pd", 165 },
		{ "gps/gps_service", "mdm/modem/root_pd", 165 },
		{ "tms/servreg", "msm/adsp/root_pd", 74 },
		{ "tms/servreg", "msm/adsp/audio_pd", 74 },
		{ "avs/audio", "msm/adsp/audio_pd", 74 },
		{ "tms/servreg", "msm/cdsp/root_pd", 76 },
		{ "tms/servreg", "msm/slpi/root_pd", 90 },
		{ "tms/servreg", "msm/slpi/sensor_pd", 90 },
	};
	const uint8_t success[4] = {0}, revision[2] = {1, 0};
	uint32_t len = 0, offset = 0, found = 0, listed = 0, at = 7;
	uint8_t total[2] = {0};
	if (found_out) *found_out = 0;
	if (wanted_out && wanted_room) wanted_out[0] = 0;
	/* Header, result TLV (7 bytes), total and database revision (5 bytes each). */
	if (!req || !answer || size < 7 || req[0] != 0 || cbd_rd16(req + 3) != 0x21 || room < 24) return 0;
	const uint8_t *name = cbd_find(req, size, 0x01, &len);
	if (!name || !len) return 0;
	if (name[len - 1] == 0) len--;
	if (wanted_out && wanted_room) {
		uint32_t n = len < wanted_room ? len : wanted_room - 1;
		memcpy(wanted_out, name, n);
		wanted_out[n] = 0;
	}
	uint32_t offset_len = 0;
	const uint8_t *skip = cbd_find(req, size, 0x10, &offset_len);
	if (skip) {
		if (offset_len != 4) return 0;
		offset = cbd_rd32(skip);
	}
	memcpy(answer, req, 7); /* echo transaction and message ID */
	answer[0] = 2;
	at += cbd_tlv(answer + at, room - at, 0x02, success, sizeof(success));
	uint8_t *total_value = answer + at + 3;
	at += cbd_tlv(answer + at, room - at, 0x10, total, sizeof(total));
	at += cbd_tlv(answer + at, room - at, 0x11, revision, sizeof(revision));
	uint32_t list = at;
	for (unsigned i = 0; i < sizeof(domains) / sizeof(domains[0]); i++) {
		if (strlen(domains[i].service) != len || memcmp(domains[i].service, name, len) != 0) continue;
		if (found++ == 0) {
			if (room - at < 4) return 0;
			answer[at] = 0x12;
			at += 4; /* TLV header + number of entries on this page, filled below */
		}
		if (found <= offset) continue;
		uint32_t n = (uint32_t)strlen(domains[i].domain);
		/* Counted name, instance, service_data_valid and service_data. */
		if (room - at < 1 + n + 4 + 1 + 4) return 0;
		answer[at++] = (uint8_t)n;
		memcpy(answer + at, domains[i].domain, n);
		at += n;
		cbd_wr32(answer + at, domains[i].instance);
		at += 4;
		memset(answer + at, 0, 5);
		at += 5;
		listed++;
	}
	if (found) {
		cbd_wr16(answer + list + 1, at - list - 3);
		answer[list + 3] = (uint8_t)listed;
	}
	cbd_wr16(total_value, found);
	cbd_wr16(answer + 5, at - 7);
	if (found_out) *found_out = found;
	return at;
}
