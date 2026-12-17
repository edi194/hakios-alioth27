/* SPDX-License-Identifier: BSD-2-Clause
 *
 * Stubs for the audio-DSP voice hooks the alioth call-sound (Phase C) bridge calls.
 *
 * hakios.alioth_baseband.cpp includes umi_voice_audio_control.inc, which is the
 * serialized voice worker for the SDX55 + WCD/CS35L41 call path.  That call
 * path lives in the old iOS 16.5 port's adsp/sound/mic/speaker drivers and is
 * not part of the Darwin 27.2 Alioth base yet.  The worker is dormant unless
 * boot-arg voice_audio=N (1..3) is given (its default is 0), so these stubs
 * keep the native CommCenter/AppleBaseband bridge linkable and make the
 * dormant call-audio path fail cleanly if someone turns it on before porting
 * those drivers.
 *
 * The QRTR-forwarding hooks are likewise disabled: hakios_adsp_fwd_node() == 0
 * makes alioth_mdm.c skip the SDX55 <-> audio-DSP forwarding path.
 */
#include <stdbool.h>
#include <stdint.h>
#include <sys/errno.h>
#include "umi_voice_audio.h"

int
umi_voice_audio_memory_alioth(uint64_t *adsp, uint64_t *pcie)
{
	(void)adsp;
	(void)pcie;
	return ENOSYS;
}

int
umi_voice_mailbox_config(uint64_t adsp, uint64_t pcie, uint32_t *dsp_result)
{
	(void)adsp;
	(void)pcie;
	if (dsp_result != 0) {
		*dsp_result = UINT32_MAX;
	}
	return ENOSYS;
}

int
umi_voice_apr(uint8_t service, uint16_t local_port, uint16_t dsp_port, uint32_t opcode,
    const void *data, uint32_t bytes, struct uva_reply *reply)
{
	(void)service; (void)local_port; (void)dsp_port; (void)opcode;
	(void)data; (void)bytes; (void)reply;
	return ENOSYS;
}

void
umi_voice_apr_events_log(void)
{
}

int
umi_voice_route_take(void) { return ENOSYS; }
int
umi_voice_route_set(enum umi_voice_route route, uint32_t percent) { (void)route; (void)percent; return ENOSYS; }
int
umi_voice_route_switch(enum umi_voice_route route) { (void)route; return ENOSYS; }
int
umi_voice_route_release(void) { return ENOSYS; }
int
umi_voice_route_health(void) { return 0; }
bool
umi_voice_route_mic(void) { return false; }
int
umi_voice_mic_take(void) { return ENOSYS; }
int
umi_voice_mic_release(void) { return 0; }

void
umi_voice_diag_begin(uint32_t call, unsigned direction, unsigned rat) { (void)call; (void)direction; (void)rat; }
void
umi_voice_diag_mailbox(const char *when, bool started, enum umi_voice_route route) { (void)when; (void)started; (void)route; }
void
umi_voice_diag_replay(void) {}

bool
umi_speaker_voice_receiver(bool receiver) { (void)receiver; return false; }

/* audio DSP (hakios.adsp.c) QRTR forwarding and MHI satellite hooks, absent in this base */
void
hakios_adsp_qrtr_report(void) {}
void
hakios_adsp_mhi_sat_notify(void) {}
uint32_t
hakios_adsp_fwd_node(void) { return 0; }
int
hakios_adsp_fwd_queue(uint32_t type, uint32_t src_node, uint32_t src_port, uint32_t confirm,
    uint32_t dst_node, uint32_t dst_port, const void *payload, uint32_t size)
{
	(void)type; (void)src_node; (void)src_port; (void)confirm;
	(void)dst_node; (void)dst_port; (void)payload; (void)size;
	return ENOSYS;
}
bool
hakios_adsp_is_servreg(uint32_t node, uint32_t port) { (void)node; (void)port; return false; }
unsigned
hakios_adsp_fwd_servers(uint32_t (*out)[4], unsigned room) { (void)out; (void)room; return 0; }
