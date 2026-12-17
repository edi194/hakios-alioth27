/* SPDX-License-Identifier: BSD-2-Clause
 * q6voice passive modem path. No AP vocoder/network/timing or RTP commands.
 * All objects and route ownership belong to the serialized switch worker.
 *
 * From the Mi 10 (umi) port's umi_voice_audio_session.inc (xm6661885/hakios-xnu-kernel-umi-fixes), for the Redmi
 * K40 (Phase C): the vocproc's RX port is always TERT_MI2S_RX 0x1004 (stereo, 16-bit, 48 kHz -- both CS35L41 on it;
 * the earpiece is the amplifier @40, so "receiver" only mutes @41: hakios.voice.inc), the mono downlink duplicated
 * into both channels as q6voice does for a stereo device; a route change needs no new session. TX is the main
 * microphone's TX_CDC_DMA_TX_3 0xb037. Stage 2 (voice_audio=2) stops after the passive MVM/CVS and dual control.
 * Commands (q6voice.h of the phone's own kernel source, techpack/audio): VSS_IVERSION_CMD_GET 0x11378,
 * VSS_IMVM_CMD_CREATE_PASSIVE_CONTROL_SESSION 0x110ff, VSS_ISTREAM_CMD_CREATE_PASSIVE_CONTROL_SESSION 0x11140,
 * VSS_IMVM_CMD_SET_POLICY_DUAL_CONTROL 0x11327, VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V2/V3 0x112bf/0x13169,
 * VSS_IVOCPROC_CMD_TOPOLOGY_SET_DEV_CHANNELS 0x13199, _TOPOLOGY_COMMIT 0x13198, VSS_ICOMMON_CMD_SET_PARAM_V2
 * 0x1133d, VSS_IVOCPROC_CMD_ENABLE 0x100c6, VSS_IMVM_CMD_ATTACH/DETACH_VOCPROC 0x1123e/0x1123f,
 * VSS_IVOLUME_CMD_SET_STEP 0x112c2, VSS_IVOLUME_CMD_MUTE_V2 0x1138b, VSS_IMVM_CMD_START/STOP_VOICE 0x11190/0x11192,
 * APRV2_IBASIC_CMD_DESTROY_SESSION 0x1003c.
 */
#define UVA_RX_PORT 0x1004u     /* TERT_MI2S_RX: hakios.sound.c's UMI port */
#define UVA_TX_PORT 0xb037u     /* TX_CDC_DMA_TX_3: hakios.mic.c's */
struct uva_config {
 uint32_t vsid, tx_topology, rx_topology, cvp_version, volume_steps, stage;
};
static struct {
 uint16_t mvm, cvs, cvp, apr_port;
 unsigned cvd;
 bool route, attached, started, unknown;
 enum umi_voice_route output;
 struct uva_config config;
} uva_session;

/* q6voice.c: voice_get_idx_for_session(). Keep the original sender for custom VSIDs
 * without a known passive path. The mailbox is configured independently by voice_mhi. */
static uint16_t uva_session_port(uint32_t vsid)
{
 switch (vsid) {
 case 0x10c01000: return 0; /* primary circuit-switched voice */
 case 0x10c02000: return 2; /* VoLTE */
 case 0x10dc1000: return 3; /* Voice2 */
 case 0x10803000: return 4; /* QChat */
 case 0x10002000: return 5; /* VoWLAN */
 case 0x11c05000: return 6; /* VoiceMMode1 */
 case 0x11dc5000: return 7; /* VoiceMMode2 */
 default: return UVA_MAILBOX_PORT;
 }
}

static int uva_cmd(uint8_t service, uint16_t port, uint32_t opcode, const void *data, uint32_t bytes)
{
 struct uva_reply reply;
 return umi_voice_apr(service, uva_session.apr_port, port, opcode, data, bytes, &reply);
}
static int uva_create(uint8_t service, uint32_t opcode, const void *p, uint32_t n, uint16_t *handle)
{
 struct uva_reply reply;
 int error = umi_voice_apr(service, uva_session.apr_port, 0, opcode, p, n, &reply);
 if (!error) *handle = reply.port;
 else if (error == ETIMEDOUT || error == EPROTO) uva_session.unknown = true;
 return error;
}
static int uva_module_param(uint32_t module, uint32_t id, const void *data, uint16_t n)
{
 struct {
  uint32_t address_low, address_high, handle, size;
  uint32_t module, id; uint16_t bytes, reserved;
  uint8_t data[96];
 } __attribute__((packed)) p = { 0, 0, 0, (uint32_t)(12 + n), module, id, n, 0, {0} };
 if (n > sizeof(p.data)) return EMSGSIZE;
 memcpy(p.data, data, n);
 return uva_cmd(11, uva_session.cvp, 0x1133d, &p, 28u + n);
}
static int uva_param(uint32_t id, const void *data, uint16_t n)
{
 return uva_module_param(0x1316e, id, data, n);
}
/* The vocproc's formats: TX mono, RX stereo (the port is), the mono downlink in both channels. */
static int uva_formats(void)
{
 int error;
 const unsigned rx_channels = 2;
 if (uva_session.cvd < 22) return 0;
 if (uva_session.config.cvp_version < 2) {
  uint16_t channels[2] = { 1, 1 }; /* vendor legacy command permits RX mono only */
  error = uva_cmd(11, uva_session.cvp, 0x13199, channels, sizeof(channels));
  if (error) return error;
 } else {
  for (unsigned tx = 0; tx < 3; tx++) {
   struct { uint32_t channels, bits; uint8_t map[32]; } p = { tx == 1 ? 1u : rx_channels, 16, {1,0} };
   if (tx != 1) p.map[1] = 2;
   error = uva_param(tx == 2 ? 0x13290 : tx == 1 ? 0x1328e : 0x1328f, &p, sizeof(p));
   if (error) return error;
  }
 }
 if (uva_session.cvd >= 23) {
  for (unsigned tx = 0; tx < 2; tx++) {
   struct {
    uint32_t port; uint16_t channels, bits; uint32_t rate; uint8_t map[32];
   } __attribute__((packed)) p = { tx ? UVA_TX_PORT : UVA_RX_PORT, (uint16_t)(tx ? 1 : rx_channels), 16, 48000, {1,0} };
   if (!tx) p.map[1] = 2;
   error = uva_param(tx ? 0x13253 : 0x13254, &p, sizeof(p));
   if (error) return error;
  }
 }
 error = uva_cmd(11, uva_session.cvp, 0x13198, NULL, 0);
 if (error || uva_session.config.cvp_version < 2) return error;
 /* q6voice duplicates the mono vocproc input into both speaker channels. */
 struct {
  uint32_t index; uint16_t outputs, inputs, out_map[2], in_map, gain[2], reserved;
 } __attribute__((packed)) mixer = {0, 2, 1, {1,2}, 1, {0x4000,0x4000}, 0};
 error = uva_module_param(0x10912, 0x10342, &mixer, sizeof(mixer));
 if (error) return error;
 struct { uint32_t rate; uint16_t bits, channels, map[32]; } format = {48000,16,2,{1,2}};
 return uva_module_param(0x10912, 0x10913, &format, sizeof(format));
}
static int uva_set_mute(unsigned muted)
{
 uint16_t p[3] = {0, (uint16_t)muted, 20};
 return uva_cmd(10, uva_session.cvs, 0x1138b, p, sizeof(p));
}
static int uva_set_volume(unsigned percent)
{
 struct { uint16_t direction; uint32_t value; uint16_t ramp; } __attribute__((packed)) p = {
  1, (100 - percent) * uva_session.config.volume_steps / 100, 20 };
 int error = uva_cmd(11, uva_session.cvp, 0x112c2, &p, sizeof(p));
 /* (K40, tested 2026-12-04) Without the vendor's volume calibration table the DSP answers SET_STEP with
  * ADSP_EFAILED (rc=5 dsp=1). Not fatal: the call's loudness is the amplifiers' attenuation instead. */
 if (error) UVA_LOG("volume step rc=%d: not fatal, the amplifiers' attenuation sets the loudness\n", error);
 return umi_voice_route_set(uva_session.output, percent);
}
/* Stop on the first teardown failure: never give AFE back while firmware may
 * still own it. Another explicit stop retries the remaining real operation.
 * (K40) An unresolved create (a lost reply) is not destroyed -- its handle is not known -- but the route is still
 * given back to iOS's sound: the caller latches the voice path off for the rest of the boot. */
static int uva_session_stop(void)
{
 int error;
 if (uva_session.unknown) {
  UVA_LOG("unresolved-create rc=%d (the route is given back anyway; no more calls this boot)\n", EBUSY);
  if (uva_session.route && !umi_voice_route_release()) uva_session.route = false;
  return EBUSY;
 }
 if (uva_session.started) {
  error = uva_cmd(9, uva_session.mvm, 0x11192, NULL, 0);
  if (error) return error;
  uva_session.started = false;
 }
 if (uva_session.attached) {
  error = uva_cmd(9, uva_session.mvm, 0x1123f, &uva_session.cvp, 2);
  if (error) return error;
  uva_session.attached = false;
 }
 if (uva_session.cvp) {
  error = uva_cmd(11, uva_session.cvp, 0x1003c, NULL, 0);
  if (error) return error;
  uva_session.cvp = 0;
 }
 if (uva_session.cvs) {
  error = uva_cmd(10, uva_session.cvs, 0x1003c, NULL, 0);
  if (error) return error;
  uva_session.cvs = 0;
 }
 if (uva_session.mvm) {
  error = uva_cmd(9, uva_session.mvm, 0x1003c, NULL, 0);
  if (error) return error;
  uva_session.mvm = 0;
 }
 if (uva_session.route) {
  error = umi_voice_route_release();
  if (error) return error;
  uva_session.route = false;
 }
 return 0;
}
/* 0 and *passive_only: stage 2 done (sessions up, nothing started). */
static int uva_session_start(struct uva_config config, enum umi_voice_route route, unsigned muted, unsigned volume)
{
 int error;
 struct uva_reply reply;
 char name[20] = {0};
 uint8_t dual = 1;
 struct {
  uint16_t direction, tx_port; uint32_t tx_topology;
  uint16_t rx_port; uint32_t rx_topology, profile, mode;
  uint16_t ec_port; char name[20];
 } __attribute__((packed)) cvp = { 2, UVA_TX_PORT, config.tx_topology, UVA_RX_PORT, config.rx_topology,
     0x1135e, 0x10f7c, 0xffff, {0} };
 uva_session.config = config;
 uva_session.output = route;
 uva_session.apr_port = uva_session_port(config.vsid);
 error = umi_voice_apr(9, uva_session.apr_port, 0, 0x11378, NULL, 0, &reply);
 if (error) return error;
 /* Vendor strings are "2.1" through "2.4"; log only parsed version. */
 if (reply.bytes < 4 || reply.data[1] != '.' || reply.data[0] < '0' || reply.data[0] > '9' ||
     reply.data[2] < '0' || reply.data[2] > '9') return EPROTO;
 uva_session.cvd = (reply.data[0] - '0') * 10 + reply.data[2] - '0';
 UVA_LOG("cvd=%u cvp-api=%u vsid=0x%08x stage=%u\n", uva_session.cvd, config.cvp_version, config.vsid, config.stage);
 /* (q6voice.h: VOICEMMODE1_VSID_STR "11C05000" is what the vendor's passive create is given for VoiceMMode1) */
 if (config.vsid == 0x10c02000) memcpy(name, "default volte voice", 20);
 else if (config.vsid == 0x10c01000) memcpy(name, "default modem voice", 20);
 else snprintf(name, sizeof(name), "%08X", config.vsid);
 error = uva_create(9, 0x110ff, name, sizeof(name), &uva_session.mvm);
 if (error) return error;
 UVA_LOG("mvm passive rc=0 handle=%u\n", uva_session.mvm);
 error = uva_create(10, 0x11140, name, sizeof(name), &uva_session.cvs);
 if (error) return error;
 UVA_LOG("cvs passive rc=0 handle=%u\n", uva_session.cvs);
 error = uva_cmd(9, uva_session.mvm, 0x11327, &dual, sizeof(dual));
 if (error) return error;
 UVA_LOG("dual-control rc=0\n");
 if (config.stage < 3) {
  UVA_LOG("stage 2: passive sessions up, nothing routed or started (voice_audio=3 for the sound)\n");
  return 0;
 }
 /* Claim is set even on partial acquisition: release restores that partial path. */
 uva_session.route = true;
 error = umi_voice_route_take();
 if (error) return error;
 error = umi_voice_route_set(route, volume);
 if (error) return error;
 error = uva_create(11, uva_session.cvd >= 22 ? 0x13169 : 0x112bf, &cvp, sizeof(cvp), &uva_session.cvp);
 if (error) return error;
 UVA_LOG("cvp rc=0 handle=%u rx=0x%x tx=0x%x\n", uva_session.cvp, UVA_RX_PORT, UVA_TX_PORT);
 error = uva_formats();
 if (error) return error;
 error = uva_cmd(11, uva_session.cvp, 0x100c6, NULL, 0);
 if (error) return error;
 error = uva_cmd(9, uva_session.mvm, 0x1123e, &uva_session.cvp, 2);
 if (error) return error;
 uva_session.attached = true;
 error = uva_set_volume(volume);
 if (error) return error;
 error = uva_set_mute(muted);
 if (error) UVA_LOG("mute rc=%d: not fatal, going on to START\n", error);
 error = uva_cmd(9, uva_session.mvm, 0x11190, NULL, 0);
 /* A lost START reply must also be stopped before releasing the route. */
 uva_session.started = error == 0 || error == ETIMEDOUT || error == EPROTO;
 if (!error) UVA_LOG("START rc=0: the call's sound runs (mic=%u)\n", umi_voice_route_mic() ? 1u : 0u);
 return error;
}
