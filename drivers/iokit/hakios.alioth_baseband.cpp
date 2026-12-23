// SPDX-License-Identifier: BSD-2-Clause
/*
 * umi_modem=2: iOS's own CommCenter drives the Mi 10's X55 (devices/xiaomi-mi-10/COMMCENTER-umi.md).
 *
 * The IOKit side of Apple's PCIe Qualcomm baseband as iPhone10,3's CommCenter/ABM/BBUpdater expect it: AppleBaseband (board
 * methods), AppleBasebandPCIControl, one AppleBasebandPCIInterface per libPCITransport channel (ABPInterfaceProtocol = pbl,
 * sahara, ..., qmux1, qmux2, ...), the Mav PDP manager and AppleIPAppender, each with the user-client class name CommCenter's
 * sandbox knows. QMUX on qmux1/qmux2 goes to the X55's QMI services over QRTR (coachz_bb_qmux.h); the sahara channel is a
 * device end that takes BBUpdater's images and drops them (coachz_bb_sahara.h): the X55 runs its own firmware, loaded by
 * umi_modem.c. Apple-private QMI (BSP activation, carrier files, chip info) is answered here (coachz_bb_data.h), the rest of
 * it QMI_ERR_NOT_SUPPORTED. pdp_ip0..3 carry QMAP muxes 1..4 of IP_HW0; CommCenter owns WDS and their addresses, this file
 * only watches WDS to know which mux carries which family.
 *
 * Ported from UniXNU/QcomBaseband dd0199cf, baseband/coachz_baseband.cpp and coachz_bb_pdp.cpp: Copyright (c) 2026,
 * Trogdor-ipadOS contributors (HoshinoYumeka, @chiba233), BSD-2-Clause. Differences: no eSIM (VINYL answers unsupported); no
 * IPA/DPM port setup, and a bind that names only a mux gets the X55's IP_HW0 endpoint {PCIe 3, 4}; every request is answered
 * (umi_bb_pending.h), and DMS reset/shutdown is taken to low power: the X55's bring-up, and after a link fault its bounded
 * restart, are umi_modem.c's service thread (umi_baseband.h), which also pulls uplink packets; services are published
 * before the modem is up and SAHARA's HELLO waits for it; Mav20's chip id (SDX55/X55).
 *
 * Threads: the modem's service thread owns MHI and QRTR and calls every umi_bb_* function; user threads only queue and wake
 * it. bb_lock covers the bridge, bb_pdp_lock the interfaces' queues; user memory is copied outside them and asynchronous
 * reads complete on a thread call. Logged: QMI header fields and counts, never TLV contents (no IMEI, IMSI, ICCID, number,
 * APN or address).
 */
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOPlatformExpert.h>
#include <kern/thread_call.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSerialize.h>
#include <string.h>
#include <sys/errno.h>
#include <sys/proc.h>
#include <sys/socket.h>
/* <net/if.h> is not C++-clean in xnu-12377 without BSD_BUILD; the KPI headers below are. */
#ifndef IFF_UP
#define IFF_UP 0x1
#define IFF_POINTOPOINT 0x10
#define IFF_RUNNING 0x40
#define IFF_MULTICAST 0x8000
#endif
#ifndef IFEF_NOAUTOIPV6LL
#define IFEF_NOAUTOIPV6LL 0x00002000u
#endif
#ifndef IFNAMSIZ
#define IFNAMSIZ 16
#endif
/* Size-only types <sys/sockio.h>'s SIOC* macros take sizeof of (xnu-12377 arm64). */
struct ifdevmtu {
	int ifdm_current;
	int ifdm_min;
	int ifdm_max;
};
struct ifreq {
	char ifr_name[IFNAMSIZ];
	union {
		struct sockaddr ifru_addr;
		struct sockaddr ifru_dstaddr;
		struct sockaddr ifru_broadaddr;
		struct ifdevmtu ifru_devmtu;
		short ifru_flags;
		int ifru_metric;
		int ifru_mtu;
		int ifru_phys;
		int ifru_media;
		caddr_t ifru_data;
	} ifr_ifru;
};
#ifndef ifr_mtu
#define ifr_mtu ifr_ifru.ifru_mtu
#endif
#ifndef ifr_devmtu
#define ifr_devmtu ifr_ifru.ifru_devmtu
#endif
struct ifaliasreq {
	char ifra_name[IFNAMSIZ];
	struct sockaddr ifra_addr;
	struct sockaddr ifra_broadaddr;
	struct sockaddr ifra_mask;
};
#include <sys/sockio.h>
/* The private media ioctl types are opaque outside BSD_BUILD (sizeof 40 and 44 on arm64). */
#undef SIOCGIFMEDIA32
#undef SIOCGIFMEDIA64
#define SIOCGIFMEDIA32 _IOWR('i', 56, char[40])
#define SIOCGIFMEDIA64 _IOWR('i', 56, char[44])
/* <netinet6/in6_var.h> pulls C++-unfriendly private headers; these are its ioctl numbers for this release
 * (sizeof(struct in6_ifreq) = 288, sizeof(struct in6_aliasreq) = 128 on arm64). */
#ifndef SIOCSIFADDR_IN6
#define SIOCSIFADDR_IN6 _IOW('i', 12, char[288])
#define SIOCSIFDSTADDR_IN6 _IOW('i', 14, char[288])
#define SIOCSIFNETMASK_IN6 _IOW('i', 22, char[288])
#define SIOCAIFADDR_IN6 _IOW('i', 26, char[128])
#endif
#include <netinet/in.h>
#include <stdint.h>
/* pdp_ip address installation from the WDS runtime settings: the IPv6 stack's own address ioctl.
 * CommCenter reads the interface address once, when the 0x2d reply is handled, so the address has to
 * be there before the reply is handed over (Apple's baseband owns the PDP interface's addresses). */
struct bb_in6_aliasreq {
  char ifra_name[IFNAMSIZ];
  struct sockaddr_in6 ifra_addr, ifra_dstaddr, ifra_prefixmask;
  int ifra_flags;
  struct { int64_t expire, preferred; uint32_t vltime, pltime; } ifra_lifetime;
};
static_assert(sizeof(bb_in6_aliasreq) == 128, "the kernel if6_aliasreq ioctl size");
#define BB_IN6_IFF_NODAD 0x0020u   // the network assigned this address; CommCenter's own configuration follows
extern "C" int in6_control(struct socket *, u_long, caddr_t, struct ifnet *, struct proc *);
extern "C" int in_control(struct socket *, u_long, caddr_t, struct ifnet *, struct proc *);
#include <sys/kpi_mbuf.h>
#include <net/if_types.h>
#include <net/kpi_interface.h>
#include <net/kpi_protocol.h>
#include "../../bsd/dev/board/coachz_bb_qmux.h"
#include "../../bsd/dev/board/coachz_bb_sahara.h"
#include "../../bsd/dev/board/coachz_bb_control.h"
#include "../../bsd/dev/board/coachz_bb_channels.h"
#include "../../bsd/dev/board/coachz_bb_data.h"
#include "../../bsd/dev/board/hakios.uim_status.h"
#include "../../bsd/dev/board/hakios.wds_binding.h"
#include "../../bsd/dev/board/coachz_bb_pdp.h"
#include <miscfs/devfs/devfs.h>
#include <sys/conf.h>
#include <sys/proc.h>
#include <sys/uio.h>
#include "../../bsd/dev/board/hakios_imsrtp_abi.h"
#include "../../bsd/dev/board/umi_baseband.h"
#include "../../bsd/dev/board/umi_bb_pending.h"

extern "C" void hakios_tl(const char *format, ...) __printflike(1, 2);
#define BB_LOG(...) hakios_tl("ALIOTH BB: " __VA_ARGS__)

#define BB_FRAME_MAX (64u * 1024u)       // one read or write: a QMUX frame, a SAHARA packet or a READ_DATA answer
// Frames waiting for ABM, per channel. With 64 the reference lost boot-time indications and CommCenter reset the baseband.
#define BB_QUEUE 1024u
#define BB_READS 8u                      // asynchronous reads waiting for a frame, per channel
#define BB_TX 128u                       // QMI messages waiting for the modem's thread
#define BB_SYNC_READ_SECONDS 30u
#define BB_SVC_UIM 0x0bu
#define BB_SVC_WDA 0x1au
#define BB_SVC_VINYL 0xe5u
#define BB_QMAP_MAX 32768u               // umi_modem_mhi.inc MD_PACKET: one IP_HW0 transfer
#define BB_PDP_QUEUE 128u
/* iOS 27's CommCenter opens ~20 NAS QMI clients; the SDX55M NAS service over QRTR exhausts at ~12 source ports
 * (QMI_ERR_CLIENT_IDS_EXHAUSTED) and then stops answering. NAS logical clients share this small set of physical
 * QRTR ports; transactions are remapped uniquely per wire port and indications are copied to every client mapped
 * to that port. WDS/UIM/DMS keep one port per client (their per-client modem state matters). */
#define BB_NAS_MUX_BASE 0x4300u
#define BB_NAS_MUX_PORTS 8u

// The SAHARA image the device end asks for: SBL1 (Qualcomm image id 0x15), the first a boot loader requests.
static const uint32_t bb_sahara_images[] = { 0x15 };

namespace {
struct bb_frame { uint32_t len; uint8_t *data; };
struct bb_read { OSAsyncReference64 reference; IOMemoryDescriptor *memory; uint32_t len; void *owner; };
struct bb_channel {
  bb_frame frames[BB_QUEUE];
  uint32_t head, count;
  bb_read reads[BB_READS];
  uint32_t reads_waiting;
  void *owner;
  uint32_t opens, frames_in, frames_out, frames_dropped, bytes_in, bytes_out;
};
struct bb_tx { uint32_t local_port, node, port, len; uint8_t *data; };
struct bb_pdp_if {
  ifnet_t ifp;
  uint32_t families, blocked, owned_families;   // owned: installed by the bridge from a 0x2d answer
  uint64_t tx, rx, dropped, bytes_out, bytes_in;
  uint8_t dad_addrs[4][16];
  uint8_t dad_prefixes[4];
  uint32_t dad_count;
  uint32_t dad_last_ms;
  uint8_t dad_v6[17];      // the 0x2d runtime-settings candidate, when no ifaddr has appeared yet
  uint32_t dad_v6_at;      // when dad_v6 was first seen for this activation (0: none)
};
}

static IOLock *bb_lock, *bb_pdp_lock;
static thread_call_t bb_complete_call, bb_reset_msg_call, bb_ready_call;
static struct cbq_bridge bb_qmux;
static struct cbs_device bb_sahara;
static struct cbc_state bb_control;
static bb_channel bb_ch[CBH_PUBLISHED];
static bb_tx bb_txq[BB_TX];
static uint32_t bb_tx_head, bb_tx_count, bb_tx_dropped;
static int bb_published;
static uint32_t bb_private_seen[64], bb_private_count, bb_ctl_logged, bb_activations;
static uint8_t bb_out[BB_FRAME_MAX];     // answers built under bb_lock
static struct cbp_client bb_pdp_clients[CBQ_MAX_CLIENTS];
static uint32_t bb_pdp_owners[CBQ_MAX_CLIENTS];
static enum wds_binding bb_wds_bindings[CBQ_MAX_CLIENTS];
// The subscription each NAS client bound to (NAS Bind Subscription 0x45): NAS indications are copied per
// wire port, so clients of the two SIMs must not share one or each line hears the other's registration.
static uint8_t bb_nas_sub[CBQ_MAX_CLIENTS];
static bool bb_nas_sub_known[CBQ_MAX_CLIENTS];   // (0 is a valid subscription: the primary)
static uint32_t bb_wds_stop_at[CBQ_MAX_CLIENTS];   // when this client's Stop Network was sent (bb_lock)
// The last handle a mux (1..4) won, with its profile: after an ABM reset the context comes back on a
// NEW cid, its Start gets 205, and the call it asks for is the one this handle already names.
static uint32_t bb_wds_mux_handle[5], bb_wds_mux_handle_at[5], bb_wds_mux_profile[5];
static uint8_t bb_wds_borrowed[CBQ_MAX_CLIENTS];   // this client was answered with the mux 1 handle
// An Internet Start the X55 refuses with a "not ready / busy" reason is retried here, with the
// host's txn kept pending, so the host never sees an error that makes it drop the context.
static uint8_t bb_wds_retry_sdu[CBQ_MAX_CLIENTS][192];
static uint16_t bb_wds_retry_len[CBQ_MAX_CLIENTS], bb_wds_retry_txn[CBQ_MAX_CLIENTS];
static uint32_t bb_wds_retry_at[CBQ_MAX_CLIENTS], bb_wds_retry_count[CBQ_MAX_CLIENTS];
static uint8_t bb_wds_internet[CBQ_MAX_CLIENTS];
static bool bb_wds_secondary_ok;                   // wds_secondary_start_ok=1: a secondary Start gets the Internet handle
static uint32_t bb_wds_start_profile;               // wds_start_profile=N: Start Network's profile index rewritten to N
static bool bb_wds_bind_before;                     // wds_bind_before_start=1: 0xa2/0xaf/0xb0 before the Start
static uint16_t bb_wds_b0_txn[CBQ_MAX_CLIENTS];
static uint32_t bb_wds_reset_at;                    // when ABM last reset the baseband (0: never)
static uint32_t bb_wds_not_before[CBQ_MAX_CLIENTS]; // a Start held until this time (after a reset)
static bool bb_wds_internet_force_family;   // wds_internet_force_family=1: 0x4d=4 + 0x19=4 at an Internet Start
static bool bb_wds_cached_handle;           // wds_cached_handle=1: answer a same mux/profile Start with the cached handle
// The fallback Bind Subscription follows the one iOS bound last (1 until it binds one): with two SIMs a
// client of the second line must not be forced to the first.
static uint8_t bb_wds_bind_sub[14] = {
  0x00, 0xaf, 0xfe, 0xaf, 0x00, 0x07, 0x00,
  0x01, 0x04, 0x00, 0x01, 0x00, 0x00, 0x00
};
static uint32_t bb_last_host_sub = 1;
// One WDS Start Network to the X55 at a time: its WDS blocks on the first start (no answer at all) and answers the ones
// behind it "device not ready" (0x1a); several in flight ended with the modem resetting. Starts of other clients wait
// here, in order, until the one in flight is answered (or a Stop on its port is). After 15 s without an answer the
// gate is given up and the waiting ones are answered here instead of sent (a Start timeout never restarts the
// modem). wds_serial=0 turns it off.
#define BB_WDS_HELD 8u
#define BB_WDS_HELD_BYTES 192u
#define BB_WDS_START_MS 15000u
#define BB_WDS_STOP_MS 16000u    /* a Stop without an answer this long is a wedge, and the modem is restarted;
                                 * the UBP deadline for a Stop is 15 s (the X55 answered at ~8 s with error 3) */
#define BB_WDS_WEDGE_MS 1000u
struct bb_wds_held_entry { uint8_t used, channel, rewrite_19, wait_internet; uint16_t txn; uint32_t local_port, node, port, cid, len; uint8_t sdu[BB_WDS_HELD_BYTES]; };
static struct bb_wds_held_entry bb_wds_held[BB_WDS_HELD];
static uint32_t bb_wds_held_head, bb_wds_held_count;
static bool bb_wds_start_busy, bb_wds_serial = true;
static uint32_t bb_wds_start_port, bb_wds_start_at;
static uint16_t bb_wds_start_txn;
// A new Start waits while the Stop of that client has no answer: sent anyway, it is what the X55 was seen
// hanging on (its WDS then stops answering every client until it resets).
static bool bb_wds_start_blocked;
static void bb_wds_note_failure(uint32_t slot);
static uint32_t bb_wds_start_blocked_at;
// The next Start of a client is held this long after its Stop answered: the client's own call state may
// need the time, and a Start 63 ms after the Stop answer was the one the X55 never answered.
static uint32_t bb_wds_start_not_before, bb_wds_restart_delay = 1500u;
// A WDS request the X55 never answered (the Stop after a call is what wedges it): the driver is asked to
// take the link down and bring the modem up again, which is a real restart now that DMA is reused.
static volatile uint32_t bb_wds_wedged_at;
static bb_pdp_if bb_pdp_ifaces[CBP_INTERFACES];
static uint32_t bb_pdp_next;
// IP_HW0 is raw IP over QMAP (5): set by the kernel (umi_bb_link) and kept unless ABM's own WDA request changes it.
static bool bb_link_ok;
// BBUpdater pushes SBL with sendImage on pbl, then opens sahara and waits 40 s for the loaded SBL's HELLO. Here the HELLO
// also waits for the X55's QRTR services: a booted baseband is one whose QMI answers.
static bool bb_boot_image_sent, bb_hello_wanted, bb_modem_ready;
static void bb_set_bootstage(int32_t stage, bool notify);
static void bb_announce_ready(void);
static void bb_reset_detected_notify(unsigned delay_ms);
// Who asked for the 0xE3FF8000 reset event, for the milestone (the details are lost with the log).
static const char *bb_reset_reason = "unknown";
// The X55's transport died (umi_bb_modem_lost) and has not come back (umi_bb_modem_ready): ABM's QMUX
// requests are dropped without a reply so its own ATCS timer fires and CommCenter resets the baseband
// (v29t: 25 s to "Reset requested"; with a synthetic error answer it never does). Never derived from
// bb_modem_ready, which is false during every boot: only a fault sets this.
static bool bb_transport_lost;
static uint32_t bb_lost_drops;           // host QMUX frames dropped because of it
static struct ubp bb_pending;            // requests forwarded to the X55 and not answered yet
static uint8_t bb_fix[2048];             // a request as the X55 gets it, when the bridge changed it
static uint8_t bb_wda_req[2048];          // WDA Set Data Format with aggregation (5) for the X55
static uint32_t bb_wda_ul[CBQ_MAX_CLIENTS], bb_wda_dl[CBQ_MAX_CLIENTS]; // what ABM asked for, echoed back
static uint8_t bb_nas[256];              // NAS 0x33 with the modem-ims voice domain rewritten
static uint32_t bb_endpoint_fixes, bb_req_lines;
#define BB_REQ_LINES 800u                // per-request trace budget (req, rsp, local answers, timeouts)

static uint32_t bb_now_ms(void)
{
  uint64_t ticks, ns;
  clock_get_uptime(&ticks);
  absolutetime_to_nanoseconds(ticks, &ns);
  return (uint32_t)(ns / 1000000u);
}

#include "../../bsd/dev/board/umi_gnss.inc"
#include "../../bsd/dev/board/umi_voice.inc"
static void bb_push(uint32_t channel, const uint8_t *data, uint32_t len); /* used by umi_ims.inc */

// ------------------------------------------------------------------ /dev/hakios-imsrtp (+ -data) for userland VoLTE RTP media
#define IMSRTP_RING_LEN    32u
#define IMSRTP_RX_RING_LEN 64u
#define IMSRTP_RX_PKT_MAX  1460u

struct imsrtp_rx_slot {
  uint16_t len;
  uint8_t  data[IMSRTP_RX_PKT_MAX];
};

static IOLock *imsrtp_dev_lock;
static struct hakios_imsrtp_event imsrtp_ring[IMSRTP_RING_LEN];
static uint32_t imsrtp_ring_head, imsrtp_ring_count;
static struct hakios_imsrtp_route imsrtp_route;
static volatile uint32_t imsrtp_route_active_fast;
static struct imsrtp_rx_slot *imsrtp_rx_ring;
static uint32_t imsrtp_rx_head, imsrtp_rx_count;
static uint32_t imsrtp_rx_tapped, imsrtp_rx_dropped, imsrtp_tx_sent, imsrtp_tx_err;
static uint16_t imsrtp_ipv4_id;
static int imsrtp_dev_ready;

static errno_t bb_pdp_enqueue(ifnet_t ifp, mbuf_t m);

static void imsrtp_dev_push(const struct hakios_imsrtp_event *ev)
{
  if (!imsrtp_dev_lock || !ev) return;
  IOLockLock(imsrtp_dev_lock);
  if (imsrtp_ring_count == IMSRTP_RING_LEN) {
    imsrtp_ring_head = (imsrtp_ring_head + 1u) % IMSRTP_RING_LEN;
    imsrtp_ring_count--;
  }
  imsrtp_ring[(imsrtp_ring_head + imsrtp_ring_count) % IMSRTP_RING_LEN] = *ev;
  imsrtp_ring_count++;
  IOLockWakeup(imsrtp_dev_lock, &imsrtp_ring, false);
  IOLockUnlock(imsrtp_dev_lock);
}

static bool imsrtp_rx_try_tap(uint32_t version, const uint8_t *ip, uint32_t n)
{
  if (!imsrtp_route_active_fast || !imsrtp_dev_lock || !imsrtp_rx_ring) return false;
  uint32_t hdr_len = 0;
  uint16_t dport = 0, ulen = 0;
  if (version == 6u) {
    if (n < 48u || ip[6] != 17u) return false;
    hdr_len = 40u;
    dport = (uint16_t)(((uint16_t)ip[42] << 8) | ip[43]);
    ulen  = (uint16_t)(((uint16_t)ip[44] << 8) | ip[45]);
  } else if (version == 4u) {
    if (n < 28u || ip[9] != 17u) return false;
    hdr_len = (uint32_t)(ip[0] & 0x0fu) * 4u;
    if (hdr_len < 20u || n < hdr_len + 8u) return false;
    dport = (uint16_t)(((uint16_t)ip[hdr_len + 2u] << 8) | ip[hdr_len + 3u]);
    ulen  = (uint16_t)(((uint16_t)ip[hdr_len + 4u] << 8) | ip[hdr_len + 5u]);
  } else {
    return false;
  }

  IOLockLock(imsrtp_dev_lock);
  if (!imsrtp_route.active || imsrtp_route.local_port == 0) {
    IOLockUnlock(imsrtp_dev_lock);
    return false;
  }
  const uint16_t lp = imsrtp_route.local_port;
  if (dport != lp) {
    IOLockUnlock(imsrtp_dev_lock);
    return false;
  }
  {
    const uint32_t avail = n - (hdr_len + 8u);
    uint32_t pay_len = (ulen >= 8u && hdr_len + ulen <= n) ? (uint32_t)(ulen - 8u) : avail;
    if (pay_len > IMSRTP_RX_PKT_MAX) pay_len = IMSRTP_RX_PKT_MAX;
    if (pay_len > 0) {
      if (imsrtp_rx_count == IMSRTP_RX_RING_LEN) {
        imsrtp_rx_head = (imsrtp_rx_head + 1u) % IMSRTP_RX_RING_LEN;
        imsrtp_rx_count--;
        imsrtp_rx_dropped++;
      }
      struct imsrtp_rx_slot *slot = &imsrtp_rx_ring[(imsrtp_rx_head + imsrtp_rx_count) % IMSRTP_RX_RING_LEN];
      slot->len = (uint16_t)pay_len;
      memcpy(slot->data, ip + hdr_len + 8u, pay_len);
      imsrtp_rx_count++;
      imsrtp_rx_tapped++;
      IOLockWakeup(imsrtp_dev_lock, &imsrtp_rx_ring, false);
    }
  }
  IOLockUnlock(imsrtp_dev_lock);
  return true;
}

static uint32_t imsrtp_csum_add(uint32_t sum, const uint8_t *buf, uint32_t len)
{
  uint32_t i = 0;
  for (; i + 1u < len; i += 2u) sum += ((uint32_t)buf[i] << 8) | buf[i + 1u];
  if (i < len) sum += (uint32_t)buf[i] << 8;
  return sum;
}

static uint16_t imsrtp_csum_finish(uint32_t sum)
{
  while (sum >> 16) sum = (sum & 0xffffu) + (sum >> 16);
  return (uint16_t)(~sum & 0xffffu);
}

static int imsrtp_dev_open(dev_t, int, int, struct proc *) { return 0; }

static int imsrtp_dev_close(dev_t dev, int, int, struct proc *)
{
  if (minor(dev) == 1 && imsrtp_dev_lock) {
    IOLockLock(imsrtp_dev_lock);
    if (imsrtp_route.active) {
      BB_LOG("imsrtp-data: closed while active (rx_tap=%u drop=%u tx=%u err=%u)\n",
             imsrtp_rx_tapped, imsrtp_rx_dropped, imsrtp_tx_sent, imsrtp_tx_err);
      bzero(&imsrtp_route, sizeof imsrtp_route);
      imsrtp_route_active_fast = 0;
      imsrtp_rx_head = imsrtp_rx_count = 0;
      IOLockWakeup(imsrtp_dev_lock, &imsrtp_rx_ring, false);
    }
    IOLockUnlock(imsrtp_dev_lock);
  }
  return 0;
}

static int imsrtp_dev_read(dev_t dev, struct uio *uio, int ioflag)
{
  if (!imsrtp_dev_lock) return ENXIO;
  if (minor(dev) == 1) {
    if (!imsrtp_rx_ring) return ENXIO;
    uint8_t pkt[IMSRTP_RX_PKT_MAX];
    uint16_t plen = 0;
    IOLockLock(imsrtp_dev_lock);
    while (imsrtp_rx_count == 0) {
      if (!imsrtp_route.active) {
        IOLockUnlock(imsrtp_dev_lock);
        return 0; /* clean EOF when call stops */
      }
      if (ioflag & IO_NDELAY) {
        IOLockUnlock(imsrtp_dev_lock);
        return EWOULDBLOCK;
      }
      int w = IOLockSleep(imsrtp_dev_lock, &imsrtp_rx_ring, THREAD_ABORTSAFE);
      if (w == THREAD_INTERRUPTED) {
        IOLockUnlock(imsrtp_dev_lock);
        return EINTR;
      }
    }
    struct imsrtp_rx_slot *slot = &imsrtp_rx_ring[imsrtp_rx_head];
    plen = slot->len;
    memcpy(pkt, slot->data, plen);
    imsrtp_rx_head = (imsrtp_rx_head + 1u) % IMSRTP_RX_RING_LEN;
    imsrtp_rx_count--;
    IOLockUnlock(imsrtp_dev_lock);
    if ((user_ssize_t)plen > uio_resid(uio)) plen = (uint16_t)uio_resid(uio);
    return uiomove((caddr_t)pkt, (int)plen, uio);
  }

  if (uio_resid(uio) < (user_ssize_t)sizeof(struct hakios_imsrtp_event)) return EINVAL;
  struct hakios_imsrtp_event ev;
  IOLockLock(imsrtp_dev_lock);
  while (imsrtp_ring_count == 0) {
    if (ioflag & IO_NDELAY) {
      IOLockUnlock(imsrtp_dev_lock);
      return EWOULDBLOCK;
    }
    int w = IOLockSleep(imsrtp_dev_lock, &imsrtp_ring, THREAD_ABORTSAFE);
    if (w == THREAD_INTERRUPTED) {
      IOLockUnlock(imsrtp_dev_lock);
      return EINTR;
    }
  }
  ev = imsrtp_ring[imsrtp_ring_head];
  imsrtp_ring_head = (imsrtp_ring_head + 1u) % IMSRTP_RING_LEN;
  imsrtp_ring_count--;
  IOLockUnlock(imsrtp_dev_lock);
  return uiomove((caddr_t)&ev, (int)sizeof(ev), uio);
}

static int imsrtp_dev_write(dev_t dev, struct uio *uio, int)
{
  if (minor(dev) != 1 || !imsrtp_dev_lock) return ENODEV;
  const user_ssize_t req = uio_resid(uio);
  if (req < 2 || req > 1401) return EINVAL;
  uint8_t ubuf[1404];
  int err = uiomove((caddr_t)ubuf, (int)req, uio);
  if (err) return err;

  struct hakios_imsrtp_route r;
  IOLockLock(imsrtp_dev_lock);
  r = imsrtp_route;
  IOLockUnlock(imsrtp_dev_lock);
  if (!r.active || !r.local_port || !r.remote_port) return ENETDOWN;
  if (!bb_pdp_ifaces[1].ifp) return ENETDOWN;

  const bool is_rtcp = (ubuf[0] & HAKIOS_IMSRTP_DATA_RTCP) != 0;
  const uint8_t *pay = ubuf + 1;
  const uint32_t pay_len = (uint32_t)(req - 1);
  const uint16_t sport = is_rtcp ? (uint16_t)(r.local_port + 1u) : r.local_port;
  const uint16_t dport = is_rtcp ? (r.remote_rtcp ? r.remote_rtcp : (uint16_t)(r.remote_port + 1u)) : r.remote_port;
  const uint16_t ulen = (uint16_t)(8u + pay_len);

  uint8_t pkt[1500];
  uint32_t total = 0;
  if (r.ip_version == 6u) {
    bzero(pkt, 48u);
    pkt[0] = 0x60; pkt[1] = 0x00; /* IPv6, TC=0 Flow=0 */
    pkt[4] = (uint8_t)(ulen >> 8); pkt[5] = (uint8_t)ulen;
    pkt[6] = 17u; pkt[7] = 64u;
    memcpy(pkt + 8, r.local_ip, 16u);
    memcpy(pkt + 24, r.remote_ip, 16u);
    pkt[40] = (uint8_t)(sport >> 8); pkt[41] = (uint8_t)sport;
    pkt[42] = (uint8_t)(dport >> 8); pkt[43] = (uint8_t)dport;
    pkt[44] = (uint8_t)(ulen >> 8);  pkt[45] = (uint8_t)ulen;
    memcpy(pkt + 48, pay, pay_len);
    uint32_t sum = 0;
    sum = imsrtp_csum_add(sum, r.local_ip, 16u);
    sum = imsrtp_csum_add(sum, r.remote_ip, 16u);
    sum += (uint32_t)ulen + 17u;
    sum = imsrtp_csum_add(sum, pkt + 40, ulen);
    uint16_t csum = imsrtp_csum_finish(sum);
    if (csum == 0) csum = 0xffffu;
    pkt[46] = (uint8_t)(csum >> 8); pkt[47] = (uint8_t)csum;
    total = 48u + pay_len;
  } else if (r.ip_version == 4u) {
    const uint16_t tlen = (uint16_t)(28u + pay_len);
    const uint16_t id = ++imsrtp_ipv4_id;
    bzero(pkt, 28u);
    pkt[0] = 0x45; pkt[1] = 0xb8;
    pkt[2] = (uint8_t)(tlen >> 8); pkt[3] = (uint8_t)tlen;
    pkt[4] = (uint8_t)(id >> 8);   pkt[5] = (uint8_t)id;
    pkt[6] = 0x40; pkt[8] = 64u;   pkt[9] = 17u;
    memcpy(pkt + 12, r.local_ip, 4u);
    memcpy(pkt + 16, r.remote_ip, 4u);
    uint16_t hcsum = imsrtp_csum_finish(imsrtp_csum_add(0, pkt, 20u));
    pkt[10] = (uint8_t)(hcsum >> 8); pkt[11] = (uint8_t)hcsum;
    pkt[20] = (uint8_t)(sport >> 8); pkt[21] = (uint8_t)sport;
    pkt[22] = (uint8_t)(dport >> 8); pkt[23] = (uint8_t)dport;
    pkt[24] = (uint8_t)(ulen >> 8);  pkt[25] = (uint8_t)ulen;
    memcpy(pkt + 28, pay, pay_len);
    uint32_t sum = 0;
    sum = imsrtp_csum_add(sum, r.local_ip, 4u);
    sum = imsrtp_csum_add(sum, r.remote_ip, 4u);
    sum += 17u + (uint32_t)ulen;
    sum = imsrtp_csum_add(sum, pkt + 20, ulen);
    uint16_t csum = imsrtp_csum_finish(sum);
    if (csum == 0) csum = 0xffffu;
    pkt[26] = (uint8_t)(csum >> 8); pkt[27] = (uint8_t)csum;
    total = 28u + pay_len;
  } else {
    return EINVAL;
  }

  mbuf_t m = nullptr;
  if (mbuf_allocpacket(MBUF_DONTWAIT, total, nullptr, &m) || !m) {
    imsrtp_tx_err++;
    return ENOBUFS;
  }
  if (mbuf_copyback(m, 0, total, pkt, MBUF_DONTWAIT)) {
    mbuf_freem(m);
    imsrtp_tx_err++;
    return ENOBUFS;
  }
  errno_t rc = bb_pdp_enqueue(bb_pdp_ifaces[1].ifp, m);
  if (rc) { imsrtp_tx_err++; return rc; }
  if (imsrtp_tx_sent == 0) {
    BB_LOG("imsrtp-data: tx #1 v%u total=%u %u->%u csum=%02x%02x rtp=%02x%02x%02x%02x\n",
           r.ip_version, total, sport, dport,
           r.ip_version == 6u ? pkt[46] : pkt[26], r.ip_version == 6u ? pkt[47] : pkt[27],
           pay_len > 0 ? pay[0] : 0, pay_len > 1 ? pay[1] : 0,
           pay_len > 2 ? pay[2] : 0, pay_len > 3 ? pay[3] : 0);
  }
  imsrtp_tx_sent++;
  return 0;
}

static int imsrtp_dev_ioctl(dev_t dev, u_long cmd, caddr_t data, int, struct proc *)
{
  if (minor(dev) != 1 || !imsrtp_dev_lock) return ENOTTY;
  if (cmd != HAKIOS_IMSRTP_SET_ROUTE || !data) return ENOTTY;
  const struct hakios_imsrtp_route *nr = (const struct hakios_imsrtp_route *)data;
  IOLockLock(imsrtp_dev_lock);
  if (nr->active) {
    imsrtp_route = *nr;
    imsrtp_rx_head = imsrtp_rx_count = 0;
    imsrtp_rx_tapped = imsrtp_rx_dropped = imsrtp_tx_sent = imsrtp_tx_err = 0;
    imsrtp_route_active_fast = 1;
    BB_LOG("imsrtp-data: route ON v%u local_port=%u remote_port=%u rtcp=%u\n",
           nr->ip_version, nr->local_port, nr->remote_port, nr->remote_rtcp);
  } else {
    BB_LOG("imsrtp-data: route OFF (rx_tap=%u drop=%u tx=%u err=%u)\n",
           imsrtp_rx_tapped, imsrtp_rx_dropped, imsrtp_tx_sent, imsrtp_tx_err);
    bzero(&imsrtp_route, sizeof imsrtp_route);
    imsrtp_route_active_fast = 0;
    imsrtp_rx_head = imsrtp_rx_count = 0;
    IOLockWakeup(imsrtp_dev_lock, &imsrtp_rx_ring, false);
  }
  IOLockUnlock(imsrtp_dev_lock);
  return 0;
}

static const struct cdevsw imsrtp_cdevsw = {
  .d_open = imsrtp_dev_open,
  .d_close = imsrtp_dev_close,
  .d_read = imsrtp_dev_read,
  .d_write = imsrtp_dev_write,
  .d_ioctl = imsrtp_dev_ioctl,
  .d_stop = eno_stop,
  .d_reset = eno_reset,
  .d_ttys = nullptr,
  .d_select = eno_select,
  .d_mmap = eno_mmap,
  .d_strategy = eno_strat,
  .d_type = 0,
};

static void imsrtp_dev_init(void)
{
  if (imsrtp_dev_ready) return;
  imsrtp_dev_lock = IOLockAlloc();
  if (!imsrtp_dev_lock) return;
  imsrtp_rx_ring = static_cast<struct imsrtp_rx_slot *>(
      IOMallocZero(sizeof(struct imsrtp_rx_slot) * IMSRTP_RX_RING_LEN));
  int major = cdevsw_add(-1, &imsrtp_cdevsw);
  if (major >= 0 &&
      devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "hakios-imsrtp") != nullptr &&
      devfs_make_node(makedev(major, 1), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "hakios-imsrtp-data") != nullptr) {
    imsrtp_dev_ready = 1;
    BB_LOG("/dev/hakios-imsrtp + /dev/hakios-imsrtp-data ready for VoLTE RTP media daemon\n");
  }
}

#include "../../bsd/dev/board/umi_ims.inc"

// ------------------------------------------------- LTE VoPS override (boot argument umi_vops=1)
/* CommCenter's "Ims Voice Support on LTE" capability has one input: TLV 0x21 ("LTE Voice Support", u8)
 * of the NAS System Info indication (0x4E) or of a Get System Info response (0x4D). The X55 reports 0,
 * so CommCenter keeps IMS voice out of Bambi's services mask and registers sms only. With umi_vops=1
 * -- off unless the boot argument says so -- the bridge rewrites that one value byte to 1 in its own
 * copy of the frame on the way to iOS (cbq_from_modem's copy, not the modem's SDU). Only NAS, only
 * while the message carries the LTE system/service info (TLV 0x14/0x19, i.e. an LTE camp) and only
 * when TLV 0x21 is present; lengths, every other TLV (emergency ones included) and the modem side are
 * untouched. One line the first time it applies; bb_report carries the count. */
static bool bb_vops_on, bb_vops_logged;
static uint32_t bb_vops_flips;

static void bb_vops_claim(uint32_t service, uint8_t *frame, uint32_t len)
{
  if (!bb_vops_on || service != CBD_SVC_NAS || len < CBQ_HDR + 7u) return;
  uint8_t *sdu = frame + CBQ_HDR;
  const uint32_t n = len - CBQ_HDR;
  const uint32_t message = umi_ims_rd16(sdu + 3);
  if (!((sdu[0] == CBQ_QMI_INDICATION && message == 0x004eu) ||
        (sdu[0] == CBQ_QMI_RESPONSE && message == 0x004du)))
    return;
  uint32_t other = 0;
  // LTE System Info (0x14) or LTE Service Info (0x19): no LTE camp, no voice claim.
  if (!umi_ims_find(sdu, n, 0x14u, &other) && !umi_ims_find(sdu, n, 0x19u, &other)) return;
  uint32_t tlv_len = 0;
  uint8_t *v = (uint8_t *)umi_ims_find(sdu, n, 0x21u, &tlv_len);
  if (!v || tlv_len != 1u || v[0] == 1u) return;
  const uint32_t was = v[0];
  v[0] = 1u;
  bb_vops_flips++;
  if (!bb_vops_logged) {
    bb_vops_logged = true;
    hakios_tl("umi_vops: forcing LTE VoPS supported (msg 0x%04x tlv 0x%02x was %u)\n", message, 0x21u, was);
  }
}

// ------------------------------------------------------------------ queues (bb_lock held)
static void bb_complete(thread_call_param_t, thread_call_param_t);

// Probe: QMI header fields of each message, never TLV contents. UIM, WDA and WDS print every message; other services the
// first 6 of a kind, then each power of two. A budget keeps the log from filling.
#define BB_TRACE_KINDS 512u
#define BB_TRACE_BUDGET 4000u
static uint64_t bb_trace_key[BB_TRACE_KINDS];
static uint32_t bb_trace_count[BB_TRACE_KINDS], bb_trace_lines, bb_trace_held;
static void bb_trace(const char *dir, uint32_t channel, uint32_t service, uint32_t cid, const uint8_t *sdu, uint32_t n)
{
  if (!service || n < 7u) return;   // CTL has its own SDU layout and its own lines
  const uint32_t type = sdu[0], txn = cbd_rd16(sdu + 1), message = cbd_rd16(sdu + 3);
  const uint32_t error = type == 2u ? (cbd_sdu_ok(sdu, n) ? cbd_error(sdu, n) : 0xfffeu) : 0u;
  const uint64_t key = 1u + ((uint64_t)((uint32_t)dir[0] << 8 | (uint32_t)dir[1]) << 48 | (uint64_t)service << 40 |
    (uint64_t)type << 32 | (uint64_t)message << 16 | error);
  uint32_t count = 0;
  for (uint32_t i = 0, at = (uint32_t)(key * 0x9e3779b97f4a7c15ull >> 55) % BB_TRACE_KINDS; i < BB_TRACE_KINDS;
       i++, at = (at + 1) % BB_TRACE_KINDS) {
    if (bb_trace_key[at] != key && bb_trace_key[at]) continue;
    bb_trace_key[at] = key;
    count = ++bb_trace_count[at];
    break;
  }
  const bool always = service == BB_SVC_UIM || service == BB_SVC_WDA || service == CBD_SVC_WDS;
  if (!always && count > 6u && (count & (count - 1u))) return;
  if (bb_trace_lines >= BB_TRACE_BUDGET) { bb_trace_held++; return; }
  bb_trace_lines++;
  BB_LOG("qmi: %s ch %u svc 0x%x cid %u type %u msg 0x%x txn %u len %u err 0x%x n %u t %u\n",
         dir, channel, service, cid, type, message, txn, n, error, count, bb_now_ms());
}
// A QMUX frame (I/F type 1, length, flags, service, client id, then the SDU).
static void bb_trace_frame(const char *dir, uint32_t channel, const uint8_t *frame, uint32_t len)
{
  if (len >= CBQ_HDR + 7u && frame[0] == 1u) bb_trace(dir, channel, frame[4], frame[5], frame + CBQ_HDR, len - CBQ_HDR);
}

static void bb_push(uint32_t channel, const uint8_t *data, uint32_t len)
{
  if (channel == CBH_QMUX1 || channel == CBH_QMUX2) bb_trace_frame("to-host", channel == CBH_QMUX1 ? 1u : 2u, data, len);
  bb_channel *c = &bb_ch[channel];
  uint8_t *copy = len && len <= BB_FRAME_MAX ? static_cast<uint8_t *>(IOMallocData(len)) : nullptr;
  if (!copy || c->count == BB_QUEUE) {
    if (copy) IOFreeData(copy, len);
    if (c->frames_dropped < 32u)
      BB_LOG("dropped frame for ABM on channel %u (%s, %u queued, %u bytes) svc 0x%x type %u msg 0x%x\n", channel,
             copy ? "queue full" : "no memory", c->count, len, len > 4 ? data[4] : 0u, len > CBQ_HDR ? data[CBQ_HDR] : 0u,
             len > CBQ_HDR + 4 ? (uint32_t)(data[CBQ_HDR + 3] | data[CBQ_HDR + 4] << 8) : 0u);
    c->frames_dropped++;
    return;
  }
  memcpy(copy, data, len);
  c->frames[(c->head + c->count++) % BB_QUEUE] = { len, copy };
  c->frames_out++;
  c->bytes_out += len;
  IOLockWakeup(bb_lock, c, false);
  if (c->reads_waiting && bb_complete_call) thread_call_enter(bb_complete_call);
}

static bb_frame bb_pop(uint32_t channel)
{
  bb_channel *c = &bb_ch[channel];
  bb_frame f = { 0, nullptr };
  if (!c->count) return f;
  f = c->frames[c->head];
  c->head = (c->head + 1) % BB_QUEUE;
  c->count--;
  return f;
}

static void bb_flush(uint32_t channel)
{
  for (bb_frame f = bb_pop(channel); f.data; f = bb_pop(channel)) IOFreeData(f.data, f.len);
}

// A QMI message for the X55, sent by the modem's thread from umi_bb_poll.
static bool bb_queue_tx(uint32_t local_port, uint32_t node, uint32_t port, const uint8_t *data, uint32_t len)
{
  uint8_t *copy = len ? static_cast<uint8_t *>(IOMallocData(len)) : nullptr;
  if (!copy || bb_tx_count == BB_TX) {
    if (copy) IOFreeData(copy, len);
    bb_tx_dropped++;
    return false;
  }
  memcpy(copy, data, len);
  bb_txq[(bb_tx_head + bb_tx_count++) % BB_TX] = { local_port, node, port, len, copy };
  return true;
}

// ------------------------------------------------------------------ every request answered (bb_lock held)
static uint32_t bb_qmux_channel(uint32_t qmux) { return qmux == 0 ? CBH_QMUX1 : CBH_QMUX2; }

// The answer ABM gets for a request nobody else answers: its transaction and message, result `error`.
static void bb_answer_error(uint32_t qmux, uint32_t service, uint32_t cid, uint32_t txn, uint32_t message, uint32_t error, const char *why)
{
  const uint32_t n = cbq_private_message(CBQ_QMI_RESPONSE, txn, message, service, cid, error, nullptr, 0, bb_out, sizeof bb_out);
  if (n) bb_push(bb_qmux_channel(qmux), bb_out, n);
  if (bb_req_lines++ < BB_REQ_LINES)
    BB_LOG("req svc 0x%x msg 0x%x txn %u cid %u answered here: error 0x%x (%s)\n", service, message, txn, cid, error, why);
}

#include "../../bsd/dev/board/umi_cellinfo.inc"

// The subscription of a NAS client (1, the primary, until iOS binds one; 0 is valid).
static uint32_t bb_nas_subscription(uint32_t slot)
{
  return slot < CBQ_MAX_CLIENTS && bb_nas_sub_known[slot] ? bb_nas_sub[slot] : 1u;
}

// The wire port of a NAS client: four ports per subscription (the X55 NAS source ports are few).
static uint32_t bb_nas_wire_index(uint32_t slot)
{
  return ((bb_nas_subscription(slot) - 1u) % 2u) * 4u + slot % 4u;
}

// A request for the X55: remembered until it answers, or answered here when it cannot be sent.
static bool bb_forward(const struct cbq_result &r, const uint8_t *sdu, uint32_t n)
{
  const uint32_t txn = cbd_rd16(sdu + 1), message = cbd_rd16(sdu + 3);
  if (r.service == CBD_SVC_WDS && message == 0x0020u && n <= sizeof bb_wds_retry_sdu[0] &&
      r.local_port >= CBQ_PORT_BASE && r.local_port < CBQ_PORT_BASE + CBQ_MAX_CLIENTS) {
    const uint32_t rs = r.local_port - CBQ_PORT_BASE;
    memcpy(bb_wds_retry_sdu[rs], sdu, n);
    bb_wds_retry_len[rs] = (uint16_t)n;
    bb_wds_retry_txn[rs] = (uint16_t)txn;
  }
  uint32_t wire_port = r.local_port, wire_txn = txn;
  const uint8_t *wire_sdu = sdu;
  static uint16_t nas_wire_txn[BB_NAS_MUX_PORTS];
  static uint32_t nas_mux_logged;
  if (r.service == CBD_SVC_NAS && r.channel < CBQ_CHANNELS && r.local_port >= CBQ_PORT_BASE &&
      r.local_port < CBQ_PORT_BASE + CBQ_MAX_CLIENTS) {
    const uint32_t idx = bb_nas_wire_index(r.local_port - CBQ_PORT_BASE);
    wire_port = BB_NAS_MUX_BASE + idx;
    uint16_t wt = nas_wire_txn[idx];
    do {
      wt = (uint16_t)(wt + 1u);
      if (!wt) wt = 1u;
    } while (ubp_wire_busy(&bb_pending, wire_port, wt));
    nas_wire_txn[idx] = wt;
    wire_txn = wt;
    if (n < CBQ_SDU_HDR || n > sizeof bb_out) {
      bb_answer_error(r.channel, r.service, r.cid, txn, message, UBP_ERR_INTERNAL, "NAS frame too large");
      return false;
    }
    memcpy(bb_out, sdu, n);
    bb_out[1] = (uint8_t)wire_txn;
    bb_out[2] = (uint8_t)(wire_txn >> 8);
    wire_sdu = bb_out;
    if (nas_mux_logged++ == 0)
      BB_LOG("NAS QMI clients multiplexed onto QRTR ports 0x%x..0x%x (logical 0x%x -> 0x%x, subscription %u, txn %u -> %u)\n", BB_NAS_MUX_BASE,
             BB_NAS_MUX_BASE + BB_NAS_MUX_PORTS - 1u, r.local_port, wire_port, bb_nas_subscription(r.local_port - CBQ_PORT_BASE), txn, wire_txn);
  }
  if (!ubp_add(&bb_pending, wire_port, r.local_port, r.channel, r.cid, r.service, txn, wire_txn, message, bb_now_ms())) {
    bb_answer_error(r.channel, r.service, r.cid, txn, message, UBP_ERR_INTERNAL, "too many requests in flight");
    return false;
  }
  if (!bb_queue_tx(wire_port, r.node, r.port, wire_sdu, n)) {
    struct ubp_entry e;
    ubp_answer(&bb_pending, wire_port, wire_txn, &e);
    bb_answer_error(r.channel, r.service, r.cid, txn, message, UBP_ERR_INTERNAL, "send queue full");
    return false;
  }
  voice_note("tx", r, sdu, n);
  if (bb_req_lines++ < BB_REQ_LINES)
    BB_LOG("req svc 0x%x msg 0x%x txn %u cid %u -> X55 node %u port %u from 0x%x\n", r.service, message, txn, r.cid, r.node, r.port,
           r.local_port);
  return true;
}

// ------------------------------------------------------------------ the WDS start gate (bb_lock held)
// The X55's WDS takes one Start Network at a time: the first gets no answer while it is busy, the next ones
// "device not ready" (0x1a), and several in flight were followed by the modem's reset. So starts of other
// clients wait, in order, until the one in flight is answered (or its port's Stop is), or BB_WDS_START_MS pass.
static bool bb_wds_start_go;   // a start finished: send the next held one from umi_bb_poll
static uint32_t bb_wds_start_internet_rewrite(uint8_t *sdu, uint32_t n);   // defined with the WDS helpers
static void bb_wds_bind_now(uint32_t local_port, uint32_t node, uint32_t port, uint32_t slot);   // defined with the WDS helpers
static bool bb_wds_pacing(uint32_t slot);                                 // defined with the WDS helpers
static bool bb_wds_gate_wait(uint32_t slot);                              // defined with the WDS helpers
static bool bb_wds_internet_pending(void);                                // defined with the WDS helpers
static bool bb_wds_4d_confirmed(uint32_t slot);                          // defined with the WDS helpers
static void
bb_wds_start_dispatch(void)
{
  static uint32_t said;
  if (!bb_wds_start_go || bb_wds_start_blocked)
    return;
  if (bb_now_ms() < bb_wds_start_not_before)
    return;   // keep go: umi_bb_poll calls again
  bb_wds_start_go = false;
  while (!bb_wds_start_busy && bb_wds_held_count) {
    struct bb_wds_held_entry &q = bb_wds_held[bb_wds_held_head % BB_WDS_HELD];
    const uint32_t slot = q.local_port - CBQ_PORT_BASE;
    if (q.used && bb_wds_gate_wait(slot))
      break;   // pacing or the post-reset wait: the next poll sends it
    struct cbq_result r;
    bb_wds_held_head = (bb_wds_held_head + 1u) % BB_WDS_HELD;
    bb_wds_held_count--;
    if (!q.used)
      continue;
    if (slot < CBQ_MAX_CLIENTS && bb_pdp_clients[slot].stop_pending && bb_now_ms() - bb_wds_stop_at[slot] < 5000u) {
      bb_answer_error(q.channel, CBD_SVC_WDS, q.cid, q.txn, cbd_rd16(q.sdu + 3), 0x0fu, "WDS Stop pending");
      continue;
    }
    // A secondary IPv4 Start held behind the Internet Start: once the Internet call has a
    // handle, answer it with that handle instead of sending it (the X55 would say 55 and the
    // host would tear the whole context down).
    if (bb_wds_secondary_ok && bb_wds_mux_handle[1] && slot < CBQ_MAX_CLIENTS && bb_pdp_clients[slot].family == 4u) {
      uint32_t plen = 0;
      const uint8_t *prof = cbd_find(q.sdu, q.len, 0x31, &plen);
      const uint32_t pid = prof && plen == 1u ? prof[0] : 0xffffffffu;
      if (pid == 7u || pid == 8u) {
        uint8_t hb[4], tlv[7];
        cbd_wr32(hb, bb_wds_mux_handle[1]);
        const uint32_t tn = cbd_tlv(tlv, sizeof tlv, 0x01, hb, 4);
        const uint32_t m = cbq_private_message(CBQ_QMI_RESPONSE, q.txn, CBP_START, CBD_SVC_WDS, q.cid, 0, tlv, tn, bb_out, sizeof bb_out);
        if (m) bb_push(bb_qmux_channel(q.channel), bb_out, m);
        bb_wds_borrowed[slot] = 1;
        mdm_milestone("WDS gate secondary cid %u txn %u profile %u answered with the Internet handle 0x%x", q.cid, q.txn,
                      pid, bb_wds_mux_handle[1]);
        q.used = 0;
        continue;
      }
    }
    memset(&r, 0, sizeof r);
    r.kind = CBQ_TO_MODEM;
    r.local_port = q.local_port; r.node = q.node; r.port = q.port;
    r.channel = q.channel; r.service = CBD_SVC_WDS; r.cid = (uint8_t)q.cid;
    bb_wds_start_busy = true;
    bb_wds_start_port = q.local_port;
    bb_wds_start_txn = q.txn;
    bb_wds_start_at = bb_now_ms();
    q.used = 0;
    if (said++ < 16)
      BB_LOG("WDS start gate: sending the held start cid %u txn %u (%u still waiting)\n", q.cid, q.txn, bb_wds_held_count);
    if (q.rewrite_19 && bb_wds_4d_confirmed(slot)) {
      q.len = bb_wds_start_internet_rewrite(q.sdu, q.len);
      char gh[3 * 16 + 1];
      uint32_t gu = 0;
      for (uint32_t k = 7u; k < q.len && k < 23u; k++) gu += (uint32_t)snprintf(gh + gu, sizeof gh - gu, "%02x", q.sdu[k]);
      gh[gu] = 0;
      mdm_milestone("WDS gate start cid %u rewritten to %u bytes tlvs %s", q.cid, q.len - 7u, gh);
    }
    if (bb_wds_bind_before && q.cid != 0) bb_wds_bind_now(q.local_port, q.node, q.port, slot);
    if (!bb_forward(r, q.sdu, q.len))
      bb_wds_start_busy = false;
  }
}

// 1 when the start was put in the queue (the caller sends nothing).
static bool
bb_wds_start_hold(const struct cbq_result &r, const uint8_t *sdu, uint32_t n)
{
  if (!bb_wds_serial)
    return false;
  if (bb_wds_held_count >= BB_WDS_HELD || n > BB_WDS_HELD_BYTES) {
    bb_answer_error(r.channel, r.service, r.cid, cbd_rd16(sdu + 1), cbd_rd16(sdu + 3), 0x0fu, "WDS start queue full");
    return true;
  }
  struct bb_wds_held_entry &q = bb_wds_held[(bb_wds_held_head + bb_wds_held_count) % BB_WDS_HELD];
  q.used = 1; q.channel = (uint8_t)r.channel; q.txn = cbd_rd16(sdu + 1);
  q.local_port = r.local_port; q.node = r.node; q.port = r.port; q.cid = r.cid; q.len = n; q.rewrite_19 = 0; q.wait_internet = 0;
  memcpy(q.sdu, sdu, n);
  bb_wds_held_count++;
  static uint32_t said;
  if (said++ < 16)
    BB_LOG("WDS start held: cid %u txn %u (%u waiting behind the one in flight)\n", r.cid, q.txn, bb_wds_held_count);
  return true;
}

static void
bb_wds_start_release(uint32_t port, uint16_t txn, const char *why)
{
  if (!bb_wds_start_busy)
    return;
  // A Start answer is identified by its transaction id (the port it comes back on can differ: the client
  // was seen reallocated under a pending Start); a Stop answer has no txn here and matches the port.
  if (txn ? txn != bb_wds_start_txn : port != bb_wds_start_port)
    return;
  static uint32_t said;
  if (said++ < 16)
    BB_LOG("WDS start gate: txn %u %s after %u ms%s\n", bb_wds_start_txn, why, bb_now_ms() - bb_wds_start_at,
           port != bb_wds_start_port ? " (on another port)" : "");
  bb_wds_start_busy = false;
  bb_wds_start_go = true;
}

// The driver (alioth_mdm.c) asks this while the link runs: a WDS request has been unanswered long enough
// that the modem is taken down and brought up again.
extern "C" int
umi_bb_wds_wedged(void)
{
  const uint32_t at = __atomic_load_n(&bb_wds_wedged_at, __ATOMIC_RELAXED);

  return at != 0 && bb_now_ms() - at >= BB_WDS_WEDGE_MS;
}

// A request cbq_from_host could not route (a client ABM no longer has, a service the X55 does not announce): answered.
static void bb_answer_unrouted(uint32_t qmux, const uint8_t *f, uint32_t len)
{
  if (len < CBQ_HDR + CBQ_SDU_HDR || f[0] != CBQ_IF_TYPE || f[3] != 0 || !f[4] || f[CBQ_HDR] != CBQ_QMI_REQUEST) return;
  const uint8_t *sdu = f + CBQ_HDR;
  const bool known = cbq_client_find(&bb_qmux, qmux, f[4], f[5]) >= 0;
  bb_answer_error(qmux, f[4], f[5], cbd_rd16(sdu + 1), cbd_rd16(sdu + 3), known ? CBQ_ERR_INVALID_SERVICE_TYPE : CBQ_ERR_INVALID_CLIENT_ID,
                  known ? "service not announced by the X55" : "unknown client");
}

static void bb_sahara_restart(void)
{
  struct cbs_out o;
  bb_flush(CBH_SAHARA);
  cbs_init(&bb_sahara, bb_sahara_images, sizeof bb_sahara_images / sizeof bb_sahara_images[0], 0x10000);
  cbs_start(&bb_sahara, &o);
  for (uint32_t i = 0; i < o.count; i++) bb_push(CBH_SAHARA, o.data[i], o.len[i]);
  BB_LOG("sahara hello\n");
}

static void bb_private_note(uint32_t service, uint32_t message)
{
  const uint32_t key = service << 16 | (message & 0xffff);
  for (uint32_t i = 0; i < bb_private_count; i++)
    if (bb_private_seen[i] == key) return;
  if (bb_private_count < 64) bb_private_seen[bb_private_count++] = key;
  BB_LOG("private QMI service 0x%x message 0x%x answered not supported\n", service, message);
}

// ------------------------------------------------------------------ data: which mux carries what (bb_lock held)
// WDS is entirely CommCenter's. Observe only lifecycle facts, never credentials or addresses.
/* WDS prepare state (bound in bb_pdp_note's milestones too). */
static uint8_t bb_wds_prepared[CBQ_MAX_CLIENTS], bb_wds_prep_said[CBQ_MAX_CLIENTS];
static int32_t bb_wds_bind_err = -1, bb_wds_setfam_err = -1;
/* The last Start Network answer, kept outside the ring: count, QMI result, verbose reason. */
static uint32_t bb_wds_start_count, bb_wds_last_result, bb_wds_last_vtype, bb_wds_last_start_ms;
static uint32_t bb_wds_setfam_force;   // wds_setfam_force=4: every host Set IP Family value becomes 4
static uint32_t bb_wds_force_after = 60000, bb_wds_first_4d_ms;  // only this long after the first 0x4d
static uint8_t bb_wds_force_said;
static uint8_t bb_wds_last_apn;   // the last Start rewrite added TLV 0x14
static int32_t bb_wds_last_vcode = -1;

static void bb_pdp_note(uint32_t local_port, uint32_t cid, uint32_t channel, const uint8_t *sdu, uint32_t n)
{
  const uint32_t slot = local_port - CBQ_PORT_BASE;
  if (slot >= CBQ_MAX_CLIENTS || !cbd_sdu_ok(sdu, n)) return;
  const uint32_t owner = 1u + cid + (channel << 8);
  if (bb_pdp_owners[slot] != owner) {
    bzero(&bb_pdp_clients[slot], sizeof bb_pdp_clients[slot]);
    bb_pdp_clients[slot].family = 4; // WDS default family, overridden by Set IP Family or Start Network
    bb_pdp_owners[slot] = owner;
  }
  cbp_client &c = bb_pdp_clients[slot];
  if (ims_pdp_observe(slot, sdu, n))
    BB_LOG("pdp: WDS type %u message 0x%x txn %u mux %u family %u active %u error %u address-fields %u\n",
      sdu[0], cbd_rd16(sdu + 3), cbd_rd16(sdu + 1), c.mux, c.family, c.active, sdu[0] == 2 ? cbd_error(sdu, n) : 0, c.settings);
  if (sdu[0] == 2 && cbd_rd16(sdu + 3) == CBP_STOP && !cbd_error(sdu, n) && c.mux <= 4u) bb_wds_mux_handle[c.mux] = 0;
  if (sdu[0] == 4 && cbd_rd16(sdu + 3) == CBP_STATUS && !c.active && c.mux <= 4u) bb_wds_mux_handle[c.mux] = 0;
  if (sdu[0] == 2 && cbd_rd16(sdu + 3) == CBP_START && !cbd_error(sdu, n)) {
    static uint32_t said;
    if (said++ < 8)
      BB_LOG("WDS start answer: cid %u mux %u family %u handle %u\n", cid, c.mux, c.family, c.handle);
  }
  // Every failed WDS answer is a milestone: after a Stop the X55 leaves unanswered, Start and the
  // settings reads fail with 18 (kResourcesUnavailable) and the reason is only in these TLVs.
  if (sdu[0] == 2 && cbd_rd16(sdu + 3) == CBP_START) {
    uint32_t rl = 0, vl = 0;
    const uint8_t *rv = cbd_find(sdu, n, 0x10, &rl), *vv = cbd_find(sdu, n, 0x11, &vl);

    bb_wds_start_count++;
    bb_wds_last_result = cbd_error(sdu, n);
    bb_wds_last_start_ms = bb_now_ms();
    bb_wds_last_vtype = 0;
    bb_wds_last_vcode = -1;
    if (vv && vl == 4u) {
      bb_wds_last_vtype = cbd_rd16(vv);
      bb_wds_last_vcode = (int16_t)cbd_rd16(vv + 2);
    } else if (rv && rl == 2u) {
      bb_wds_last_vcode = (int16_t)cbd_rd16(rv);
    }
    if (bb_wds_last_result) bb_wds_note_failure(slot);
  }
  if (sdu[0] == 2 && cbd_error(sdu, n) && cbp_mux_ok(c.mux))
    mdm_milestone("WDS 0x%x failed 0x%x, mux %u family %u active %u, prepared %u bind_err %d setfam_err %d; starts %u last %u vb %u/%d",
      cbd_rd16(sdu + 3), cbd_error(sdu, n), c.mux, c.family, c.active, bb_wds_prepared[slot], bb_wds_bind_err,
      bb_wds_setfam_err, bb_wds_start_count, bb_wds_last_result, bb_wds_last_vtype, bb_wds_last_vcode);
  if (sdu[0] == 2 && cbd_error(sdu, n) && cbp_mux_ok(c.mux))
    mdm_milestone("WDS Start detail: apn %u, last vb %u/%d", bb_wds_last_apn, bb_wds_last_vtype, bb_wds_last_vcode);
  const bool start_failed = sdu[0] == 2 && cbd_rd16(sdu + 3) == CBP_START && cbd_error(sdu, n);
  if (start_failed || (sdu[0] == 4 && cbd_rd16(sdu + 3) == CBP_STATUS && !c.active)) {
    uint32_t reason_size = 0, verbose_size = 0;
    const uint8_t *reason = cbd_find(sdu, n, 0x10, &reason_size);
    const uint8_t *verbose = cbd_find(sdu, n, 0x11, &verbose_size);
    BB_LOG("pdp: %s cid %u channel %u mux %u family %u reason %u verbose type %u code %d\n",
      start_failed ? "start failed" : "disconnected", cid, channel, c.mux, c.family,
      reason && reason_size == 2u ? cbd_rd16(reason) : 0u, verbose && verbose_size == 4u ? cbd_rd16(verbose) : 0u,
      verbose && verbose_size == 4u ? static_cast<int16_t>(cbd_rd16(verbose + 2)) : 0);
  }
}

// ABM sets the data format itself (libBasebandManager "Success setting DataFormat"). Name what it asked for and what the
// X55 took; umi_modem_data.inc frames basic QMAP (5) only, so anything else stops the data path with a line saying so.
static void bb_wda_request(const uint8_t *sdu, uint32_t n)
{
  uint32_t len = 0;
  if (sdu[0] != 0u || cbd_rd16(sdu + 3) != CBD_WDA_SET_DATA_FORMAT) return;
  const uint8_t *ep = cbd_find(sdu, n, 0x17, &len);
  BB_LOG("data format asked by ABM: link %d uplink %d downlink %d datagrams %d size %d endpoint %d/%d\n",
    (int)cbd_u32(sdu, n, 0x11), (int)cbd_u32(sdu, n, 0x12), (int)cbd_u32(sdu, n, 0x13), (int)cbd_u32(sdu, n, 0x15),
    (int)cbd_u32(sdu, n, 0x16), ep && len == 8u ? (int)cbd_rd32(ep) : -1, ep && len == 8u ? (int)cbd_rd32(ep + 4) : -1);
}
static void bb_wda_answer(const uint8_t *sdu, uint32_t n)
{
  if (sdu[0] != 2u || cbd_rd16(sdu + 3) != CBD_WDA_SET_DATA_FORMAT || cbd_error(sdu, n)) return;
  const uint32_t llp = cbd_u32(sdu, n, 0x11), ul = cbd_u32(sdu, n, 0x12), dl = cbd_u32(sdu, n, 0x13), size = cbd_u32(sdu, n, 0x16);
  bb_link_ok = llp == CBD_LLP_RAW_IP && ul == CBD_DAP_QMAP && dl == CBD_DAP_QMAP && size && size <= BB_QMAP_MAX;
  BB_LOG("data format now link %d uplink %d downlink %d size %d: %s\n", (int)llp, (int)ul, (int)dl, (int)size,
    bb_link_ok ? "QMAP, data path kept" : "not basic QMAP, data path stopped");
  mdm_milestone("WDA format ul %u dl %u size %u", ul, dl, size);
}
// WDA Set Data Format TLV 0x12/0x13 (u32): rewrite what the X55 sees (basic QMAP 5) and what ABM is answered.
static bool bb_wda_dap(uint8_t *sdu, uint32_t n, uint32_t ul, uint32_t dl)
{
  if (!cbd_sdu_ok(sdu, n) || cbd_rd16(sdu + 3) != CBD_WDA_SET_DATA_FORMAT) return false;
  const uint32_t end = 7u + cbd_rd16(sdu + 5);
  bool changed = false;
  for (uint32_t at = 7u; at + 3u <= end;) {
    const uint32_t type = sdu[at], len = cbd_rd16(sdu + at + 1);
    if (at + 3u + len > end) break;
    if ((type == 0x12u || type == 0x13u) && len == 4u) {
      const uint32_t want = type == 0x12u ? ul : dl;
      if (cbd_rd32(sdu + at + 3) != want) { cbd_wr32(sdu + at + 3, want); changed = true; }
    }
    at += 3u + len;
  }
  return changed;
}

// ------------------------------------------------------------------ activation and SIM identity (bb_lock held)
// The activation indication (coachz_bb_data.h) to the BSP client that registered, with slot one's ICCID and IMSI once read.
static uint8_t bb_iccid[2][CBD_ICCID_BYTES], bb_imsi[2][CBD_IMSI_BYTES], bb_iccid_known[2], bb_imsi_known[2], bb_act_known, bb_act_channel, bb_act_cid;
// Phase 2 (0x4f/0x50/0x51 and the SIM identity) goes out only once a slot's provisioning may be released: its ICCID is
// known and 4 s have passed since it was read (or it registered); see the comment in coachz_bb_data.h. It also never
// shares a batch with the activation itself: 4 s after the phase 1 indication at the earliest.
static uint8_t bb_slot_prov_ready[2];
static uint32_t bb_iccid_time[2];
static uint32_t bb_act_phase1_ms;   // when the last phase 1 indication was sent
static uint32_t bb_act_phase2_ms;   // when phase 2 was last sent
static uint8_t bb_act_phase2_sent;  // phase 2 indications since phase 1 (it is repeated once: one can be lost)
static uint8_t bb_act_dirty;        // phase 2 owes an update (phase 1 sent, or an ICCID read since the last one)
// UIM session to physical slot (1, 4, 6 and 0 are slot one; 2, 3, 5, 7 slot two): the provisioning session of the
// secondary GW is 2, so 0 and 2 alone are not enough.
static const uint8_t bb_uim_session_slot[8] = { 0, 0, 1, 1, 0, 1, 0, 1 };

// Phase 1 (include_sim_identity false): base activation and capability TLVs only. Phase 2: with 0x4f/0x50/0x51 and
// the ICCID/IMSI of the slots whose provisioning is ready.
static void bb_activation_indicate(bool include_sim_identity)
{
  if (!bb_act_known) return;
  uint8_t tlvs[CBD_ACTIVATION_SIM_TLVS];
  const bool s0 = include_sim_identity && bb_slot_prov_ready[0] && bb_iccid_known[0];
  const bool s1 = include_sim_identity && bb_slot_prov_ready[1] && bb_iccid_known[1];
  const uint32_t t = cbd_activation_state(tlvs, sizeof tlvs, include_sim_identity,
    s0 ? bb_iccid[0] : nullptr, s0 && bb_imsi_known[0] ? bb_imsi[0] : nullptr,
    s1 ? bb_iccid[1] : nullptr, s1 && bb_imsi_known[1] ? bb_imsi[1] : nullptr);
  const uint32_t n = cbq_private_indication(CBD_BSP_ACTIVATION_REGISTER, CBD_SVC_BSP, bb_act_cid, tlvs, t, bb_out, sizeof bb_out);
  if (!n) return;
  bb_push(bb_act_channel, bb_out, n);
  const uint32_t now = bb_now_ms();
  if (include_sim_identity) {
    bb_act_dirty = 0;
    bb_act_phase2_ms = now;
    if (bb_act_phase2_sent < 255) bb_act_phase2_sent++;
  } else {
    bb_act_phase1_ms = now ? now : 1u;
    bb_act_phase2_sent = 0;
    bb_act_dirty = 1;
  }
  static uint32_t sent;
  if (sent++ < 8) {
    if (include_sim_identity)
      BB_LOG("activation indication sent: phase 2 (%u ms after phase 1), slot1 %u slot2 %u (0x50/0x51 = 3)\n",
             now - bb_act_phase1_ms, s0 ? 1u : 0u, s1 ? 1u : 0u);
    else
      BB_LOG("activation indication sent: phase 1 (base only), no 0x4f/0x50/0x51\n");
  }
  mdm_milestone("activation %s, slot1 %u slot2 %u", include_sim_identity ? "phase 2" : "phase 1", s0 ? 1u : 0u, s1 ? 1u : 0u);
}

// Phase 2 for a slot whose ICCID was read 4 s ago, and only 4 s after phase 1: the activation must be
// processed (baseband activated) before the card provisioning arrives, or CommCenter queues the stale
// kUnknown and puts the provisioned state back.
static void bb_activation_prov_poll(uint32_t now)
{
  for (unsigned s = 0; s < 2; s++) {
    if (!bb_iccid_known[s] || bb_slot_prov_ready[s] || !bb_iccid_time[s] || now - bb_iccid_time[s] < 4000u) continue;
    bb_slot_prov_ready[s] = 1;
    bb_act_dirty = 1;
    BB_LOG("slot %u activation provisioning released after %u ms\n", s + 1u, now - bb_iccid_time[s]);
  }
  if (!bb_act_phase1_ms || now - bb_act_phase1_ms < 4000u) return;
  if (!bb_slot_prov_ready[0] && !bb_slot_prov_ready[1]) return;
  if (!bb_act_dirty) {
    // the first phase 2 may have been lost while CommCenter reset its BSP client: repeat it once
    if (bb_act_phase2_sent != 1 || now - bb_act_phase2_ms < 6000u) return;
  }
  bb_activation_indicate(true);
}

// CommCenter's own EF_ICCID and EF_IMSI reads: client, transaction and file, so the answer can be recognized. Never logged.
struct bb_sim_read { uint8_t used, channel, cid, have_session, session; uint16_t txn, file; };
static bb_sim_read bb_sim_reads[8];
static uint32_t bb_sim_next;
static void bb_sim_request(const struct cbq_result &r, const uint8_t *sdu)
{
  if (r.service != CBD_SVC_UIM) return;
  const uint32_t file = cbd_uim_read_file(sdu, r.len);
  if (file != CBD_EF_ICCID && file != CBD_EF_IMSI) return;
  uint32_t sl = 0;
  const uint8_t *sv = cbd_find(sdu, r.len, 0x01u, &sl);
  const uint8_t sess = sv && sl ? sv[0] : 0xffu;
  bb_sim_reads[bb_sim_next++ % 8] = { 1, r.channel, r.cid, (uint8_t)(sv && sl), sess, cbd_rd16(sdu + 1), (uint16_t)file };
  static uint32_t dbg;
  if (dbg++ < 32) {
    char t[96]; uint32_t used = 0; t[0] = 0;
    const uint32_t end = 7u + cbd_rd16(sdu + 5);
    for (uint32_t at = 7; at + 3 <= end && used + 16 < sizeof t;) {
      const uint32_t ty = sdu[at], l = cbd_rd16(sdu + at + 1);
      if (ty == 0x02u) used += (uint32_t)snprintf(t + used, sizeof t - used, "%s2:%u(EF)", used ? " " : "", l);
      else used += (uint32_t)snprintf(t + used, sizeof t - used, "%s%02x:%u=%02x", used ? " " : "", ty, l, l ? sdu[at + 3] : 0);
      at += 3 + l;
    }
    BB_LOG("UIM ReadTransparent %s len %u session=%u tlvs=[%s]\n", file == CBD_EF_ICCID ? "EF_ICCID" : "EF_IMSI",
           r.len, (unsigned)sess, t);
  }
}
static void bb_sim_answer(const struct cbq_result &r, const uint8_t *sdu, uint32_t n)
{
  if (r.service != CBD_SVC_UIM || !cbd_sdu_ok(sdu, n) || sdu[0] != CBQ_QMI_RESPONSE) return;
  const uint32_t message = cbd_rd16(sdu + 3);
  if (message == 0x002fu && cbd_error(sdu, n) == 0) {
    uint32_t length = 0;
    const uint8_t *status = cbd_find(sdu, n, 0x10, &length);
    struct uim_inventory inventory;
    if (status && uim_status_inventory(status, length, &inventory)) {
      BB_LOG("UIM inventory: %u reported slots, %u cards present, %u ready SIMs, primary GW index 0x%x, secondary GW index 0x%x\n",
             inventory.slots, inventory.present, inventory.ready, inventory.primary_gw, inventory.secondary_gw);
    } else {
      BB_LOG("UIM inventory: no complete card status TLV (%u bytes)\n", length);
    }
  }
  if (message != CBD_UIM_READ_TRANSPARENT) return;
  for (auto &q : bb_sim_reads) {
    if (!q.used || q.channel != r.channel || q.cid != r.cid || q.txn != cbd_rd16(sdu + 1)) continue;
    q.used = 0;
    uint8_t ef[16], value[CBD_ICCID_BYTES];
    const uint32_t len = cbd_uim_read_content(sdu, n, ef, sizeof ef);
    const bool iccid = q.file == CBD_EF_ICCID;
    if (iccid ? !cbd_iccid_from_ef(ef, len, value) : !cbd_imsi_from_ef(ef, len, value)) return;
    const int slot = q.session < 8 ? (int)bb_uim_session_slot[q.session] : -1;
    if (slot < 0) return;
    uint8_t *have = iccid ? bb_iccid[slot] : bb_imsi[slot], *known = iccid ? &bb_iccid_known[slot] : &bb_imsi_known[slot];
    const uint32_t size = iccid ? CBD_ICCID_BYTES : CBD_IMSI_BYTES;
    if (*known && !memcmp(value, have, size)) return;
    memcpy(have, value, size); *known = 1;
    if (iccid) bb_iccid_time[slot] = bb_now_ms();
    bb_act_dirty = 1;
    BB_LOG("slot %d %s read session=%u first=%02x%02x%02x%02x, phase 2 %s\n", slot + 1, iccid ? "ICCID" : "IMSI",
           (unsigned)q.session, value[0], value[1], value[2], value[3],
           bb_slot_prov_ready[slot] ? "re-sent with it" : "after the 4 s delay");
    return;
  }
}

// Apple's MFSE (QMI service 0x2c) drives RFS sync: EnableSyncEvent (0x0800) and SyncNoWait (0x0020, Token TLV 0x10).
// The SDX55M has no MFSE service, so answer success and Token 0 (same as the driver's old token: dirty=0, success=1),
// which clears the 27 s RFS watchdog. Never forwarded to the X55.
static int bb_mfse_answer(uint32_t channel, const struct cbq_result &r, const uint8_t *sdu)
{
  if (!cbd_sdu_ok(sdu, r.len) || sdu[0] != CBQ_QMI_REQUEST) return 0;
  const uint32_t message = cbd_rd16(sdu + 3);
  if (message == 0x0800) {
    const uint32_t n = cbq_private_answer(sdu, r.service, r.cid, 0, nullptr, 0, bb_out, sizeof bb_out);
    if (n) bb_push(channel, bb_out, n);
    static uint32_t logged;
    if (logged++ < 4) BB_LOG("MFSE EnableSyncEvent (0x800) answered locally\n");
    return 1;
  }
  if (message == 0x0020) {
    static const uint8_t token0[7] = { 0x10, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00 };
    const uint32_t n = cbq_private_answer(sdu, r.service, r.cid, 0, token0, sizeof token0, bb_out, sizeof bb_out);
    if (n) bb_push(channel, bb_out, n);
    static uint32_t logged;
    if (logged++ < 4) BB_LOG("MFSE SyncNoWait (0x20) answered locally: success, Token 0 (nothing dirty)\n");
    return 1;
  }
  return 0;
}

// A private request the bridge answers itself: 1 when it did.
static int bb_private_answer(uint32_t channel, const struct cbq_result &r, const uint8_t *sdu)
{
  const uint32_t message = (uint32_t)(sdu[3] | sdu[4] << 8);
  if (r.service == CBQ_SVC_MFSE) return bb_mfse_answer(channel, r, sdu);
  if (r.service != CBD_SVC_BSP) return 0;
  // Carrier bundle files: accepted and dropped, each segment acknowledged with the next segment number.
  if (message == CBD_BSP_SEND_FILE) {
    struct cbd_file_segment f;
    if (!cbd_bsp_file_segment(sdu, r.len, &f)) return 0;
    uint8_t tlvs[8];
    const uint32_t t = cbd_bsp_file_answer(&f, tlvs, sizeof tlvs);
    const uint32_t n = cbq_private_answer(sdu, r.service, r.cid, 0, tlvs, t, bb_out, sizeof bb_out);
    if (n) bb_push(channel, bb_out, n);
    if (f.segment + 1u == f.count) {
      // The file is complete: report it received as an Apple modem does (FileTransferStatus), or CommCenter times out after 22 s.
      uint8_t done[12];
      const uint32_t d = cbd_bsp_file_done(&f, done, sizeof done);
      const uint32_t m = cbq_private_indication(CBD_BSP_FILE_TRANSFER_STATUS, r.service, r.cid, done, d, bb_out, sizeof bb_out);
      if (m) bb_push(channel, bb_out, m);
      BB_LOG("carrier file type %u taken (%u segments, last %u bytes), dropped, transfer status sent\n", f.type, f.count, f.bytes);
    }
    return 1;
  }
  if (message == CBD_BSP_CHIP_INFO) {
    uint8_t tlvs[12];
    const uint32_t t = cbd_bsp_chip_info(CBS_CHIP_ID, CBS_SERIAL, tlvs, sizeof tlvs);
    const uint32_t n = cbq_private_answer(sdu, r.service, r.cid, 0, tlvs, t, bb_out, sizeof bb_out);
    if (n) bb_push(channel, bb_out, n);
    return 1;
  }
  if (message == CBD_BSP_SET_CONFIG) {
    const uint32_t n = cbq_private_answer(sdu, r.service, r.cid, 0, nullptr, 0, bb_out, sizeof bb_out);
    if (n) bb_push(channel, bb_out, n);
    BB_LOG("baseband config (SetConfig) taken\n");
    return 1;
  }
  // BSP SetChinaSku (0xe02e, bsp::tlv::IsChinaDevice): QMIBasebandSettingsDriver::sendChinaSkuStatus.
  // The SDX55M has no such message (answers 0x5e); iOS logs "SetChinaSku::Response returned error".
  // Accept it locally: the modem has its own SKU and CommCenter only needs the success answer.
  if (message == 0xe02eu) {
    const uint32_t n = cbq_private_answer(sdu, r.service, r.cid, 0, nullptr, 0, bb_out, sizeof bb_out);
    if (n) bb_push(channel, bb_out, n);
    static uint32_t sku_logged;
    if (sku_logged++ < 4) BB_LOG("BSP SetChinaSku (0xe02e, IsChinaDevice) answered locally: success\n");
    return 1;
  }
  if (message == CBD_BSP_ACTIVATION_REGISTER) {
    const uint32_t n = cbq_private_answer(sdu, r.service, r.cid, 0, nullptr, 0, bb_out, sizeof bb_out);
    if (n) bb_push(channel, bb_out, n);
    bb_act_known = 1; bb_act_channel = (uint8_t)channel; bb_act_cid = r.cid;
    bb_activation_indicate(false);
    if (bb_activations++ < 4)
      BB_LOG("activation register answered, state activated, slot1 ICCID %s IMSI %s, slot2 ICCID %s IMSI %s\n",
             bb_iccid_known[0] ? "included" : "not read", bb_imsi_known[0] ? "included" : "not read",
             bb_iccid_known[1] ? "included" : "not read", bb_imsi_known[1] ? "included" : "not read");
    return 1;
  }
  return 0;
}

// China Broadnet (PLMN 46015) uses Apple's signed CMCC_cn.bundle (same MOCN VoLTE/IMS stack),
// whose default Internet APN is "cmnet"; rewrite the 5-byte "cmnet" APN in-place to "cbnet" on
// WDS Create/Modify Profile (0x27/0x28/0xc7) and Start Network (0x20) when slot one's IMSI is 46015.
static bool bb_cbn_apn_fix(uint32_t service, uint8_t *sdu, uint32_t n)
{
  if (service != CBD_SVC_WDS || !bb_imsi_known[0] || bb_imsi[0][0] != 0x46 || bb_imsi[0][1] != 0x01 || (bb_imsi[0][2] >> 4) != 5u) return false;
  if (!cbd_sdu_ok(sdu, n) || sdu[0] != 0u) return false;
  const uint32_t msg = cbd_rd16(sdu + 3);
  if (msg != 0x0020u && msg != 0x0027u && msg != 0x0028u && msg != 0x00c7u) return false;
  const uint32_t end = 7u + cbd_rd16(sdu + 5);
  bool changed = false;
  for (uint32_t at = 7u; at + 3u <= end;) {
    const uint32_t type = sdu[at], len = cbd_rd16(sdu + at + 1);
    if (at + 3u + len > end) break;
    if ((type == 0x14u || type == 0xa1u) && len == 5u) {
      uint8_t *v = sdu + at + 3;
      if ((v[0] | 0x20) == 'c' && (v[1] | 0x20) == 'm' && (v[2] | 0x20) == 'n' && (v[3] | 0x20) == 'e' && (v[4] | 0x20) == 't') {
        v[1] = (v[1] >= 'A' && v[1] <= 'Z') ? 'B' : 'b';
        changed = true;
        static uint32_t rewrites;
        if (rewrites++ < 16) BB_LOG("46015 CBN: WDS msg 0x%x tlv 0x%x APN cmnet -> cbnet\n", msg, type);
      }
    }
    at += 3u + len;
  }
  return changed;
}

static void bb_wds_tlv_log(uint32_t service, const uint8_t *sdu, uint32_t n)
{
  static uint32_t logged;
  if (service != CBD_SVC_WDS || !cbd_sdu_ok(sdu, n) || (sdu[0] != 0u && sdu[0] != 2u)) return;
  const uint32_t msg = cbd_rd16(sdu + 3);
  // Start Network is never skipped: its TLVs (after a rewrite) and the answer's error TLV are the point.
  if (msg != 0x0020u && logged >= 256) return;
  logged++;
  // Every WDS request and answer, by TLV type (values only for the APN, as before): the 2026-12-20
  // run left 0x30/0x85/0x3e/0x5566 unidentified and the ring alone cannot say which field failed.
  char desc[160];
  uint32_t used = 0, end = 7u + cbd_rd16(sdu + 5);
  desc[0] = 0;
  for (uint32_t at = 7u; at + 3u <= end && used + 24u < sizeof desc;) {
    const uint32_t t = sdu[at], l = cbd_rd16(sdu + at + 1);
    if (at + 3u + l > end) break;
    const uint8_t *v = sdu + at + 3;
    if (t == 0x14u && l > 0u && l <= 16u) {
      char apn[17];
      for (uint32_t k = 0; k < l; k++) apn[k] = (v[k] >= 0x20 && v[k] < 0x7f) ? (char)v[k] : '?';
      apn[l] = 0;
      used += (uint32_t)snprintf(desc + used, sizeof desc - used, "%s14='%s'", used ? " " : "", apn);
    } else if (t == 0x01u && l == 2u) {
      used += (uint32_t)snprintf(desc + used, sizeof desc - used, "%s01=%u/%u", used ? " " : "", v[0], v[1]);
    } else if (t == 0x31u && l == 1u) {
      used += (uint32_t)snprintf(desc + used, sizeof desc - used, "%s31=%u", used ? " " : "", v[0]);
    } else if ((t == 0x01u || t == 0x02u || t == 0x10u || t == 0x11u) && l > 0u && l <= 4u && used + 16u < sizeof desc) {
      // The error and call-end reason TLVs: their values are the whole point. Four bytes at most
      // (the TLVs are 2 to 4 long), and every write is bounded by what is left.
      used += (uint32_t)snprintf(desc + used, sizeof desc - used, "%s%02x=", used ? " " : "", t);
      for (uint32_t k = 0; k < l && used + 3u < sizeof desc; k++)
        used += (uint32_t)snprintf(desc + used, sizeof desc - used, "%02x", v[k]);
    } else {
      used += (uint32_t)snprintf(desc + used, sizeof desc - used, "%s%02x:%u", used ? " " : "", t, l);
    }
    at += 3u + l;
  }
  logged++;
  BB_LOG("WDS msg %u 0x%x len %u tlvs=[%s]\n", sdu[0], msg, n, desc);
}

/* Survey only: Get Profile List (0x2a), Get Profile Settings (0x2b) and Get Bind
 * Subscription (0xb0) are logged, requests and answers, and nothing is changed. A 0x2b
 * answer can be ~750 bytes, so only TLV types and lengths are printed (short values too);
 * the frame buffer is 64 KB, the message is never copied. */
static void bb_wds_survey(uint32_t cid, const uint8_t *sdu, uint32_t n)
{
  if (!cbd_sdu_ok(sdu, n) || (sdu[0] != 0u && sdu[0] != 2u)) return;
  const uint32_t msg = cbd_rd16(sdu + 3);
  if (msg != 0x002au && msg != 0x002bu && msg != 0x00b0u) return;
  static uint32_t said;
  if (said++ >= 24) return;
  char desc[192];
  uint32_t used = 0, end = 7u + cbd_rd16(sdu + 5);
  desc[0] = 0;
  for (uint32_t at = 7u; at + 3u <= end && used + 16u < sizeof desc;) {
    const uint32_t t = sdu[at], l = cbd_rd16(sdu + at + 1);
    if (at + 3u + l > end) break;
    const uint8_t *v = sdu + at + 3u;
    if (l > 0u && l <= 4u) {
      used += (uint32_t)snprintf(desc + used, sizeof desc - used, "%s%02x=", used ? " " : "", t);
      for (uint32_t k = 0; k < l && used + 3u < sizeof desc; k++)
        used += (uint32_t)snprintf(desc + used, sizeof desc - used, "%02x", v[k]);
    } else {
      used += (uint32_t)snprintf(desc + used, sizeof desc - used, "%s%02x:%u", used ? " " : "", t, l);
    }
    at += 3u + l;
  }
  BB_LOG("WDS survey %s 0x%x txn %u cid %u len %u err 0x%x tlvs=[%s]\n", sdu[0] == 0u ? "req" : "rsp", msg,
         cbd_rd16(sdu + 1), cid, n, sdu[0] == 2u ? cbd_error(sdu, n) : 0u, desc);
}

// The X55's WDS indications, header and TLV types only (0x8c Extended IP Config arrives right after a Stop).
static void bb_wds_ind_log(uint32_t cid, uint32_t port, const uint8_t *sdu, uint32_t n)
{
  static uint32_t logged;
  if (logged >= 24 || !cbd_sdu_ok(sdu, n)) return;
  char desc[128];
  uint32_t used = 0, end = 7u + cbd_rd16(sdu + 5);
  desc[0] = 0;
  for (uint32_t at = 7u; at + 3u <= end && used + 10u < sizeof desc;) {
    const uint32_t l = cbd_rd16(sdu + at + 1);
    if (at + 3u + l > end) break;
    used += (uint32_t)snprintf(desc + used, sizeof desc - used, "%s%02x:%u", used ? " " : "", sdu[at], l);
    at += 3u + l;
  }
  logged++;
  BB_LOG("WDS ind msg 0x%x len %u tlvs=[%s]\n", cbd_rd16(sdu + 3), n, desc);
  if (cbd_rd16(sdu + 3) == 0x0022u) {
    char hex[3 * 24 + 1];
    uint32_t hu = 0;
    for (uint32_t i = 0; i < n && i < 24u; i++)
      hu += (uint32_t)snprintf(hex + hu, sizeof hex - hu, "%02x", sdu[i]);
    hex[hu] = 0;
    mdm_milestone("WDS ind 0x22 cid %u port 0x%x len %u hex %s", cid, port, n, hex);
  }
}

// wds_apn_local=1 (off by default; 2026-12-08, issue #6 by @quanliew28): iOS's attach-APN push after a hand edit in
// Settings > Cellular > Cellular Data Network -- WDS Modify Profile (0x28) naming profile index 255 (TLV 0x01 = type /
// 255) with Apple's extension TLVs (0xa1..0xf0) -- is refused by the X55 (error 0x51), and CommCenter then resets the
// baseband every ~12 s ("settings push failed!", "Failure to Push"). With the switch on it is answered "success" here
// and not sent: the loop ends; the modem's own attach profile stays as it was (a hand-edited APN does not reach it).
static bool bb_wds_apn_local;
static uint32_t bb_wds_start_family;    // wds_start_family=N: Start Network's IP family (TLV 0x19) rewritten
static bool bb_wds_start_strip;         // wds_start_strip=1: Start Network without TLV 0x31 (default profile)
/* WDS Bind Mux Data Port (0x00a2) + Set IP Family (0x004d) on a client before its Start, the OnePlus
 * 8 Pro SDX55 sequence (wds_prepare=1). Bind Subscription (0x00af) follows only after the first Start
 * answer: sent between the two it left the client's WDS hanging (its Stop unanswered). Every answer
 * carries txn 0xfeNN and is matched here by bb_wds_synthetic_answer, logged and never handed to ABM. */
static bool bb_wds_prepare_on;
static uint16_t bb_wds_prep_txn = 0xfe01;
static uint32_t bb_wds_setfam_value = 4;   // wds_setfam_value: TLV 0x01 of Set IP Family (4 as before)
static uint16_t bb_wds_a2_txn[CBQ_MAX_CLIENTS], bb_wds_4d_txn[CBQ_MAX_CLIENTS], bb_wds_af_txn[CBQ_MAX_CLIENTS];
static uint8_t bb_wds_a2_ok[CBQ_MAX_CLIENTS], bb_wds_4d_ok[CBQ_MAX_CLIENTS], bb_wds_4d_said[CBQ_MAX_CLIENTS];
static uint32_t bb_wds_4d_at[CBQ_MAX_CLIENTS], bb_wds_af_at[CBQ_MAX_CLIENTS];
static uint8_t bb_wds_af_stage[CBQ_MAX_CLIENTS];              // 0 not sent, 1 sent, 2 answered or timed out
static uint16_t bb_wds_survey_txn[CBQ_MAX_CLIENTS][2];        // 0xb0, 0x2a
static uint8_t bb_wds_survey_sent[CBQ_MAX_CLIENTS];
static uint16_t bb_wds_2b_txn[CBQ_MAX_CLIENTS][3];
static uint8_t bb_wds_2d_cache[CBQ_MAX_CLIENTS][160];   // the X55's 0x2d TLVs, to answer the host's own 0x2d
static uint16_t bb_wds_2d_cache_len[CBQ_MAX_CLIENTS];
static uint32_t bb_wds_start_sent_at[CBQ_MAX_CLIENTS];   // last Start sent for this client (retry backoff)
static uint8_t bb_wds_4d_tries[CBQ_MAX_CLIENTS];         // Set IP Family 4 sent at Starts, capped
static uint32_t bb_wds_pace_ms[CBQ_MAX_CLIENTS];         // delay before the next Start (0: 500 ms)
static bool bb_wds_pacing(uint32_t slot)
{
  return slot < CBQ_MAX_CLIENTS && bb_wds_start_sent_at[slot] && bb_now_ms() - bb_wds_start_sent_at[slot] <
         (bb_wds_pace_ms[slot] ? bb_wds_pace_ms[slot] : 500u);
}
static bool bb_wds_gate_wait(uint32_t slot)
{
  return bb_wds_pacing(slot) || (slot < CBQ_MAX_CLIENTS && bb_wds_not_before[slot] && bb_now_ms() < bb_wds_not_before[slot]);
}
static bool bb_wds_internet_pending(void)
{
  for (uint32_t i = 0; i < CBQ_MAX_CLIENTS; i++)
    if (bb_wds_internet[i] && (bb_wds_retry_at[i] || bb_wds_start_busy)) return true;
  return false;
}
static uint32_t bb_wds_last_profile[CBQ_MAX_CLIENTS];    // profile of the last Start forwarded
static uint16_t bb_wds_2d_txn[CBQ_MAX_CLIENTS];           // the bridge's own Get Current Settings
static uint32_t bb_wds_2d_at[CBQ_MAX_CLIENTS];
static uint8_t bb_wds_2d_said[CBQ_MAX_CLIENTS];
static uint32_t bb_wds_survey_at[CBQ_MAX_CLIENTS];
static uint8_t bb_wds_survey_seen[CBQ_MAX_CLIENTS], bb_wds_survey_stale[CBQ_MAX_CLIENTS];
static struct { uint32_t pending, unit; uint8_t v6[17]; } bb_pdp_install_v6;   // bb_pdp_lock
static struct { uint32_t pending, unit; uint8_t v4[4], mask[4], gw[4]; } bb_pdp_install_v4;   // bb_pdp_lock
static bool bb_wds_4d_confirmed(uint32_t slot) { return slot < CBQ_MAX_CLIENTS && bb_wds_4d_ok[slot] != 0u; }

static bool
bb_wds_prepare(uint32_t local_port, uint32_t node, uint32_t port)
{
  // Nothing is sent here any more. This ran on every WDS client's first message (~16 s, before
  // attach) with a Bind Mux and a Set IP Family 4 each; v70 then never registered. The host's own
  // 0xa2 is still bound reactively by the fallback below, and Set IP Family 4 is sent at the
  // Internet Start, after registration, once per Start with an answer gate.
  const uint32_t slot = local_port - CBQ_PORT_BASE;
  static uint32_t said;
  if (slot < CBQ_MAX_CLIENTS && said++ < 8)
    BB_LOG("WDS prepare skipped for port 0x%x: no Set IP Family before the Internet start\n", local_port);
  (void)node; (void)port;
  return true;
}
/* Set IP Family 4 on this client right before an Internet Start: the X55 keeps the family of the
 * last 0x4d it took (CommCenter sends 6), and a Start with 0x19=4 then fails 0x40. The answer is
 * matched by bb_wds_synthetic_answer; a Start that needs it is held until it comes (or 2 s). */
static void
bb_wds_send_setfam(uint32_t local_port, uint32_t node, uint32_t port, uint32_t slot)
{
  if (slot >= CBQ_MAX_CLIENTS) return;
  uint8_t req[16];
  const uint16_t txn = bb_wds_prep_txn++;
  memset(req, 0, sizeof req);
  req[0] = 0; req[1] = (uint8_t)txn; req[2] = (uint8_t)(txn >> 8);
  req[3] = 0x4d; req[4] = 0x00;
  uint32_t w = 7;
  req[w++] = 0x01; req[w++] = 1; req[w++] = 0; req[w++] = (uint8_t)bb_wds_setfam_value;
  req[5] = (uint8_t)(w - 7u); req[6] = 0;
  if (bb_queue_tx(local_port, node, port, req, w)) {
    bb_wds_4d_tries[slot]++;
    bb_wds_4d_txn[slot] = txn;
    bb_wds_4d_at[slot] = bb_now_ms() ? bb_now_ms() : 1u;
    bb_wds_4d_ok[slot] = 0;
    bb_wds_4d_said[slot] = 0;
    BB_LOG("WDS Set IP Family %u sent before the Internet start (0x%x)\n", bb_wds_setfam_value, txn);
    mdm_milestone("WDS set IP family %u before start (0x%x)", bb_wds_setfam_value, txn);
  }
}

/* Bind mux and subscription on the Start's own client right before it, thyme's order (the answers
 * are matched in bb_wds_synthetic_answer). Get Bind Subscription is only read and logged. */
static void
bb_wds_bind_now(uint32_t local_port, uint32_t node, uint32_t port, uint32_t slot)
{
  if (slot >= CBQ_MAX_CLIENTS) return;
  const uint32_t mux = bb_pdp_clients[slot].mux ? bb_pdp_clients[slot].mux : 1u;
  uint8_t req[40];
  uint32_t w;
  const uint16_t a2 = bb_wds_prep_txn++;
  memset(req, 0, sizeof req);
  req[0] = 0; req[1] = (uint8_t)a2; req[2] = (uint8_t)(a2 >> 8);
  req[3] = 0xa2; req[4] = 0x00;
  w = 7;
  req[w++] = 0x10; req[w++] = 8; req[w++] = 0; req[w++] = 3; req[w++] = 0; req[w++] = 0; req[w++] = 0;
  req[w++] = 4; req[w++] = 0; req[w++] = 0; req[w++] = 0;
  req[w++] = 0x11; req[w++] = 1; req[w++] = 0; req[w++] = (uint8_t)mux;
  req[w++] = 0x13; req[w++] = 4; req[w++] = 0; req[w++] = 1; req[w++] = 0; req[w++] = 0; req[w++] = 0;
  req[5] = (uint8_t)(w - 7u); req[6] = 0;
  if (bb_queue_tx(local_port, node, port, req, w)) {
    bb_wds_a2_txn[slot] = a2;
    mdm_milestone("WDS bind mux %u sent before the start (0x%x)", mux, a2);
  }
  const uint16_t af = bb_wds_prep_txn++;
  memset(req, 0, sizeof req);
  req[0] = 0; req[1] = (uint8_t)af; req[2] = (uint8_t)(af >> 8);
  req[3] = 0xaf; req[4] = 0x00;
  w = 7;
  req[w++] = 0x01; req[w++] = 4; req[w++] = 0; req[w++] = (uint8_t)bb_last_host_sub; req[w++] = 0; req[w++] = 0; req[w++] = 0;
  req[5] = (uint8_t)(w - 7u); req[6] = 0;
  if (bb_queue_tx(local_port, node, port, req, w)) {
    bb_wds_af_txn[slot] = af;
    mdm_milestone("WDS bind subscription %u sent before the start (0x%x)", bb_last_host_sub, af);
  }
  const uint16_t b0 = bb_wds_prep_txn++;
  memset(req, 0, sizeof req);
  req[0] = 0; req[1] = (uint8_t)b0; req[2] = (uint8_t)(b0 >> 8);
  req[3] = 0xb0; req[4] = 0x00;
  if (bb_queue_tx(local_port, node, port, req, 7)) {
    bb_wds_b0_txn[slot] = b0;
    mdm_milestone("WDS get bind subscription sent before the start (0x%x)", b0);
  }
}

/* The Internet Start held for the Set IP Family answer, rewritten only once that answer is 0:
 * header, then TLV 0x19=4 (the shape v63's successful Start had). */
static uint32_t
bb_wds_start_internet_rewrite(uint8_t *sdu, uint32_t n)
{
  if (n < 7u || n > BB_WDS_HELD_BYTES - 16u) return n;
  uint8_t out[BB_WDS_HELD_BYTES];
  const uint32_t end = 7u + cbd_rd16(sdu + 5);
  uint32_t w = 7;
  bool saw19 = false;
  for (uint32_t k = 0; k < 7u; k++) out[k] = sdu[k];
  for (uint32_t at = 7u; at + 3u <= end;) {
    const uint32_t l = cbd_rd16(sdu + at + 1);
    if (at + 3u + l > end) break;
    const uint8_t ty = sdu[at];
    if (ty == 0x19u && l == 1u) {
      saw19 = true;
      out[w] = 0x19u; out[w + 1] = 1u; out[w + 2] = 0u; out[w + 3] = (uint8_t)bb_wds_setfam_value;
      w += 4u;
    } else if (w + 3u + l <= sizeof out) {
      memcpy(out + w, sdu + at, 3u + l);
      if (ty == 0x31u && l == 1u && bb_wds_start_profile) out[w + 3] = (uint8_t)bb_wds_start_profile;
      w += 3u + l;
    }
    at += 3u + l;
  }
  if (!saw19 && w + 4u <= sizeof out) {
    out[w] = 0x19u; out[w + 1] = 1u; out[w + 2] = 0u; out[w + 3] = (uint8_t)bb_wds_setfam_value;
    w += 4u;
  }
  out[5] = (uint8_t)(w - 7u); out[6] = (uint8_t)((w - 7u) >> 8);
  memcpy(sdu, out, w);
  return w;
}

static void
bb_wds_note_failure(uint32_t slot)
{
  if (slot >= CBQ_MAX_CLIENTS) return;
  const uint32_t vc = bb_wds_last_vcode;
  // 205 close in progress, 236 already present, 55 same PDN, 209/210/211 throttled: the X55 needs
  // time to finish the close, and another 0x4d + Start 0.6 s later only gets 205 again.
  bb_wds_pace_ms[slot] = (vc == 205u || vc == 236u || vc == 55u || vc == 209u || vc == 210u || vc == 211u) ? 3000u : 1000u;
  mdm_milestone("WDS next start in %u ms (last vb %u/%d)", bb_wds_pace_ms[slot], bb_wds_last_vtype, bb_wds_last_vcode);
}

/* After the first Start answer: Bind Subscription 1 once (the SIM1 line), then survey. Sent here
 * and not between Bind Mux and Set IP Family: there it left the client's WDS hanging (its Stop
 * got no answer). An unanswered 0xaf is logged by umi_bb_poll and never blocks the Start. */
static void
bb_wds_after_start(uint32_t slot)
{
  if (!bb_wds_prepare_on || slot >= CBQ_MAX_CLIENTS || bb_wds_af_stage[slot] != 0) return;
  const struct cbq_server *srv = cbq_server_find(&bb_qmux, CBD_SVC_WDS);
  if (!srv) return;
  const uint16_t txn = bb_wds_prep_txn++;
  uint8_t req[16];
  memset(req, 0, sizeof req);
  req[0] = 0; req[1] = (uint8_t)txn; req[2] = (uint8_t)(txn >> 8);
  req[3] = 0xaf; req[4] = 0x00;
  uint32_t w = 7;
  req[w++] = 0x01; req[w++] = 4; req[w++] = 0; req[w++] = 1; req[w++] = 0; req[w++] = 0; req[w++] = 0;
  req[5] = (uint8_t)(w - 7u); req[6] = 0;
  bb_wds_af_stage[slot] = 1;
  bb_wds_af_txn[slot] = txn;
  bb_wds_af_at[slot] = bb_now_ms() ? bb_now_ms() : 1u;
  if (bb_queue_tx(CBQ_PORT_BASE + slot, srv->node, srv->port, req, w))
    mdm_milestone("WDS bind subscription 1 sent after the start (0x%x)", txn);
  else {
    bb_wds_af_stage[slot] = 2;
    mdm_milestone("WDS bind subscription send failed");
  }
}

static void bb_wds_survey_2b(uint32_t slot, uint32_t type, uint32_t id, uint32_t which);

static void
bb_wds_survey_send(uint32_t slot)
{
  if (slot >= CBQ_MAX_CLIENTS || bb_wds_survey_sent[slot]) return;
  const struct cbq_server *srv = cbq_server_find(&bb_qmux, CBD_SVC_WDS);
  if (!srv) return;
  bb_wds_survey_sent[slot] = 1;
  bb_wds_survey_at[slot] = bb_now_ms() ? bb_now_ms() : 1u;
  for (uint32_t k = 0; k < 2; k++) {
    const uint16_t txn = bb_wds_prep_txn++;
    bb_wds_survey_txn[slot][k] = txn;
    uint8_t req[12];
    uint32_t w = 7;
    memset(req, 0, sizeof req);
    req[0] = 0; req[1] = (uint8_t)txn; req[2] = (uint8_t)(txn >> 8);
    req[3] = k ? 0x2au : 0xb0u; req[4] = 0;
    if (k) { req[w++] = 0x10; req[w++] = 1; req[w++] = 0; req[w++] = 0; }   // Profile Type 0: 3GPP
    if (bb_queue_tx(CBQ_PORT_BASE + slot, srv->node, srv->port, req, w))
      mdm_milestone("WDS survey 0x%x sent (0x%x)", k ? 0x2au : 0xb0u, txn);
  }
}

static void
bb_wds_survey_2b(uint32_t slot, uint32_t type, uint32_t id, uint32_t which)
{
  const struct cbq_server *srv = cbq_server_find(&bb_qmux, CBD_SVC_WDS);
  if (!srv || which >= 3u || slot >= CBQ_MAX_CLIENTS) return;
  const uint16_t txn = bb_wds_prep_txn++;
  bb_wds_2b_txn[slot][which] = txn;
  uint8_t req[16];
  memset(req, 0, sizeof req);
  req[0] = 0; req[1] = (uint8_t)txn; req[2] = (uint8_t)(txn >> 8);
  req[3] = 0x2bu; req[4] = 0x00;
  uint32_t w = 7;
  req[w++] = 0x01; req[w++] = 2; req[w++] = 0; req[w++] = (uint8_t)type; req[w++] = (uint8_t)id;
  req[5] = (uint8_t)(w - 7u); req[6] = 0;
  if (bb_queue_tx(CBQ_PORT_BASE + slot, srv->node, srv->port, req, w))
    mdm_milestone("WDS survey 0x2b sent (0x%x) profile %u type %u", txn, id, type);
}

/* The profile list is TLV 0x01: a one-byte element count, then {type, index, name} per element
 * (libqmi qmi-service-wds.json). It is logged as hex (the list ring is short and its format can
 * differ), and the settings of profiles 6, 7 and 8 -- Internet, IMS, and the one v68b started --
 * are asked for. A 0x2b answer can be ~750 bytes: it is logged by type and length, never copied. */
static void
bb_wds_survey_profiles(uint32_t slot, const uint8_t *sdu, uint32_t n)
{
  uint32_t len = 0;
  const uint8_t *list = cbd_find(sdu, n, 0x01, &len);
  if (!list || !len || slot >= CBQ_MAX_CLIENTS) return;
  char hex[3 * 24 + 1];
  uint32_t used = 0;
  for (uint32_t i = 0; i < len && i < 24u; i++)
    used += (uint32_t)snprintf(hex + used, sizeof hex - used, "%02x", list[i]);
  hex[used] = 0;
  mdm_milestone("WDS profile list len %u first %s", len, hex);
  bb_wds_survey_2b(slot, 0, 6, 0);
  bb_wds_survey_2b(slot, 0, 7, 1);
  bb_wds_survey_2b(slot, 0, 8, 2);
}

/* A Start answer with a handle: mark that pdp client active even when the transaction no longer
 * matches its last request (CommCenter can have several Starts on one client). */
static void
bb_pdp_start_success(uint32_t slot, uint32_t cid, uint32_t handle)
{
  if (slot >= CBQ_MAX_CLIENTS || !handle || handle == 0xffffffffu) return;
  struct cbp_client &c = bb_pdp_clients[slot];
  const uint32_t was = c.active;
  bb_wds_pace_ms[slot] = 0;
  if (c.mux >= 1u && c.mux <= 4u) {
    bb_wds_mux_handle[c.mux] = handle;
    bb_wds_mux_handle_at[c.mux] = bb_now_ms() ? bb_now_ms() : 1u;
    bb_wds_mux_profile[c.mux] = bb_wds_last_profile[slot];
  }
  c.active = 1;
  c.handle = handle;
  c.start_pending = 0;
  if (!c.family) c.family = 4;
  BB_LOG("pdp: start success slot %u cid %u handle 0x%x: active %u -> 1 (mux %u family %u)\n", slot, cid, handle, was, c.mux, c.family);
  mdm_milestone("pdp start success cid %u handle 0x%x mux %u family %u active 1 port 0x%x", cid, handle, c.mux, c.family,
                CBQ_PORT_BASE + slot);
}

/* The bridge's own Get Current Settings (0x2d) after a Start succeeded: v73 never got the X55's
 * Packet Service Status indication, and this reply carries the same IPv4/IPv6 addresses. */
static void
bb_wds_request_settings(uint32_t slot)
{
  if (slot >= CBQ_MAX_CLIENTS || bb_wds_2d_txn[slot]) return;
  const struct cbq_server *srv = cbq_server_find(&bb_qmux, CBD_SVC_WDS);
  if (!srv) return;
  const uint16_t txn = bb_wds_prep_txn++;
  bb_wds_2d_txn[slot] = txn;
  bb_wds_2d_at[slot] = bb_now_ms() ? bb_now_ms() : 1u;
  uint8_t req[7];
  memset(req, 0, sizeof req);
  req[0] = 0; req[1] = (uint8_t)txn; req[2] = (uint8_t)(txn >> 8);
  req[3] = 0x2d; req[4] = 0x00;
  if (bb_queue_tx(CBQ_PORT_BASE + slot, srv->node, srv->port, req, 7))
    mdm_milestone("WDS 0x2d sent after the start (0x%x)", txn);
}

static void
bb_wds_settings_answer(uint32_t slot, uint32_t cid, const uint8_t *sdu, uint32_t n)
{
  if (slot >= CBQ_MAX_CLIENTS) return;
  bb_wds_2d_said[slot] = 1;
  const uint32_t err = cbd_error(sdu, n);
  if (n >= 7u && n - 7u <= sizeof bb_wds_2d_cache[slot]) {
    memcpy(bb_wds_2d_cache[slot], sdu + 7, n - 7u);
    bb_wds_2d_cache_len[slot] = (uint16_t)(n - 7u);
  }
  mdm_milestone("WDS 0x2d answer err 0x%x len %u", err, n);
  bb_wds_survey(cid, sdu, n);   // TLV types and lengths
  if (err) return;
  char hex[3 * 32 + 1];
  for (uint32_t off = 0; off < n && off < 128u; off += 32u) {
    uint32_t hu = 0;
    for (uint32_t i = off; i < n && i < off + 32u; i++)
      hu += (uint32_t)snprintf(hex + hu, sizeof hex - hu, "%02x", sdu[i]);
    hex[hu] = 0;
    mdm_milestone("WDS 0x2d hex+%u %s", off, hex);
  }
  uint32_t l6 = 0, l4 = 0, lm = 0, lg = 0, lmtu = 0;
  const uint32_t unit = bb_pdp_clients[slot].mux ? bb_pdp_clients[slot].mux - 1u : 0u;
  const uint8_t *v6 = cbd_find(sdu, n, 0x25, &l6);
  if (v6 && l6 == 17u && v6[16] && v6[16] <= 128u) {
    mdm_milestone("WDS 0x2d IPv6 %02x%02x:%02x%02x prefix %u queued for pdp_ip%u", v6[0], v6[1], v6[2], v6[3], v6[16], unit);
    if (bb_pdp_lock) {
      IOLockLock(bb_pdp_lock);
      bb_pdp_install_v6.pending = 1;
      bb_pdp_install_v6.unit = unit;
      memcpy(bb_pdp_install_v6.v6, v6, 17);
      IOLockUnlock(bb_pdp_lock);
    }
  } else {
    mdm_milestone("WDS 0x2d no IPv6 address TLV (0x25)");
  }
  const uint8_t *v4 = cbd_find(sdu, n, 0x1e, &l4);
  const uint8_t *mask = cbd_find(sdu, n, 0x21, &lm);
  const uint8_t *gw = cbd_find(sdu, n, 0x20, &lg);
  if (v4 && l4 == 4u && mask && lm == 4u) {
    /* QMI IPv4 fields are guint32 little-endian: the wire bytes are reversed. */
    const uint8_t a[4] = { v4[3], v4[2], v4[1], v4[0] };
    const uint8_t m[4] = { mask[3], mask[2], mask[1], mask[0] };
    const uint8_t g[4] = { (uint8_t)(gw && lg == 4u ? gw[3] : 0u), (uint8_t)(gw && lg == 4u ? gw[2] : 0u),
                           (uint8_t)(gw && lg == 4u ? gw[1] : 0u), (uint8_t)(gw && lg == 4u ? gw[0] : 0u) };
    mdm_milestone("WDS 0x2d IPv4 %u.%u.%u.%u mask %u.%u.%u.%u gw %u.%u.%u.%u queued for pdp_ip%u",
                  a[0], a[1], a[2], a[3], m[0], m[1], m[2], m[3], g[0], g[1], g[2], g[3], unit);
    if (bb_pdp_lock) {
      IOLockLock(bb_pdp_lock);
      bb_pdp_install_v4.pending = 1;
      bb_pdp_install_v4.unit = unit;
      memcpy(bb_pdp_install_v4.v4, a, 4);
      memcpy(bb_pdp_install_v4.mask, m, 4);
      memcpy(bb_pdp_install_v4.gw, g, 4);
      IOLockUnlock(bb_pdp_lock);
    }
  } else if (v4 && l4 == 4u) {
    mdm_milestone("WDS 0x2d IPv4 without a mask: not installed");
  }
  uint32_t ld1 = 0, ld2 = 0;
  const uint8_t *d1 = cbd_find(sdu, n, 0x15, &ld1);
  const uint8_t *d2 = cbd_find(sdu, n, 0x16, &ld2);
  if (d1 && ld1 == 4u && d2 && ld2 == 4u)
    mdm_milestone("WDS 0x2d DNS %u.%u.%u.%u %u.%u.%u.%u", d1[3], d1[2], d1[1], d1[0], d2[3], d2[2], d2[1], d2[0]);
  for (uint32_t k = 0; k < CBQ_MAX_CLIENTS; k++)
    if (bb_wds_borrowed[k] && bb_wds_2d_cache_len[slot] && bb_wds_2d_cache_len[slot] <= sizeof bb_wds_2d_cache[k]) {
      memcpy(bb_wds_2d_cache[k], bb_wds_2d_cache[slot], bb_wds_2d_cache_len[slot]);
      bb_wds_2d_cache_len[k] = bb_wds_2d_cache_len[slot];
    }
  const uint8_t *mtu = cbd_find(sdu, n, 0x29, &lmtu);
  if (mtu && lmtu == 4u)
    mdm_milestone("WDS 0x2d mtu %u", cbd_rd32(mtu));
  else
    mdm_milestone("WDS 0x2d no MTU TLV (0x29)");
  uint32_t lp = 0;
  const uint8_t *prof = cbd_find(sdu, n, 0x11, &lp);
  if (prof && lp == 2u) mdm_milestone("WDS 0x2d profile type %u index %u", prof[0], prof[1]);
}

/* The Internet Start was answered: a secondary Start held for it either borrows the handle or
 * goes on to the X55 (no handle). */
static void
bb_wds_resolve_secondary(bool ok, uint32_t handle, bool keep_waiting)
{
  for (uint32_t k = 0; k < bb_wds_held_count; k++) {
    struct bb_wds_held_entry &q = bb_wds_held[(bb_wds_held_head + k) % BB_WDS_HELD];
    if (!q.used || !q.wait_internet) continue;
    if (!ok) { if (!keep_waiting) q.wait_internet = 0; continue; }
    uint8_t hb[4], tlv[7];
    cbd_wr32(hb, handle);
    const uint32_t tn = cbd_tlv(tlv, sizeof tlv, 0x01, hb, 4);
    const uint32_t m = cbq_private_message(CBQ_QMI_RESPONSE, q.txn, CBP_START, CBD_SVC_WDS, q.cid, 0, tlv, tn, bb_out, sizeof bb_out);
    if (m) bb_push(bb_qmux_channel(q.channel), bb_out, m);
    const uint32_t hs = q.local_port - CBQ_PORT_BASE;
    if (hs < CBQ_MAX_CLIENTS) bb_wds_borrowed[hs] = 1;
    mdm_milestone("WDS held secondary cid %u txn %u answered with the Internet handle 0x%x", q.cid, q.txn, handle);
    q.used = 0;
  }
}

/* Answers to the bridge's own 0xfeNN WDS requests: matched, logged and never handed to ABM. */
static void
bb_wds_synthetic_answer(uint32_t local_port, uint32_t cid, const uint8_t *sdu, uint32_t n)
{
  const uint32_t slot = local_port - CBQ_PORT_BASE;
  if (!cbd_sdu_ok(sdu, n)) return;
  const uint32_t txn = cbd_rd16(sdu + 1), msg = cbd_rd16(sdu + 3), err = cbd_error(sdu, n);
  if (slot >= CBQ_MAX_CLIENTS) {
    BB_LOG("WDS synthetic answer msg 0x%x txn %u: port 0x%x has no client\n", msg, txn, local_port);
    return;
  }
  if (msg == 0x00a2u && txn == bb_wds_a2_txn[slot]) {
    bb_wds_a2_ok[slot] = err == 0;
    mdm_milestone("WDS 0xa2 answer 0x%x", err);
  } else if (msg == 0x004du && txn == bb_wds_4d_txn[slot]) {
    bb_wds_4d_ok[slot] = err == 0;
    bb_wds_4d_said[slot] = 1;
    BB_LOG("WDS Set IP Family answer txn 0x%x err 0x%x\n", txn, err);
    mdm_milestone("WDS 0x4d answer 0x%x (family %u)", err, bb_wds_setfam_value);
    bb_wds_start_go = true;   // a Start held for this answer may go
  } else if (msg == 0x00afu && txn == bb_wds_af_txn[slot] && bb_wds_af_stage[slot] == 1) {
    bb_wds_af_stage[slot] = 2;
    BB_LOG("WDS Bind Subscription answer txn 0x%x err 0x%x\n", txn, err);
    mdm_milestone("WDS 0xaf answer 0x%x", err);
    bb_wds_survey_send(slot);
  } else if ((msg == 0x00b0u && txn == bb_wds_survey_txn[slot][0]) ||
             (msg == 0x002au && txn == bb_wds_survey_txn[slot][1])) {
    bb_wds_survey_seen[slot] = 1;
    bb_wds_survey(cid, sdu, n);
    if (msg == 0x002au) bb_wds_survey_profiles(slot, sdu, n);
  } else if (msg == 0x00b0u && txn == bb_wds_b0_txn[slot]) {
    uint32_t bl = 0;
    const uint8_t *bv = cbd_find(sdu, n, 0x01, &bl);
    mdm_milestone("WDS 0xb0 bind subscription answer %u err 0x%x", bv && bl ? bv[0] : 0xffffu, err);
  } else if (msg == 0x002du && txn == bb_wds_2d_txn[slot]) {
    bb_wds_settings_answer(slot, cid, sdu, n);
  } else {
    bool mine = false;
    for (uint32_t k = 0; k < 3u && !mine; k++)
      if (msg == 0x002bu && txn == bb_wds_2b_txn[slot][k]) { bb_wds_survey(cid, sdu, n); bb_wds_survey_seen[slot] = 1; mine = true; }
    if (!mine)
      BB_LOG("WDS synthetic answer msg 0x%x txn %u cid %u err 0x%x: not ours\n", msg, txn, cid, err);
  }
}

static char bb_wds_start_apn[33];       // wds_start_apn=NAME: TLV 0x14 APN added to Start Network if it has none
static uint32_t bb_wds_start_insert_family; // wds_start_insert_family=N: TLV 0x19 added when Start has none
static bool bb_wds_start_insert;        // wds_start_insert=1: TLV 0x19=0 added (the value 0, never tried)
static bool bb_wds_start_minimal;       // wds_start_minimal=1: Start keeps only TLV 0x19
static uint8_t bb_wds_start_req[192];
static bool bb_wds_profile_min;         // wds_profile_min=1: 0xc7 is forwarded with only 0x01/0x11/0x14

static bool bb_wds_attach_push(uint32_t service, const uint8_t *sdu, uint32_t n)
{
  if (service != CBD_SVC_WDS || !cbd_sdu_ok(sdu, n) || sdu[0] != 0u || cbd_rd16(sdu + 3) != 0x0028u) return false;
  const uint32_t end = 7u + cbd_rd16(sdu + 5);
  for (uint32_t at = 7u; at + 3u <= end;) {
    const uint32_t type = sdu[at], len = cbd_rd16(sdu + at + 1);
    if (at + 3u + len > end) break;
    if (type == 0x01u && len == 2u) return sdu[at + 4] == 0xffu;
    at += 3u + len;
  }
  return false;
}

// One write from ABM on a channel, after its bytes were copied in.
static void bb_host_write(uint32_t channel, const uint8_t *data, uint32_t len)
{
  bb_channel *c = &bb_ch[channel];
  c->frames_in++;
  c->bytes_in += len;
  if (channel == CBH_SAHARA) {
    const enum cbs_state before = bb_sahara.state;
    for (uint32_t at = 0; at < len && bb_sahara.state != CBS_FAILED;) {
      struct cbs_out o;
      const uint32_t used = cbs_receive(&bb_sahara, data + at, len - at, &o);
      for (uint32_t i = 0; i < o.count; i++) bb_push(CBH_SAHARA, o.data[i], o.len[i]);
      if (!used) break;
      at += used;
    }
    if (bb_sahara.state != before && bb_sahara.state == CBS_COMMAND)
      BB_LOG("sahara command mode\n");
    if (bb_sahara.state != before && (bb_sahara.state == CBS_FINISHED || bb_sahara.state == CBS_FAILED || bb_sahara.state == CBS_WAIT_DONE))
      BB_LOG("sahara %s, image %u of %u (id 0x%x), host mode %u status %u, last command %u, %u requests, %llu bytes\n",
             bb_sahara.state == CBS_FINISHED ? "finished" : bb_sahara.state == CBS_FAILED ? "failed" : "image read",
             bb_sahara.image_index + 1, bb_sahara.image_count, bb_sahara.images[bb_sahara.image_index], bb_sahara.host_mode,
             bb_sahara.host_status, bb_sahara.last_command, bb_sahara.requests, bb_sahara.bytes);
    return;
  }
  if (channel != CBH_QMUX1 && channel != CBH_QMUX2) return;   // counted above, nothing behind it
  const uint32_t qmux = channel == CBH_QMUX1 ? 0 : 1;
  bb_trace_frame("host", qmux + 1u, data, len);
  // A faulted X55 is not answered at all: ABM's in-flight QMI transaction must stay unanswered so its ATCS
  // timer fires and CommCenter runs its own baseband reset. A live link passes even before umi_bb_modem_ready
  // clears the flag (umi_mdm_restart=1). Boot never reaches this: only a fault sets the flag.
  if (bb_transport_lost && umi_modem_state() != 1) {
    if (!bb_lost_drops)   // once per boot; the periodic summary carries the count
      BB_LOG("transport lost: dropping host QMUX (no reply) so ABM resets (qmux reads waiting %u/%u)\n",
             bb_ch[CBH_QMUX1].reads_waiting, bb_ch[CBH_QMUX2].reads_waiting);
    bb_lost_drops++;
    return;
  }
  // A switch sampled since the last poll pass applies before this frame is answered: the gate a
  // frame sees (0x28 private, the 0xe1/0x28 stub answers) is never older than the last sample.
  ims_apply_switch();
  const struct cbq_result r = cbq_from_host(&bb_qmux, qmux, data, len, bb_out, sizeof bb_out);
  cellinfo_prune();   // CTL release/sync/allocation may change NAS ownership immediately
  ims_prune();
  switch (r.kind) {
  case CBQ_TO_HOST:
    // CTL allocation or release may recycle a QRTR port with a different QMUX owner.
    if (r.service == CBD_SVC_WDS && r.local_port >= CBQ_PORT_BASE && r.local_port < CBQ_PORT_BASE + CBQ_MAX_CLIENTS) {
      const uint32_t ws = r.local_port - CBQ_PORT_BASE;
      bb_wds_bindings[ws] = WDS_UNBOUND;
      bb_wds_prepared[ws] = bb_wds_prep_said[ws] = 0;
      bb_wds_a2_txn[ws] = bb_wds_4d_txn[ws] = bb_wds_af_txn[ws] = 0;
      bb_wds_a2_ok[ws] = bb_wds_4d_ok[ws] = bb_wds_af_stage[ws] = bb_wds_survey_sent[ws] = 0;
      bb_wds_4d_tries[ws] = 0;
      bb_wds_pace_ms[ws] = 0;
      bb_wds_last_profile[ws] = 0;
      bb_wds_not_before[ws] = 0;
      bb_wds_retry_at[ws] = bb_wds_retry_count[ws] = bb_wds_retry_len[ws] = bb_wds_internet[ws] = 0;
      bb_wds_2d_txn[ws] = 0; bb_wds_2d_at[ws] = 0; bb_wds_2d_said[ws] = 0;
      bb_wds_survey_at[ws] = 0; bb_wds_survey_seen[ws] = bb_wds_survey_stale[ws] = 0;
      for (uint32_t k = 0; k < 2; k++) bb_wds_survey_txn[ws][k] = 0;
      for (uint32_t k = 0; k < 3; k++) bb_wds_2b_txn[ws][k] = 0;
      bb_wds_2d_cache_len[ws] = 0;
    }
    if (r.service == CBD_SVC_WDS && data && len >= CBQ_HDR + 4u) {
      const uint32_t ctlm = (uint32_t)(data[CBQ_HDR + 2] | data[CBQ_HDR + 3] << 8);
      static uint32_t ctl_said;
      if ((ctlm == CBQ_CTL_GET_CLIENT_ID || ctlm == CBQ_CTL_RELEASE_CLIENT_ID) && ctl_said++ < 60u) {
        mdm_milestone("WDS CTL %s cid %u port 0x%x", ctlm == CBQ_CTL_GET_CLIENT_ID ? "alloc" : "free", r.cid, r.local_port);
        BB_LOG("WDS CTL %s cid %u port 0x%x\n", ctlm == CBQ_CTL_GET_CLIENT_ID ? "alloc" : "free", r.cid, r.local_port);
      }
    }
    ims_note_ctl(data, len, bb_out, r.len);
    bb_push(channel, bb_out, r.len);
    if (bb_qmux.ctl_other != bb_ctl_logged) {
      bb_ctl_logged = bb_qmux.ctl_other;
      BB_LOG("CTL message 0x%x accepted without action\n", (uint32_t)(data[CBQ_HDR + 2] | data[CBQ_HDR + 3] << 8));
    }
    break;
  case CBQ_TO_MODEM: {
    const uint8_t *sdu = data + CBQ_HDR;
    uint32_t n = r.len;
    // Apple-private NAS DisableIccidRequest (0x00eb, from QMIMav20DataSubscriptionCommandDriver::sendDisableIccidCommand_sync)
    // and its indication 0x00ec: the SDX55M answers 0x46 and CommCenter soft-resets baseband with "Data Subscription failure."
    // after six retries. Answer the request success locally and send the modem's DisableIccidIndication (TLV 0x10 = nas::tlv::Iccid,
    // value is a 1-byte length plus the bytes; echo the request's Iccid TLV or an empty one) so the driver completes.
    if (r.service == CBD_SVC_NAS && cbd_sdu_ok(sdu, n) && sdu[0] == CBQ_QMI_REQUEST) {
      const uint32_t nas_msg = cbd_rd16(sdu + 3);
      if (nas_msg == 0x00ebu) {
        const uint32_t m = cbq_private_answer(sdu, r.service, r.cid, 0, nullptr, 0, bb_out, sizeof bb_out);
        if (m) bb_push(channel, bb_out, m);
        uint8_t tlvs[256];
        uint32_t tlen = 0, ilen = 0;
        const uint8_t *iv = cbd_find(sdu, n, 0x10u, &ilen);
        if (iv && ilen && ilen <= sizeof(tlvs) - 3u) {
          tlvs[0] = 0x10u; cbd_wr16(tlvs + 1, ilen); memcpy(tlvs + 3, iv, ilen); tlen = 3u + ilen;
        } else {
          static const uint8_t empty_iccid[4] = { 0x10u, 0x01u, 0x00u, 0x00u };
          memcpy(tlvs, empty_iccid, sizeof empty_iccid); tlen = sizeof empty_iccid;
        }
        const uint32_t ind = cbq_private_message(CBQ_QMI_INDICATION, 0, 0x00ecu, r.service, r.cid, 0, tlvs, tlen, bb_out,
                                                 sizeof bb_out);
        if (ind) bb_push(channel, bb_out, ind);
        static uint32_t logged;
        if (logged++ < 8)
          BB_LOG("NAS DisableIccidRequest (0xeb) answered locally: success + DisableIccidIndication (0xec), Iccid TLV %u bytes\n",
                 tlen);
        break;
      }
      if (nas_msg == 0x00ecu) {
        const uint32_t m = cbq_private_answer(sdu, r.service, r.cid, CBQ_ERR_NOT_SUPPORTED, nullptr, 0, bb_out, sizeof bb_out);
        if (m) bb_push(channel, bb_out, m);
        break;
      }
    }
    // Route B probe (report INVESTIGATION-routeB-x55-noreg.md §3.2b): one line for iOS's IMS Start
    // Network -- TLV 0x31 profile index and vendor 0xC2 -- so it can be matched against the modem's
    // own IMSDCM 0x20 request. Off with the switch; never changes the request.
    ims_wds_profile_probe(r.cid, r.service, sdu, n);
    if (cellinfo_host(r, sdu, n)) break;
    // Route B (modem-ims): NAS voice domain preference PS only; with the switch off this returns 0
    // and the request is forwarded byte for byte.
    const uint32_t nas = ims_nas_voice_domain(r.service, sdu, n, bb_nas, sizeof bb_nas);
    if (nas) { sdu = bb_nas; n = nas; }
    const struct umi_ims_request_fix ims = ims_prepare(r.service, sdu, n);
    if (ims.len) { sdu = ims_fix; n = ims.len; }
    if (ims_enabled && umi_ims_modem_registration_command(r.service, cbd_rd16(sdu + 3))) {
      bb_answer_error(r.channel, r.service, r.cid, cbd_rd16(sdu + 1), cbd_rd16(sdu + 3), CBQ_ERR_NOT_SUPPORTED,
                      "Apple IMS owns registration; modem IMS configuration prohibited");
      break;
    }
    if (ims.is_ims && !ims_bearer_allowed()) {
      IMS_LOG("IMS start held: modem registration %d; audit required\n", ims_audit.registration);
      bb_answer_error(r.channel, r.service, r.cid, cbd_rd16(sdu + 1), cbd_rd16(sdu + 3), 0x5au,
                      "modem IMS registration audit not idle");
      break;
    }
    ims_note("tx", r, sdu, n);
    // Apple's report configuration this firmware does not know (coachz_bb_data.h): accepted here, not forwarded.
    if (cbd_vendor_reporting(r.service, sdu, n)) {
      const uint32_t m = cbq_private_answer(sdu, r.service, r.cid, 0, nullptr, 0, bb_out, sizeof bb_out);
      if (m) bb_push(channel, bb_out, m);
      if (bb_req_lines++ < BB_REQ_LINES)
        BB_LOG("req svc 0x%x msg 0x%x txn %u cid %u answered here: success (vendor reporting)\n", r.service, cbd_rd16(sdu + 3),
               cbd_rd16(sdu + 1), r.cid);
      break;
    }
    if (bb_wds_apn_local && bb_wds_attach_push(r.service, sdu, n)) {
      const uint32_t m = cbq_private_answer(sdu, r.service, r.cid, 0, nullptr, 0, bb_out, sizeof bb_out);
      if (m) bb_push(channel, bb_out, m);
      static uint32_t apn_local_said;
      if (apn_local_said++ < 8)
        BB_LOG("WDS attach-APN push (Modify Profile 0x28, profile 255) answered here: success, not sent (wds_apn_local)\n");
      break;
    }
    // WDS Modify Profile Settings (0xc7): the X55 answers QMI_ERR_INTERNAL and CommCenter gives up the
    // whole context activation on it. Answered here with success, the context goes on to Start Network
    // on the profile the X55 already has. wds_apn_local=1 (the X55 does not get iOS's profile).
    if (bb_wds_apn_local && r.service == CBD_SVC_WDS && cbd_sdu_ok(sdu, n) && sdu[0] == 0u && cbd_rd16(sdu + 3) == 0x00c7u) {
      bb_wds_tlv_log(r.service, sdu, n);   // the request is answered here, so the forward path never logs it
      if (bb_wds_profile_min) {
        // Only the profile id/type, the PDP type and the APN go to the X55: the Apple TLVs (dd/1b/1c/1d)
        // are what its QMI_ERR_INTERNAL may be about. Its answer is passed on as it comes.
        uint8_t req[128];
        const uint32_t end = 7u + cbd_rd16(sdu + 5);
        uint32_t w = 7;
        for (uint32_t k = 0; k < 7u; k++) req[k] = sdu[k];
        for (uint32_t at = 7u; at + 3u <= end && w + 3u < sizeof req;) {
          const uint32_t l = cbd_rd16(sdu + at + 1);
          if (at + 3u + l > end) break;
          const uint8_t ty = sdu[at];
          if ((ty == 0x01u || ty == 0x11u || ty == 0x14u) && w + 3u + l <= sizeof req) {
            memcpy(req + w, sdu + at, 3u + l);
            w += 3u + l;
          }
          at += 3u + l;
        }
        req[5] = (uint8_t)(w - 7u);
        req[6] = (uint8_t)((w - 7u) >> 8);
        mdm_milestone("WDS 0xc7 minimal, %u bytes to the X55", w - 7u);
        bb_forward(r, req, w);
        break;
      }
      const uint32_t m = cbq_private_answer(sdu, r.service, r.cid, 0, nullptr, 0, bb_out, sizeof bb_out);
      if (m) bb_push(channel, bb_out, m);
      mdm_milestone("WDS 0xc7 answered here (wds_apn_local)");
      break;
    }
    if (r.service == CBD_SVC_NAS && cbd_sdu_ok(sdu, n) && sdu[0] == CBQ_QMI_REQUEST && cbd_rd16(sdu + 3) == 0x0045u) {
      uint32_t blen = 0;
      const uint8_t *bv = cbd_find(sdu, n, 0x01, &blen);
      if (bv && blen >= 1) {
        const uint32_t sub = blen >= 4 ? (uint32_t)(bv[0] | bv[1] << 8 | bv[2] << 16 | bv[3] << 24) : bv[0];
        const uint32_t nslot = r.local_port - CBQ_PORT_BASE;
        if (nslot < CBQ_MAX_CLIENTS) {
          bb_nas_sub[nslot] = sub <= 0xfe ? (uint8_t)sub : 1u;
          bb_nas_sub_known[nslot] = true;
        }
        BB_LOG("NAS host bind subscription %u for port 0x%x (wire 0x%x)\n", sub, r.local_port,
               BB_NAS_MUX_BASE + bb_nas_wire_index(nslot));
      }
    }
    if (r.service == CBD_SVC_WDS) bb_pdp_note(r.local_port, r.cid, r.channel, sdu, n);
    if (r.service == CBD_SVC_WDS && r.local_port >= CBQ_PORT_BASE && r.local_port < CBQ_PORT_BASE + CBQ_MAX_CLIENTS &&
        cbd_sdu_ok(sdu, n) && sdu[0] == 0u && cbd_rd16(sdu + 3) == 0x004du) {
      const uint32_t hslot = r.local_port - CBQ_PORT_BASE;
      bb_wds_4d_ok[hslot] = 0;      // the host changed the family: ours must be sent again
      bb_wds_4d_tries[hslot] = 0;
    }
    if (r.service == CBD_SVC_WDS) bb_wds_survey(r.cid, sdu, n);
    if (r.service == BB_SVC_WDA) bb_wda_request(sdu, n);
    bb_sim_request(r, sdu);
    // A bind naming only a mux (v23: WDS 0xa2 and QOS 0x2b, answered QMI_ERR_INVALID_ARG 0x30) gets the X55's data port.
    const struct cbd_fix f = cbd_endpoint_fix(r.service, sdu, n, bb_fix, sizeof bb_fix, CBD_EP_PCIE, CBD_EP_IP_HW0);
    if (f.len) {
      if (bb_endpoint_fixes++ < 16)
        BB_LOG("data port: service %u message 0x%x endpoint %u/%u %s %u/%u\n", r.service, cbd_rd16(sdu + 3), f.before_type,
               f.before_interface, f.inserted ? "added as" : "now", CBD_EP_PCIE, CBD_EP_IP_HW0);
      sdu = bb_fix;
      n = f.len;
    } else if (n <= sizeof bb_fix) {
      memcpy(bb_fix, sdu, n);
      if (const uint32_t mode = ubp_dms_mode_fix(r.service, bb_fix, n)) {
        BB_LOG("DMS operating mode %u (%s) sent as low power (1): the X55 is not restarted here\n", mode,
               mode == UBP_MODE_RESET ? "reset" : "shutting down");
        sdu = bb_fix;
      } else if (bb_cbn_apn_fix(r.service, bb_fix, n)) {
        sdu = bb_fix;
      }
    }
    bb_wds_tlv_log(r.service, sdu, n);
    // On dual-SIM X55M with physical slot 2 switched to logical slot 1 (Primary GW provisioned),
    // the modem's EFS default data subscription may still point to subscription 2, causing
    // CM_ACL_FAILURE (verbose 3/1042) on every single-SIM CommCenter WDS Start Network unless
    // each WDS client binds Subscription 1 (PRIMARY) via WDS Bind Subscription (0x00af).
    const uint32_t slot = r.local_port - CBQ_PORT_BASE;
    if (r.service == BB_SVC_WDA && slot < CBQ_MAX_CLIENTS && sdu[0] == CBQ_QMI_REQUEST && cbd_sdu_ok(sdu, n) &&
        cbd_rd16(sdu + 3) == CBD_WDA_SET_DATA_FORMAT && n <= sizeof bb_wda_req) {
      const uint32_t llp = cbd_u32(sdu, n, 0x11), ul = cbd_u32(sdu, n, 0x12), dl = cbd_u32(sdu, n, 0x13), size = cbd_u32(sdu, n, 0x16);
      bb_wda_ul[slot] = bb_wda_dl[slot] = 0;
      if (llp == CBD_LLP_RAW_IP && size && size <= BB_QMAP_MAX && ul != 0xffffffffu && dl != 0xffffffffu &&
          (ul != CBD_DAP_QMAP || dl != CBD_DAP_QMAP)) {
        memcpy(bb_wda_req, sdu, n);
        if (bb_wda_dap(bb_wda_req, n, CBD_DAP_QMAP, CBD_DAP_QMAP)) {
          sdu = bb_wda_req;
          bb_wda_ul[slot] = ul; bb_wda_dl[slot] = dl;
          BB_LOG("data format for the X55: link %d uplink %d downlink %d -> %d/%d (basic QMAP, alioth MHI framing), ABM's answer echoes %d/%d\n",
                 (int)llp, (int)ul, (int)dl, CBD_DAP_QMAP, CBD_DAP_QMAP, (int)ul, (int)dl);
          mdm_milestone("WDA ABM asked %u/%u, X55 told %u/%u", ul, dl, CBD_DAP_QMAP, CBD_DAP_QMAP);
        }
      }
    }
    if (r.service != CBD_SVC_WDS || slot >= CBQ_MAX_CLIENTS) {
      bb_forward(r, sdu, n);
      break;
    }
    enum wds_binding &binding = bb_wds_bindings[slot];
    const uint32_t msg = cbd_sdu_ok(sdu, n) && sdu[0] == CBQ_QMI_REQUEST ? cbd_rd16(sdu + 3) : 0u;
    if (bb_wds_prepare_on && !bb_wds_prepared[slot]) {
      // From the first WDS message of the client (v55/v60 shape): doing it at Start broke registration.
      if (!bb_wds_prep_said[slot]) {
        bb_wds_prep_said[slot] = 1;
        mdm_milestone("WDS prepare no-op, msg 0x%x (reactive binds only)", msg);
      }
      if (bb_wds_prepare(r.local_port, r.node, r.port))
        bb_wds_prepared[slot] = 1;
    }
    if (msg == WDS_BIND_SUBSCRIPTION) {
      uint32_t len = 0;
      const uint8_t *v = cbd_find(sdu, n, 0x01, &len);
      if (v && len >= 1) {
        bb_last_host_sub = len >= 4 ? (uint32_t)(v[0] | v[1] << 8 | v[2] << 16 | v[3] << 24) : v[0];
        bb_wds_bind_sub[10] = (uint8_t)bb_last_host_sub;
        bb_wds_bind_sub[11] = (uint8_t)(bb_last_host_sub >> 8);
        bb_wds_bind_sub[12] = (uint8_t)(bb_last_host_sub >> 16);
        bb_wds_bind_sub[13] = (uint8_t)(bb_last_host_sub >> 24);
      }
      static uint32_t said;
      if (said++ < 8)
        BB_LOG("WDS host bind subscription %u (TLV %u bytes) cid %u: the fallback bind now %u\n", v && len ? v[0] : 0xffffu, len,
               r.cid, bb_last_host_sub);
    }
    if (msg == 0x004du && bb_wds_setfam_force && !bb_wds_first_4d_ms) bb_wds_first_4d_ms = bb_now_ms() ? bb_now_ms() : 1u;
    if (msg == 0x004du && bb_wds_setfam_force && bb_now_ms() - bb_wds_first_4d_ms >= bb_wds_force_after &&
        sdu[0] == 0u && n <= sizeof bb_wds_start_req) {
      // Gated: the force at 16 s (before UIM/NAS) came with NotRegistered in v61/v62; v60, without it, registered.
      if (!bb_wds_force_said) { bb_wds_force_said = 1; mdm_milestone("WDS force active after %u ms", bb_wds_force_after); }
      // thyme: Set IP Family first, 4/6 accepted; CommCenter sends 6 and a Start [19=4] then gets 0x40.
      memcpy(bb_wds_start_req, sdu, n);
      const uint32_t fend = 7u + cbd_rd16(bb_wds_start_req + 5);
      for (uint32_t at = 7u; at + 3u <= fend;) {
        const uint32_t l = cbd_rd16(bb_wds_start_req + at + 1);
        if (at + 3u + l > fend) break;
        if (bb_wds_start_req[at] == 0x01u && l == 1u) {
          bb_wds_start_req[at + 3] = (uint8_t)bb_wds_setfam_force;
          mdm_milestone("WDS 0x4d family %u -> %u", sdu[at + 3], bb_wds_setfam_force);
          sdu = bb_wds_start_req;
          break;
        }
        at += 3u + l;
      }
    }
    if (msg == CBP_SETTINGS && cbd_sdu_ok(sdu, n) && bb_wds_2d_cache_len[slot] && 7u + bb_wds_2d_cache_len[slot] <= sizeof bb_out) {
      const uint32_t cl = bb_wds_2d_cache_len[slot];
      bb_out[0] = CBQ_QMI_RESPONSE; bb_out[1] = sdu[1]; bb_out[2] = sdu[2];
      bb_out[3] = 0x2du; bb_out[4] = 0; bb_out[5] = (uint8_t)cl; bb_out[6] = (uint8_t)(cl >> 8);
      memcpy(bb_out + 7, bb_wds_2d_cache[slot], cl);
      bb_push(channel, bb_out, 7u + cl);
      mdm_milestone("WDS host 0x2d answered from the X55 cache (%u bytes) port 0x%x", cl, r.local_port);
      break;
    }
    if (msg == CBP_START) {
      uint32_t len = 0;
      const uint8_t *profile = cbd_find(sdu, n, 0x31, &len);
      const uint32_t profile_id = profile && len == 1u ? profile[0] : 0xffffffffu;
      const bool mux1 = slot < CBQ_MAX_CLIENTS && bb_pdp_clients[slot].mux == 1u;
      const bool family6_start = slot < CBQ_MAX_CLIENTS && bb_pdp_clients[slot].family == 6u;
      // The Internet line is mux 1. Only its family 6 Start gets the Set IP Family 4 + hold + 0x19=4
      // rewrite (v75 won with it; v76's mux 1 profile 7 family 6, passed unchanged, failed 6/50).
      // Mux 2/3 (IMS and the rest) and every family 4 Start are left exactly as the host sent them.
      const bool internet = mux1 && family6_start;

      static uint32_t said;
      if (said++ < 16)
        BB_LOG("WDS start: cid %u txn %u mux %u family %u profile %u port 0x%x\n", r.cid, cbd_rd16(sdu + 1),
               bb_pdp_clients[slot].mux, bb_pdp_clients[slot].family, profile && len == 1u ? profile[0] : 0xffffu,
               r.local_port);
      static uint32_t said_ms;
      if (said_ms++ < 40u)
        mdm_milestone("WDS start req cid %u txn %u mux %u family %u profile %u port 0x%x", r.cid, cbd_rd16(sdu + 1),
                      bb_pdp_clients[slot].mux, bb_pdp_clients[slot].family, profile_id, r.local_port);
      const uint32_t cmux = bb_pdp_clients[slot].mux;
      // A secondary IPv4 context (WirelessModemAuthentication, mux 2) started 1 ms after the
      // Internet one got 55 from the X55 and that error tore down the whole kDataContextBB,
      // Activated included. Borrow the Internet handle instead: now if the call is active, or
      // wait here for its answer when the Internet Start is still in flight. IPv6 (IMS) is not
      // touched, and the borrowed client's Stop is answered locally so it cannot end the call.
      if (bb_wds_secondary_ok && !internet && bb_pdp_clients[slot].family == 4u) {
        if (bb_wds_mux_handle[1]) {
          uint8_t hb[4], tlv[7];
          cbd_wr32(hb, bb_wds_mux_handle[1]);
          const uint32_t tn = cbd_tlv(tlv, sizeof tlv, 0x01, hb, 4);
          const uint32_t m = cbq_private_message(CBQ_QMI_RESPONSE, cbd_rd16(sdu + 1), CBP_START, r.service, r.cid, 0,
                                                 tlv, tn, bb_out, sizeof bb_out);
          if (m) bb_push(channel, bb_out, m);
          bb_wds_borrowed[slot] = 1;
          mdm_milestone("WDS secondary start cid %u mux %u profile %u answered with the Internet handle 0x%x", r.cid, cmux,
                        profile_id, bb_wds_mux_handle[1]);
          break;
        }
        const uint32_t held_before2 = bb_wds_held_count;
        if (bb_wds_internet_pending() && bb_wds_start_hold(r, sdu, n)) {
          if (bb_wds_held_count > held_before2)
            bb_wds_held[(bb_wds_held_head + bb_wds_held_count - 1u) % BB_WDS_HELD].wait_internet = 1;
          mdm_milestone("WDS secondary start cid %u held for the Internet answer", r.cid);
          break;
        }
      }
      if (bb_wds_cached_handle && cmux >= 1u && cmux <= 4u && bb_wds_mux_handle[cmux] &&
          bb_now_ms() - bb_wds_mux_handle_at[cmux] < 300000u && bb_wds_mux_profile[cmux] == profile_id) {
        uint8_t hb[4], tlv[7];
        cbd_wr32(hb, bb_wds_mux_handle[cmux]);
        const uint32_t tn = cbd_tlv(tlv, sizeof tlv, 0x01, hb, 4);
        const uint32_t m = cbq_private_message(CBQ_QMI_RESPONSE, cbd_rd16(sdu + 1), CBP_START, r.service, r.cid, 0,
                                               tlv, tn, bb_out, sizeof bb_out);
        if (m) bb_push(channel, bb_out, m);
        mdm_milestone("WDS start cid %u mux %u profile %u answered with the cached handle 0x%x", r.cid, cmux, profile_id,
                      bb_wds_mux_handle[cmux]);
        break;
      }
      // The X55 answers 0xe (CALL_FAILED) and CommCenter retries every ~60 ms: answer the close
      // repeats here instead of sending them, so the modem sees at most two Starts a second.
      if (bb_wds_pacing(slot) && bb_wds_start_hold(r, sdu, n)) {
        static uint32_t paced;
        if (paced++ < 16)
          BB_LOG("WDS start cid %u txn %u held by the 500 ms pacing\n", r.cid, cbd_rd16(sdu + 1));
        break;
      }
      bb_wds_start_sent_at[slot] = bb_now_ms() ? bb_now_ms() : 1u;
      bb_wds_last_profile[slot] = profile_id;
      if (internet && bb_wds_reset_at && bb_now_ms() - bb_wds_reset_at < 20000u) {
        bb_wds_not_before[slot] = bb_wds_reset_at + 20000u;
        if (bb_wds_start_hold(r, sdu, n)) {
          mdm_milestone("WDS Internet start parked until %u ms after the ABM reset", bb_wds_not_before[slot] - bb_wds_reset_at);
          break;
        }
      }
      const bool internet_prep = internet && bb_wds_internet_force_family;
      bb_wds_internet[slot] = internet ? 1u : 0u;
      if (internet_prep && !bb_wds_4d_ok[slot] && bb_wds_4d_tries[slot] < 3u)
        bb_wds_send_setfam(r.local_port, r.node, r.port, slot);
      const uint32_t held_before = bb_wds_held_count;
      if (internet_prep && !bb_wds_4d_ok[slot] && !bb_wds_4d_said[slot] && bb_wds_start_hold(r, sdu, n)) {
        if (bb_wds_held_count > held_before)
          bb_wds_held[(bb_wds_held_head + bb_wds_held_count - 1u) % BB_WDS_HELD].rewrite_19 = 1;
        static uint32_t held_said;
        if (held_said++ < 8)
          BB_LOG("WDS Internet start cid %u txn %u held for the 0x4d answer\n", r.cid, cbd_rd16(sdu + 1));
        mdm_milestone("WDS Internet start held for 0x4d");
        break;
      }
      // wds_start_profile=N: Start Network's TLV 0x31 (the profile index) is rewritten to N. With 0xc7
      // answered here the X55 does not have iOS's profile, and a start naming it fails CALL_FAILED.
      if (bb_wds_last_result == 0x40u && bb_now_ms() - bb_wds_last_start_ms < 2000u) {
        // backoff: the same Start every 60 ms after 0x40 only floods the ring
      } else if (internet_prep && bb_wds_4d_ok[slot] && (bb_wds_start_profile || bb_wds_start_family || bb_wds_start_strip || bb_wds_start_insert_family ||
           bb_wds_start_insert || bb_wds_start_apn[0] || bb_wds_start_minimal) && n <= sizeof bb_wds_start_req) {
        const uint32_t end = 7u + cbd_rd16(sdu + 5);
        const bool keep_all = internet;   // Internet keeps 31/35/3e, only 0x19 is ensured
        uint32_t w = 7;
        bool family_seen = false, kept31 = false, kept19 = false, kept14 = false;

        bb_wds_last_apn = 0;

        for (uint32_t k = 0; k < 7u; k++) bb_wds_start_req[k] = sdu[k];
        for (uint32_t at = 7u; at + 3u <= end;) {
          const uint32_t l = cbd_rd16(sdu + at + 1);
          const uint8_t ty = sdu[at];

          if (at + 3u + l > end) break;
          if (ty == 0x19u && l == 1u) family_seen = true;
          if (!(bb_wds_start_strip && ty == 0x31u) && !(bb_wds_start_minimal && !keep_all && ty != 0x19u) &&
              w + 3u + l <= sizeof bb_wds_start_req) {
            memcpy(bb_wds_start_req + w, sdu + at, 3u + l);
            if (ty == 0x31u && l == 1u && bb_wds_start_profile) bb_wds_start_req[w + 3] = (uint8_t)bb_wds_start_profile;
            if (ty == 0x19u && l == 1u && (bb_wds_start_family || internet))
              bb_wds_start_req[w + 3] = (uint8_t)(bb_wds_start_family ? bb_wds_start_family : bb_wds_setfam_value);
            kept31 |= ty == 0x31u;
            kept19 |= ty == 0x19u;
            kept14 |= ty == 0x14u;
            w += 3u + l;
          }
          at += 3u + l;
        }
        /* The OnePlus 8 Pro sequence is a Start with only TLV 0x19 (IP family): iOS never sends
         * one, so it has to be added, not rewritten. */
        if (!family_seen && (bb_wds_start_insert_family || bb_wds_start_insert) && w + 4u <= sizeof bb_wds_start_req) {
          bb_wds_start_req[w] = 0x19u;
          bb_wds_start_req[w + 1] = 1u;
          bb_wds_start_req[w + 2] = 0u;
          bb_wds_start_req[w + 3] = (uint8_t)(bb_wds_start_insert ? 0u : bb_wds_start_insert_family);
          kept19 = true;   /* the inserted one counts too: it is why the milestone said 19 0 on a 4 byte Start */
          w += 4u;
        }
        if (bb_wds_start_apn[0]) {
          uint32_t alen = 0;
          const uint8_t *apn = cbd_find(sdu, n, 0x14u, &alen);

          if (!apn) {
            alen = (uint32_t)strlen(bb_wds_start_apn);
            if (w + 3u + alen <= sizeof bb_wds_start_req) {
              bb_wds_start_req[w] = 0x14u;
              bb_wds_start_req[w + 1] = (uint8_t)alen;
              bb_wds_start_req[w + 2] = (uint8_t)(alen >> 8);
              memcpy(bb_wds_start_req + w + 3u, bb_wds_start_apn, alen);
              w += 3u + alen;
              bb_wds_last_apn = 1;
            }
          }
        }
        bb_wds_start_req[5] = (uint8_t)(w - 7u);
        bb_wds_start_req[6] = (uint8_t)((w - 7u) >> 8);
        sdu = bb_wds_start_req;
        n = w;
        mdm_milestone("WDS 0x20 rewritten: %u bytes, 31 %u 19 %u 14 %u, strip %u, prepared %u bind_err %d setfam_err %d cid %u", w - 7u,
          kept31 ? 1u : 0u, kept19 ? 1u : 0u, (kept14 || bb_wds_last_apn) ? 1u : 0u, bb_wds_start_strip ? 1u : 0u,
          slot < CBQ_MAX_CLIENTS ? bb_wds_prepared[slot] : 0u, bb_wds_bind_err, bb_wds_setfam_err, r.cid);
        char sent_hex[3 * 16 + 1];
        uint32_t sent_used = 0;
        for (uint32_t i = 7u; i < w && i < 23u; i++)
          sent_used += (uint32_t)snprintf(sent_hex + sent_used, sizeof sent_hex - sent_used, "%02x", bb_wds_start_req[i]);
        sent_hex[sent_used] = 0;
        mdm_milestone("WDS 0x20 sent cid %u tlvs %s", r.cid, sent_hex);
      } else {
        static uint32_t said_pass;
        if (said_pass++ < 16)
          mdm_milestone("WDS Start mux %u profile %u family %u passed unchanged",
                        slot < CBQ_MAX_CLIENTS ? bb_pdp_clients[slot].mux : 0u, profile_id,
                        slot < CBQ_MAX_CLIENTS ? bb_pdp_clients[slot].family : 0u);
      }
    }
    // A Stop Network is being processed by the X55: its Apple-private status notifications (0x55xx) are
    // answered here with 0xf (info unavailable, what the X55 itself returned after an answered Stop) for
    // 5 s, so they do not overlap it. Standard requests (0x2d Get Current Settings, the teardown's own read)
    // still go to the X55: holding them back may be what keeps its WDS from finishing the Stop.
    if (msg == CBP_STOP) {
      uint32_t hlen = 0;
      const uint8_t *handle = cbd_find(sdu, n, 0x01, &hlen);
      static uint32_t stops_said;
      if (stops_said++ < 8)
        BB_LOG("WDS stop: cid %u txn %u mux %u family %u handle %u\n", r.cid, cbd_rd16(sdu + 1), bb_pdp_clients[slot].mux,
               bb_pdp_clients[slot].family, handle && hlen == 4u ? cbd_rd32(handle) : 0xffffffffu);
      if (bb_wds_borrowed[slot]) {
        const uint32_t m = cbq_private_message(CBQ_QMI_RESPONSE, cbd_rd16(sdu + 1), CBP_STOP, r.service, r.cid, 0, nullptr, 0,
                                               bb_out, sizeof bb_out);
        if (m) bb_push(bb_qmux_channel(r.channel), bb_out, m);
        bb_wds_borrowed[slot] = 0;
        mdm_milestone("WDS borrowed cid %u txn %u Stop answered here, the Internet call is kept", r.cid, cbd_rd16(sdu + 1));
        break;
      }
      bb_wds_stop_at[slot] = bb_now_ms();
      /* a start still waiting for the gate is answered here: the Stop comes first now */
      for (uint32_t i = 0, j = bb_wds_held_head; i < bb_wds_held_count; i++, j++) {
        struct bb_wds_held_entry &q = bb_wds_held[j % BB_WDS_HELD];
        if (!q.used || q.local_port != r.local_port) continue;
        q.used = 0;
        bb_answer_error(q.channel, CBD_SVC_WDS, q.cid, q.txn, cbd_rd16(q.sdu + 3), 0x0fu, "WDS stop before start");
      }
    } else if (bb_pdp_clients[slot].stop_pending && (msg & 0xff00u) == 0x5500u && bb_now_ms() - bb_wds_stop_at[slot] < 5000u) {
      bb_answer_error(r.channel, r.service, r.cid, cbd_rd16(sdu + 1), msg, 0x0fu, "WDS Stop pending");
      break;
    }
    const enum wds_bind_action action = wds_bind_action_for(binding, msg);
    if (action == WDS_BIND_BEFORE && bb_queue_tx(r.local_port, r.node, r.port, bb_wds_bind_sub, sizeof bb_wds_bind_sub))
      binding = WDS_FALLBACK;
    // A Start right after the Stop answered waits: the X55 was seen never answering that one.
    if (msg == CBP_START && bb_wds_serial && bb_now_ms() < bb_wds_start_not_before && bb_wds_start_hold(r, sdu, n))
      break;
    // A Start while that client's Stop has no answer waits: the X55's WDS was seen hanging on exactly that.
    if (msg == CBP_START && bb_wds_serial && bb_pdp_clients[slot].stop_pending && bb_wds_start_hold(r, sdu, n)) {
      if (!bb_wds_start_busy && !bb_wds_start_blocked) {
        bb_wds_start_blocked = true;
        bb_wds_start_blocked_at = bb_now_ms();
        BB_LOG("WDS start blocked until the Stop of cid %u is resolved\n", r.cid);
      }
      break;
    }
    // One start in flight: the others wait (see the gate above).
    if (msg == CBP_START && bb_wds_serial && (bb_wds_start_busy || bb_wds_held_count) && bb_wds_start_hold(r, sdu, n))
      break;
    if (msg == CBP_START && bb_wds_serial && !bb_wds_start_busy) {
      bb_wds_start_busy = true;
      bb_wds_start_port = r.local_port;
      bb_wds_start_txn = cbd_rd16(sdu + 1);
      bb_wds_start_at = bb_now_ms();
    }
    if (bb_forward(r, sdu, n)) {
      if (action == WDS_RECORD_EXPLICIT)
        binding = WDS_EXPLICIT;
      else if (action == WDS_BIND_AFTER_MUX && bb_queue_tx(r.local_port, r.node, r.port, bb_wds_bind_sub, sizeof bb_wds_bind_sub))
        binding = WDS_FALLBACK;
    } else if (msg == CBP_START) {
      bb_wds_start_release(r.local_port, cbd_rd16(sdu + 1), "not sent");
    }
    break;
  }
  case CBQ_PRIVATE: {
    const uint8_t *sdu = data + CBQ_HDR;
    if (bb_private_answer(channel, r, sdu)) break;
    if (ims_audio_answer(channel, r, sdu)) break;   // AUDIO 0xe1 ARI CallEvent: media init's first gate
    if (ims_rtp_answer(channel, r, sdu)) break;   // IMSRTP 0x28 stub while the IMS switch is on
    ims_note_private(r.service, (uint32_t)(sdu[3] | sdu[4] << 8));
    bb_private_note(r.service, (uint32_t)(sdu[3] | sdu[4] << 8));
    const uint32_t n = cbq_private_unsupported(sdu, r.service, r.cid, bb_out, sizeof bb_out);
    if (n) bb_push(channel, bb_out, n);
    break;
  }
  case CBQ_DROP:
    bb_answer_unrouted(qmux, data, len);
    break;
  }
}

// ------------------------------------------------------------------ asynchronous completions
// IOUserClient::sendAsyncResult64 is a protected static; this never-instantiated subclass only forwards to it.
class UmiBasebandAsync : public IOUserClient {
public:
  static IOReturn send(OSAsyncReference64 reference, IOReturn result, io_user_reference_t *args, UInt32 count)
  {
    return sendAsyncResult64(reference, result, args, count);
  }
};

static void bb_finish_read(bb_read *read, IOReturn result, const uint8_t *data, uint32_t len)
{
  io_user_reference_t args[1] = { 0 };
  if (data && read->memory) {
    const uint32_t n = len < read->len ? len : read->len;
    args[0] = read->memory->writeBytes(0, data, n);
    if (len > read->len) result = kIOReturnOverrun;
  }
  if (read->memory) {
    read->memory->complete();
    read->memory->release();
    read->memory = nullptr;
  }
  UmiBasebandAsync::send(read->reference, result, args, 1);
}

static void bb_complete(thread_call_param_t, thread_call_param_t)
{
  for (;;) {
    bb_read read;
    bb_frame frame = { 0, nullptr };
    bool found = false;
    IOLockLock(bb_lock);
    for (uint32_t c = 0; c < CBH_PUBLISHED && !found; c++) {
      bb_channel *ch = &bb_ch[c];
      if (!ch->reads_waiting || !ch->count) continue;
      read = ch->reads[0];
      memmove(&ch->reads[0], &ch->reads[1], (--ch->reads_waiting) * sizeof ch->reads[0]);
      frame = bb_pop(c);
      found = true;
    }
    IOLockUnlock(bb_lock);
    if (!found) return;
    bb_finish_read(&read, kIOReturnSuccess, frame.data, frame.len);
    IOFreeData(frame.data, frame.len);
  }
}

// Every read a client has waiting ends with `result` (close, abort).
static void bb_abort_reads(uint32_t channel, void *owner, IOReturn result)
{
  bb_read ended[BB_READS];
  uint32_t n = 0;
  IOLockLock(bb_lock);
  bb_channel *ch = &bb_ch[channel];
  for (uint32_t i = 0; i < ch->reads_waiting;) {
    if (!owner || ch->reads[i].owner == owner) {
      ended[n++] = ch->reads[i];
      memmove(&ch->reads[i], &ch->reads[i + 1], (--ch->reads_waiting - i) * sizeof ch->reads[0]);
    } else {
      i++;
    }
  }
  IOLockWakeup(bb_lock, ch, false);
  IOLockUnlock(bb_lock);
  for (uint32_t i = 0; i < n; i++) bb_finish_read(&ended[i], result, nullptr, 0);
}

// ------------------------------------------------------------------ user memory
static uint8_t *bb_copy_in(task_t task, mach_vm_address_t address, uint32_t len)
{
  if (!len || len > BB_FRAME_MAX) return nullptr;
  IOMemoryDescriptor *memory = IOMemoryDescriptor::withAddressRange(address, len, kIODirectionOut, task);
  uint8_t *copy = static_cast<uint8_t *>(IOMallocData(len));
  bool ok = memory && copy && memory->prepare() == kIOReturnSuccess;
  if (ok) {
    ok = memory->readBytes(0, copy, len) == len;
    memory->complete();
  }
  OSSafeReleaseNULL(memory);
  if (!ok && copy) {
    IOFreeData(copy, len);
    copy = nullptr;
  }
  return copy;
}

static bool bb_async(IOExternalMethodArguments *args) { return args->asyncWakePort != MACH_PORT_NULL && args->asyncReference; }

static void bb_reply(IOExternalMethodArguments *args, IOReturn result, uint32_t count, uint64_t a = 0, uint64_t b = 0)
{
  io_user_reference_t values[2] = { a, b };
  OSAsyncReference64 reference;
  memset(reference, 0, sizeof reference);
  memcpy(reference, args->asyncReference, sizeof(io_user_reference_t) *
         (args->asyncReferenceCount < kOSAsyncRef64Count ? args->asyncReferenceCount : kOSAsyncRef64Count));
  UmiBasebandAsync::send(reference, result, values, count);
}

// ------------------------------------------------------------------ AppleBasebandPCIInterface
class AppleBasebandPCIUserClient : public IOUserClient {
  OSDeclareDefaultStructors(AppleBasebandPCIUserClient)
  task_t fTask;
  uint32_t fChannel;
public:
  bool initWithTask(task_t task, void *security, UInt32 type, OSDictionary *properties) override
  {
    fTask = task;
    return IOUserClient::initWithTask(task, security, type, properties);
  }
  void setChannel(uint32_t channel) { fChannel = channel; }
  IOReturn clientClose() override
  {
    closeChannel();
    terminate();
    return kIOReturnSuccess;
  }
  void closeChannel()
  {
    bb_abort_reads(fChannel, this, kIOReturnAborted);
    IOLockLock(bb_lock);
    if (bb_ch[fChannel].owner == this) bb_ch[fChannel].owner = nullptr;
    IOLockUnlock(bb_lock);
  }
  IOReturn write(IOExternalMethodArguments *args);
  IOReturn read(IOExternalMethodArguments *args);
  IOReturn readRegister(IOExternalMethodArguments *args);
  IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *, OSObject *, void *) override;
};
OSDefineMetaClassAndStructors(AppleBasebandPCIUserClient, IOUserClient)

IOReturn AppleBasebandPCIUserClient::write(IOExternalMethodArguments *args)
{
  uint8_t *copy = nullptr;
  uint32_t len = 0;
  if (bb_async(args)) {
    if (args->scalarInputCount < 2) return kIOReturnBadArgument;
    len = (uint32_t)args->scalarInput[1];
    copy = bb_copy_in(fTask, args->scalarInput[0], len);
  } else if (args->structureInputDescriptor) {
    IOMemoryDescriptor *memory = args->structureInputDescriptor;
    len = (uint32_t)memory->getLength();
    copy = len && len <= BB_FRAME_MAX ? static_cast<uint8_t *>(IOMallocData(len)) : nullptr;
    bool ok = copy && memory->prepare() == kIOReturnSuccess;
    if (ok) {
      ok = memory->readBytes(0, copy, len) == len;
      memory->complete();
    }
    if (!ok && copy) {
      IOFreeData(copy, len);
      copy = nullptr;
    }
  } else if (args->structureInput && args->structureInputSize) {
    len = args->structureInputSize;
    copy = len <= BB_FRAME_MAX ? static_cast<uint8_t *>(IOMallocData(len)) : nullptr;
    if (copy) memcpy(copy, args->structureInput, len);
  }
  if (!copy) return kIOReturnBadArgument;
  // umi_bb_poll samples the switch files at most once a second; a CTL request that allocates a
  // client or lists services (0x28 is private only while an IMS owner is on) samples them again
  // here, on this thread: VFS outside bb_lock, never on the modem thread (v31 §5.2).
  if (ims_ctl_wants_switch(copy, len)) ims_sample_switch();
  IOLockLock(bb_lock);
  bb_host_write(fChannel, copy, len);
  const bool to_modem = bb_tx_count != 0;
  IOLockUnlock(bb_lock);
  IOFreeData(copy, len);
  if (to_modem) umi_modem_wake();
  if (bb_async(args)) bb_reply(args, kIOReturnSuccess, 1, len);
  return kIOReturnSuccess;
}

IOReturn AppleBasebandPCIUserClient::read(IOExternalMethodArguments *args)
{
  if (bb_async(args)) {
    if (args->scalarInputCount < 2 || !args->scalarInput[1]) return kIOReturnBadArgument;
    bb_read r;
    memset(&r, 0, sizeof r);
    memcpy(r.reference, args->asyncReference, sizeof(io_user_reference_t) *
           (args->asyncReferenceCount < kOSAsyncRef64Count ? args->asyncReferenceCount : kOSAsyncRef64Count));
    r.len = (uint32_t)args->scalarInput[1];
    r.owner = this;
    r.memory = IOMemoryDescriptor::withAddressRange(args->scalarInput[0], r.len, kIODirectionIn, fTask);
    if (!r.memory || r.memory->prepare() != kIOReturnSuccess) {
      OSSafeReleaseNULL(r.memory);
      return kIOReturnVMError;
    }
    IOLockLock(bb_lock);
    bb_channel *ch = &bb_ch[fChannel];
    const bool queued = ch->reads_waiting < BB_READS;
    if (queued) ch->reads[ch->reads_waiting++] = r;
    if (queued && ch->count && bb_complete_call) thread_call_enter(bb_complete_call);
    IOLockUnlock(bb_lock);
    if (!queued) {
      r.memory->complete();
      r.memory->release();
      return kIOReturnNoResources;
    }
    return kIOReturnSuccess;
  }
  // synchronous: the next frame, waiting up to BB_SYNC_READ_SECONDS
  uint64_t deadline = 0;
  clock_interval_to_deadline(BB_SYNC_READ_SECONDS, kSecondScale, &deadline);
  IOLockLock(bb_lock);
  bb_channel *ch = &bb_ch[fChannel];
  int waited = THREAD_AWAKENED;
  while (!ch->count && ch->owner == this && waited == THREAD_AWAKENED)
    waited = IOLockSleepDeadline(bb_lock, ch, deadline, THREAD_INTERRUPTIBLE);
  bb_frame frame = bb_pop(fChannel);
  IOLockUnlock(bb_lock);
  if (!frame.data) return waited == THREAD_TIMED_OUT ? kIOReturnTimeout : kIOReturnAborted;
  IOReturn result = kIOReturnSuccess;
  if (args->structureOutputDescriptor) {
    IOMemoryDescriptor *memory = args->structureOutputDescriptor;
    const uint32_t room = (uint32_t)memory->getLength(), n = frame.len < room ? frame.len : room;
    if (memory->prepare() == kIOReturnSuccess) {
      memory->writeBytes(0, frame.data, n);
      memory->complete();
      args->structureOutputDescriptorSize = n;
    } else {
      result = kIOReturnVMError;
    }
    if (frame.len > room) result = kIOReturnOverrun;
  } else if (args->structureOutput) {
    const uint32_t n = frame.len < args->structureOutputSize ? frame.len : args->structureOutputSize;
    memcpy(args->structureOutput, frame.data, n);
    if (frame.len > args->structureOutputSize) result = kIOReturnOverrun;
    args->structureOutputSize = n;
  } else {
    result = kIOReturnBadArgument;
  }
  IOFreeData(frame.data, frame.len);
  return result;
}

// readRegister (BHI): one scalar, the register, and a structure output of the size asked for (cbs_read_register).
IOReturn AppleBasebandPCIUserClient::readRegister(IOExternalMethodArguments *args)
{
  if (args->scalarInputCount < 1) return kIOReturnBadArgument;
  const uint32_t reg = (uint32_t)args->scalarInput[0];
  static uint32_t seen;
  if (reg < 32 && !(__atomic_fetch_or(&seen, 1u << reg, __ATOMIC_RELAXED) & (1u << reg)))
    BB_LOG("%s register %u read, %u bytes\n", cbh_published[fChannel], reg,
           args->structureOutputDescriptor ? (uint32_t)args->structureOutputDescriptor->getLength() : args->structureOutputSize);
  if (args->structureOutput && args->structureOutputSize) {
    cbs_read_register(reg, static_cast<uint8_t *>(args->structureOutput), args->structureOutputSize);
    return kIOReturnSuccess;
  }
  if (IOMemoryDescriptor *memory = args->structureOutputDescriptor) {
    const uint32_t size = (uint32_t)memory->getLength();
    if (!size || size > BB_FRAME_MAX) return kIOReturnBadArgument;
    uint8_t *data = static_cast<uint8_t *>(IOMallocData(size));
    if (!data) return kIOReturnNoMemory;
    cbs_read_register(reg, data, size);
    IOReturn result = memory->prepare();
    if (result == kIOReturnSuccess) {
      memory->writeBytes(0, data, size);
      memory->complete();
      args->structureOutputDescriptorSize = size;
    }
    IOFreeData(data, size);
    return result;
  }
  return kIOReturnBadArgument;
}

// Selectors and shapes: coachz_bb_channels.h (libIOABP's IOConnectCall* sites; 20F66's channel table checked identical).
IOReturn AppleBasebandPCIUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *,
                                                    OSObject *, void *)
{
  if (!args) return kIOReturnBadArgument;
  switch (selector) {
  case 0: {   // open
    IOLockLock(bb_lock);
    bb_channel *ch = &bb_ch[fChannel];
    const bool free_channel = !ch->owner || ch->owner == this;
    if (free_channel) {
      ch->owner = this;
      if (!ch->opens++) BB_LOG("%s opened\n", cbh_published[fChannel]);
      if (fChannel == CBH_SAHARA && bb_boot_image_sent) {
        bb_boot_image_sent = false;
        if (bb_modem_ready) bb_sahara_restart();
        else {
          bb_hello_wanted = true;
          BB_LOG("sahara opened before the X55's QMI services: hello held until they are up\n");
        }
      }
    }
    IOLockUnlock(bb_lock);
    return free_channel ? kIOReturnSuccess : kIOReturnExclusiveAccess;
  }
  case 1:     // close
    closeChannel();
    return kIOReturnSuccess;
  case 2:
    return write(args);
  case 3:
    return read(args);
  case 4:     // sendImage (BHI): the X55 already runs its own firmware; the image is accepted and dropped
    BB_LOG("%s sendImage %llu bytes dropped\n", cbh_published[fChannel], args->scalarInputCount > 1 ? args->scalarInput[1] : 0ull);
    IOLockLock(bb_lock);
    if (fChannel == CBH_PBL) bb_boot_image_sent = true;
    IOLockUnlock(bb_lock);
    if (bb_async(args)) bb_reply(args, kIOReturnSuccess, 2, args->scalarInputCount > 1 ? args->scalarInput[1] : 0, 0);
    return kIOReturnSuccess;
  case 5:
    return readRegister(args);
  case 6:     // abort channel: pending reads end
    bb_abort_reads(fChannel, this, kIOReturnAborted);
    if (bb_async(args)) bb_reply(args, kIOReturnSuccess, 0);
    return kIOReturnSuccess;
  case 7:     // start channel
  case 9:     // map shared memory: nothing here reads it
  case 10:    // unmap
  case 12:    // deregister time event
    if (bb_async(args)) bb_reply(args, kIOReturnSuccess, 0);
    return kIOReturnSuccess;
  case 11:    // register time event: none is ever sent
    return kIOReturnSuccess;
  default:    // 8 time sync: no time base behind this channel
    BB_LOG("channel %s selector %u unsupported\n", cbh_published[fChannel], selector);
    return kIOReturnUnsupported;
  }
}

template <class Client>
static IOReturn bb_open(IOService *service, task_t task, void *security, UInt32 type, OSDictionary *properties, IOUserClient **out)
{
  if (!out) return kIOReturnBadArgument;
  *out = nullptr;
  Client *client = OSTypeAlloc(Client);
  if (!client) return kIOReturnNoMemory;
  if (!client->initWithTask(task, security, type, properties) || !client->attach(service)) {
    client->release();
    return kIOReturnError;
  }
  if (!client->start(service)) {
    client->detach(service);
    client->release();
    return kIOReturnError;
  }
  *out = client;
  return kIOReturnSuccess;
}

class AppleBasebandPCIInterface : public IOService {
  OSDeclareDefaultStructors(AppleBasebandPCIInterface)
  uint32_t fChannel;
public:
  bool setup(uint32_t channel)
  {
    fChannel = channel;
    return setProperty(CBH_PROTOCOL_KEY, cbh_published[channel]);
  }
  // libIOABP puts ABPInterfaceProtocol straight in the IOServiceMatching dictionary. IOKit does not compare a key it does not
  // know: the family's matchPropertyTable does, and without it every client gets whichever channel comes first.
  bool matchPropertyTable(OSDictionary *table, SInt32 *score) override
  {
    return IOService::matchPropertyTable(table, score) && matchProtocol(table);
  }
  bool matchPropertyTable(OSDictionary *table) override
  {
    return IOService::matchPropertyTable(table) && matchProtocol(table);
  }
  bool matchProtocol(OSDictionary *table) const
  {
    OSString *wanted = OSDynamicCast(OSString, table->getObject(CBH_PROTOCOL_KEY));
    bool ok = !wanted || wanted->isEqualTo(cbh_published[fChannel]);
    static uint32_t mlog;
    if (__atomic_fetch_add(&mlog, 1u, __ATOMIC_RELAXED) < 48)
      BB_LOG("channel match probe %s wanted %s -> %d\n", cbh_published[fChannel],
             wanted ? wanted->getCStringNoCopy() : "-", ok);
    return ok;
  }
  IOReturn newUserClient(task_t task, void *security, UInt32 type, OSDictionary *properties, IOUserClient **out) override
  {
    static uint32_t seen;
    if (!(__atomic_fetch_or(&seen, 1u << fChannel, __ATOMIC_RELAXED) & (1u << fChannel)))
      BB_LOG("first user client on %s\n", cbh_published[fChannel]);
    if (!out) return kIOReturnBadArgument;
    *out = nullptr;
    AppleBasebandPCIUserClient *client = OSTypeAlloc(AppleBasebandPCIUserClient);
    if (!client) return kIOReturnNoMemory;
    client->setChannel(fChannel);
    if (!client->initWithTask(task, security, type, properties) || !client->attach(this)) {
      client->release();
      return kIOReturnError;
    }
    if (!client->start(this)) {
      client->detach(this);
      client->release();
      return kIOReturnError;
    }
    *out = client;
    return kIOReturnSuccess;
  }
  IOReturn newUserClient(task_t task, void *security, UInt32 type, IOUserClient **out) override
  {
    return newUserClient(task, security, type, nullptr, out);
  }
};
OSDefineMetaClassAndStructors(AppleBasebandPCIInterface, IOService)

// ------------------------------------------------------------------ AppleBasebandPCIControl
class AppleBasebandPCIControlUserClient : public IOUserClient {
  OSDeclareDefaultStructors(AppleBasebandPCIControlUserClient)
  OSAsyncReference64 fLogs;
  bool fLogsPending;
public:
  void endLogs()
  {
    if (!fLogsPending) return;
    fLogsPending = false;
    io_user_reference_t none[1] = { 0 };
    UmiBasebandAsync::send(fLogs, kIOReturnAborted, none, 1);
  }
  IOReturn clientClose() override
  {
    endLogs();
    terminate();
    return kIOReturnSuccess;
  }
  IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *, OSObject *, void *) override
  {
    if (!args) return kIOReturnBadArgument;
    {
      static uint32_t mlog;
      if (__atomic_fetch_add(&mlog, 1u, __ATOMIC_RELAXED) < 16)
        BB_LOG("PCIControl user client selector %u in/out %u/%u\n", selector, args->scalarInputCount, args->scalarOutputCount);
    }
    switch (selector) {
    case 0:   // open
    case 3:   // logger tune
      return kIOReturnSuccess;
    case 1:   // close
      endLogs();
      return kIOReturnSuccess;
    case 2:   // read logs: there are none; the request waits until close
      if (!bb_async(args) || fLogsPending) return kIOReturnBadArgument;
      memset(fLogs, 0, sizeof fLogs);
      memcpy(fLogs, args->asyncReference, sizeof(io_user_reference_t) *
             (args->asyncReferenceCount < kOSAsyncRef64Count ? args->asyncReferenceCount : kOSAsyncRef64Count));
      fLogsPending = true;
      return kIOReturnSuccess;
    default:
      return kIOReturnUnsupported;
    }
  }
};
OSDefineMetaClassAndStructors(AppleBasebandPCIControlUserClient, IOUserClient)

class AppleBasebandPCIControl : public IOService {
  OSDeclareDefaultStructors(AppleBasebandPCIControl)
public:
  OSObject *getProperty(const OSSymbol *aKey) const APPLE_KEXT_OVERRIDE
  {
    OSObject *v = IOService::getProperty(aKey);
    static uint32_t plog;
    if (__atomic_fetch_add(&plog, 1u, __ATOMIC_RELAXED) < 24) {
      char pn[32] = "";
      proc_selfname(pn, (int)sizeof(pn));
      BB_LOG("AppleBasebandPCIControl getProperty %s by %s -> %p\n", aKey ? aKey->getCStringNoCopy() : "?", pn, v);
    }
    return v;
  }
  /* abpMAVDeviceExecEnv, which AppleBasebandPCIControl publishes as a 32-bit SInt32 "bootstage":
   * 0 PBL, 1 SBL, 2 AMSS. libTelephonyBasebandDynamic reads it twice (TelephonyBasebandController
   * IsBootStageDown -> IsBootStageDownABP opens this driver and treats < 2 as down), and ABM's boot
   * module listens for 0xE3FF8100 to learn the stage changed (nx789j's m0_commcenter_re.md, Q3). */
  void setBootstage(int32_t stage, bool notify)
  {
    setProperty("bootstage", (unsigned long long)(uint32_t)stage, 32);
    if (!notify) return;
    /* iOS 26/27: 0xE3FF8100 is an ABP PCI error event (kABPCompletionUnaligned),
     * not a boot-stage notification. Publishing the property is what ABM reads;
     * broadcasting 0xE3FF8100 makes ABM see a phantom PCI error and reset-loop. */
    BB_LOG("bootstage %d (property set; no 0xE3FF8100 event)\n", stage);
  }
  IOReturn newUserClient(task_t t, void *s, UInt32 type, OSDictionary *p, IOUserClient **out) override
  {
    static uint32_t seen;
    if (!__atomic_exchange_n(&seen, 1, __ATOMIC_RELAXED)) BB_LOG("first user client on AppleBasebandPCIControl\n");
    return bb_open<AppleBasebandPCIControlUserClient>(this, t, s, type, p, out);
  }
  IOReturn newUserClient(task_t t, void *s, UInt32 type, IOUserClient **out) override { return newUserClient(t, s, type, nullptr, out); }
};
OSDefineMetaClassAndStructors(AppleBasebandPCIControl, IOService)

// ------------------------------------------------------------------ AppleBaseband (board methods, coachz_bb_control.h)
// A baseband reset ends every data call. The X55 is not reset, so the calls ABM started are stopped here (WDS Stop Network with
// the handle its Start Network got), or after the reset ABM's Start Network joins the old call, no Packet Service Status
// indication follows and its context stays activating until CommCenter resets the baseband again (v25, 13:00:03 -> 13:06:03).
// The answers come back to pooled ports and are dropped. bb_lock held.
static uint32_t bb_reset_calls(void)
{
  const struct cbq_server *wds = cbq_server_find(&bb_qmux, CBD_SVC_WDS);
  uint32_t stopped = 0;
  for (uint32_t i = 0; wds && i < CBQ_MAX_CLIENTS; i++) {
    const struct cbq_client &c = bb_qmux.client[i];
    const struct cbp_client &p = bb_pdp_clients[i];
    if (!c.used || c.channel >= CBQ_CHANNELS || c.service != CBD_SVC_WDS || !p.active || !p.handle ||
        bb_pdp_owners[i] != 1u + c.cid + (uint32_t(c.channel) << 8)) continue;
    uint8_t sdu[14], handle[4];
    cbd_wr32(handle, p.handle);
    const uint32_t n = cbd_request(sdu, 0xff00u + i, CBP_STOP, cbd_tlv(sdu + 7, sizeof sdu - 7, 0x01, handle, 4));
    if (bb_queue_tx(CBQ_PORT_BASE + i, wds->node, wds->port, sdu, n)) stopped++;
  }
  if (stopped) umi_modem_wake();
  return stopped;
}

class AppleBasebandUserClient : public IOUserClient {
  OSDeclareDefaultStructors(AppleBasebandUserClient)
public:
  IOReturn clientClose() override
  {
    terminate();
    return kIOReturnSuccess;
  }
  IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *, OSObject *, void *) override
  {
    if (!args) return kIOReturnBadArgument;
    uint64_t out[4] = { 0 };
    uint32_t nout = args->scalarOutputCount < 4 ? args->scalarOutputCount : 4;
    bool reset_event = false;
    IOLockLock(bb_lock);
    const int result = cbc_call(&bb_control, selector, args->scalarInput, args->scalarInputCount, out, &nout);
    // A reset or power-on goes back to before sendImage: nothing greets until the next one. When the transport is up the
    // X55 itself is untouched, but to ABM the baseband restarts: its QMI clients are gone (DEL_CLIENT to the X55 from
    // umi_bb_poll), what was queued for them is dropped, and activation waits for its next registration. When it is not up
    // (umi_modem.c stopped it after a fault) this call is what starts the real bring-up again, and the log below says so.
    if (!result && (selector == CBC_RESET_MODEM || selector == CBC_POWERCYCLE || (selector == CBC_POWER && args->scalarInputCount && args->scalarInput[0]))) {
      bb_boot_image_sent = false;
      bb_hello_wanted = false;
      bb_flush(CBH_SAHARA);
      bb_flush(CBH_QMUX1);
      bb_flush(CBH_QMUX2);
      bb_act_known = 0;
      const uint32_t stopped = bb_reset_calls();
      for (uint32_t i = 0; i < 5u; i++) bb_wds_mux_handle[i] = 0;   // the handle belongs to the reset ABM's client
      bb_wds_reset_at = bb_now_ms() ? bb_now_ms() : 1u;
      for (uint32_t i = 0; i < CBQ_MAX_CLIENTS; i++)
        if (bb_qmux.client[i].used && bb_qmux.client[i].channel < CBQ_CHANNELS) ubp_forget(&bb_pending, CBQ_PORT_BASE + i);
      const uint32_t freed = cbq_reset_host_clients(&bb_qmux);
      cellinfo_prune();
      // Report what is really there: only a live link may be called untouched. umi_modem.c holds PERST after a fault and
      // restarts the X55 itself, so a reset ABM asks for while the transport is dead is what starts (or retries) that
      // bring-up. Refused: kill switch off, the per-boot cap used up, or no service thread left.
      const int transport = umi_modem_state();
      const int bringing = umi_modem_bringing_up();
      const uint32_t restart = transport == 1 || bringing ? 0u : (uint32_t)umi_modem_restart();
      if (transport != 1)
        bb_control.in_reset = 1;
      /* cell4d / guacamole 27.2: ABM ResetDetection expects 0xe3ff8000 10 ms after EVERY selector 0/1/6,
       * even when the X55 keeps running. Without it ABM's 'Baseband Crash Recovery' sees its stale boot-time
       * 'alive' and resets the baseband forever (~3 s loop here). */
      reset_event = true;
      if (transport == 1)
        BB_LOG("AppleBaseband selector %u (reset or power) recorded; the X55 keeps running; %u QMI clients of ABM pooled, %u data calls stopped, %u restarts so far\n",
               selector, freed, stopped, umi_modem_restarts());
      else
        BB_LOG("AppleBaseband selector %u (reset or power) recorded; the X55 is NOT running; full bring-up %s; %u QMI clients of ABM pooled, %u data calls stopped, %u restarts so far\n",
               selector, restart ? "requested" : bringing ? "already in progress" : transport ? "refused (disabled or per-boot limit)" : "impossible (no service thread)",
               freed, stopped, umi_modem_restarts());
      mdm_milestone("ABM selector %u: %s (X55 %s, %u clients pooled, %u calls stopped)", selector,
        restart ? "restart" : bringing ? "bring-up in progress" : transport ? "refused" : "impossible",
        transport == 1 ? "running" : "not running", freed, stopped);
    }
    IOLockUnlock(bb_lock);
    if (reset_event) {
      bb_reset_reason = "ABM selector";
      bb_reset_detected_notify(10);
    }
    if (result == CBC_UNSUPPORTED) BB_LOG("AppleBaseband selector %u unsupported\n", selector);
    // Every board call while ABM boots: what it asked and what it was told (scalars only).
    static uint32_t logged;
    if (logged++ < 64)
      BB_LOG("board call %u: selector %u in %u [0x%llx 0x%llx] -> 0x%x out %u [0x%llx 0x%llx]\n", logged, selector,
             args->scalarInputCount, args->scalarInputCount > 0 ? args->scalarInput[0] : 0ull,
             args->scalarInputCount > 1 ? args->scalarInput[1] : 0ull, result, nout, nout > 0 ? out[0] : 0ull, nout > 1 ? out[1] : 0ull);
    for (uint32_t i = 0; i < nout; i++) args->scalarOutput[i] = out[i];
    args->scalarOutputCount = nout;
    return result;
  }
};
OSDefineMetaClassAndStructors(AppleBasebandUserClient, IOUserClient)

class AppleBaseband : public IOService {
  OSDeclareDefaultStructors(AppleBaseband)
public:
  OSObject *getProperty(const OSSymbol *aKey) const APPLE_KEXT_OVERRIDE
  {
    OSObject *v = IOService::getProperty(aKey);
    static uint32_t plog;
    if (__atomic_fetch_add(&plog, 1u, __ATOMIC_RELAXED) < 24) {
      char pn[32] = "";
      proc_selfname(pn, (int)sizeof(pn));
      BB_LOG("AppleBaseband getProperty %s by %s -> %p\n", aKey ? aKey->getCStringNoCopy() : "?", pn, v);
    }
    return v;
  }
  // libTelephonyBaseband sets StartDevice / StopDevice (booleans) on the "baseband" service to power the modem: recorded;
  // the X55 is umi_modem.c's. Anything else is named in the log and refused.
  IOReturn setProperties(OSObject *properties) override
  {
    OSDictionary *dict = OSDynamicCast(OSDictionary, properties);
    if (!dict) return kIOReturnBadArgument;
    IOReturn result = kIOReturnSuccess;
    OSCollectionIterator *keys = OSCollectionIterator::withCollection(dict);
    while (OSSymbol *key = keys ? OSDynamicCast(OSSymbol, keys->getNextObject()) : nullptr) {
      const bool known = key->isEqualTo("StartDevice") || key->isEqualTo("StopDevice");
      BB_LOG("AppleBaseband property %s = %s %s\n", key->getCStringNoCopy(), dict->getObject(key) == kOSBooleanTrue ? "true" : "other",
             known ? "taken" : "refused");
      if (!known) result = kIOReturnUnsupported;
    }
    OSSafeReleaseNULL(keys);
    return result;
  }
  IOReturn newUserClient(task_t t, void *s, UInt32 type, OSDictionary *p, IOUserClient **out) override
  {
    static uint32_t seen;
    if (!__atomic_exchange_n(&seen, 1, __ATOMIC_RELAXED)) BB_LOG("first user client on AppleBaseband\n");
    IOReturn res = bb_open<AppleBasebandUserClient>(this, t, s, type, p, out);
    if (res == kIOReturnSuccess && bb_modem_ready) bb_announce_ready();
    return res;
  }
  IOReturn newUserClient(task_t t, void *s, UInt32 type, IOUserClient **out) override { return newUserClient(t, s, type, nullptr, out); }
};
OSDefineMetaClassAndStructors(AppleBaseband, IOService)

// ------------------------------------------------------------------ pdp_ip0..3: QMAP muxes 1..4 of IP_HW0
#define BB_PDP_MTU 1500u
static errno_t bb_pdp_demux(ifnet_t, mbuf_t m, char *, protocol_family_t *family)
{
  uint8_t first;
  if (mbuf_copydata(m, 0, 1, &first)) return ENOENT;
  *family = first >> 4 == 4 ? PF_INET : first >> 4 == 6 ? PF_INET6 : 0;
  return *family ? 0 : EPROTONOSUPPORT;
}
static errno_t bb_pdp_add_proto(ifnet_t, protocol_family_t f, const struct ifnet_demux_desc *, uint32_t)
{
  return f == PF_INET || f == PF_INET6 ? 0 : EPROTONOSUPPORT;
}
static errno_t bb_pdp_del_proto(ifnet_t, protocol_family_t) { return 0; }
static errno_t bb_pdp_input(ifnet_t ifp, protocol_family_t f, mbuf_t m, char *)
{
  if (proto_input(f, m)) { mbuf_freem(m); ifnet_stat_increment_in(ifp, 0, 0, 1); }
  return 0;
}
static errno_t bb_pdp_pre_output(ifnet_t, protocol_family_t, mbuf_t *, const struct sockaddr *, void *, char *, char *)
{
  return 0;  // raw IP: no link header
}
// Plumbed again after CommCenter tears an IP service down (in_domifattach/proto_plumb): utun_attach_proto's contract.
static errno_t bb_pdp_plumb(ifnet_t ifp, protocol_family_t family)
{
  if (family != PF_INET && family != PF_INET6) return EPROTONOSUPPORT;
  struct ifnet_attach_proto_param proto = {};
  proto.input = bb_pdp_input;
  proto.pre_output = bb_pdp_pre_output;
  const errno_t error = ifnet_attach_protocol(ifp, family, &proto);
  BB_LOG("pdp: plumb unit %u family %u result %d\n", ifnet_unit(ifp), family, error);
  // EEXIST is success here on purpose: in6_domifattach only runs in6_ifattach_prelim (which initializes
  // ND6's per-interface info) when proto_plumb returns 0, and pdp_ip is pre-attached at boot.
  return error == EEXIST ? 0 : error;
}
static void bb_pdp_unplumb(ifnet_t ifp, protocol_family_t family)
{
  (void)ifnet_detach_protocol(ifp, family);
}
static errno_t bb_pdp_ioctl(ifnet_t ifp, unsigned long cmd, void *data)
{
  const errno_t ims_error = ims_pdp_ioctl(ifp, cmd, data);
  if (ims_error != -1) {
    const bool address = cmd == SIOCAIFADDR || cmd == SIOCAIFADDR_IN6 || cmd == SIOCSIFADDR || cmd == SIOCSIFADDR_IN6;
    if (ims_enabled && address)
      IMS_LOG("address ioctl 0x%lx result %d; DAD delegated to XNU\n", cmd, ims_error);
    // Diagnostic only: XNU calls this ioctl only for an interface's first address, so the IMS unit
    // never sees one. Arming is driven by the WDS 0x2d reply (see umi_ims.inc).
    if (address && !ims_error) ims_address_installed(ifnet_unit(ifp));
    return ims_error;
  }
  switch (cmd) {
  case SIOCGIFDEVMTU: {
    struct ifreq *ifr = static_cast<struct ifreq *>(data);
    ifr->ifr_devmtu.ifdm_current = (int)ifnet_mtu(ifp);
    ifr->ifr_devmtu.ifdm_min = 576;
    ifr->ifr_devmtu.ifdm_max = (int)BB_PDP_MTU;
    return 0;
  }
  case SIOCSIFMTU: {
    const int mtu = static_cast<struct ifreq *>(data)->ifr_mtu;
    if (mtu < 576 || mtu > (int)BB_PDP_MTU) return EINVAL;
    return ifnet_set_mtu(ifp, static_cast<uint32_t>(mtu));
  }
  case SIOCSIFFLAGS: case SIOCSIFADDR: case SIOCSIFDSTADDR: case SIOCAIFADDR:
    return 0;
  case SIOCGIFMEDIA32: case SIOCGIFMEDIA64:   // configd's media query: a cellular link has none
    return EOPNOTSUPP;
  default: {
    static unsigned long seen[16];
    static uint32_t count;
    bool known = false;
    for (uint32_t i = 0; i < count && !known; i++) known = seen[i] == cmd;
    if (!known && count < 16) {
      seen[count++] = cmd;
      BB_LOG("pdp: ioctl 0x%lx unit %u unsupported\n", cmd, ifnet_unit(ifp));
    }
    return EOPNOTSUPP;
  }
  }
}
// Skywalk flowswitch output: pre_enqueue admits a packet into the interface's queue and start wakes the modem owner thread.
static errno_t bb_pdp_enqueue(ifnet_t ifp, mbuf_t m)
{
  auto *p = static_cast<bb_pdp_if *>(ifnet_softc(ifp));
  const size_t len = mbuf_pkthdr_len(m);
  uint8_t first = 0;
  if (!len || len > ifnet_mtu(ifp) || mbuf_copydata(m, 0, 1, &first)) { mbuf_freem(m); return EMSGSIZE; }
  const uint32_t bit = cbp_family_bit(first >> 4);
  IOLockLock(bb_pdp_lock);
  if (!bit || !(p->families & bit) || p->blocked) {
    static uint32_t drop_said[CBP_INTERFACES];
    const uint32_t u = ifnet_unit(ifp);
    if (u < CBP_INTERFACES && drop_said[u]++ < 4u)
      BB_LOG("pdp: pdp_ip%u enqueue dropped: family bit %u families %u blocked %u\n", u, bit, p->families, p->blocked);
    p->dropped++;
    IOLockUnlock(bb_pdp_lock);
    mbuf_freem(m);
    return ENETDOWN;
  }
  const errno_t status = ifnet_enqueue(ifp, m);
  IOLockUnlock(bb_pdp_lock);
  if (!status) umi_modem_wake();
  return status;
}
static void bb_pdp_start(ifnet_t) { umi_modem_wake(); }

static void bb_pdp_init(void)
{
  if (!bb_pdp_lock) return;
  const errno_t ipv4 = proto_register_plumber(PF_INET, IFNET_FAMILY_CELLULAR, bb_pdp_plumb, bb_pdp_unplumb);
  const errno_t ipv6 = proto_register_plumber(PF_INET6, IFNET_FAMILY_CELLULAR, bb_pdp_plumb, bb_pdp_unplumb);
  BB_LOG("pdp: protocol plumbers IPv4 %d IPv6 %d\n", ipv4, ipv6);
  for (uint32_t i = 0; i < CBP_INTERFACES; i++) {
    bb_pdp_if *p = &bb_pdp_ifaces[i];
    char uniqueid[16];
    snprintf(uniqueid, sizeof(uniqueid), "pdp_ip%u", i);
    struct ifnet_init_eparams init = {};
    init.ver = IFNET_INIT_CURRENT_VERSION;
    init.len = sizeof init;
    init.uniqueid = uniqueid;
    init.uniqueid_len = static_cast<uint32_t>(strlen(uniqueid));
    init.flags = 0;
    init.sndq_maxlen = BB_PDP_QUEUE;
    init.name = "pdp_ip";
    init.unit = i;
    init.family = IFNET_FAMILY_CELLULAR;
    init.type = IFT_CELLULAR;
    init.softc = p;
    init.pre_enqueue = bb_pdp_enqueue;
    init.start = bb_pdp_start;
    init.demux = bb_pdp_demux;
    init.add_proto = bb_pdp_add_proto;
    init.del_proto = bb_pdp_del_proto;
    init.ioctl = bb_pdp_ioctl;
    errno_t error = ifnet_allocate_extended(&init, &p->ifp);
    if (!error) {
      ifnet_set_hdrlen(p->ifp, 0);
      ifnet_set_addrlen(p->ifp, 0);
      ifnet_set_mtu(p->ifp, BB_PDP_MTU);
      ifnet_set_flags(p->ifp, IFF_POINTOPOINT | IFF_MULTICAST, 0xffff);
      ifnet_set_eflags(p->ifp, IFEF_NOAUTOIPV6LL, IFEF_NOAUTOIPV6LL);
      error = ifnet_attach(p->ifp, nullptr);
      if (error) { ifnet_release(p->ifp); p->ifp = nullptr; }
    }
    if (!error) {
      error = bb_pdp_plumb(p->ifp, PF_INET);
      if (!error || error == EEXIST) error = bb_pdp_plumb(p->ifp, PF_INET6);
    }
    BB_LOG("pdp: pdp_ip%u mux %u registered result %d (down until CommCenter starts a context on it)\n", i, i + 1u, error);
  }
}

static int bb_pdp_ipv6_global(const uint8_t addr[16])
{
  if (!addr) return 0;
  if (addr[0] == 0xffu) return 0;
  if (addr[0] == 0xfeu && (addr[1] & 0xc0u) == 0x80u) return 0;
  int nonzero = 0;
  for (unsigned i = 0; i < 15u; i++) nonzero |= addr[i];
  if (!nonzero && (addr[15] == 0u || addr[15] == 1u)) return 0;
  return 1;
}
static uint32_t bb_pdp_build_dad_complete(const uint8_t ipv6[16], uint8_t prefix_len, uint8_t *sdu, uint32_t cap)
{
  if (!sdu || !ipv6 || cap < 27u || !prefix_len || prefix_len > 128u || !bb_pdp_ipv6_global(ipv6)) return 0;
  sdu[0] = 4u; // QMI indication
  cbd_wr16(sdu + 1u, 0u);
  cbd_wr16(sdu + 3u, 0x5561u);
  uint8_t val[17];
  memcpy(val, ipv6, 16u);
  val[16] = prefix_len;
  const uint32_t n = cbd_tlv(sdu + 7u, cap - 7u, 0x01u, val, sizeof(val));
  if (!n) return 0;
  cbd_wr16(sdu + 5u, n);
  return 7u + n;
}
// Install the IPv6 address a 0x2d reply carries on its pdp_ip, through the IPv6 stack's own address ioctl, before
// CommCenter handles the reply. Its later configuration of the same address updates this ifaddr (in6_update_ifa).
static errno_t bb_pdp_ifaddr_add(ifnet_t ifp, const uint8_t v6[17])
{
  if (!ifp || !v6[16] || v6[16] > 128u) return EINVAL;
  bb_in6_aliasreq ifra = {};
  snprintf(ifra.ifra_name, sizeof ifra.ifra_name, "pdp_ip%u", ifnet_unit(ifp));
  ifra.ifra_addr.sin6_len = sizeof ifra.ifra_addr;
  ifra.ifra_addr.sin6_family = AF_INET6;
  memcpy(&ifra.ifra_addr.sin6_addr, v6, 16u);
  ifra.ifra_flags = BB_IN6_IFF_NODAD;   // no tentativeness: CommCenter reads it right after this returns
  ifra.ifra_prefixmask.sin6_len = sizeof ifra.ifra_prefixmask;
  ifra.ifra_prefixmask.sin6_family = AF_INET6;
  cbp_prefix_mask(ifra.ifra_prefixmask.sin6_addr.s6_addr, v6[16]);
  ifra.ifra_lifetime.vltime = ifra.ifra_lifetime.pltime = 0xffffffffu;
  return in6_control(nullptr, SIOCAIFADDR_IN6, reinterpret_cast<caddr_t>(&ifra), reinterpret_cast<struct ifnet *>(ifp), kernproc);
}
#ifndef RTM_ADD
#define RTM_ADD 0x1
#define RTF_UP 0x1
#define RTF_GATEWAY 0x2
#define RTF_STATIC 0x800
#endif
struct rtentry;
extern "C" int rtrequest(int, struct sockaddr *, struct sockaddr *, struct sockaddr *, int, struct rtentry **);
/* The default route through the PDP's gateway; the connected route comes with the address. */
static errno_t bb_pdp_add_default_route(ifnet_t ifp, const uint8_t gw[4])
{
  if (!ifp) return EINVAL;
  struct sockaddr_in dst = {}, gate = {}, mask = {};
  dst.sin_len = sizeof dst; dst.sin_family = AF_INET; dst.sin_addr.s_addr = INADDR_ANY;
  gate.sin_len = sizeof gate; gate.sin_family = AF_INET; memcpy(&gate.sin_addr, gw, 4);
  mask.sin_len = sizeof mask; mask.sin_family = AF_INET; mask.sin_addr.s_addr = INADDR_ANY;
  const int error = rtrequest(RTM_ADD, reinterpret_cast<struct sockaddr *>(&dst), reinterpret_cast<struct sockaddr *>(&gate),
                              reinterpret_cast<struct sockaddr *>(&mask), RTF_UP | RTF_GATEWAY | RTF_STATIC, nullptr);
  return error == EEXIST ? 0 : (errno_t)error;
}
/* The IPv4 twin: the address, mask and broadcast from a 0x2d answer (already byte-reversed). */
static errno_t bb_pdp_ifaddr_add_v4(ifnet_t ifp, const uint8_t v4[4], const uint8_t mask[4], const uint8_t gw[4])
{
  if (!ifp) return EINVAL;
  struct ifaliasreq ifra = {};
  snprintf(ifra.ifra_name, sizeof ifra.ifra_name, "pdp_ip%u", ifnet_unit(ifp));
  struct sockaddr_in *a = reinterpret_cast<struct sockaddr_in *>(&ifra.ifra_addr);
  a->sin_len = sizeof *a; a->sin_family = AF_INET; memcpy(&a->sin_addr, v4, 4);
  struct sockaddr_in *m = reinterpret_cast<struct sockaddr_in *>(&ifra.ifra_mask);
  m->sin_len = sizeof *m; m->sin_family = AF_INET; memcpy(&m->sin_addr, mask, 4);
  struct sockaddr_in *b = reinterpret_cast<struct sockaddr_in *>(&ifra.ifra_broadaddr);
  b->sin_len = sizeof *b; b->sin_family = AF_INET;
  for (uint32_t i = 0; i < 4u; i++) reinterpret_cast<uint8_t *>(&b->sin_addr)[i] = (uint8_t)((v4[i] & mask[i]) | ~mask[i]);
  (void)gw;
  return in_control(nullptr, SIOCAIFADDR, reinterpret_cast<caddr_t>(&ifra), reinterpret_cast<struct ifnet *>(ifp), kernproc);
}
static void bb_pdp_emit_dad_complete(unsigned mux, const uint8_t ipv6[16], uint8_t prefix_len, const char *source)
{
  uint8_t sdu[32];
  const uint32_t sdu_len = bb_pdp_build_dad_complete(ipv6, prefix_len, sdu, sizeof(sdu));
  if (!sdu_len) return;
  IOLockLock(bb_lock);
  for (uint32_t i = 0; i < CBQ_MAX_CLIENTS; i++) {
    const struct cbq_client &cl = bb_qmux.client[i];
    const struct cbp_client &pc = bb_pdp_clients[i];
    if (!cl.used || cl.service != CBD_SVC_WDS || cl.channel >= CBQ_CHANNELS) continue;
    if (!pc.active || pc.mux != mux || pc.family != 6u) continue;
    if (sdu_len + CBQ_HDR > sizeof bb_out) continue;
    const uint32_t hdr = cbq_frame_header(bb_out, sdu_len, CBD_SVC_WDS, cl.cid);
    memcpy(bb_out + hdr, sdu, sdu_len);
    bb_push(cl.channel ? CBH_QMUX2 : CBH_QMUX1, bb_out, hdr + sdu_len);
  }
  IOLockUnlock(bb_lock);
  static uint32_t dad_logs;
  if (dad_logs++ < 16)
    BB_LOG("pdp: DAD complete sent mux %u prefix %u from %s\n", mux, prefix_len, source);
}
static uint8_t bb_pdp_mask_prefix(const uint8_t mask[16])
{
  uint8_t bits = 0;
  for (unsigned i = 0; i < 16u; i++) {
    uint8_t b = mask[i];
    if (b == 0xffu) { bits += 8u; continue; }
    while (b & 0x80u) { bits++; b <<= 1; }
    break;
  }
  return bits ? bits : 64u;
}
static bool bb_pdp_dad_new(bb_pdp_if *p, const uint8_t ip6[16], uint8_t prefix)
{
  for (uint32_t j = 0; j < p->dad_count; j++)
    if (p->dad_prefixes[j] == prefix && memcmp(p->dad_addrs[j], ip6, 16u) == 0) return false;
  if (p->dad_count >= 4u) return false;   // bounded: never send a candidate that is not remembered
  memcpy(p->dad_addrs[p->dad_count], ip6, 16u);
  p->dad_prefixes[p->dad_count] = prefix;
  p->dad_count++;
  return true;
}
static void bb_pdp_check_dad(bb_pdp_if *p, unsigned mux)
{
  if (!p || !(p->families & cbp_family_bit(6))) return;
  const uint32_t now = bb_now_ms();
  if (p->dad_last_ms && now - p->dad_last_ms < 250u) return;
  p->dad_last_ms = now;
  if (p->ifp) {
    ifaddr_t *addrs = nullptr;
    if (!ifnet_get_address_list_family(p->ifp, &addrs, AF_INET6) && addrs) {
      for (unsigned k = 0; addrs[k]; k++) {
        struct sockaddr_in6 sa = {};
        if (ifaddr_address(addrs[k], reinterpret_cast<struct sockaddr *>(&sa), sizeof(sa)) || sa.sin6_family != AF_INET6)
          continue;
        const uint8_t *ip6 = sa.sin6_addr.s6_addr;
        if (!bb_pdp_ipv6_global(ip6)) continue;
        struct sockaddr_in6 nm = {};
        uint8_t prefix = 64u;
        if (!ifaddr_netmask(addrs[k], reinterpret_cast<struct sockaddr *>(&nm), sizeof(nm)) && nm.sin6_family == AF_INET6)
          prefix = bb_pdp_mask_prefix(nm.sin6_addr.s6_addr);
        if (prefix > 128u) prefix = 128u;
        if (bb_pdp_dad_new(p, ip6, prefix)) bb_pdp_emit_dad_complete(mux, ip6, prefix, "ifaddr");
      }
      ifnet_free_address_list(addrs);
    }
  }
  // No usable ifaddr (the interface can be down or blocked while CommCenter runs DAD): the 0x2d
  // runtime settings carry the same address and prefix CommCenter's handler compares, so send the
  // candidate once the reply has had time to reach it. Extra indications are harmless: the handler
  // walks its own address table and cancels the timer when any entry matches.
  if (p->dad_v6_at && now - p->dad_v6_at >= 500u && p->dad_v6[16] && p->dad_v6[16] <= 128u &&
      bb_pdp_ipv6_global(p->dad_v6) && bb_pdp_dad_new(p, p->dad_v6, p->dad_v6[16]))
    bb_pdp_emit_dad_complete(mux, p->dad_v6, p->dad_v6[16], "runtime settings");
}

// Which families each mux carries, from WDS (bb_pdp_clients) and the link format. Modem thread; takes both locks in turn.
static void bb_pdp_update(void)
{
  if (!bb_pdp_lock) return;
  uint32_t active[CBP_INTERFACES];
  uint8_t v6[CBP_INTERFACES][17];
  uint32_t v6_seen[CBP_INTERFACES];
  bzero(v6, sizeof v6);
  bzero(v6_seen, sizeof v6_seen);
  IOLockLock(bb_lock);
  for (uint32_t i = 0; i < CBQ_MAX_CLIENTS; i++) {
    if (!bb_qmux.client[i].used || bb_qmux.client[i].service != CBD_SVC_WDS ||
        bb_pdp_owners[i] != (1u + bb_qmux.client[i].cid + (uint32_t(bb_qmux.client[i].channel) << 8)))
      bzero(&bb_pdp_clients[i], sizeof bb_pdp_clients[i]);
  }
  for (uint32_t i = 0; i < CBP_INTERFACES; i++) {
    active[i] = bb_link_ok ? cbp_active_families(bb_pdp_clients, CBQ_MAX_CLIENTS, i + 1u) : 0;
    v6_seen[i] = (active[i] & cbp_family_bit(6)) ? cbp_v6_candidate(bb_pdp_clients, CBQ_MAX_CLIENTS, i + 1u, v6[i]) : 0;
  }
  IOLockUnlock(bb_lock);
  const unsigned first = bb_pdp_next++ % CBP_INTERFACES;
  for (unsigned offset = 0; offset < CBP_INTERFACES; offset++) {
    const unsigned i = (first + offset) % CBP_INTERFACES;
    bb_pdp_if *p = &bb_pdp_ifaces[i];
    if (!p->ifp) continue;
    IOLockLock(bb_pdp_lock);
    active[i] |= p->owned_families;
    if (p->owned_families) p->blocked = 0;
    const bool changed = p->families != active[i];
    if ((p->families & ~active[i]) || p->blocked) ifnet_purge(p->ifp);
    if (!(active[i] & cbp_family_bit(6))) { p->dad_count = 0; p->dad_last_ms = 0; }
    if (v6_seen[i]) {
      if (memcmp(p->dad_v6, v6[i], 17u) != 0) { memcpy(p->dad_v6, v6[i], 17u); p->dad_v6_at = bb_now_ms(); }
    } else {
      p->dad_v6_at = 0;
    }
    p->families = active[i];
    const uint32_t blocked = p->blocked;
    IOLockUnlock(bb_pdp_lock);
    if (changed) {
      ifnet_set_flags(p->ifp, active[i] ? IFF_RUNNING : 0, IFF_RUNNING);
      BB_LOG("pdp: pdp_ip%u active families %u (1 IPv4, 2 IPv6), ifflags 0x%x blocked %u\n",
        i, active[i], ifnet_flags(p->ifp), blocked);
    }
    // DAD is CommCenter's, not the traffic policy's: check even while blocked or before IFF_UP,
    // otherwise the ~10 s DAD window expires and CommCenter stops the context.
    if (active[i] & cbp_family_bit(6)) bb_pdp_check_dad(p, i + 1u);
  }
}

static IOReturn bb_pdp_block(uint32_t unit, uint32_t blocked)
{
  if (unit >= CBP_INTERFACES || !bb_pdp_lock) return kIOReturnBadArgument;
  IOLockLock(bb_pdp_lock);
  bb_pdp_ifaces[unit].blocked = !!blocked;
  IOLockUnlock(bb_pdp_lock);
  BB_LOG("pdp: pdp_ip%u traffic %s by CommCenter\n", unit, blocked ? "blocked" : "allowed");
  return kIOReturnSuccess;
}

extern "C" int umi_bb_data_input(uint32_t mux, const uint8_t *ip, uint32_t n)
{
  if (!bb_pdp_lock || !cbp_mux_ok(mux) || !n) return 0;
  const uint32_t version = ip[0] >> 4;
  bb_pdp_if *p = &bb_pdp_ifaces[mux - 1u];
  IOLockLock(bb_pdp_lock);
  const bool usable = p->ifp && (p->families & cbp_family_bit(version)) && !p->blocked;
  if (!usable) p->dropped++;
  IOLockUnlock(bb_pdp_lock);
  if (!usable || !(ifnet_flags(p->ifp) & IFF_UP)) return 0;
  if (mux == 2u && imsrtp_route_active_fast) {
    static uint32_t rx_dbg;
    if (rx_dbg < 6u) {
      const uint8_t proto = (version == 6u && n >= 7u) ? ip[6] : ((version == 4u && n >= 10u) ? ip[9] : 0);
      uint16_t sp = 0, dp = 0;
      if (version == 6u && proto == 17u && n >= 48u) {
        sp = (uint16_t)(((uint16_t)ip[40] << 8) | ip[41]);
        dp = (uint16_t)(((uint16_t)ip[42] << 8) | ip[43]);
      }
      if (sp != 5060u && dp != 5060u && sp != 5061u && dp != 5061u) {
        rx_dbg++;
        char pay[40];
        uint32_t pos = 0, off = (version == 6u && proto == 17u) ? 48u : 40u;
        uint32_t avail = n > off ? (n - off) : 0u;
        if (avail > 16u) avail = 16u;
        for (uint32_t k = 0; k < avail && pos + 3u < sizeof pay; k++)
          pos += (uint32_t)snprintf(pay + pos, sizeof pay - pos, "%02x", ip[off + k]);
        pay[pos] = 0;
        BB_LOG("imsrtp-data: mux2 rx #%u v%u proto=%u n=%u %u->%u pay=%s\n", rx_dbg, version, proto, n, sp, dp, pay);
      }
    }
    if (imsrtp_rx_try_tap(version, ip, n)) {
      IOLockLock(bb_pdp_lock);
      p->rx++;
      p->bytes_in += n;
      IOLockUnlock(bb_pdp_lock);
      return 1;
    }
  }
  mbuf_t m = nullptr;
  if (mbuf_allocpacket(MBUF_DONTWAIT, n, nullptr, &m) || !m) return 0;
  if (mbuf_copyback(m, 0, n, ip, MBUF_DONTWAIT)) { mbuf_freem(m); return 0; }
  mbuf_pkthdr_setrcvif(m, p->ifp);
  mbuf_pkthdr_setheader(m, mbuf_data(m));
  struct ifnet_stat_increment_param inc = {};
  inc.packets_in = 1;
  inc.bytes_in = n;
  const errno_t status = ifnet_input(p->ifp, m, &inc);   // ifnet_input consumes the mbuf on success and error
  IOLockLock(bb_pdp_lock);
  if (status) p->dropped++;
  else { p->rx++; p->bytes_in += n; }
  IOLockUnlock(bb_pdp_lock);
  if (status) return 0;
  static uint32_t rx_logged[CBP_INTERFACES];
  if (rx_logged[mux - 1u]++ == 0)
    BB_LOG("pdp: pdp_ip%u first rx %u bytes v%u\n", mux - 1u, n, version);
  return 1;
}

extern "C" uint32_t umi_bb_data_take(uint8_t *mux, uint8_t *ip, uint32_t room)
{
  if (!bb_pdp_lock) return 0;
  for (uint32_t k = 0; k < CBP_INTERFACES; k++) {
    const uint32_t i = (bb_pdp_next + k) % CBP_INTERFACES;
    bb_pdp_if *p = &bb_pdp_ifaces[i];
    if (!p->ifp) continue;
    IOLockLock(bb_pdp_lock);
    const uint32_t families = p->blocked ? 0 : p->families;
    IOLockUnlock(bb_pdp_lock);
    if (!families || !(ifnet_flags(p->ifp) & IFF_UP)) continue;
    for (uint32_t tries = 0; tries < 16; tries++) {
      mbuf_t m = nullptr;
      if (ifnet_dequeue_multi(p->ifp, 1, &m, nullptr, nullptr, nullptr) || !m) break;
      const uint32_t n = (uint32_t)mbuf_pkthdr_len(m);
      uint8_t first = 0;
      bool ok = n && n <= room && n <= ifnet_mtu(p->ifp) && !mbuf_copydata(m, 0, 1, &first) &&
                (families & cbp_family_bit(first >> 4)) && !mbuf_copydata(m, 0, n, ip);
      if (!ok) {
        mbuf_freem(m);
        IOLockLock(bb_pdp_lock);
        p->dropped++;
        IOLockUnlock(bb_pdp_lock);
        ifnet_stat_increment_out(p->ifp, 0, 0, 1);
        continue;
      }
      mbuf_freem(m);
      IOLockLock(bb_pdp_lock);
      p->tx++;
      p->bytes_out += n;
      IOLockUnlock(bb_pdp_lock);
      ifnet_stat_increment_out(p->ifp, 1, n, 0);
      static uint32_t tx_logged[CBP_INTERFACES];
      if (tx_logged[i]++ == 0)
        BB_LOG("pdp: pdp_ip%u first tx %u bytes v%u qmap mux %u\n", i, n, first >> 4, i + 1u);
      bb_pdp_next = i + 1u;
      *mux = (uint8_t)(i + 1u);
      return n;
    }
  }
  return 0;
}

// ------------------------------------------------------------------ the data plane's kernel services
// ABM's data::TransportService calls ApplePDPHelperInterface::getInstance()->enableMetadataTrailer() without a null check, and
// getInstance is null without an AppleIPAppender service to open. ApplePDPHelper picks its variant by which PDP manager is
// registered; this is the Mav one. Every AppleIPAppender method (0 addFlow ... 20 registerFilterRuleCallBack) succeeds with
// zeroed outputs except 16, Block PDP traffic; the first use of each is logged with its shape (sizes only).
class AppleIPAppenderUserClient : public IOUserClient {
  OSDeclareDefaultStructors(AppleIPAppenderUserClient)
public:
  IOReturn clientClose() override
  {
    terminate();
    return kIOReturnSuccess;
  }
  IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *, OSObject *, void *) override
  {
    if (!args) return kIOReturnBadArgument;
    static uint32_t shapes_seen;
    if (selector < 32 && !(__atomic_fetch_or(&shapes_seen, 1u << selector, __ATOMIC_RELAXED) & (1u << selector)))
      BB_LOG("pdp: appender selector %u scalar-in %u scalar-out %u struct-in %u struct-out %u descriptor-in %llu descriptor-out %llu\n",
        selector, args->scalarInputCount, args->scalarOutputCount, args->structureInputSize, args->structureOutputSize,
        static_cast<unsigned long long>(args->structureInputDescriptor ? args->structureInputDescriptor->getLength() : 0),
        static_cast<unsigned long long>(args->structureOutputDescriptor ? args->structureOutputDescriptor->getLength() : 0));
    if (selector == 16) {
      if (args->scalarInputCount != 2) return kIOReturnBadArgument;
      return bb_pdp_block(static_cast<uint32_t>(args->scalarInput[0]), static_cast<uint32_t>(args->scalarInput[1]));
    }
    for (uint32_t i = 0; i < args->scalarOutputCount; i++) args->scalarOutput[i] = 0;
    if (args->structureOutput && args->structureOutputSize) bzero(args->structureOutput, args->structureOutputSize);
    if (args->structureOutputDescriptor) args->structureOutputDescriptorSize = 0;
    return kIOReturnSuccess;
  }
};
OSDefineMetaClassAndStructors(AppleIPAppenderUserClient, IOUserClient)

class AppleIPAppender : public IOService {
  OSDeclareDefaultStructors(AppleIPAppender)
public:
  IOReturn newUserClient(task_t t, void *s, UInt32 type, OSDictionary *p, IOUserClient **out) override
  {
    return bb_open<AppleIPAppenderUserClient>(this, t, s, type, p, out);
  }
  IOReturn newUserClient(task_t t, void *s, UInt32 type, IOUserClient **out) override { return newUserClient(t, s, type, nullptr, out); }
};
OSDefineMetaClassAndStructors(AppleIPAppender, IOService)

// libPCITransport's pci::event::PDPListener matches the base class, ApplePDPHelper the leaf.
class AppleBasebandPCIPDPManagerBase : public IOService {
  OSDeclareDefaultStructors(AppleBasebandPCIPDPManagerBase)
};
OSDefineMetaClassAndStructors(AppleBasebandPCIPDPManagerBase, IOService)

class AppleBasebandPCIPDPManager : public AppleBasebandPCIPDPManagerBase {
  OSDeclareDefaultStructors(AppleBasebandPCIPDPManager)
};
OSDefineMetaClassAndStructors(AppleBasebandPCIPDPManager, AppleBasebandPCIPDPManagerBase)

class AppleBasebandPCIMAVPDPManager : public AppleBasebandPCIPDPManager {
  OSDeclareDefaultStructors(AppleBasebandPCIMAVPDPManager)
};
OSDefineMetaClassAndStructors(AppleBasebandPCIMAVPDPManager, AppleBasebandPCIPDPManager)

// bootstage/BasebandState: what iOS 16.5's libTelephonyBasebandDynamic asks the IOKit side. The state enum is
// VAYU's (0 Not Booted, 1 Resetting, 2 Booting, 3 Booted, 4 IsReady, 5 Boot Error, 6 Dead).
static AppleBasebandPCIControl *bb_ctl_service;
static AppleBaseband *bb_nub_service;
// bb_state=1 (off by default; 2026-12-08, from @edi194 in issue #6): all of the above published and announced;
// with it off nothing here runs and the services look as before
static bool bb_state_on;

static void bb_set_bootstage(int32_t stage, bool notify)
{
  if (bb_state_on && bb_ctl_service) bb_ctl_service->setBootstage(stage, notify);
}

static void bb_set_baseband_state(uint32_t state)
{
  if (bb_state_on && bb_nub_service) bb_nub_service->setProperty("BasebandState", (unsigned long long)state, 64);
}

// The driver's view of the boot stage, for ABM: 0 PBL, 1 SBL, 2 AMSS (umi_baseband.h).
extern "C" void
umi_bb_bootstage(int32_t stage)
{
  bb_set_bootstage(stage, true);
}

static void
bb_ready_msg_fire(thread_call_param_t, thread_call_param_t)
{
  if (umi_modem_state() != 1) return;
  bb_announce_ready();
  BB_LOG("AppleBaseband: ready state re-announced after the ABM reset; its clients may come back\n");
  mdm_milestone("ABM reset: baseband ready re-announced");
}

static void
bb_reset_msg_fire(thread_call_param_t, thread_call_param_t)
{
  if (!bb_nub_service) return;
  IOLockLock(bb_lock);
  bb_control.in_reset = 1;
  IOLockUnlock(bb_lock);
  (void)bb_nub_service->messageClients(0xE3FF8000u, nullptr, 0);
  BB_LOG("AppleBaseband: 0xE3FF8000 reset detected sent (%s)\n", bb_reset_reason);
  mdm_milestone("reset event 0xE3FF8000 (%s)", bb_reset_reason);
  // The X55 keeps running through an ABM reset, so umi_bb_modem_ready (which normally announces
  // Booted/IsReady) never comes: without this, ABM's clients stayed at 0 for the rest of the test.
  if (bb_ready_call && umi_modem_state() == 1 && !thread_call_isactive(bb_ready_call)) {
    uint64_t deadline;
    clock_interval_to_deadline(500, kMillisecondScale, &deadline);
    thread_call_enter_delayed(bb_ready_call, deadline);
  }
}

static void
bb_reset_detected_notify(unsigned delay_ms)
{
  if (!bb_nub_service) return;
  if (!bb_reset_msg_call) {
    IOLockLock(bb_lock);
    bb_control.in_reset = 1;
    IOLockUnlock(bb_lock);
    (void)bb_nub_service->messageClients(0xE3FF8000u, nullptr, 0);
    BB_LOG("AppleBaseband: 0xE3FF8000 reset detected sent (direct)\n");
    return;
  }
  if (thread_call_isactive(bb_reset_msg_call)) return;
  uint64_t deadline;
  clock_interval_to_deadline(delay_ms, kMillisecondScale, &deadline);
  thread_call_enter_delayed(bb_reset_msg_call, deadline);
}

static void bb_announce_ready(void)
{
  if (!bb_state_on) return;
  bb_control.in_reset = 0;
  bb_set_bootstage(2, true);             /* AMSS: the only "baseband is running" criterion ABM has */
  bb_set_baseband_state(3);              /* Booted */
  if (bb_nub_service) { uint32_t s = 3; (void)bb_nub_service->messageClients(0xE3FF8001u, &s, sizeof s); }
  bb_set_baseband_state(4);              /* IsReady */
  if (bb_nub_service) { uint32_t s = 4; (void)bb_nub_service->messageClients(0xE3FF8004u, &s, sizeof s); }
  BB_LOG("AppleBaseband: state 3 (Booted) as 0xE3FF8001, then 4 (IsReady) as 0xE3FF8004\n");
}

// ------------------------------------------------------------------ publication and the modem thread's entry points
// `node`: a device-tree node whose name and properties the service takes, as a DT-backed nub would. libTelephonyBaseband
// finds the board by IOServiceNameMatching("baseband") and reads its "config" (_TelephonyBasebandControllerLoadConfigOnce).
template <class Service>
static Service *bb_publish(IOService *provider, uint32_t channel = ~0u, const char *node = nullptr)
{
  Service *service = OSTypeAlloc(Service);
  bool ok = service && service->init();
  if (ok && node) {
    IORegistryEntry *dt = IORegistryEntry::fromPath(node, gIODTPlane);
    OSDictionary *props = dt ? dt->dictionaryWithProperties() : nullptr;
    OSCollectionIterator *keys = props ? OSCollectionIterator::withCollection(props) : nullptr;
    while (OSSymbol *key = keys ? OSDynamicCast(OSSymbol, keys->getNextObject()) : nullptr) service->setProperty(key, props->getObject(key));
    BB_LOG("%s: %u properties from IODeviceTree:%s (config %s)\n", service->getMetaClass()->getClassName(),
           props ? props->getCount() : 0u, node, props && props->getObject("config") ? "present" : "MISSING");
    service->setName(dt ? dt->getName() : "baseband");
    OSSafeReleaseNULL(keys);
    OSSafeReleaseNULL(props);
    OSSafeReleaseNULL(dt);
  }
  if (ok && channel != ~0u) {
    AppleBasebandPCIInterface *interface = OSDynamicCast(AppleBasebandPCIInterface, service);
    ok = interface && interface->setup(channel);
  }
  ok = ok && service->attach(provider);
  if (ok && !service->start(provider)) {
    service->detach(provider);
    ok = false;
  }
  if (!ok) {
    OSSafeReleaseNULL(service);
    return nullptr;
  }
  service->registerService();
  return service;
}

// ------------------------------------------------------------------ ApplePPM: CPMS support key
// CPMS.framework's +[CPMSAgent isCPMSSupportedForAnyClient] looks up the IORegistry service "ApplePPM"
// and reads its CFNumber property "CPMSSupported"; without it +sharedCPMSAgent returns nil and
// libBasebandManagerICE's CPMSModule aborts with ABM ASSERT fCPMSAgent (CommCenter SIGTRAP).
// guacamole cell2/cell5: publish the stand-in under the platform expert, give it an ApplePPMUserClient
// whose selector 0xc echoes the admission check, and hide CPMSSupported from every process but CommCenter
// (audiomxd's haptics/wifid otherwise ask CPMS for power budgets this stand-in cannot grant).
static OSNumber *ppm_zero;

static bool
ppm_caller_gets_cpms(void)
{
	char n[32] = "";
	proc_selfname(n, (int)sizeof(n));
	return strcmp(n, "CommCenter") == 0;
}

static bool
ppm_echo_admission(IOExternalMethodArguments *args)
{
	if (args->structureInput == nullptr || args->structureInputSize < 7 ||
	    args->structureOutput == nullptr || args->structureOutputSize < 7)
		return false;
	uint32_t n = args->structureInputSize < args->structureOutputSize ? args->structureInputSize :
	    args->structureOutputSize;
	bcopy(args->structureInput, args->structureOutput, n);
	uint32_t level;
	bcopy((const uint8_t *)args->structureInput + 3, &level, sizeof(level));
	if (level == 0) {
		level = 100;
		bcopy(&level, (uint8_t *)args->structureOutput + 3, sizeof(level));
	}
	return true;
}

class ApplePPMUserClient : public IOUserClient {
  OSDeclareDefaultStructors(ApplePPMUserClient)
public:
  IOReturn clientClose() override
  {
    terminate();
    return kIOReturnSuccess;
  }
  IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *,
                          OSObject *, void *) override
  {
    if (args == nullptr) return kIOReturnBadArgument;
    bool admission = selector == 0xc && ppm_echo_admission(args);
    static uint32_t logged;
    if (__atomic_fetch_add(&logged, 1u, __ATOMIC_RELAXED) < 24)
      BB_LOG("ApplePPM user client method %u: scalar in/out %u/%u, struct in/out %u/%u%s\n",
             selector, args->scalarInputCount, args->scalarOutputCount, args->structureInputSize,
             args->structureOutputSize, admission ? " (0xc admitted)" : "");
    if (args->scalarOutput != nullptr && args->scalarOutputCount != 0)
      memset(args->scalarOutput, 0, (size_t)args->scalarOutputCount * sizeof(uint64_t));
    if (!admission && args->structureOutput != nullptr && args->structureOutputSize != 0)
      memset(args->structureOutput, 0, args->structureOutputSize);
    return kIOReturnSuccess;
  }
};
OSDefineMetaClassAndStructors(ApplePPMUserClient, IOUserClient)

class ApplePPM : public IOService {
  OSDeclareDefaultStructors(ApplePPM)
public:
  OSObject *getProperty(const OSSymbol *aKey) const APPLE_KEXT_OVERRIDE;
  OSPtr<OSDictionary> dictionaryWithProperties(void) const APPLE_KEXT_OVERRIDE;
  bool serializeProperties(OSSerialize *s) const APPLE_KEXT_OVERRIDE;
  virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE
  {
    if (!IOService::start(provider)) return false;
    setName("ApplePPM");
    if (ppm_zero == nullptr) ppm_zero = OSNumber::withNumber(0ULL, 32);
    setProperty("CPMSSupported", 1ULL, 32);
    setProperty("CPMSThermalOnlyDevice", 0ULL, 32);
    setProperty(kIOUserClientClassKey, "ApplePPMUserClient");
    return true;
  }
  IOReturn newUserClient(task_t task, void *security, UInt32 type, OSDictionary *properties, IOUserClient **out) override
  {
    if (out == nullptr) return kIOReturnBadArgument;
    *out = nullptr;
    ApplePPMUserClient *client = OSTypeAlloc(ApplePPMUserClient);
    if (client == nullptr) return kIOReturnNoMemory;
    if (!client->initWithTask(task, security, type, properties) || !client->attach(this)) {
      client->release();
      return kIOReturnError;
    }
    if (!client->start(this)) {
      client->detach(this);
      client->release();
      return kIOReturnError;
    }
    *out = client;
    return kIOReturnSuccess;
  }
  IOReturn newUserClient(task_t task, void *security, UInt32 type, IOUserClient **out) override
  {
    return newUserClient(task, security, type, nullptr, out);
  }
};
OSDefineMetaClassAndStructors(ApplePPM, IOService)

OSObject *
ApplePPM::getProperty(const OSSymbol *aKey) const
{
	if (ppm_zero && aKey && aKey->isEqualTo("CPMSSupported") && !ppm_caller_gets_cpms()) {
		return ppm_zero;
	}
	return IOService::getProperty(aKey);
}

OSPtr<OSDictionary>
ApplePPM::dictionaryWithProperties(void) const
{
	OSPtr<OSDictionary> d = IOService::dictionaryWithProperties();
	if (d && ppm_zero && !ppm_caller_gets_cpms()) {
		d->setObject("CPMSSupported", ppm_zero);
	}
	return d;
}

bool
ApplePPM::serializeProperties(OSSerialize *s) const
{
	if (!ppm_zero || ppm_caller_gets_cpms()) {
		return IOService::serializeProperties(s);
	}
	OSPtr<OSDictionary> d = dictionaryWithProperties();
	bool ok = d && d->serialize(s);
	OSSafeReleaseNULL(d);
	return ok;
}

extern "C" void umi_bb_publish(void)
{
  if (bb_published) return;
  bb_lock = IOLockAlloc();
  bb_pdp_lock = IOLockAlloc();
  bb_complete_call = thread_call_allocate(bb_complete, nullptr);
  bb_reset_msg_call = thread_call_allocate(bb_reset_msg_fire, nullptr);
  bb_ready_call = thread_call_allocate(bb_ready_msg_fire, nullptr);
  if (!bb_lock || !bb_pdp_lock || !bb_complete_call) {
    BB_LOG("no memory for the bridge: nothing published\n");
    return;
  }
  cellinfo_switch_call = thread_call_allocate(cellinfo_check_switch, nullptr);
  voice_switch_call = thread_call_allocate(voice_check_switch, nullptr);
  ims_switch_call = thread_call_allocate(ims_check_switch, nullptr);
  ims_dad_call = thread_call_allocate(ims_dad_fire, nullptr);
  ims_dad_hold_call = thread_call_allocate(ims_dad_hold_fire, nullptr);
  ims_rtp_trip_call = thread_call_allocate(ims_rtp_trip_fire, nullptr);   /* IMSRTP 0x28: one round trip */
  if (!voice_switch_call) VOICE_LOG("switch worker unavailable; voice diagnostics disabled\n");
  int vforce = 0;
  voice_forced = PE_parse_boot_argn("mdm_voice", &vforce, sizeof vforce) && vforce != 0;
  int codec_diag = 0;
  voice_codec_enabled = PE_parse_boot_argn("voice_codec_diag", &codec_diag, sizeof codec_diag) && codec_diag == 1;
  if (voice_forced) VOICE_LOG("voice observer forced on by mdm_voice=1 (call diagnostics)\n");
  if (!ims_switch_call) IMS_LOG("switch worker unavailable; IMS bearer changes disabled\n");
  if (!ims_dad_call) IMS_LOG("DAD indication worker unavailable; synthesized DAD complete disabled\n");
  if (!ims_dad_hold_call) IMS_LOG("DAD hold timer unavailable; the modem poll releases held replies\n");
  if (!ims_rtp_trip_call) IMS_LOG("IMSRTP worker unavailable; 0x28 answers are delivered immediately\n");
  int vops = 0;
  bb_vops_on = PE_parse_boot_argn("umi_vops", &vops, sizeof vops) && vops == 1;
  int rtpok = 0;   /* umi_rtpok=1: IMSRTP 0x28 session lifecycle answered success (umi_ims.inc) */
  ims_rtpok_on = PE_parse_boot_argn("umi_rtpok", &rtpok, sizeof rtpok) && rtpok == 1;
  cbq_init(&bb_qmux);
  cbc_init(&bb_control);
  bb_control.manager_state = 3;   /* OneiOS 27.2: fresh session starts MANAGER_STOPPED(3), not 0 */
  cbs_init(&bb_sahara, bb_sahara_images, sizeof bb_sahara_images / sizeof bb_sahara_images[0], 0x10000);
  bb_pdp_init();
  imsrtp_dev_init();
  int bbstate = 0;
  bb_state_on = PE_parse_boot_argn("bb_state", &bbstate, sizeof bbstate) && bbstate == 1;
  if (bb_state_on) BB_LOG("bb_state=1: bootstage and BasebandState published for libTelephonyBasebandDynamic\n");
  int apnlocal = 0;
  bb_wds_apn_local = PE_parse_boot_argn("wds_apn_local", &apnlocal, sizeof apnlocal) && apnlocal == 1;
  (void)PE_parse_boot_argn("wds_start_profile", &bb_wds_start_profile, sizeof bb_wds_start_profile);
  (void)PE_parse_boot_argn("wds_start_family", &bb_wds_start_family, sizeof bb_wds_start_family);
  if (PE_parse_boot_argn("wds_start_apn", bb_wds_start_apn, sizeof bb_wds_start_apn)) {
    BB_LOG("wds_start_apn '%s'\n", bb_wds_start_apn);
  }
  (void)PE_parse_boot_argn("wds_start_insert_family", &bb_wds_start_insert_family, sizeof bb_wds_start_insert_family);
  uint32_t start_insert = 0;
  bb_wds_start_insert = PE_parse_boot_argn("wds_start_insert", &start_insert, sizeof start_insert) && start_insert != 0;
  uint32_t start_min = 0;
  bb_wds_start_minimal = PE_parse_boot_argn("wds_start_minimal", &start_min, sizeof start_min) && start_min != 0;
  uint32_t start_strip = 0;
  bb_wds_start_strip = PE_parse_boot_argn("wds_start_strip", &start_strip, sizeof start_strip) && start_strip != 0;
  uint32_t profile_min = 0, prepare = 0;
  bb_wds_profile_min = PE_parse_boot_argn("wds_profile_min", &profile_min, sizeof profile_min) && profile_min != 0;
  bb_wds_prepare_on = PE_parse_boot_argn("wds_prepare", &prepare, sizeof prepare) && prepare != 0;
  (void)PE_parse_boot_argn("wds_setfam_value", &bb_wds_setfam_value, sizeof bb_wds_setfam_value);
  (void)PE_parse_boot_argn("wds_setfam_force", &bb_wds_setfam_force, sizeof bb_wds_setfam_force);
  (void)PE_parse_boot_argn("wds_force_after_ms", &bb_wds_force_after, sizeof bb_wds_force_after);
  uint32_t forcefam = 0, cachedh = 0;
  bb_wds_internet_force_family = PE_parse_boot_argn("wds_internet_force_family", &forcefam, sizeof forcefam) && forcefam != 0;
  bb_wds_cached_handle = PE_parse_boot_argn("wds_cached_handle", &cachedh, sizeof cachedh) && cachedh != 0;
  uint32_t bindbefore = 0;
  bb_wds_bind_before = PE_parse_boot_argn("wds_bind_before_start", &bindbefore, sizeof bindbefore) && bindbefore != 0;
  uint32_t secondary = 0;
  bb_wds_secondary_ok = PE_parse_boot_argn("wds_secondary_start_ok", &secondary, sizeof secondary) && secondary != 0;
  BB_LOG("Internet Start: %s; cached handle answer: %s (wds_internet_force_family, wds_cached_handle)\n",
         bb_wds_internet_force_family ? "0x4d=4 and 0x19=4" : "as the host sent it", bb_wds_cached_handle ? "on" : "off");
  if (bb_wds_apn_local) BB_LOG("wds_apn_local=1: iOS's attach-APN push (WDS 0x28, profile 255) is answered here, not sent\n");
  int wdsserial = 1;
  bb_wds_serial = !PE_parse_boot_argn("wds_serial", &wdsserial, sizeof wdsserial) || wdsserial != 0;
  BB_LOG("WDS start gate %s (wds_serial)\n", bb_wds_serial ? "on: one Start Network to the X55 at a time" : "off");
  int wdsdelay = 1500;
  if (PE_parse_boot_argn("wds_restart_delay_ms", &wdsdelay, sizeof wdsdelay) && wdsdelay >= 0)
    bb_wds_restart_delay = (uint32_t)wdsdelay;
  BB_LOG("WDS start after a Stop waits %u ms (wds_restart_delay_ms)\n", bb_wds_restart_delay);
  IOService *provider = IOService::getResourceService();
  int made = 0;
  bb_nub_service = provider ? bb_publish<AppleBaseband>(provider, ~0u, "/baseband") : nullptr;
  made += bb_nub_service != nullptr;
  bb_ctl_service = provider ? bb_publish<AppleBasebandPCIControl>(provider) : nullptr;
  made += bb_ctl_service != nullptr;
  if (bb_state_on && bb_ctl_service) bb_ctl_service->setBootstage(0, false);   /* PBL: the X55 is not up yet */
  for (uint32_t c = 0; c < CBH_PUBLISHED; c++) made += provider && bb_publish<AppleBasebandPCIInterface>(provider, c);
  made += provider && bb_publish<AppleBasebandPCIMAVPDPManager>(provider);
  made += provider && bb_publish<AppleIPAppender>(provider);
  {
    IOService *ppm_parent = IOService::getPlatform();
    if (ppm_parent == nullptr) ppm_parent = provider;
    if (ppm_parent) {
      ApplePPM *ppm = OSTypeAlloc(ApplePPM);
      if (ppm && ppm->init() && ppm->attach(ppm_parent) && ppm->start(ppm_parent)) {
        ppm->registerService();
        BB_LOG("ApplePPM published under %s: CPMSSupported=1 for CommCenter only (CPMSAgent will not be nil)\n",
               ppm_parent->getName() ? ppm_parent->getName() : "?");
      } else {
        if (ppm) { ppm->detach(ppm_parent); ppm->release(); }
        BB_LOG("ApplePPM could not be published\n");
      }
    } else {
      BB_LOG("ApplePPM not published: no platform expert or resource service\n");
    }
  }
  bb_published = 1;
  BB_LOG("%d of %u services published (AppleBaseband, AppleBasebandPCIControl, %u channels, the Mav PDP manager, AppleIPAppender)\n",
         made, 4u + CBH_PUBLISHED, CBH_PUBLISHED);
}

extern "C" void umi_bb_modem_ready(void)
{
  if (!bb_published) return;
  IOLockLock(bb_lock);
  uint32_t servers = 0;
  for (uint32_t i = 0; i < CBQ_MAX_SERVERS; i++) servers += bb_qmux.server[i].present;
  bb_modem_ready = true;
  bb_transport_lost = false;   // QMI answers again: ABM's next GetClientId must be served
  bb_wds_wedged_at = 0;        // a fresh link: the WDS wedge of the one before is gone
  for (uint32_t i = 0; i < 5u; i++) bb_wds_mux_handle[i] = 0;   // a real restart ends the calls
  bb_wds_start_blocked = false;
  bb_control.in_reset = 0;
  const bool hello = bb_hello_wanted;
  bb_hello_wanted = false;
  if (hello) bb_sahara_restart();
  IOLockUnlock(bb_lock);
  bb_announce_ready();
  BB_LOG("X55 QMI is up (%u services known)%s\n", servers, hello ? ": the held sahara hello is sent" : "");
  {
    OSDictionary *cm = IOService::serviceMatching("ApplePPM");
    IOService *cf = cm ? IOService::copyMatchingService(cm) : nullptr;
    OSNumber *cv = cf ? OSDynamicCast(OSNumber, cf->getProperty("CPMSSupported")) : nullptr;
    BB_LOG("ApplePPM later check: found %#llx value %u name %s (kernel thread sees 0 outside CommCenter)\n",
           (unsigned long long)(uintptr_t)cf, cv ? cv->unsigned32BitValue() : 0, cf ? cf->getName() : "-");
    if (cf) cf->release();
    if (cm) cm->release();
  }
}

// The X55's transport died (umi_modem.c: MHI/SMMU fault, PERST held). Nothing the bridge holds for that link is valid:
// the requests already in flight are answered here, its QMI clients are pooled (their QRTR ports stay, as after a baseband
// reset), and the node-3 service table is emptied so the restarted modem's own NEW_SERVER announcements are the only ones
// CommCenter can see. Every request that comes after this is dropped with no reply at all (bb_host_write): an error answer
// would keep ABM's ATCS timer from expiring, and only its timeout makes CommCenter reset the baseband. The IMS audit,
// cellinfo and voice state drop their port so the next discovery re-binds them. Called on the modem thread before the
// restart runs; the modem thread is not in umi_bb_poll.
extern "C" void umi_bb_modem_lost(void)
{
  if (!bb_published) return;
  IOLockLock(bb_lock);
  bb_modem_ready = false;
  bb_transport_lost = true;    // from here on ABM's QMUX requests are dropped, not answered
  bb_wds_wedged_at = 0;
  bb_control.in_reset = 1;
  bb_link_ok = false;
  bzero(bb_wda_ul, sizeof bb_wda_ul);
  bzero(bb_wda_dl, sizeof bb_wda_dl);
  bb_act_known = 0;
  uint32_t answered = 0;
  for (uint32_t i = 0; i < UBP_MAX; i++) {
    struct ubp_entry &e = bb_pending.e[i];
    if (!e.used) continue;
    e.used = 0;
    answered++;
    bb_answer_error(e.channel, e.service, e.cid, e.txn, e.message, UBP_ERR_INTERNAL, "X55 link lost");
  }
  while (bb_wds_held_count) {
    struct bb_wds_held_entry &q = bb_wds_held[bb_wds_held_head % BB_WDS_HELD];
    bb_wds_held_head = (bb_wds_held_head + 1u) % BB_WDS_HELD;
    bb_wds_held_count--;
    bb_answer_error(q.channel, CBD_SVC_WDS, q.cid, q.txn, cbd_rd16(q.sdu + 3), UBP_ERR_INTERNAL, "X55 link lost");
  }
  bb_wds_start_busy = false;
  bb_wds_start_go = false;
  bb_wds_start_blocked = false;
  bb_wds_start_not_before = 0;
  uint32_t queued = 0;
  while (bb_tx_count) {
    IOFreeData(bb_txq[bb_tx_head].data, bb_txq[bb_tx_head].len);
    bb_tx_head = (bb_tx_head + 1) % BB_TX;
    bb_tx_count--;
    queued++;
  }
  uint32_t servers = 0;
  for (uint32_t i = 0; i < CBQ_MAX_SERVERS; i++) servers += bb_qmux.server[i].present;
  uint32_t freed = cbq_reset_host_clients(&bb_qmux);
  bzero(bb_qmux.server, sizeof bb_qmux.server);
  bzero(bb_pdp_clients, sizeof bb_pdp_clients);
  bzero(bb_pdp_owners, sizeof bb_pdp_owners);
  bzero(bb_wds_bindings, sizeof bb_wds_bindings);
  ims_audit.registration = -1; ims_audit.pending = false; ims_audit.bound = false;
  ims_audit.release = false; ims_audit.port = 0; ims_audit.next_at = bb_now_ms();
  ims_imss_chain = 0;   /* the 0x2a control-point registration died with the modem: redo the preamble */
  cellinfo_finish(3); cellinfo.pending = false; cellinfo.port = 0; cellinfo.sampled = false; cellinfo.release = false;
  voice.node = voice.port = 0; voice.pending = 0;
  bzero(voice_reg, sizeof voice_reg);
  codec_forget(false);
  IOLockUnlock(bb_lock);
  bb_set_bootstage(0, true);   /* PBL: to ABM the baseband is down again */
  bb_set_baseband_state(0);
  bb_reset_reason = "X55 transport lost";
  bb_reset_detected_notify(10);   /* AppleBaseband 0xE3FF8000 reset detected */
  BB_LOG("X55 transport lost: %u QMI services and %u clients dropped, %u requests answered here, %u queued frames dropped\n",
         servers, freed, answered, queued);
  // The modem thread may end right after this (umi_mdm_restart=0): take pdp_ip0..3's IFF_RUNNING down now
  // instead of never. Outside bb_lock -- bb_pdp_update takes it and bb_pdp_lock itself, and sets ifnet flags.
  bb_pdp_update();
}

extern "C" void umi_bb_new_server(uint32_t service, uint32_t version_instance, uint32_t node, uint32_t port)
{
  if (!bb_published) return;
  IOLockLock(bb_lock);
  cbq_server_new(&bb_qmux, service, version_instance, node, port);
  IOLockUnlock(bb_lock);
}

extern "C" void umi_bb_del_server(uint32_t service, uint32_t node, uint32_t port)
{
  if (!bb_published) return;
  IOLockLock(bb_lock);
  cbq_server_del(&bb_qmux, service, node, port);
  if (service == 9 && codec_client.node == node && codec_client.port == port) codec_forget(true);
  if (service == UMI_IMS_IMSA && ims_audit.node == node && ims_audit.port == port) {
    ims_audit.registration = -1; ims_audit.pending = false; ims_audit.bound = false; ims_audit.indications = 0;
    ims_audit.release = true; ims_audit.port = 0;
    ims_audit.next_at = bb_now_ms();
  }
  if (service == UMI_IMS_IMSS && ims_imss.node == node && ims_imss.port == port) {
    ims_imss.pending = false; ims_imss.release = true; ims_imss.node = ims_imss.port = 0;
  }
  if (service == UCI_SERVICE && cellinfo.node == node && cellinfo.port == port) {
    cellinfo_finish(3); cellinfo.pending = false; cellinfo.port = 0; cellinfo.sampled = false; cellinfo.release = true;
  }
  if (service == CBD_SVC_WDS) {
    bzero(bb_pdp_clients, sizeof bb_pdp_clients); bzero(bb_wds_bindings, sizeof bb_wds_bindings);
    bb_wds_held_head = bb_wds_held_count = 0;
    bb_wds_start_busy = false; bb_wds_start_go = false;
  }
  IOLockUnlock(bb_lock);
  BB_LOG("X55 service %u left (node %u port %u)\n", service, node, port);
}

extern "C" int umi_bb_qrtr(uint32_t dst_port, uint32_t src_node, uint32_t src_port, const void *body, uint32_t size)
{
  if (dst_port == UMI_IMS_AUDIT_PORT) {
    if (bb_published) {
      IOLockLock(bb_lock);
      ims_receive(src_node, src_port, static_cast<const uint8_t *>(body), size);
      IOLockUnlock(bb_lock);
    }
    return 1;
  }
  if (dst_port == UMI_IMS_IMSS_AUDIT_PORT) {
    if (bb_published) {
      IOLockLock(bb_lock);
      ims_imss_receive(src_node, src_port, static_cast<const uint8_t *>(body), size);
      IOLockUnlock(bb_lock);
    }
    return 1;
  }
  // Route B probe: the host-side IMSDCM port (announced only with the switch on) and QMI CTL on
  // the host node, which is where the modem's 770 client id comes from. With the switch off
  // ims_dcm_receive() answers nothing, so an unhandled packet keeps the old unknown-port log.
  if (dst_port == UMI_IMS_DCM_PORT || dst_port == UMI_IMS_QRTR_CTRL) {
    if (bb_published) {
      IOLockLock(bb_lock);
      const int handled = ims_dcm_receive(dst_port, src_node, src_port, static_cast<const uint8_t *>(body), size);
      IOLockUnlock(bb_lock);
      if (handled) return 1;
    }
    return 0;
  }
  if (dst_port == VOICE_PORT || (voice_codec_enabled && dst_port == VOICE_CODEC_PORT)) {
    if (bb_published) {
      IOLockLock(bb_lock);
      if (dst_port == VOICE_CODEC_PORT) codec_receive(src_node, src_port, static_cast<const uint8_t *>(body), size);
      else voice_receive(src_node, src_port, static_cast<const uint8_t *>(body), size);
      IOLockUnlock(bb_lock);
    }
    return 1;
  }
  if (dst_port == UCI_PORT) {
    if (bb_published) {
      IOLockLock(bb_lock);
      cellinfo_receive(src_node, src_port, static_cast<const uint8_t *>(body), size);
      IOLockUnlock(bb_lock);
    }
    return 1;
  }
  if (dst_port == UGL_PORT) {
    if (bb_published) {
      IOLockLock(bb_lock);
      gnss_receive(src_node, src_port, static_cast<const uint8_t *>(body), size);
      IOLockUnlock(bb_lock);
    }
    return 1;
  }
  if (dst_port >= BB_NAS_MUX_BASE && dst_port < BB_NAS_MUX_BASE + BB_NAS_MUX_PORTS) {
    if (!bb_published) return 1;
    const uint8_t *sdu = static_cast<const uint8_t *>(body);
    if (!sdu || size < CBQ_SDU_HDR) return 1;
    IOLockLock(bb_lock);
    const uint32_t pidx = dst_port - BB_NAS_MUX_BASE;
    if (sdu[0] == CBQ_QMI_RESPONSE) {
      struct ubp_entry e;
      const uint16_t wire_txn = cbd_rd16(sdu + 1);
      const uint32_t message = cbd_rd16(sdu + 3);
      if (!ubp_answer(&bb_pending, dst_port, wire_txn, &e)) {
        if (bb_req_lines++ < BB_REQ_LINES)
          BB_LOG("rsp svc 0x%x msg 0x%x txn %u owed to nobody on mux port 0x%x: dropped\n", CBD_SVC_NAS, message, wire_txn, dst_port);
        IOLockUnlock(bb_lock);
        return 1;
      }
      const uint32_t lslot = e.logical_port - CBQ_PORT_BASE;
      if (lslot >= CBQ_MAX_CLIENTS || !bb_qmux.client[lslot].used || bb_qmux.client[lslot].channel != e.channel ||
          bb_qmux.client[lslot].service != e.service || bb_qmux.client[lslot].cid != e.cid || CBQ_HDR + size > sizeof bb_out) {
        IOLockUnlock(bb_lock);
        return 1;
      }
      cbq_frame_header(bb_out, size, e.service, e.cid);
      memcpy(bb_out + CBQ_HDR, sdu, size);
      bb_out[CBQ_HDR + 1] = (uint8_t)e.txn;
      bb_out[CBQ_HDR + 2] = (uint8_t)(e.txn >> 8);
      if (bb_req_lines++ < BB_REQ_LINES)
        BB_LOG("rsp svc 0x%x msg 0x%x txn %u cid %u error 0x%x after %u ms\n", e.service, message, e.txn, e.cid,
               cbd_sdu_ok(sdu, size) ? cbd_error(sdu, size) : 0xfffeu, bb_now_ms() - e.sent_ms);
      struct cbq_result rr = { CBQ_TO_HOST, size, 0, 0, e.logical_port, e.channel, e.service, e.cid };
      voice_note("rx", rr, bb_out + CBQ_HDR, size);
      bb_push(bb_qmux_channel(e.channel), bb_out, CBQ_HDR + size);
    } else if (sdu[0] == CBQ_QMI_INDICATION && CBQ_HDR + size <= sizeof bb_out) {
      if (cbd_rd16(sdu + 3) == 0x24u) {
        static uint32_t said;
        if (said++ < 16)
          BB_LOG("NAS serving system indication on wire port 0x%x: subscription %u\n", dst_port, pidx / 4u + 1u);
      }
      for (uint32_t i = 0; i < CBQ_MAX_CLIENTS; i++) {
        const struct cbq_client &c = bb_qmux.client[i];
        if (!c.used || c.channel >= CBQ_CHANNELS || c.service != CBD_SVC_NAS || bb_nas_wire_index(i) != pidx) continue;
        cbq_frame_header(bb_out, size, c.service, c.cid);
        memcpy(bb_out + CBQ_HDR, sdu, size);
        struct cbq_result rr = { CBQ_TO_HOST, size, 0, 0, CBQ_PORT_BASE + i, c.channel, c.service, c.cid };
        voice_note("rx", rr, sdu, size);
        bb_push(bb_qmux_channel(c.channel), bb_out, CBQ_HDR + size);
      }
    }
    IOLockUnlock(bb_lock);
    return 1;
  }
  if (dst_port < CBQ_PORT_BASE || dst_port >= CBQ_PORT_BASE + CBQ_MAX_CLIENTS) return 0;
  if (!bb_published) return 1;
  const uint8_t *sdu = static_cast<const uint8_t *>(body);
  IOLockLock(bb_lock);
  // Only the client's own service may speak to it: a message from another X55 service (a port that changed hands, v25: a WDS
  // 0x22 indication parsed by ABM as another service's, "QMI parsing error … msgId=0x0022", ABM ASSERT, CommCenter SIGTRAP)
  // is dropped.
  const struct cbq_client &owner = bb_qmux.client[dst_port - CBQ_PORT_BASE];
  const struct cbq_server *from = owner.used ? cbq_server_find(&bb_qmux, owner.service) : nullptr;
  if (from && (from->node != src_node || from->port != src_port)) {
    static uint32_t foreign;
    if (foreign++ < 16)
      BB_LOG("X55 message for port 0x%x (svc 0x%x) from %u:%u, not its service's %u:%u: dropped\n", dst_port, owner.service, src_node,
             src_port, from->node, from->port);
    IOLockUnlock(bb_lock);
    return 1;
  }
  const struct cbq_result r = cbq_from_modem(&bb_qmux, dst_port, src_node, sdu, size, bb_out, sizeof bb_out);
  bool bb_retry_hold = false;
  if (r.kind == CBQ_TO_HOST && r.channel < CBQ_CHANNELS && sdu[0] == CBQ_QMI_RESPONSE) {
    struct ubp_entry e;
    const uint32_t txn = cbd_rd16(sdu + 1), message = cbd_rd16(sdu + 3);
    if (r.service == CBD_SVC_WDS && (txn & 0xff00u) == 0xfe00u) {
      bb_wds_synthetic_answer(dst_port, r.cid, sdu, size);
      IOLockUnlock(bb_lock);
      return 1;
    }
    // The X55 finished the start the gate waits for (even past its own timeout: the answer may be late), or
    // it answered a Stop on that port: the next held start may go.
    if (r.service == CBD_SVC_WDS && message == CBP_START)
      bb_wds_start_release(dst_port, (uint16_t)txn, "answered");
    else if (r.service == CBD_SVC_WDS && message == CBP_STOP) {
      bb_wds_start_blocked = false;
      bb_wds_start_go = true;
      bb_wds_start_not_before = bb_now_ms() + bb_wds_restart_delay;
      bb_wds_start_release(dst_port, 0, "after the stop");
    }
    if (!ubp_answer(&bb_pending, dst_port, txn, &e)) {
      // A Stop answered after its deadline: the restart the expiry requested is cancelled, the answer
      // shows the X55's WDS alive after all (it answers Stops at ~8 s with error 3).
      if (r.service == CBD_SVC_WDS && message == CBP_STOP && bb_wds_wedged_at) {
        const uint32_t s = dst_port - CBQ_PORT_BASE;
        if (s < CBQ_MAX_CLIENTS && bb_pdp_clients[s].stop_pending && txn == bb_pdp_clients[s].stop_txn) {
          bb_pdp_clients[s].stop_pending = 0;
          bb_wds_wedged_at = 0;
          BB_LOG("WDS: the late Stop answer txn %u cid %u arrived; the modem restart is cancelled\n", txn, r.cid);
        }
      }
      // Already answered here (timeout) or never asked: ABM must not get a second answer.
      if (bb_req_lines++ < BB_REQ_LINES)
        BB_LOG("rsp svc 0x%x msg 0x%x txn %u cid %u from the X55 owed to nobody: dropped\n", r.service, message, txn, r.cid);
      IOLockUnlock(bb_lock);
      return 1;
    }
    if (r.service == UCI_SERVICE) cellinfo_observe(dst_port - CBQ_PORT_BASE, sdu, size);
    if (bb_req_lines++ < BB_REQ_LINES)
      BB_LOG("rsp svc 0x%x msg 0x%x txn %u cid %u error 0x%x after %u ms\n", r.service, message, txn, r.cid,
             cbd_sdu_ok(sdu, size) ? cbd_error(sdu, size) : 0xfffeu, bb_now_ms() - e.sent_ms);
  }
  struct { bool install; uint32_t unit, channel, len; uint8_t v6[17]; uint8_t frame[512]; } pre = {};
  if (r.kind == CBQ_TO_HOST && r.channel < CBQ_CHANNELS) {
    voice_note("rx", r, sdu, size);
    ims_note("rx", r, sdu, size);
    if (r.service == CBD_SVC_WDS) {
      bb_pdp_note(dst_port, r.cid, r.channel, sdu, size);
      if (sdu[0] == CBQ_QMI_RESPONSE && cbd_rd16(sdu + 3) == CBP_START) {
        const uint32_t sslot = dst_port - CBQ_PORT_BASE;
        uint32_t hlen = 0;
        const uint8_t *hv = cbd_find(sdu, size, 0x01, &hlen);
        const uint32_t handle = hv && hlen == 4u ? cbd_rd32(hv) : 0xffffffffu;
        const uint32_t rerr = cbd_error(sdu, size);
        // Always in the milestone ring: the trace ring can lose the one line that matters.
        mdm_milestone("WDS 0x20 rsp txn %u err 0x%x handle 0x%x len %u port 0x%x", cbd_rd16(sdu + 1), rerr, handle, size, dst_port);
        {
          char rhx[3 * 24 + 1];
          uint32_t rhu = 0;
          for (uint32_t hi = 0; hi < size && hi < 24u; hi++)
            rhu += (uint32_t)snprintf(rhx + rhu, sizeof rhx - rhu, "%02x", sdu[hi]);
          rhx[rhu] = 0;
          mdm_milestone("WDS 0x20 rsp hex %s", rhx);
        }
        if (rerr && sslot < CBQ_MAX_CLIENTS && bb_wds_internet[sslot] && bb_wds_retry_count[sslot] < 60u &&
            bb_wds_retry_len[sslot] && bb_wds_retry_txn[sslot] == cbd_rd16(sdu + 1) &&
            ubp_add(&bb_pending, dst_port, dst_port, r.channel, r.cid, CBD_SVC_WDS, cbd_rd16(sdu + 1), cbd_rd16(sdu + 1),
                    0x20u, bb_now_ms())) {
          bb_wds_retry_count[sslot]++;
          bb_wds_retry_at[sslot] = bb_now_ms() + 1000u;
          bb_retry_hold = true;
          mdm_milestone("WDS Start retry %u in 1000 ms (err 0x%x kept from the host)", bb_wds_retry_count[sslot], rerr);
        }
        if (rerr == 0u) bb_wds_retry_count[sslot] = bb_wds_retry_at[sslot] = 0;
        if (sslot < CBQ_MAX_CLIENTS && bb_wds_last_profile[sslot] == 6u) bb_wds_survey_send(sslot);
        if (sslot < CBQ_MAX_CLIENTS && bb_wds_last_profile[sslot] == 6u)
          bb_wds_resolve_secondary(rerr == 0u && handle != 0xffffffffu && handle != 0u, handle, bb_wds_retry_at[sslot] != 0u);
        if (sslot < CBQ_MAX_CLIENTS && rerr == 0u && handle != 0xffffffffu && handle != 0u) {
          bb_pdp_start_success(sslot, r.cid, handle);
          bb_wds_request_settings(sslot);
          bb_wds_after_start(sslot);
        }
      }
      if (sdu[0] == CBQ_QMI_INDICATION) bb_wds_ind_log(r.cid, dst_port, sdu, size);
      bb_wds_survey(r.cid, sdu, size);        // 0x2a/0x2b profile survey, 0xb0 bind subscription
      bb_wds_tlv_log(r.service, sdu, size);   // the answer's TLVs too (error, call end reason)
      if (sdu[0] == CBQ_QMI_RESPONSE && cbd_sdu_ok(sdu, size)) {
        const uint32_t m = cbd_rd16(sdu + 3), e = cbd_error(sdu, size);
        if (m == 0x00a2u) bb_wds_bind_err = (int32_t)e;
        if (m == 0x004du) bb_wds_setfam_err = (int32_t)e;
      }
    }
    if (r.service == BB_SVC_WDA) {
      bb_wda_answer(sdu, size);
      const uint32_t wslot = dst_port - CBQ_PORT_BASE;
      if (wslot < CBQ_MAX_CLIENTS && sdu[0] == CBQ_QMI_RESPONSE && cbd_sdu_ok(sdu, size) &&
          cbd_rd16(sdu + 3) == CBD_WDA_SET_DATA_FORMAT) {
        if (!cbd_error(sdu, size) && bb_wda_ul[wslot] && r.len >= CBQ_HDR + CBQ_SDU_HDR &&
            bb_wda_dap(bb_out + CBQ_HDR, r.len - CBQ_HDR, bb_wda_ul[wslot], bb_wda_dl[wslot]))
          BB_LOG("data format to ABM: echoed link %d uplink %d downlink %d (the X55 keeps basic QMAP %d/%d)\n",
                 (int)cbd_u32(bb_out + CBQ_HDR, r.len - CBQ_HDR, 0x11), (int)bb_wda_ul[wslot], (int)bb_wda_dl[wslot],
                 CBD_DAP_QMAP, CBD_DAP_QMAP);
        bb_wda_ul[wslot] = bb_wda_dl[wslot] = 0;
      }
    }
    // An IMS context's 0x2d (runtime settings) reply is held until its pdp_ip has a global IPv6
    // address, at most IMS_DAD_HOLD_MS: CommCenter reads that interface address once, when this reply
    // arrives, and the address is ~57 ms late (umi_ims.inc ims_dad_hold_response).
    const uint32_t bb_channel = r.channel == 0 ? CBH_QMUX1 : CBH_QMUX2;
    const uint32_t pdp_slot = dst_port - CBQ_PORT_BASE;
    // CommCenter reads pdp_ip's IPv6 address once, while it handles this 0x2d reply, and keeps it for its DAD
    // timer. Install the address the reply carries first, or that read is empty and every 0x5561 is ignored.
    const bool pre_install = pdp_slot < CBQ_MAX_CLIENTS && r.service == CBD_SVC_WDS && cbd_sdu_ok(sdu, size) &&
        sdu[0] == CBQ_QMI_RESPONSE && cbd_rd16(sdu + 3) == CBP_SETTINGS && !cbd_error(sdu, size) &&
        bb_pdp_clients[pdp_slot].mux == 1u && bb_pdp_clients[pdp_slot].family == 6u &&
        cbp_v6_global(bb_pdp_clients[pdp_slot].v6cfg) && r.len <= sizeof pre.frame;
    if (pre_install) {
      pre.install = true;
      pre.unit = bb_pdp_clients[pdp_slot].mux - 1u;
      pre.channel = bb_channel;
      pre.len = r.len;
      memcpy(pre.v6, bb_pdp_clients[pdp_slot].v6cfg, sizeof pre.v6);
      memcpy(pre.frame, bb_out, r.len);
    }
    if (!(r.service == CBD_SVC_WDS &&
          ims_dad_hold_response(bb_channel, pdp_slot, sdu, size, bb_out, r.len))) {
      if (!pre_install && !bb_retry_hold) {
        bb_vops_claim(r.service, bb_out, r.len);   // umi_vops=1: NAS 0x4E/0x4D TLV 0x21 0 -> 1
        bb_push(bb_channel, bb_out, r.len);
      }
    }
    // A Start Network refused with a 3GPP / Mobile IP reason: the Packet Service Status indication Apple's baseband sends with
    // that reason, which CommCenter waits for (umi_bb_pending.h). The X55's own reason, family and status, nothing invented.
    uint8_t ind[32];
    const uint32_t t = ubp_start_failure_indication(r.service, sdu, size, bb_pdp_clients[dst_port - CBQ_PORT_BASE].family, ind, sizeof ind);
    if (t) {
      const uint32_t m = cbq_private_indication(UBP_WDS_PACKET_SERVICE_STATUS, r.service, r.cid, ind, t, bb_out, sizeof bb_out);
      if (m) {
        bb_pdp_note(dst_port, r.cid, r.channel, bb_out + CBQ_HDR, m - CBQ_HDR);
        bb_push(r.channel == 0 ? CBH_QMUX1 : CBH_QMUX2, bb_out, m);
        uint32_t vlen = 0;
        const uint8_t *v = ubp_tlv(sdu, size, 0x11, &vlen);
        BB_LOG("pdp: start refused (cid %u family %u, verbose type %u code %d): disconnected indication sent with the X55's reason\n", r.cid,
               bb_pdp_clients[dst_port - CBQ_PORT_BASE].family, v ? (uint32_t)(v[0] | v[1] << 8) : 0u, v ? (int16_t)(v[2] | v[3] << 8) : 0);
      }
    }
    bb_sim_answer(r, sdu, size);   // after the answer itself: bb_activation_indicate reuses bb_out
  }
  IOLockUnlock(bb_lock);
  if (pre.install) {
    const errno_t error = bb_pdp_ifaddr_add(bb_pdp_ifaces[pre.unit].ifp, pre.v6);
    BB_LOG("pdp: 0x2d IPv6 address for pdp_ip%u installed before the reply (prefix %u): result %d\n",
      pre.unit, pre.v6[16], error);
    IOLockLock(bb_lock);
    bb_push(pre.channel, pre.frame, pre.len);
    IOLockUnlock(bb_lock);
  }
  return 1;
}

extern "C" void umi_bb_link(uint32_t dl_max_size)
{
  if (!bb_published) return;
  IOLockLock(bb_lock);
  bb_link_ok = dl_max_size && dl_max_size <= BB_QMAP_MAX;
  IOLockUnlock(bb_lock);
  BB_LOG("data link: IP_HW0 raw IP over QMAP %s (downlink aggregate %u bytes)\n", bb_link_ok ? "ready" : "NOT ready", dl_max_size);
  mdm_milestone("data link %s, aggregate %u", bb_link_ok ? "ready" : "NOT ready", dl_max_size);
}

extern "C" unsigned umi_bb_poll(umi_bb_send_t send, umi_bb_release_t release)
{
  if (!bb_published) return 0;
  voice_schedule_switch();
  ims_schedule_switch();
  uint8_t voice_packet[7];
  uint32_t voice_node = 0, voice_port = 0;
  bool voice_release;
  uint8_t codec_packet[VOICE_CODEC_REG_BYTES];
  uint32_t codec_node = 0, codec_port = 0;
  bool codec_release;
  bb_tx batch[16];
  uint32_t n = 0, released[16], r = 0, port;
  uint8_t loc[32];
  uint32_t loc_node = 0, loc_port = 0;
  uint8_t cell[7];
  uint32_t cell_node = 0, cell_port = 0;
  uint8_t ims_packet[16];
  uint32_t ims_node = 0, ims_port = 0;
  uint8_t imss_packet[24];   /* the 0x2a Config Ind Register request is 23 bytes */
  uint32_t imss_node = 0, imss_port = 0;
  uint8_t dcm_packet[32];    /* a QMI CTL answer: Get Version Info 23 bytes at most */
  uint32_t dcm_node = 0, dcm_port = 0, dcm_reply_local = 0;
  uint32_t dcm_service = 0, dcm_version = 0, dcm_instance = 0, dcm_local = 0;
  cellinfo_schedule_switch(); // VFS work is queued to a separate thread
  // pdp_ip ifaddrs for the DAD candidates: only while an activation is waiting for its send, and
  // before bb_lock because the ifnet walk takes ifnet locks and may sleep (Z_WAITOK).
  if (ims_dad_ifaddr_wanted()) ims_dad_ifaddr_refresh(false);
  if (bb_pdp_lock) {
    IOLockLock(bb_pdp_lock);
    const bool install6 = bb_pdp_install_v6.pending != 0, install4 = bb_pdp_install_v4.pending != 0;
    const uint32_t unit6 = bb_pdp_install_v6.unit, unit4 = bb_pdp_install_v4.unit;
    uint8_t v6[17], v4[4], mask[4], gw[4];
    memcpy(v6, bb_pdp_install_v6.v6, sizeof v6);
    memcpy(v4, bb_pdp_install_v4.v4, 4); memcpy(mask, bb_pdp_install_v4.mask, 4); memcpy(gw, bb_pdp_install_v4.gw, 4);
    bb_pdp_install_v6.pending = bb_pdp_install_v4.pending = 0;
    IOLockUnlock(bb_pdp_lock);
    if (install6 || install4)
      mdm_milestone("pdp install consuming: unit6 %u unit4 %u", unit6, unit4);
    if (install6 && unit6 < CBP_INTERFACES && bb_pdp_ifaces[unit6].ifp) {
      ifnet_t ifp = bb_pdp_ifaces[unit6].ifp;
      ifnet_set_flags(ifp, IFF_UP, IFF_UP);
      const errno_t error = bb_pdp_ifaddr_add(ifp, v6);
      mdm_milestone("pdp IPv6 install pdp_ip%u prefix %u errno %d flags 0x%x", unit6, v6[16], error, ifnet_flags(ifp));
      IOLockLock(bb_pdp_lock);
      bb_pdp_ifaces[unit6].owned_families |= cbp_family_bit(6);
      bb_pdp_ifaces[unit6].blocked = 0;
      IOLockUnlock(bb_pdp_lock);
    }
    if (install4 && unit4 < CBP_INTERFACES && bb_pdp_ifaces[unit4].ifp) {
      ifnet_t ifp = bb_pdp_ifaces[unit4].ifp;
      ifnet_set_flags(ifp, IFF_UP, IFF_UP);
      ifaddr_t *old = nullptr;
      if (!ifnet_get_address_list_family(ifp, &old, AF_INET) && old) {
        for (uint32_t k = 0; old[k]; k++) {
          struct sockaddr_in sa = {};
          if (ifaddr_address(old[k], reinterpret_cast<struct sockaddr *>(&sa), sizeof sa) || sa.sin_family != AF_INET) continue;
          const uint8_t *b = reinterpret_cast<const uint8_t *>(&sa.sin_addr);
          if (memcmp(b, v4, 4u) == 0) continue;
          struct ifaliasreq del = {};
          snprintf(del.ifra_name, sizeof del.ifra_name, "pdp_ip%u", unit4);
          struct sockaddr_in *da = reinterpret_cast<struct sockaddr_in *>(&del.ifra_addr);
          da->sin_len = sizeof *da; da->sin_family = AF_INET; memcpy(&da->sin_addr, b, 4);
          const errno_t derr = in_control(nullptr, SIOCDIFADDR, reinterpret_cast<caddr_t>(&del),
                                         reinterpret_cast<struct ifnet *>(ifp), kernproc);
          mdm_milestone("pdp_ip%u removed stale IPv4 %u.%u.%u.%u errno %d", unit4, b[0], b[1], b[2], b[3], derr);
        }
        ifnet_free_address_list(old);
      }
      const errno_t error = bb_pdp_ifaddr_add_v4(ifp, v4, mask, gw);
      mdm_milestone("pdp IPv4 install pdp_ip%u %u.%u.%u.%u errno %d flags 0x%x", unit4, v4[0], v4[1], v4[2], v4[3], error,
                    ifnet_flags(ifp));
      IOLockLock(bb_pdp_lock);
      bb_pdp_ifaces[unit4].owned_families |= cbp_family_bit(4);
      bb_pdp_ifaces[unit4].blocked = 0;
      mdm_milestone("pdp pdp_ip%u owned families %u blocked %u", unit4, bb_pdp_ifaces[unit4].owned_families,
                    bb_pdp_ifaces[unit4].blocked);
      IOLockUnlock(bb_pdp_lock);
      (void)ifnet_set_mtu(ifp, BB_PDP_MTU);
      const errno_t rterr = bb_pdp_add_default_route(ifp, gw);
      mdm_milestone("pdp pdp_ip%u mtu %u default route %u.%u.%u.%u errno %d", unit4, ifnet_mtu(ifp), gw[0], gw[1], gw[2], gw[3], rterr);
      ifaddr_t *addrs = nullptr;
      if (!ifnet_get_address_list_family(ifp, &addrs, AF_INET) && addrs) {
        for (uint32_t k = 0; addrs[k]; k++) {
          struct sockaddr_in sa = {};
          if (!ifaddr_address(addrs[k], reinterpret_cast<struct sockaddr *>(&sa), sizeof sa) && sa.sin_family == AF_INET) {
            const uint8_t *b = reinterpret_cast<const uint8_t *>(&sa.sin_addr);
            mdm_milestone("pdp_ip%u IPv4 ifaddr %u.%u.%u.%u", unit4, b[0], b[1], b[2], b[3]);
          }
        }
        ifnet_free_address_list(addrs);
      }
      addrs = nullptr;
      if (!ifnet_get_address_list_family(ifp, &addrs, AF_INET6) && addrs) {
        for (uint32_t k = 0; addrs[k]; k++) {
          struct sockaddr_in6 sa6 = {};
          if (!ifaddr_address(addrs[k], reinterpret_cast<struct sockaddr *>(&sa6), sizeof sa6) && sa6.sin6_family == AF_INET6)
            mdm_milestone("pdp_ip%u IPv6 ifaddr %02x%02x::%02x%02x", unit4, sa6.sin6_addr.s6_addr[0], sa6.sin6_addr.s6_addr[1],
                          sa6.sin6_addr.s6_addr[14], sa6.sin6_addr.s6_addr[15]);
        }
        ifnet_free_address_list(addrs);
      }
    }
  }
  IOLockLock(bb_lock);
  // A Stop the X55 does not answer in 10 s is a wedge: its call is gone (a 0x22 says so) but its WDS does not
  // answer, and the Start iOS sends next only piles on it. The driver is asked to restart the modem. The old
  // 3 s restarted the modem 1.5 s before an answer the X55 did send (error 3 after 4.6 s).
  if (bb_wds_wedged_at == 0) {
    for (uint32_t i = 0; i < CBQ_MAX_CLIENTS; i++) {
      if (bb_pdp_clients[i].stop_pending && bb_now_ms() - bb_wds_stop_at[i] >= BB_WDS_STOP_MS) {
        // Not a modem restart any more: the cycle that got here had activation and registration, and the
        // restart threw them away. The host is answered (the Stop's own txn) and the client let go; a link
        // that is really gone is caught by the MHI poll separately.
        BB_LOG("WDS Stop of port 0x%x still unanswered after %u ms: answered here, the modem is left running\n",
               CBQ_PORT_BASE + i, BB_WDS_STOP_MS);
        mdm_milestone("WDS Stop unanswered %u ms, no restart", BB_WDS_STOP_MS);
        bb_answer_error(0, CBD_SVC_WDS, bb_qmux.client[i].cid, bb_pdp_clients[i].stop_txn, CBP_STOP, 0x0fu, "X55 silent");
        bb_pdp_clients[i].stop_pending = 0;
        break;
      }
    }
  }
  // A Start the X55 leaves unanswered is NOT a reason to restart the modem: in every observed case the X55
  // answered 4.6-8 s late (error 3), and one restart in cellular10 was declared while the answer to that very
  // txn had already arrived. After BB_WDS_START_MS the gate is given up instead: the waiting starts are
  // answered here so the host's own retry decides. A Stop with no answer still restarts (below).
  if (bb_wds_start_busy && bb_now_ms() - bb_wds_start_at >= BB_WDS_START_MS) {
    // The X55 never answered the start in flight: do not hand it another one yet; answer the waiting
    // ones here so the host's own retry can decide. No modem restart follows from this.
    BB_LOG("WDS start gate: no answer in %u ms; %u waiting starts answered here, not sent\n", BB_WDS_START_MS, bb_wds_held_count);
    bb_wds_start_busy = false;
    bb_wds_start_go = false;
    while (bb_wds_held_count) {
      struct bb_wds_held_entry &q = bb_wds_held[bb_wds_held_head % BB_WDS_HELD];
      bb_wds_held_head = (bb_wds_held_head + 1u) % BB_WDS_HELD;
      bb_wds_held_count--;
      if (!q.used) continue;
      bb_answer_error(q.channel, CBD_SVC_WDS, q.cid, q.txn, cbd_rd16(q.sdu + 3), 0x0fu, "X55 WDS busy");
    }
  }
  bb_activation_prov_poll(bb_now_ms());
  for (uint32_t i = 0; i < CBQ_MAX_CLIENTS; i++) {
    if (bb_wds_4d_txn[i] && !bb_wds_4d_said[i] && bb_now_ms() - bb_wds_4d_at[i] >= 2000u) {
      bb_wds_4d_said[i] = 1;
      BB_LOG("WDS set IP family txn 0x%x: no answer in 2000 ms\n", bb_wds_4d_txn[i]);
      mdm_milestone("WDS 0x4d no answer");
      bb_wds_start_go = true;   // a held Start may go
    }
    if (bb_wds_af_stage[i] == 1 && bb_now_ms() - bb_wds_af_at[i] >= 1000u) {
      bb_wds_af_stage[i] = 2;
      BB_LOG("WDS bind subscription txn 0x%x: no answer in 1000 ms, survey skipped\n", bb_wds_af_txn[i]);
      mdm_milestone("WDS 0xaf no answer, survey skipped");
    }
    if (bb_wds_2d_txn[i] && !bb_wds_2d_said[i] && bb_now_ms() - bb_wds_2d_at[i] >= 3000u) {
      bb_wds_2d_said[i] = 1;
      mdm_milestone("WDS 0x2d no answer in 3000 ms");
    }
    if (bb_wds_survey_at[i] && !bb_wds_survey_seen[i] && !bb_wds_survey_stale[i] &&
        bb_now_ms() - bb_wds_survey_at[i] >= 3000u) {
      bb_wds_survey_stale[i] = 1;
      mdm_milestone("WDS survey 0x2a/0xb0 no answer in 3000 ms");
    }
    if (bb_wds_retry_at[i] && bb_now_ms() >= bb_wds_retry_at[i]) {
      bb_wds_retry_at[i] = 0;
      const struct cbq_server *srv = cbq_server_find(&bb_qmux, CBD_SVC_WDS);
      if (srv && bb_wds_retry_len[i] && bb_queue_tx(CBQ_PORT_BASE + i, srv->node, srv->port, bb_wds_retry_sdu[i], bb_wds_retry_len[i]))
        mdm_milestone("WDS Start retry %u sent (txn %u)", bb_wds_retry_count[i], bb_wds_retry_txn[i]);
    }
  }
  if (bb_wds_held_count && !bb_wds_start_busy && !bb_wds_start_blocked && bb_now_ms() >= bb_wds_start_not_before)
    bb_wds_start_go = true;
  bb_wds_start_dispatch();
  ims_apply_switch();
  /* D3 (v30 diag): IMSA stops answering 6-20 s into a VoLTE attempt, 60-95 s before the whole PCIe
   * function leaves the bus (v29t/u/v). umi_ims.inc times a request out inside ims_poll; sampling the
   * same deadline just before that call gives one line per run of three consecutive lost audits
   * instead of one per query. Timeouts leave registration at -1, so an answered audit clears the run. */
  static uint32_t imsa_misses;
  const bool imsa_lost = ims_audit.pending && bb_now_ms() - ims_audit.sent_at >= 5000u;
  const uint32_t ims_len = ims_poll(ims_packet, &ims_node, &ims_port);
  if (imsa_lost) {
    if (++imsa_misses == 3)
      BB_LOG("IMSA silent: 3 consecutive audit timeouts (txn %u); the rest of the X55 still answers\n", ims_audit.txn);
  } else if (ims_audit.registration >= 0) imsa_misses = 0;
  const bool ims_release = ims_audit.release;
  ims_audit.release = false;
  const uint32_t imss_len = ims_imss_poll(imss_packet, &imss_node, &imss_port);
  const bool imss_release = ims_imss.release;
  ims_imss.release = false;
  // Route B probe: once per switch-on, ask the kernel to publish IMSDCM 770 (type-4 NEW_SERVER);
  // and drain a queued QMI CTL answer for the modem.
  const bool dcm_announce = ims_dcm_announce(&dcm_service, &dcm_version, &dcm_instance, &dcm_local) != 0;
  const uint32_t dcm_len = ims_dcm_reply(dcm_packet, sizeof dcm_packet, &dcm_node, &dcm_port, &dcm_reply_local);
  ims_dad_poll();   // synthesized WDS DAD complete: absorbs diagnostic ioctls and fires due timers
  const uint32_t cell_len = cellinfo_poll(cellinfo_switch_wanted, cell, &cell_node, &cell_port);
  const bool cell_release = cellinfo.release;
  cellinfo.release = false;
  const uint32_t voice_len = voice_poll(voice_switch_wanted, voice_packet, &voice_node, &voice_port, &voice_release);
  const unsigned codec_len = codec_poll(voice_switch_wanted && bb_modem_ready && bb_link_ok,
      codec_packet, &codec_node, &codec_port, &codec_release);
  const uint32_t loc_len = gnss_poll(loc, &loc_node, &loc_port);
  while (bb_tx_count && n < 16) {
    batch[n++] = bb_txq[bb_tx_head];
    bb_tx_head = (bb_tx_head + 1) % BB_TX;
    bb_tx_count--;
  }
  while (r < 16 && (port = cbq_next_release(&bb_qmux))) {
    released[r++] = port;
    ubp_forget(&bb_pending, port);
    // a start still waiting for the gate on a client that is gone is not sent
    for (uint32_t i = 0, j = bb_wds_held_head; i < bb_wds_held_count; i++, j++) {
      struct bb_wds_held_entry &q = bb_wds_held[j % BB_WDS_HELD];
      if (q.used && q.local_port == port) q.used = 0;
    }
  }
  struct ubp_entry late;
  while (ubp_expired(&bb_pending, bb_now_ms(), &late)) {
    BB_LOG("no answer from the X55 in %u ms: svc 0x%x msg 0x%x txn %u cid %u port 0x%x\n", UBP_ANSWER_MS, late.service, late.message,
           late.txn, late.cid, late.logical_port);
    if (cbq_client_find(&bb_qmux, late.channel, late.service, late.cid) == (int)(late.logical_port - CBQ_PORT_BASE))
      bb_answer_error(late.channel, late.service, late.cid, late.txn, late.message, UBP_ERR_INTERNAL, "X55 silent");
    // A Stop that is never answered no longer restarts the modem: the cycles that reached activation and
    // registration were thrown away by it. The host has its answer (above); a dead link is the MHI poll's.
    if (late.service == CBD_SVC_WDS && late.message == CBP_STOP) {
      mdm_milestone("WDS Stop txn %u unanswered, no restart", late.txn);
    }
  }
  IOLockUnlock(bb_lock);
  for (uint32_t i = 0; i < n; i++) {
    send(batch[i].local_port, batch[i].node, batch[i].port, batch[i].data, batch[i].len);
    IOFreeData(batch[i].data, batch[i].len);
  }
  for (uint32_t i = 0; i < r; i++) release(released[i]);
  if (voice_release) release(VOICE_PORT);
  if (voice_len) send(VOICE_PORT, voice_node, voice_port, voice_packet, voice_len);
  if (codec_release) release(VOICE_CODEC_PORT);
  if (codec_len) send(VOICE_CODEC_PORT, codec_node, codec_port, codec_packet, codec_len);
  if (loc_len) send(UGL_PORT, loc_node, loc_port, loc, loc_len);
  if (cell_release) release(UCI_PORT);
  if (cell_len) send(UCI_PORT, cell_node, cell_port, cell, cell_len);
  if (ims_release) release(UMI_IMS_AUDIT_PORT);
  if (ims_len) send(UMI_IMS_AUDIT_PORT, ims_node, ims_port, ims_packet, ims_len);
  if (imss_release) release(UMI_IMS_IMSS_AUDIT_PORT);
  if (imss_len) send(UMI_IMS_IMSS_AUDIT_PORT, imss_node, imss_port, imss_packet, imss_len);
  if (dcm_announce) umi_bb_announce(dcm_service, dcm_version, dcm_instance, dcm_local);
  if (dcm_len) send(dcm_reply_local, dcm_node, dcm_port, dcm_packet, dcm_len);
  bb_pdp_update();
  return n + r + !!loc_len + !!voice_len + voice_release + !!codec_len + codec_release + !!cell_len + cell_release + !!ims_len + ims_release +
         !!imss_len + imss_release + !!dcm_len + dcm_announce;
}

extern "C" void umi_bb_report(unsigned second)
{
  if (!bb_published) return;
  IOLockLock(bb_pdp_lock);
  for (uint32_t i = 0; i < CBP_INTERFACES; i++) {
    const bb_pdp_if &p = bb_pdp_ifaces[i];
    if (p.families || p.tx || p.rx || p.dropped) {
      uint32_t queued = 0;
      if (p.ifp) (void)ifnet_get_sndq_len(p.ifp, &queued);
      BB_LOG("pdp: %u s pdp_ip%u families %u blocked %u queued %u tx %llu rx %llu drop %llu out %llu in %llu\n",
        second, i, p.families, p.blocked, queued, p.tx, p.rx, p.dropped, p.bytes_out, p.bytes_in);
    }
  }
  IOLockUnlock(bb_pdp_lock);
  IOLockLock(bb_lock);
  uint32_t clients = 0, servers = 0;
  for (uint32_t i = 0; i < CBQ_MAX_CLIENTS; i++) clients += bb_qmux.client[i].used;
  for (uint32_t i = 0; i < CBQ_MAX_SERVERS; i++) servers += bb_qmux.server[i].present;
  uint32_t owed = 0;
  for (uint32_t i = 0; i < UBP_MAX; i++) owed += bb_pending.e[i].used;
  BB_LOG("%u s: %u QMI services, %u clients, dropped %u/%u; sahara state %u, %u requests; board calls %u (%u unsupported); %u activations; trace %u lines, %u held; vops flips %u; restarts %u\n",
         second, servers, clients, bb_qmux.dropped, bb_tx_dropped, bb_sahara.state, bb_sahara.requests, bb_control.calls,
         bb_control.unsupported, bb_activations, bb_trace_lines, bb_trace_held, bb_vops_flips, umi_modem_restarts());
  BB_LOG("%u s: requests answered by the X55 %u, by timeout %u, in flight %u, table full %u, dropped on a lost transport %u\n",
         second, bb_pending.answered, bb_pending.expired, owed, bb_pending.overflow, bb_lost_drops);
  BB_LOG("%u s: NAS5G: mode=%d nr5g_dis=%d (set=%d/%d #%u) pref=%u sys=%u reg=%d rat=%d lte_svc=%d vops=%d nr5g_svc=%d dom=%d cap=%d endc=%d dcnr=%d\n",
         second, nas_obs.mode, nas_obs.nr5g_dis, nas_obs.set_mode, nas_obs.set_nr5g_dis, nas_obs.set_seen,
         nas_obs.pref_seen, nas_obs.sys_info_seen, nas_obs.serving_reg, nas_obs.serving_rat,
         nas_obs.lte_svc, nas_obs.lte_vops, nas_obs.nr5g_svc, nas_obs.nr5g_dom, nas_obs.nr5g_cap,
         nas_obs.endc_avail, nas_obs.dc_nr_restr);
  for (uint32_t c = 0; c < CBH_PUBLISHED; c++) {
    const bb_channel *ch = &bb_ch[c];
    if (ch->opens)
      BB_LOG("%s: opens %u, in %u frames %u bytes, out %u frames %u bytes, dropped %u, queued %u, reads waiting %u\n",
             cbh_published[c], ch->opens, ch->frames_in, ch->bytes_in, ch->frames_out, ch->bytes_out, ch->frames_dropped, ch->count,
             ch->reads_waiting);
  }
  IOLockUnlock(bb_lock);
}
