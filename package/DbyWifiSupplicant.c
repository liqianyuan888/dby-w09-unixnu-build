/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* dby_w09: in-kernel control-channel station supplicant over org.unixnu.wifi.control.
 *
 * Talks exclusively to mainline cfg80211/mac80211 through nw_wifi_control_attach /
 * nw_wifi_control_receive / nw_control_* messages. Handles scan, Open, WPA2-PSK
 * (CCMP pairwise, CCMP/TKIP group), 4-way handshake, GTK rekey, disconnect and power.
 * Never logs passphrases, PMK, PTK, GTK or raw EAPOL payloads.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "lx_plat.h"
#include "nw_abi.h"
#include "nw_control.h"
#include "nw_control_endpoint.h"
#include "nw_crypto.h"

#define DBY_CIPHER_TKIP      0x000fac02u
#define DBY_CIPHER_CCMP      0x000fac04u
#define DBY_AKM_PSK          0x000fac02u
#define DBY_AUTHTYPE_OPEN    0u
#define DBY_ETH_P_PAE        0x888eu
#define DBY_EID_RSN          48u
#define DBY_REASON_PREV_AUTH 2u
#define DBY_REASON_LEAVING   3u
#define DBY_REASON_4WAY_TO   15u

#define DBY_JOIN_TIMEOUT_MS  15000u
#define DBY_M4_INSTALL_MS    250u

static const uint8_t kOuiRsn[3] = { 0x00, 0x0f, 0xac };

struct eapol_key_hdr {
  uint8_t ver;
  uint8_t type;
  uint8_t len[2];
  uint8_t desc;
  uint8_t info[2];
  uint8_t keylen[2];
  uint8_t replay[8];
  uint8_t nonce[32];
  uint8_t iv[16];
  uint8_t rsc[8];
  uint8_t id[8];
  uint8_t mic[16];
  uint8_t datalen[2];
  uint8_t data[];
} __attribute__((packed));

enum sup_state {
  SUP_IDLE = 0,
  SUP_WAIT_SCAN_FOR_JOIN,
  SUP_AUTH,
  SUP_ASSOC,
  SUP_4WAY_M1,
  SUP_4WAY_M3,
  SUP_4WAY_M4_ACK,
  SUP_CONNECTED,
};

struct ctrl_slice {
  const uint8_t *bytes;
  size_t length;
};

static struct {
  bool started;
  bool info_ready;
  bool radio_on;
  bool initial_scan_sent;
  uint64_t session;
  uint64_t gen;
  uint32_t seq;
  uint8_t mac[6];

  enum sup_state state;
  uint64_t state_since_ms;
  bool scan_retried;

  /* Requested target */
  uint8_t req_ssid[32];
  uint8_t req_ssid_len;
  uint8_t req_bssid[6];
  bool req_has_bssid;
  uint32_t req_freq;
  char req_pass[65];
  uint8_t req_pass_len;
  bool req_secure;

  /* Selected BSS */
  uint8_t bssid[6];
  uint32_t freq;
  uint32_t pairwise_cipher;
  uint32_t group_cipher;
  uint32_t akm;
  uint8_t rsn_ie[22];

  /* PMK cache for last (ssid, pass) */
  bool pmk_cache_valid;
  uint8_t pmk_cache_ssid[32];
  uint8_t pmk_cache_ssid_len;
  char pmk_cache_pass[65];
  uint8_t pmk_cache_pass_len;
  uint8_t pmk_cache[32];

  /* Active 4-way handshake material */
  uint8_t pmk[32];
  uint8_t ptk[48];
  uint8_t anonce[32];
  uint8_t snonce[32];
  uint64_t replay;
  bool have_replay;
  bool ptk_ready;
  uint32_t nonce_counter;

  /* Deferred key install after M4 TX status */
  uint8_t gtk[32];
  uint8_t gtk_seq[6];
  uint8_t gtk_len;
  uint8_t gtk_idx;
  bool have_gtk;
  uint64_t m4_sent_ms;
  uint64_t m4_cookie;
  uint32_t m4_tx_seq;
  bool m4_have_cookie;
  bool m4_acked;
} S;

static uint64_t read_be64(const uint8_t p[8]) {
  uint64_t v = 0;
  for (int i = 0; i < 8; i++) v = (v << 8) | p[i];
  return v;
}

static uint32_t read_be32(const uint8_t p[4]) {
  return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

static uint16_t read_le16(const uint8_t p[2]) {
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static int slice_reader(void *ctx, void *dst, size_t len) {
  const struct ctrl_slice *sl = (const struct ctrl_slice *)ctx;
  if (!sl || len > sl->length) return -1;
  memcpy(dst, sl->bytes, len);
  return 0;
}

static int send_builder(const struct nw_control_builder *b) {
  if (!S.session || !b || !b->bytes || b->length < NW_CONTROL_HEADER_SIZE) return NW_CONTROL_NOT_READY;
  struct ctrl_slice sl = { b->bytes, b->length };
  return nw_wifi_control_receive(S.session, b->length, slice_reader, &sl);
}

static void clear_handshake(void) {
  nw_control_clear(S.pmk, sizeof S.pmk);
  nw_control_clear(S.ptk, sizeof S.ptk);
  nw_control_clear(S.anonce, sizeof S.anonce);
  nw_control_clear(S.snonce, sizeof S.snonce);
  nw_control_clear(S.gtk, sizeof S.gtk);
  memset(S.gtk_seq, 0, sizeof S.gtk_seq);
  S.replay = 0;
  S.have_replay = false;
  S.ptk_ready = false;
  S.gtk_len = 0;
  S.gtk_idx = 0;
  S.have_gtk = false;
  S.m4_sent_ms = 0;
  S.m4_cookie = 0;
  S.m4_tx_seq = 0;
  S.m4_have_cookie = false;
  S.m4_acked = false;
}

static void reset_connection(void) {
  clear_handshake();
  nw_control_clear(S.req_pass, sizeof S.req_pass);
  S.req_pass_len = 0;
  S.req_ssid_len = 0;
  S.req_has_bssid = false;
  S.req_freq = 0;
  S.req_secure = false;
  S.scan_retried = false;
  memset(S.bssid, 0, sizeof S.bssid);
  S.freq = 0;
  S.state = SUP_IDLE;
  S.state_since_ms = 0;
}

static void send_report_result(uint32_t status_code, uint32_t reason_attr) {
  uint8_t buf[96];
  struct nw_control_builder b;
  if (nw_control_begin(&b, buf, sizeof buf, NW_CONTROL_REQUEST, NW_CONTROL_REPORT_RESULT,
                       ++S.seq, S.session, S.gen, 0)) return;
  if (nw_control_put_u32(&b, NW_CONTROL_ATTR_STATUS_CODE, status_code)) return;
  if (reason_attr && nw_control_put_u32(&b, NW_CONTROL_ATTR_REASON, reason_attr)) return;
  send_builder(&b);
}

static void send_deauth(const uint8_t bssid[6], uint32_t reason) {
  uint8_t buf[96];
  struct nw_control_builder b;
  if (nw_control_begin(&b, buf, sizeof buf, NW_CONTROL_REQUEST, NW_CONTROL_DEAUTHENTICATE,
                       ++S.seq, S.session, S.gen, 0)) return;
  if (nw_control_put(&b, NW_CONTROL_ATTR_BSSID, bssid, 6) ||
      nw_control_put_u32(&b, NW_CONTROL_ATTR_REASON, reason)) return;
  send_builder(&b);
}

static void send_set_port(uint32_t authorized) {
  uint8_t buf[96];
  struct nw_control_builder b;
  if (nw_control_begin(&b, buf, sizeof buf, NW_CONTROL_REQUEST, NW_CONTROL_SET_PORT,
                       ++S.seq, S.session, S.gen, 0)) return;
  if (nw_control_put_u32(&b, NW_CONTROL_ATTR_AUTHORIZED, authorized)) return;
  send_builder(&b);
}

static void send_set_operstate(uint32_t up) {
  uint8_t buf[96];
  struct nw_control_builder b;
  if (nw_control_begin(&b, buf, sizeof buf, NW_CONTROL_REQUEST, NW_CONTROL_SET_OPERSTATE,
                       ++S.seq, S.session, S.gen, 0)) return;
  if (nw_control_put_u32(&b, NW_CONTROL_ATTR_OPERSTATE, up)) return;
  send_builder(&b);
}

static void send_scan(const uint8_t *ssid, size_t ssid_len, uint32_t freq_mhz) {
  uint8_t buf[192];
  uint8_t ssids[66];
  size_t ssids_bytes = 33;
  memset(ssids, 0, sizeof ssids);
  if (ssid && ssid_len > 0 && ssid_len <= 32) {
    ssids[0] = (uint8_t)ssid_len;
    memcpy(ssids + 1, ssid, ssid_len);
    /* Second record is wildcard (length 0) so broadcast beacons are also captured. */
    ssids_bytes = 66;
  }
  struct nw_control_builder b;
  if (nw_control_begin(&b, buf, sizeof buf, NW_CONTROL_REQUEST, NW_CONTROL_SCAN,
                       ++S.seq, S.session, S.gen, 0)) return;
  if (nw_control_put(&b, NW_CONTROL_ATTR_SCAN_SSIDS, ssids, ssids_bytes)) return;
  if (freq_mhz) {
    uint8_t fbytes[4];
    fbytes[0] = (uint8_t)(freq_mhz & 0xffu);
    fbytes[1] = (uint8_t)((freq_mhz >> 8) & 0xffu);
    fbytes[2] = (uint8_t)((freq_mhz >> 16) & 0xffu);
    fbytes[3] = (uint8_t)((freq_mhz >> 24) & 0xffu);
    if (nw_control_put(&b, NW_CONTROL_ATTR_SCAN_FREQUENCIES, fbytes, sizeof fbytes)) return;
  }
  int rc = send_builder(&b);
  lx_log(6, "dby-sup: scan sent ssid_len=%u freq=%u rc=%d", (unsigned)ssid_len, freq_mhz, rc);
}

static int hex_nibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

static void derive_pmk(void) {
  if (S.pmk_cache_valid &&
      S.pmk_cache_ssid_len == S.req_ssid_len &&
      S.pmk_cache_pass_len == S.req_pass_len &&
      memcmp(S.pmk_cache_ssid, S.req_ssid, S.req_ssid_len) == 0 &&
      memcmp(S.pmk_cache_pass, S.req_pass, S.req_pass_len) == 0) {
    memcpy(S.pmk, S.pmk_cache, 32);
    return;
  }
  if (S.req_pass_len == 64) {
    bool all_hex = true;
    uint8_t raw[32];
    for (int i = 0; i < 32; i++) {
      int hi = hex_nibble(S.req_pass[2 * i]);
      int lo = hex_nibble(S.req_pass[2 * i + 1]);
      if (hi < 0 || lo < 0) { all_hex = false; break; }
      raw[i] = (uint8_t)((hi << 4) | lo);
    }
    if (all_hex) {
      memcpy(S.pmk, raw, 32);
      nw_control_clear(raw, sizeof raw);
      goto cache;
    }
  }
  nw_pbkdf2_sha1(S.req_pass, S.req_pass_len, S.req_ssid, S.req_ssid_len, 4096u, S.pmk, 32);
cache:
  memcpy(S.pmk_cache, S.pmk, 32);
  memcpy(S.pmk_cache_ssid, S.req_ssid, S.req_ssid_len);
  S.pmk_cache_ssid_len = S.req_ssid_len;
  memcpy(S.pmk_cache_pass, S.req_pass, S.req_pass_len);
  S.pmk_cache_pass_len = S.req_pass_len;
  S.pmk_cache_valid = true;
}

static void parse_bss_rsn(const struct nw_bss_info *bss) {
  S.pairwise_cipher = DBY_CIPHER_CCMP;
  S.group_cipher = DBY_CIPHER_CCMP;
  S.akm = DBY_AKM_PSK;

  const uint8_t *ie = bss->ie;
  size_t len = bss->ie_len;
  for (size_t i = 0; i + 2 <= len;) {
    uint8_t eid = ie[i];
    uint8_t elen = ie[i + 1];
    if (i + 2 + elen > len) break;
    if (eid == DBY_EID_RSN && elen >= 6) {
      const uint8_t *d = ie + i + 2;
      if (read_le16(d) == 1u) {
        uint32_t grp = read_be32(d + 2);
        if (grp == DBY_CIPHER_TKIP || grp == DBY_CIPHER_CCMP) S.group_cipher = grp;
      }
      break;
    }
    i += 2u + elen;
  }

  /* Build 22-byte STA RSN IE matching AP's group cipher + CCMP pairwise + PSK AKM. */
  S.rsn_ie[0] = DBY_EID_RSN;
  S.rsn_ie[1] = 20;
  S.rsn_ie[2] = 1; S.rsn_ie[3] = 0;
  S.rsn_ie[4] = (uint8_t)(S.group_cipher >> 24);
  S.rsn_ie[5] = (uint8_t)(S.group_cipher >> 16);
  S.rsn_ie[6] = (uint8_t)(S.group_cipher >> 8);
  S.rsn_ie[7] = (uint8_t)(S.group_cipher & 0xffu);
  S.rsn_ie[8] = 1; S.rsn_ie[9] = 0;
  S.rsn_ie[10] = 0x00; S.rsn_ie[11] = 0x0f; S.rsn_ie[12] = 0xac; S.rsn_ie[13] = 0x04;
  S.rsn_ie[14] = 1; S.rsn_ie[15] = 0;
  S.rsn_ie[16] = 0x00; S.rsn_ie[17] = 0x0f; S.rsn_ie[18] = 0xac; S.rsn_ie[19] = 0x02;
  S.rsn_ie[20] = 0; S.rsn_ie[21] = 0;
}

static bool find_matching_bss(struct nw_bss_info *best_out) {
  int count = nw_wifi_bss_count();
  bool found = false;
  int best_rssi = -200;
  struct nw_bss_info best;
  memset(&best, 0, sizeof best);

  /* Pass 1: if BSSID requested, try exact BSSID + SSID match first. */
  if (S.req_has_bssid) {
    for (int i = 0; i < count; i++) {
      struct nw_bss_info b;
      if (nw_wifi_bss_get(i, &b) != 0) continue;
      if (b.ssid_len == S.req_ssid_len &&
          memcmp(b.ssid, S.req_ssid, S.req_ssid_len) == 0 &&
          memcmp(b.bssid, S.req_bssid, 6) == 0) {
        *best_out = b;
        return true;
      }
    }
  }
  /* Pass 2: strongest BSS with matching SSID. */
  for (int i = 0; i < count; i++) {
    struct nw_bss_info b;
    if (nw_wifi_bss_get(i, &b) != 0) continue;
    if (b.ssid_len != S.req_ssid_len || memcmp(b.ssid, S.req_ssid, S.req_ssid_len) != 0) continue;
    if (!found || b.signal_dbm > best_rssi) {
      best = b;
      best_rssi = b.signal_dbm;
      found = true;
    }
  }
  if (found) *best_out = best;
  return found;
}

static void start_authenticate(const struct nw_bss_info *bss) {
  memcpy(S.bssid, bss->bssid, 6);
  S.freq = bss->freq_mhz;
  if (S.req_secure) {
    parse_bss_rsn(bss);
    derive_pmk();
  } else {
    S.pairwise_cipher = 0;
    S.group_cipher = 0;
    S.akm = 0;
  }

  uint8_t buf[192];
  struct nw_control_builder b;
  if (nw_control_begin(&b, buf, sizeof buf, NW_CONTROL_REQUEST, NW_CONTROL_AUTHENTICATE,
                       ++S.seq, S.session, S.gen, 0) ||
      nw_control_put(&b, NW_CONTROL_ATTR_BSSID, S.bssid, 6) ||
      nw_control_put(&b, NW_CONTROL_ATTR_SSID, S.req_ssid, S.req_ssid_len) ||
      nw_control_put_u32(&b, NW_CONTROL_ATTR_FREQUENCY, S.freq) ||
      nw_control_put_u32(&b, NW_CONTROL_ATTR_AUTH_TYPE, DBY_AUTHTYPE_OPEN)) {
    send_report_result(NW_CONTROL_NO_MEMORY, 0);
    reset_connection();
    return;
  }
  S.state = SUP_AUTH;
  S.state_since_ms = lx_now_ms();
  int rc = send_builder(&b);
  lx_log(6, "dby-sup: auth -> %02x:%02x:%02x:%02x:%02x:%02x freq=%u secure=%u grp=%08x rc=%d",
         S.bssid[0], S.bssid[1], S.bssid[2], S.bssid[3], S.bssid[4], S.bssid[5],
         S.freq, S.req_secure ? 1u : 0u, S.group_cipher, rc);
}

static void start_associate(void) {
  uint8_t buf[256];
  struct nw_control_builder b;
  if (nw_control_begin(&b, buf, sizeof buf, NW_CONTROL_REQUEST, NW_CONTROL_ASSOCIATE,
                       ++S.seq, S.session, S.gen, 0) ||
      nw_control_put(&b, NW_CONTROL_ATTR_BSSID, S.bssid, 6) ||
      nw_control_put(&b, NW_CONTROL_ATTR_SSID, S.req_ssid, S.req_ssid_len) ||
      nw_control_put_u32(&b, NW_CONTROL_ATTR_FREQUENCY, S.freq) ||
      nw_control_put_u32(&b, NW_CONTROL_ATTR_PAIRWISE_CIPHER, S.pairwise_cipher) ||
      nw_control_put_u32(&b, NW_CONTROL_ATTR_GROUP_CIPHER, S.group_cipher) ||
      nw_control_put_u32(&b, NW_CONTROL_ATTR_AKM, S.akm) ||
      nw_control_put_u32(&b, NW_CONTROL_ATTR_MFP, 0u)) {
    send_report_result(NW_CONTROL_NO_MEMORY, 0);
    reset_connection();
    return;
  }
  if (S.req_secure && nw_control_put(&b, NW_CONTROL_ATTR_IE, S.rsn_ie, sizeof S.rsn_ie)) {
    send_report_result(NW_CONTROL_NO_MEMORY, 0);
    reset_connection();
    return;
  }
  S.state = SUP_ASSOC;
  S.state_since_ms = lx_now_ms();
  int rc = send_builder(&b);
  lx_log(6, "dby-sup: assoc -> %02x:%02x:%02x:%02x:%02x:%02x freq=%u rc=%d",
         S.bssid[0], S.bssid[1], S.bssid[2], S.bssid[3], S.bssid[4], S.bssid[5], S.freq, rc);
}

static void make_snonce(void) {
  uint8_t seed[64];
  uint8_t h1[20], h2[20];
  uint64_t tns = lx_now_ns();
  uint64_t tms = lx_now_ms();
  S.nonce_counter++;
  memset(seed, 0, sizeof seed);
  memcpy(seed + 0, &tns, 8);
  memcpy(seed + 8, &tms, 8);
  memcpy(seed + 16, S.mac, 6);
  memcpy(seed + 22, S.bssid, 6);
  memcpy(seed + 28, &S.nonce_counter, 4);
  memcpy(seed + 32, S.anonce, 32);
  nw_sha1(seed, sizeof seed, h1);
  seed[0] ^= 0x5au;
  seed[31] ^= 0xa5u;
  nw_sha1(seed, sizeof seed, h2);
  memcpy(S.snonce, h1, 20);
  memcpy(S.snonce + 20, h2, 12);
  nw_control_clear(seed, sizeof seed);
  nw_control_clear(h1, sizeof h1);
  nw_control_clear(h2, sizeof h2);
}

static void derive_ptk(void) {
  uint8_t data[76];
  if (memcmp(S.mac, S.bssid, 6) < 0) {
    memcpy(data + 0, S.mac, 6);
    memcpy(data + 6, S.bssid, 6);
  } else {
    memcpy(data + 0, S.bssid, 6);
    memcpy(data + 6, S.mac, 6);
  }
  if (memcmp(S.snonce, S.anonce, 32) < 0) {
    memcpy(data + 12, S.snonce, 32);
    memcpy(data + 44, S.anonce, 32);
  } else {
    memcpy(data + 12, S.anonce, 32);
    memcpy(data + 44, S.snonce, 32);
  }
  nw_prf(S.pmk, 32, "Pairwise key expansion", data, sizeof data, S.ptk, 384u);
  nw_control_clear(data, sizeof data);
  S.ptk_ready = true;
}

static void sign_eapol(struct eapol_key_hdr *k, size_t total) {
  uint8_t digest[20];
  memset(k->mic, 0, 16);
  nw_hmac_sha1(S.ptk, 16, (const uint8_t *)k, total, digest);
  memcpy(k->mic, digest, 16);
  nw_control_clear(digest, sizeof digest);
}

static uint32_t send_tx_eapol(const void *eapol, size_t len, uint32_t no_encrypt) {
  uint8_t buf[384];
  struct nw_control_builder b;
  uint32_t seq = ++S.seq;
  if (nw_control_begin(&b, buf, sizeof buf, NW_CONTROL_REQUEST, NW_CONTROL_TX_EAPOL,
                       seq, S.session, S.gen, 0) ||
      nw_control_put(&b, NW_CONTROL_ATTR_BSSID, S.bssid, 6) ||
      nw_control_put_u32(&b, NW_CONTROL_ATTR_ETHERTYPE, DBY_ETH_P_PAE) ||
      nw_control_put_u32(&b, NW_CONTROL_ATTR_NO_ENCRYPT, no_encrypt) ||
      nw_control_put(&b, NW_CONTROL_ATTR_EAPOL, eapol, len)) {
    nw_control_clear(buf, sizeof buf);
    return 0;
  }
  int rc = send_builder(&b);
  nw_control_clear(buf, sizeof buf);
  return rc == NW_CONTROL_OK ? seq : 0;
}

static void send_set_key(bool pairwise, uint32_t idx, uint32_t flags, uint32_t cipher,
                         const uint8_t *key, size_t key_len, const uint8_t *seq_bytes, size_t seq_len) {
  uint8_t buf[256];
  struct nw_control_builder b;
  if (nw_control_begin(&b, buf, sizeof buf, NW_CONTROL_REQUEST, NW_CONTROL_SET_KEY,
                       ++S.seq, S.session, S.gen, 0) ||
      nw_control_put_u32(&b, NW_CONTROL_ATTR_KEY_INDEX, idx) ||
      nw_control_put_u32(&b, NW_CONTROL_ATTR_KEY_FLAGS, flags) ||
      nw_control_put_u32(&b, NW_CONTROL_ATTR_CIPHER, cipher) ||
      nw_control_put(&b, NW_CONTROL_ATTR_KEY, key, key_len)) {
    nw_control_clear(buf, sizeof buf);
    return;
  }
  if (pairwise && nw_control_put(&b, NW_CONTROL_ATTR_BSSID, S.bssid, 6)) {
    nw_control_clear(buf, sizeof buf);
    return;
  }
  if (seq_bytes && seq_len > 0 && nw_control_put(&b, NW_CONTROL_ATTR_KEY_SEQUENCE, seq_bytes, seq_len)) {
    nw_control_clear(buf, sizeof buf);
    return;
  }
  send_builder(&b);
  nw_control_clear(buf, sizeof buf);
}

static void finish_4way_keys(void) {
  /* Install PTK (CCMP 16 B) */
  send_set_key(true, 0u, NW_CONTROL_KEY_PAIRWISE, S.pairwise_cipher, S.ptk + 32, 16u, NULL, 0);
  /* Install GTK if received in M3 */
  if (S.have_gtk && (S.gtk_len == 16u || S.gtk_len == 32u)) {
    send_set_key(false, S.gtk_idx, NW_CONTROL_KEY_DEFAULT_TX, S.group_cipher,
                 S.gtk, S.gtk_len, S.gtk_seq, sizeof S.gtk_seq);
  }
  send_set_port(1u);
  send_set_operstate(1u);
  S.state = SUP_CONNECTED;
  S.state_since_ms = lx_now_ms();
  lx_log(6, "dby-sup: PTK+GTK installed (gtk_idx=%u gtk_len=%u), port authorized",
         (unsigned)S.gtk_idx, (unsigned)S.gtk_len);
}

static void handle_rx_eapol(const uint8_t *p, size_t len) {
  if (len < sizeof(struct eapol_key_hdr)) return;
  const struct eapol_key_hdr *k = (const struct eapol_key_hdr *)p;
  if (k->type != 3u || (k->desc != 2u && k->desc != 254u)) return;
  unsigned info = ((unsigned)k->info[0] << 8) | k->info[1];
  unsigned dlen = ((unsigned)k->datalen[0] << 8) | k->datalen[1];
  size_t total = sizeof(struct eapol_key_hdr) + dlen;
  if (total > len || total > 512u) return;

  unsigned desc_ver = info & 7u;
  if (desc_ver != 2u) {
    lx_log(4, "dby-sup: unsupported EAPOL key descriptor version %u", desc_ver);
    return;
  }
  bool pairwise = (info & 0x0008u) != 0;
  bool ack = (info & 0x0080u) != 0;
  bool mic = (info & 0x0100u) != 0;
  bool encrypted = (info & 0x1000u) != 0;

  /* Message 1: Pairwise + Ack + !MIC */
  if (pairwise && ack && !mic) {
    if (S.state != SUP_4WAY_M1 && S.state != SUP_4WAY_M3) return;
    memcpy(S.anonce, k->nonce, 32);
    make_snonce();
    derive_ptk();
    S.replay = read_be64(k->replay);
    S.have_replay = true;

    uint8_t out[sizeof(struct eapol_key_hdr) + sizeof S.rsn_ie];
    memset(out, 0, sizeof out);
    struct eapol_key_hdr *m2 = (struct eapol_key_hdr *)out;
    unsigned body = (unsigned)(sizeof out - 4u);
    m2->ver = 2; m2->type = 3;
    m2->len[0] = (uint8_t)(body >> 8); m2->len[1] = (uint8_t)(body & 0xffu);
    m2->desc = 2;
    m2->info[0] = 0x01; m2->info[1] = 0x0a;
    memcpy(m2->replay, k->replay, 8);
    memcpy(m2->nonce, S.snonce, 32);
    m2->datalen[0] = 0; m2->datalen[1] = (uint8_t)sizeof S.rsn_ie;
    memcpy(m2->data, S.rsn_ie, sizeof S.rsn_ie);
    sign_eapol(m2, sizeof out);
    send_tx_eapol(out, sizeof out, 1u);
    nw_control_clear(out, sizeof out);
    S.state = SUP_4WAY_M3;
    S.state_since_ms = lx_now_ms();
    lx_log(6, "dby-sup: EAPOL M1 -> M2 sent");
    return;
  }

  if (!S.ptk_ready || !mic) return;

  /* Verify MIC with KCK = ptk[0..15] */
  uint8_t copy[512];
  memcpy(copy, p, total);
  struct eapol_key_hdr *c = (struct eapol_key_hdr *)copy;
  memset(c->mic, 0, 16);
  uint8_t digest[20];
  nw_hmac_sha1(S.ptk, 16, copy, total, digest);
  bool mic_ok = (memcmp(digest, k->mic, 16) == 0);
  nw_control_clear(copy, total);
  nw_control_clear(digest, sizeof digest);

  if (!mic_ok) {
    lx_log(4, "dby-sup: EAPOL MIC check failed");
    if (pairwise && (S.state == SUP_4WAY_M3 || S.state == SUP_4WAY_M1)) {
      send_deauth(S.bssid, DBY_REASON_PREV_AUTH);
      send_report_result(NW_CONTROL_AUTH_FAILED, 0);
      reset_connection();
    }
    return;
  }

  uint64_t rc = read_be64(k->replay);
  if (S.have_replay && rc <= S.replay && !(pairwise && S.state == SUP_4WAY_M3)) {
    return;
  }
  S.replay = rc;
  S.have_replay = true;

  /* Unwrap Key Data if Encrypted bit is set */
  const uint8_t *kd = k->data;
  size_t kd_len = dlen;
  uint8_t plain[400];
  if (encrypted) {
    if (dlen < 24u || dlen > sizeof plain + 8u || (dlen % 8u) != 0) return;
    if (nw_aes_unwrap(S.ptk + 16, k->data, dlen, plain) != 0) {
      lx_log(4, "dby-sup: EAPOL key data unwrap failed");
      nw_control_clear(plain, sizeof plain);
      return;
    }
    kd = plain;
    kd_len = dlen - 8u;
  }

  /* Extract GTK KDE (0xdd, len>=6, 00:0f:ac, type=1) */
  const uint8_t *gtk = NULL;
  size_t gtk_len = 0;
  uint8_t gtk_idx = 0;
  for (size_t i = 0; i + 2 <= kd_len;) {
    uint8_t t = kd[i], l = kd[i + 1];
    if (t == 0xdd && l == 0) break;
    if (i + 2u + l > kd_len) break;
    if (t == 0xdd && l >= 6u && memcmp(kd + i + 2, kOuiRsn, 3) == 0 && kd[i + 5] == 1u) {
      gtk_idx = (uint8_t)(kd[i + 6] & 3u);
      gtk = kd + i + 8;
      gtk_len = l - 6u;
    }
    i += 2u + l;
  }

  /* Message 3: Pairwise + Ack + MIC */
  if (pairwise && ack) {
    if (S.state != SUP_4WAY_M3 && S.state != SUP_4WAY_M4_ACK && S.state != SUP_CONNECTED) {
      if (encrypted) nw_control_clear(plain, sizeof plain);
      return;
    }
    if (memcmp(k->nonce, S.anonce, 32) != 0) {
      lx_log(4, "dby-sup: EAPOL M3 ANonce mismatch");
      if (encrypted) nw_control_clear(plain, sizeof plain);
      return;
    }

    uint8_t out[sizeof(struct eapol_key_hdr)];
    memset(out, 0, sizeof out);
    struct eapol_key_hdr *m4 = (struct eapol_key_hdr *)out;
    unsigned body = (unsigned)(sizeof out - 4u);
    m4->ver = 2; m4->type = 3;
    m4->len[0] = (uint8_t)(body >> 8); m4->len[1] = (uint8_t)(body & 0xffu);
    m4->desc = 2;
    m4->info[0] = 0x03; m4->info[1] = 0x0a;
    memcpy(m4->replay, k->replay, 8);
    sign_eapol(m4, sizeof out);

    uint32_t expected_gtk = (S.group_cipher == DBY_CIPHER_TKIP) ? 32u : 16u;
    bool already_waiting = (S.state == SUP_4WAY_M4_ACK || S.state == SUP_CONNECTED);
    uint32_t no_enc = (S.state == SUP_CONNECTED) ? 0u : 1u;
    uint32_t tx_seq = send_tx_eapol(out, sizeof out, no_enc);
    nw_control_clear(out, sizeof out);

    if (!already_waiting) {
      if (gtk && gtk_len >= expected_gtk && expected_gtk <= sizeof S.gtk) {
        memcpy(S.gtk, gtk, expected_gtk);
        memcpy(S.gtk_seq, k->rsc, 6);
        S.gtk_len = (uint8_t)expected_gtk;
        S.gtk_idx = gtk_idx;
        S.have_gtk = true;
      } else {
        S.have_gtk = false;
      }
      S.m4_sent_ms = lx_now_ms();
      S.m4_tx_seq = tx_seq;
      S.m4_have_cookie = false;
      S.m4_acked = false;
      S.state = SUP_4WAY_M4_ACK;
      S.state_since_ms = S.m4_sent_ms;
    }
    lx_log(6, "dby-sup: EAPOL M3 -> M4 sent%s", already_waiting ? " (retry)" : "");
    if (encrypted) nw_control_clear(plain, sizeof plain);
    return;
  }

  /* Group Key Update: !Pairwise + Ack + MIC */
  if (!pairwise && ack && S.state == SUP_CONNECTED) {
    uint32_t expected_gtk = (S.group_cipher == DBY_CIPHER_TKIP) ? 32u : 16u;
    if (gtk && gtk_len >= expected_gtk && expected_gtk <= sizeof S.gtk) {
      send_set_key(false, gtk_idx, NW_CONTROL_KEY_DEFAULT_TX, S.group_cipher,
                   gtk, expected_gtk, k->rsc, 6u);
    }
    uint8_t out[sizeof(struct eapol_key_hdr)];
    memset(out, 0, sizeof out);
    struct eapol_key_hdr *gm2 = (struct eapol_key_hdr *)out;
    unsigned body = (unsigned)(sizeof out - 4u);
    gm2->ver = 2; gm2->type = 3;
    gm2->len[0] = (uint8_t)(body >> 8); gm2->len[1] = (uint8_t)(body & 0xffu);
    gm2->desc = 2;
    gm2->info[0] = 0x03; gm2->info[1] = 0x02;
    memcpy(gm2->replay, k->replay, 8);
    sign_eapol(gm2, sizeof out);
    send_tx_eapol(out, sizeof out, 0u);
    nw_control_clear(out, sizeof out);
    lx_log(6, "dby-sup: GTK rekey applied idx=%u", (unsigned)gtk_idx);
  }

  if (encrypted) nw_control_clear(plain, sizeof plain);
}

static void handle_reply(const struct nw_control_view *view) {
  uint32_t op = view->header.operation;
  int status = view->header.status;
  if (view->header.generation > S.gen) S.gen = view->header.generation;

  if (op == NW_CONTROL_INFO && status == NW_CONTROL_OK) {
    size_t mlen = 0;
    const uint8_t *mac = (const uint8_t *)nw_control_get(view, NW_CONTROL_ATTR_MAC, &mlen);
    if (mac && mlen == 6u) memcpy(S.mac, mac, 6);
    uint32_t oper = 1;
    if (nw_control_get_u32(view, NW_CONTROL_ATTR_OPERSTATE, &oper) == 0) S.radio_on = (oper != 0);
    else S.radio_on = true;
    S.info_ready = true;
    lx_log(6, "dby-sup: INFO ready gen=%llu mac=%02x:%02x:%02x:%02x:%02x:%02x radio=%u",
           (unsigned long long)S.gen,
           S.mac[0], S.mac[1], S.mac[2], S.mac[3], S.mac[4], S.mac[5], S.radio_on ? 1u : 0u);
    if (!S.initial_scan_sent && S.radio_on) {
      S.initial_scan_sent = true;
      send_scan(NULL, 0, 0);
    }
    return;
  }

  if (op == NW_CONTROL_SCAN && status != NW_CONTROL_OK) {
    lx_log(4, "dby-sup: scan rejected status=%d", status);
    if (S.state == SUP_WAIT_SCAN_FOR_JOIN) {
      send_report_result(status, 0);
      reset_connection();
    } else {
      send_report_result(status, NW_CONTROL_SCAN_REQUEST);
    }
    return;
  }

  if (op == NW_CONTROL_AUTHENTICATE && status != NW_CONTROL_OK && S.state == SUP_AUTH) {
    lx_log(4, "dby-sup: auth cmd failed status=%d retried=%u", status, S.scan_retried ? 1u : 0u);
    if (status == NW_CONTROL_NOT_FOUND && !S.scan_retried) {
      /* BSS may have aged out across dev_close/dev_open: run one directed scan and retry. */
      S.scan_retried = true;
      S.state = SUP_WAIT_SCAN_FOR_JOIN;
      S.state_since_ms = lx_now_ms();
      send_scan(S.req_ssid, S.req_ssid_len, S.req_freq);
      return;
    }
    send_report_result(status, 0);
    reset_connection();
    return;
  }

  if (op == NW_CONTROL_ASSOCIATE && status != NW_CONTROL_OK && S.state == SUP_ASSOC) {
    lx_log(4, "dby-sup: assoc cmd failed status=%d", status);
    send_report_result(status, 0);
    reset_connection();
    return;
  }

  if (op == NW_CONTROL_TX_EAPOL && S.state == SUP_4WAY_M4_ACK &&
      view->header.sequence == S.m4_tx_seq) {
    uint64_t cookie = 0;
    if (status == NW_CONTROL_OK && nw_control_get_u64(view, NW_CONTROL_ATTR_COOKIE, &cookie) == 0) {
      S.m4_cookie = cookie;
      S.m4_have_cookie = true;
    } else if (status != NW_CONTROL_OK) {
      lx_log(4, "dby-sup: M4 tx failed status=%d", status);
    }
    return;
  }

  if (status != NW_CONTROL_OK &&
      (op == NW_CONTROL_SET_KEY || op == NW_CONTROL_SET_PORT || op == NW_CONTROL_DEAUTHENTICATE)) {
    lx_log(4, "dby-sup: op=0x%x reply status=%d", op, status);
  }
}

static void handle_event(const struct nw_control_view *view) {
  uint32_t op = view->header.operation;
  if (view->header.generation > S.gen) S.gen = view->header.generation;

  switch (op) {
  case NW_CONTROL_SCAN_REQUEST: {
    if (!S.radio_on) {
      send_report_result(NW_CONTROL_NOT_READY, NW_CONTROL_SCAN_REQUEST);
      return;
    }
    size_t slen = 0;
    const uint8_t *ssid = (const uint8_t *)nw_control_get(view, NW_CONTROL_ATTR_SSID, &slen);
    if (S.state != SUP_IDLE && S.state != SUP_CONNECTED) {
      /* Do not interrupt an active auth/assoc/handshake with a UI scan. */
      send_report_result(NW_CONTROL_BUSY, NW_CONTROL_SCAN_REQUEST);
      return;
    }
    send_scan(ssid, slen, 0);
    return;
  }

  case NW_CONTROL_SCAN_DONE: {
    lx_log(6, "dby-sup: scan done bss=%d state=%d", nw_wifi_bss_count(), (int)S.state);
    if (S.state == SUP_WAIT_SCAN_FOR_JOIN) {
      struct nw_bss_info bss;
      if (find_matching_bss(&bss)) {
        start_authenticate(&bss);
      } else if (S.req_freq != 0) {
        /* Targeted single-channel scan missed; fall back to full-band directed scan once. */
        S.req_freq = 0;
        S.state_since_ms = lx_now_ms();
        send_scan(S.req_ssid, S.req_ssid_len, 0);
      } else {
        lx_log(4, "dby-sup: target SSID not found after scan");
        send_report_result(NW_CONTROL_NOT_FOUND, 0);
        reset_connection();
      }
    }
    return;
  }

  case NW_CONTROL_JOIN_REQUEST: {
    reset_connection();
    size_t slen = 0, plen = 0, blen = 0;
    const uint8_t *ssid = (const uint8_t *)nw_control_get(view, NW_CONTROL_ATTR_SSID, &slen);
    const uint8_t *pass = (const uint8_t *)nw_control_get(view, NW_CONTROL_ATTR_PASSWORD, &plen);
    const uint8_t *bssid = (const uint8_t *)nw_control_get(view, NW_CONTROL_ATTR_BSSID, &blen);
    uint32_t freq = 0;
    nw_control_get_u32(view, NW_CONTROL_ATTR_FREQUENCY, &freq);

    if (!ssid || slen == 0 || slen > 32 || plen > 64) {
      send_report_result(NW_CONTROL_INVALID, 0);
      return;
    }
    memcpy(S.req_ssid, ssid, slen);
    S.req_ssid_len = (uint8_t)slen;
    if (bssid && blen == 6u) {
      memcpy(S.req_bssid, bssid, 6);
      S.req_has_bssid = true;
    }
    S.req_freq = freq;
    if (pass && plen > 0) {
      memcpy(S.req_pass, pass, plen);
      S.req_pass[plen] = 0;
      S.req_pass_len = (uint8_t)plen;
      S.req_secure = true;
    }
    lx_log(6, "dby-sup: JOIN req gen=%llu ssid_len=%u secure=%u freq=%u",
           (unsigned long long)S.gen, (unsigned)S.req_ssid_len,
           S.req_secure ? 1u : 0u, S.req_freq);

    struct nw_bss_info bss;
    if (find_matching_bss(&bss)) {
      start_authenticate(&bss);
    } else {
      S.scan_retried = true;
      S.state = SUP_WAIT_SCAN_FOR_JOIN;
      S.state_since_ms = lx_now_ms();
      send_scan(S.req_ssid, S.req_ssid_len, S.req_freq);
    }
    return;
  }

  case NW_CONTROL_AUTH_FRAME: {
    if (S.state != SUP_AUTH) return;
    size_t flen = 0;
    const uint8_t *frame = (const uint8_t *)nw_control_get(view, NW_CONTROL_ATTR_FRAME, &flen);
    if (!frame || flen < 30u) return;
    uint16_t status_code = read_le16(frame + 28);
    if (status_code != 0) {
      lx_log(4, "dby-sup: auth refused status=%u", (unsigned)status_code);
      send_report_result(NW_CONTROL_AUTH_FAILED, 0);
      reset_connection();
      return;
    }
    lx_log(6, "dby-sup: auth ok -> associating");
    start_associate();
    return;
  }

  case NW_CONTROL_ASSOC_RESULT: {
    if (S.state != SUP_ASSOC) return;
    uint32_t status_code = 1;
    nw_control_get_u32(view, NW_CONTROL_ATTR_STATUS_CODE, &status_code);
    if (status_code != 0) {
      lx_log(4, "dby-sup: assoc refused status=%u", status_code);
      reset_connection();
      return;
    }
    if (!S.req_secure) {
      lx_log(6, "dby-sup: open assoc ok -> port authorized");
      send_set_port(1u);
      send_set_operstate(1u);
      S.state = SUP_CONNECTED;
      S.state_since_ms = lx_now_ms();
    } else {
      lx_log(6, "dby-sup: wpa2 assoc ok -> waiting for EAPOL M1");
      S.state = SUP_4WAY_M1;
      S.state_since_ms = lx_now_ms();
    }
    return;
  }

  case NW_CONTROL_RX_EAPOL: {
    size_t elen = 0;
    const uint8_t *eapol = (const uint8_t *)nw_control_get(view, NW_CONTROL_ATTR_EAPOL, &elen);
    if (eapol && elen > 0) handle_rx_eapol(eapol, elen);
    return;
  }

  case NW_CONTROL_EAPOL_STATUS: {
    if (S.state != SUP_4WAY_M4_ACK) return;
    uint64_t cookie = 0;
    uint32_t acked = 0;
    nw_control_get_u64(view, NW_CONTROL_ATTR_COOKIE, &cookie);
    nw_control_get_u32(view, NW_CONTROL_ATTR_ACKED, &acked);
    if (!S.m4_have_cookie || cookie == S.m4_cookie) {
      lx_log(6, "dby-sup: M4 tx status acked=%u", acked);
      S.m4_acked = true;
      finish_4way_keys();
    }
    return;
  }

  case NW_CONTROL_AUTH_TIMEOUT:
  case NW_CONTROL_ASSOC_TIMEOUT: {
    if (S.state == SUP_AUTH || S.state == SUP_ASSOC) {
      lx_log(4, "dby-sup: %s timeout", op == NW_CONTROL_AUTH_TIMEOUT ? "auth" : "assoc");
      send_report_result(NW_CONTROL_TIMED_OUT, 0);
      reset_connection();
    }
    return;
  }

  case NW_CONTROL_DISCONNECTED: {
    uint32_t reason = 0;
    nw_control_get_u32(view, NW_CONTROL_ATTR_REASON, &reason);
    lx_log(6, "dby-sup: disconnected event reason=%u state=%d", reason, (int)S.state);
    reset_connection();
    return;
  }

  case NW_CONTROL_DISCONNECT_REQUEST: {
    lx_log(6, "dby-sup: DISCONNECT req gen=%llu", (unsigned long long)S.gen);
    if (S.state >= SUP_AUTH) {
      send_set_port(0u);
      send_set_operstate(0u);
      send_deauth(S.bssid, DBY_REASON_LEAVING);
    }
    reset_connection();
    return;
  }

  case NW_CONTROL_POWER_REQUEST: {
    uint32_t enabled = 0;
    nw_control_get_u32(view, NW_CONTROL_ATTR_OPERSTATE, &enabled);
    S.radio_on = (enabled != 0);
    lx_log(6, "dby-sup: POWER req gen=%llu enabled=%u", (unsigned long long)S.gen, enabled);
    reset_connection();
    return;
  }

  default:
    return;
  }
}

void dby_supplicant_start(void) {
  if (S.started) return;
  memset(&S, 0, sizeof S);
  S.radio_on = true;
  int rc = nw_wifi_control_attach(&S.session);
  lx_log(6, "dby-sup: attach rc=%d session=%llu", rc, (unsigned long long)S.session);
  if (rc != NW_CONTROL_OK) return;
  S.started = true;

  uint8_t buf[96];
  struct nw_control_builder b;
  if (nw_control_begin(&b, buf, sizeof buf, NW_CONTROL_REQUEST, NW_CONTROL_INFO,
                       ++S.seq, S.session, 0, 0) == 0) {
    int rrc = send_builder(&b);
    lx_log(6, "dby-sup: INFO sent rc=%d", rrc);
  }
}

int dby_supplicant_on_rx(uint64_t session, const void *bytes, size_t len) {
  if (!S.started || session != S.session || !bytes || len < NW_CONTROL_HEADER_SIZE) {
    return NW_CONTROL_SEND_OK;
  }
  struct nw_control_view view;
  if (nw_control_decode(bytes, len, &view) != 0) return NW_CONTROL_SEND_OK;
  if (view.header.kind == NW_CONTROL_REPLY) {
    handle_reply(&view);
  } else if (view.header.kind == NW_CONTROL_EVENT) {
    handle_event(&view);
  }
  return NW_CONTROL_SEND_OK;
}

void dby_supplicant_poll(void) {
  if (!S.started || S.state == SUP_IDLE || S.state == SUP_CONNECTED) return;
  uint64_t now = lx_now_ms();
  if (S.state == SUP_4WAY_M4_ACK && now - S.m4_sent_ms >= DBY_M4_INSTALL_MS) {
    lx_log(6, "dby-sup: M4 status timer expired -> installing keys");
    finish_4way_keys();
    return;
  }
  if (S.state_since_ms && now - S.state_since_ms >= DBY_JOIN_TIMEOUT_MS) {
    lx_log(4, "dby-sup: state=%d timed out after %llu ms",
           (int)S.state, (unsigned long long)(now - S.state_since_ms));
    if (S.state >= SUP_AUTH) {
      send_deauth(S.bssid, S.state >= SUP_4WAY_M1 ? DBY_REASON_4WAY_TO : DBY_REASON_LEAVING);
    }
    send_report_result(NW_CONTROL_TIMED_OUT, 0);
    reset_connection();
  }
}
