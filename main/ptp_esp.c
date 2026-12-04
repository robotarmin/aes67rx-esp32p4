/*
 * A kód mesterséges intelligencia segítségével készült. Ezt az egyetemi szabályzatnak megfelelően itt jelölöm. [AI1]
 * PTP timeReceiver ESP32-P4-re (IEEE 1588-2008, AES67 4. es A melleklet) es a media ora (5.).
 *
 *   - UDP/IPv4 (1588 D. melleklet), csak timeReceiver (clockClass 255), egy- es ketlepeses Sync.
 *   - Kesleltetesmeres: delay request-response (E2E, alapeset) vagy peer-to-peer (P2P,
 *     menuconfig; egy linken csak az egyik lehet, A.2.3). P2P-ben a szomszed Pdelay_Req-jere
 *     ketlepesesen valaszolunk (Pdelay_Resp + Pdelay_Resp_Follow_Up).
 *   - Idobelyegek: az EMAC IEEE 1588 oraja (PHC). Vetel: minden keret hardveres idobelyeget
 *     kap (net.c, ts4all), a 319-es portra erkezoket a ptp_rx_frame() jegyzi fel. Adas: az
 *     esemenyuzeneteket nyers Ethernet-keretkent kuldjuk (esp_eth_transmit_ctrl_vargs), igy a
 *     meghajto visszaadja az adasi idobelyeget. DSCP EF (46) (6.2, 1. tablazat), TTL 1.
 *   - timeTransmitter-valasztas (BTCA, 1588 9.3): idegen timeTransmitter akkor jelolt, ha
 *     4 Announce-intervallumon belul legalabb 2 Announce-a jott (9.3.2.4.5); adathalmaz-
 *     osszehasonlitas a 9.3.4 szerint (azonos grandmasternel stepsRemoved es topologia);
 *     timeReceiver-only orakent (9.3.3) a legjobb jeloltet koveti; announceReceiptTimeout
 *     (2-10) utan LISTENING.
 *   - Management uzenetek (15. fejezet, A.2.3): ptp_mgmt.c.
 *   - Szervo: az elso ket mintabol frekvenciabecsles es (20 us felett) leptetes, utana PI
 *     kritikus csillapitassal (idoallando 1 s -> 4 s), kiugro ertekek szurese, 1 ms felett
 *     ujraleptetes. Az utkesleltetest 9 elemu mozgo median simitja.
 *   - A media ora maga a PHC (a grandmaster idoskalaja: TAI).
 */
#include "aes67.h"
#include "net.h"
#include "ptp_priv.h"

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <sys/select.h>
#include <sys/socket.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_random.h"
#include "esp_pthread.h"

#define NTS            32               /* vett esemenyuzenetek idobelyegei */
#define STEP_FIRST_NS  20000
#define STEP_NS        1000000
#define OUTLIER_NS     100000.0
#define TAU_FAST       1.0
#define TAU_SLOW       4.0
#define TAU_RAMP       30.0
#define MAX_PPB        500000.0
#define DSCP_EF        (46 << 2)
#define FM_THRESHOLD   2                /* 1588 9.3.2.4.5 */
#define FM_WINDOW      4

#ifndef CONFIG_AES67_PTP_LOG_PDELAY
#define CONFIG_AES67_PTP_LOG_PDELAY 0
#endif

typedef struct {
    uint8_t  type, dom, flags;
    int64_t  corr;                      /* ns */
    uint8_t  port[10];
    uint16_t seq;
    int8_t   logint;
} hdr_t;

ptp_state_t ptp;
int g_fd_gen = -1;

/* a kozos API allapota (mas szalak olvassak) */
static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_t g_thread;
static volatile int g_run;
static int     g_have_thread, g_fd_ev = -1;
static int     g_verbose, g_ok;
static long    g_lock_ns, g_offset;
static int64_t g_updated;
static char    g_gmid[24];
static volatile int32_t g_ppb;           /* a PHC-ra utoljara adott korrekcio */

/* a bemeneti hook altal feljegyzett hardveres idobelyegek */
static struct { uint8_t type, dom; uint16_t seq; int64_t ns; } g_ts[NTS];
static unsigned g_ts_w;
static portMUX_TYPE g_ts_mux = portMUX_INITIALIZER_UNLOCKED;

int thread_start(pthread_t *t, void *(*fn)(void *), void *arg, int prio)
{
    /* a Linuxos SCHED_FIFO prioritasok FreeRTOS-megfeleloi: hang (70) az 1. magon a
     * legmagasabb, RTP vetel (60) a 0. magon az lwIP mellett, a tobbi alacsony */
    esp_pthread_cfg_t c = esp_pthread_get_default_config();
    c.stack_size = 8192;
    c.prio = prio >= 70 ? configMAX_PRIORITIES - 3 : prio >= 60 ? 17 : 6;
    c.pin_to_core = prio >= 70 ? 1 : prio >= 60 ? 0 : tskNO_AFFINITY;
    c.thread_name = prio >= 70 ? "aes67_audio" : prio >= 60 ? "aes67_rx" : "aes67";
    c.inherit_cfg = false;
    esp_pthread_set_cfg(&c);
    int rc = pthread_create(t, NULL, fn, arg);
    c = esp_pthread_get_default_config();
    esp_pthread_set_cfg(&c);
    return rc;
}

/* ---- PHC ---- */

static int phc_get(int64_t *ns)
{
    eth_mac_time_t a, b;
    esp_eth_mac_t *m = net_mac();
    for (int i = 0; m && i < 4; i++) {         /* a masodperc- es nanoszekundum-regiszter */
        if (esp_eth_mac_get_ptp_time(m, &a) != ESP_OK || esp_eth_mac_get_ptp_time(m, &b) != ESP_OK)
            return -1;                         /* nem egyszerre olvashato: konzisztens par kell */
        if (a.seconds == b.seconds && b.nanoseconds >= a.nanoseconds) {
            *ns = (int64_t)b.seconds * 1000000000 + b.nanoseconds;
            return 0;
        }
    }
    return -1;
}

static void phc_freq(double ppb)
{
    ppb = fmax(-MAX_PPB, fmin(MAX_PPB, ppb));
    for (int i = 0; i < 3; i++) {             /* az elozo addend-frissites meg folyamatban lehet */
        if (esp_eth_mac_adj_ptp_time(net_mac(), (int32_t)lrint(ppb)) == ESP_OK) {
            g_ppb = (int32_t)lrint(ppb);
            return;
        }
        vTaskDelay(1);
    }
}

static void phc_step(int64_t off)
{
    int64_t now;
    if (phc_get(&now)) return;
    now -= off;
    eth_mac_time_t t = { .seconds = (uint32_t)(now / 1000000000), .nanoseconds = (uint32_t)(now % 1000000000) };
    esp_eth_mac_set_ptp_time(net_mac(), &t);
    ptp.step_guard = now;                      /* ennel korabbi idobelyeg a leptetes elotti */
    ptp.sync_wait = ptp.dreq_pending = ptp.have_sync = 0;
    ptp.pd_state = 0;
    ptp.last_t2 = 0;
    if (llabs(off) >= 1000000000) printf("PTP: ora leptetve %+.3f s-mal\n", -off * 1e-9);
    else printf("PTP: ora leptetve %+lld ns-mal\n", (long long)-off);
}

static uint64_t samples(int64_t ns, uint32_t rate)
{
    return (uint64_t)(ns / 1000000000) * rate + (uint64_t)(ns % 1000000000) * rate / 1000000000u;
}

int64_t ptp_now_ns(void)
{
    int64_t ns;
    return phc_get(&ns) == 0 ? ns : -1;
}

int32_t ptp_freq_ppb(void) { return g_ppb; }

uint64_t media_now(uint32_t rate)
{
    int64_t ns;
    return phc_get(&ns) == 0 ? samples(ns, rate) : raw_now(rate);
}

uint64_t raw_now(uint32_t rate)
{
    return samples(esp_timer_get_time() * 1000, rate);
}

/* ---- allapot a tobbi modulnak ---- */

static void set_state(long off, int ok)
{
    pthread_mutex_lock(&g_lock);
    g_offset = off;
    g_ok = ok;
    g_updated = esp_timer_get_time();
    pthread_mutex_unlock(&g_lock);
}

static void set_gmid(const uint8_t *gm)
{
    pthread_mutex_lock(&g_lock);
    if (gm)
        snprintf(g_gmid, sizeof(g_gmid), "%02X-%02X-%02X-%02X-%02X-%02X-%02X-%02X",
                 gm[0], gm[1], gm[2], gm[3], gm[4], gm[5], gm[6], gm[7]);
    else
        g_gmid[0] = 0;
    pthread_mutex_unlock(&g_lock);
}

int ptp_locked(void)
{
    pthread_mutex_lock(&g_lock);
    int ok = g_ok && esp_timer_get_time() - g_updated < 4000000 && labs(g_offset) < g_lock_ns;
    pthread_mutex_unlock(&g_lock);
    return ok;
}

long ptp_offset(void)
{
    pthread_mutex_lock(&g_lock);
    long v = g_offset;
    pthread_mutex_unlock(&g_lock);
    return v;
}

int ptp_gmid(char *out, size_t n)
{
    pthread_mutex_lock(&g_lock);
    int rc = g_gmid[0] && n > strlen(g_gmid) ? 0 : -1;
    if (!rc) strcpy(out, g_gmid);
    pthread_mutex_unlock(&g_lock);
    return rc;
}

int ptp_port_state(void)
{
    if (ptp.disabled) return PS_DISABLED;
    if (!ptp.have_master) return PS_LISTENING;
    return ptp.state == 2 ? PS_SLAVE : PS_UNCALIBRATED;
}

/* ---- vett keretek: hardveres idobelyeg a 319-es (esemeny) portra erkezo uzenetekhez ---- */

void ptp_rx_frame(const uint8_t *f, uint32_t len, const eth_mac_time_t *ts)
{
    if (!ts || (!ts->seconds && !ts->nanoseconds) || len < 14 + 20 + 8 + 34) return;
    if (f[12] != 0x08 || f[13] != 0x00) return;                 /* IPv4 (VLAN nelkul) */
    const uint8_t *ip = f + 14;
    const size_t ihl = (size_t)(ip[0] & 0x0F) * 4;
    if ((ip[0] >> 4) != 4 || ip[9] != 17 || (ip[6] & 0x3F) || ip[7]) return;   /* UDP, nem tordelt */
    const uint8_t *udp = ip + ihl, *p = udp + 8;
    if (p + 34 > f + len || (udp[2] << 8 | udp[3]) != EV_PORT) return;
    taskENTER_CRITICAL(&g_ts_mux);
    unsigned i = g_ts_w++ % NTS;
    g_ts[i].type = p[0] & 0x0F;
    g_ts[i].dom = p[4];
    g_ts[i].seq = (uint16_t)(p[30] << 8 | p[31]);
    g_ts[i].ns = (int64_t)ts->seconds * 1000000000 + ts->nanoseconds;
    taskEXIT_CRITICAL(&g_ts_mux);
}

static int rx_ts(uint8_t type, uint16_t seq, int64_t *ns)
{
    int found = 0;
    taskENTER_CRITICAL(&g_ts_mux);
    for (unsigned k = 1; k <= NTS && !found; k++) {
        unsigned i = (g_ts_w - k) % NTS;
        if (g_ts[i].ns && g_ts[i].type == type && g_ts[i].seq == seq && g_ts[i].dom == ptp.domain) {
            *ns = g_ts[i].ns;
            found = 1;
        }
    }
    taskEXIT_CRITICAL(&g_ts_mux);
    return found;
}

/* ---- adas ---- */

static int64_t ts_ns(const uint8_t *p) { return get_be(p, 6) * 1000000000 + get_be(p + 6, 4); }

static int parse_hdr(const uint8_t *b, size_t n, hdr_t *h)
{
    if (n < 34 || (b[1] & 0x0F) != 2 || (size_t)(b[2] << 8 | b[3]) > n) return -1;
    h->type = b[0] & 0x0F;
    h->dom = b[4];
    h->flags = b[6];
    h->corr = get_be(b + 8, 8) / 65536;           /* correctionField: ns * 2^16 */
    memcpy(h->port, b + 20, 10);
    h->seq = (uint16_t)(b[30] << 8 | b[31]);
    h->logint = (int8_t)b[33];
    return 0;
}

static uint16_t ip_sum(const uint8_t *p, size_t n)
{
    uint32_t sum = 0;
    for (size_t i = 0; i < n; i += 2) sum += (uint32_t)(p[i] << 8 | p[i + 1]);
    while (sum >> 16) sum = (sum & 0xFFFF) + (sum >> 16);
    return (uint16_t)~sum;
}

/* PTP uzenet nyers UDP/IPv4 multicast keretkent (TTL 1, DSCP EF). tx != NULL: hardveres
 * adasi idobelyeg (az esemenyuzenetekhez). 0 = elkuldve. */
static int send_raw(uint32_t group, uint16_t port, const uint8_t *msg, size_t len, int64_t *tx)
{
    uint8_t f[14 + 20 + 8 + 64] = { 0x01, 0x00, 0x5E };
    uint8_t *ip = f + 14, *udp = ip + 20;
    const uint32_t src = net_ip(), dst = htonl(group);
    if (!src || len > 64) return -1;
    f[3] = (uint8_t)(group >> 16 & 0x7F);
    f[4] = (uint8_t)(group >> 8);
    f[5] = (uint8_t)group;
    net_hwaddr(f + 6);
    f[12] = 0x08;
    ip[0] = 0x45;
    ip[1] = DSCP_EF;
    put16(ip + 2, (uint32_t)(20 + 8 + len));
    put16(ip + 4, ++ptp.ipid);
    ip[8] = 1;
    ip[9] = 17;
    memcpy(ip + 12, &src, 4);                     /* mar halozati bajtsorrendben */
    memcpy(ip + 16, &dst, 4);
    put16(ip + 10, ip_sum(ip, 20));
    put16(udp, port);
    put16(udp + 2, port);
    put16(udp + 4, (uint32_t)(8 + len));         /* UDP ellenorzo osszeg: 0 (IPv4-en megengedett) */
    memcpy(udp + 8, msg, len);

    eth_mac_time_t ts = { 0 };
    if (esp_eth_transmit_ctrl_vargs(net_eth(), tx ? &ts : NULL, 2, f, (uint32_t)(14 + 20 + 8 + len)) != ESP_OK)
        return -1;
    if (tx) {
        if (!ts.seconds && !ts.nanoseconds) return -1;
        *tx = (int64_t)ts.seconds * 1000000000 + ts.nanoseconds;
    }
    return 0;
}

static void send_delay_req(void)
{
    uint8_t p[44] = { 0 };
    ptp_header(p, DELAY_REQ, sizeof(p), 0, ++ptp.dreq_seq, 1, 0x7F, 0);
    ptp.dreq_pending = send_raw(PTP_GROUP, EV_PORT, p, sizeof(p), &ptp.t3) == 0 && ptp.t3 >= ptp.step_guard;
}

static void send_pdelay_req(void)
{
    uint8_t p[54] = { 0 };
    ptp_header(p, PDELAY_REQ, sizeof(p), 0, ++ptp.pd_seq, 5, 0x7F, 0);
    ptp.pd_state = send_raw(PDELAY_GROUP, EV_PORT, p, sizeof(p), &ptp.pd_t1) == 0 ? 1 : 0;
}

/* 1588 11.4.3: valasz a szomszed Pdelay_Req-jere, ketlepesesen */
static void pdelay_respond(const hdr_t *h, int64_t t2)
{
    uint8_t p[54];
    int64_t t3;
    ptp_header(p, PDELAY_RESP, sizeof(p), 0x02, h->seq, 5, 0x7F, 0);
    put_ts(p + 34, t2);                           /* requestReceiptTimestamp */
    memcpy(p + 44, h->port, 10);                  /* requestingPortIdentity */
    if (send_raw(PDELAY_GROUP, EV_PORT, p, sizeof(p), &t3)) return;
    ptp_header(p, PDELAY_RESP_FU, sizeof(p), 0, h->seq, 5, 0x7F, h->corr);
    put_ts(p + 34, t3);                           /* responseOriginTimestamp */
    memcpy(p + 44, h->port, 10);
    send_raw(PDELAY_GROUP, GEN_PORT, p, sizeof(p), NULL);
}

/* ---- timeTransmitter-valasztas (1588 9.3) ---- */

static int64_t interval_us(int8_t log2s) { return (int64_t)(1e6 * pow(2.0, log2s)); }

/* jelolt: FM_WINDOW Announce-intervallumon belul legalabb FM_THRESHOLD Announce */
static int qualified(const fm_t *f, int64_t now)
{
    return f->cnt >= FM_THRESHOLD && now - f->t_prev <= FM_WINDOW * interval_us(ptp.log_announce);
}

/* 9.3.4 adathalmaz-osszehasonlitas: < 0 a jobb, > 0 b jobb. A fogado port mindig a mienk. */
static int compare(const fm_t *a, const fm_t *b)
{
    int c = memcmp(a->gm, b->gm, 8);
    if (c) {                                      /* kulonbozo grandmaster (27. abra) */
        if (a->p1 != b->p1) return a->p1 - b->p1;
        if (a->cls != b->cls) return a->cls - b->cls;
        if (a->acc != b->acc) return a->acc - b->acc;
        if (a->var != b->var) return a->var - b->var;
        if (a->p2 != b->p2) return a->p2 - b->p2;
        return c;
    }
    /* azonos grandmaster (28. abra): kevesebb lepes jobb; egy lepes kulonbsegnel a topologia
     * (a fogado port mi vagyunk) ugyanigy dont; egyenlo lepesnel a kuldo portIdentity */
    if (a->steps != b->steps) return a->steps < b->steps ? -1 : 1;
    return memcmp(a->port, b->port, 10);
}

void ptp_port_reset(void)
{
    ptp.state = 0;
    ptp.have_sync = ptp.sync_wait = ptp.dreq_pending = 0;
    if (!ptp.p2p) {                               /* a P2P linkkesleltetes a szomszede, marad */
        ptp.ndly = ptp.idly = 0;
        ptp.delay = 0;
    }
    ptp.last_t2 = 0;
    set_state(0, 0);
}

static void select_master(int64_t now)
{
    const int64_t timeout = ptp.ann_timeout * interval_us(ptp.log_announce);
    if (ptp.have_master && now - ptp.master_seen > timeout) {
        for (int i = 0; i < NFM; i++)             /* ANNOUNCE_RECEIPT_TIMEOUT_EXPIRES */
            if (!memcmp(ptp.fm[i].port, ptp.parent.port, 10)) ptp.fm[i].cnt = 0;
        fprintf(stderr, "PTP: FIGYELEM: a timeTransmitter Announce-ai elmaradtak (timeout)\n");
    }
    const fm_t *best = NULL;
    for (int i = 0; i < NFM; i++) {
        fm_t *f = &ptp.fm[i];
        if (f->cnt && now - f->t_last > (timeout > FM_WINDOW * interval_us(ptp.log_announce) ?
                                         timeout : FM_WINDOW * interval_us(ptp.log_announce)))
            f->cnt = 0;                           /* elavult rekord */
        if (!ptp.disabled && qualified(f, now) && (!best || compare(f, best) < 0)) best = f;
    }
    if (best && ptp.have_master && !memcmp(best->port, ptp.parent.port, 10)) {
        ptp.parent = *best;                       /* a grandmaster a port mogott valtozhat */
        set_gmid(best->gm);
        return;
    }
    if (best) {
        char gm[24];
        ptp.parent = *best;
        ptp.have_master = 1;
        ptp.master_seen = best->t_last;
        set_gmid(best->gm);
        ptp_gmid(gm, sizeof(gm));
        printf("PTP: legjobb grandmaster %s (prioritas1 %u, clockClass %u, stepsRemoved %u), domain %d\n",
               gm, best->p1, best->cls, best->steps, ptp.domain);
        ptp_port_reset();
        ptp.dreq_next = now;
    } else if (ptp.have_master) {
        ptp.have_master = 0;
        set_gmid(NULL);
        ptp_port_reset();
    }
}

static void announce(const hdr_t *h, const uint8_t *b, size_t n, int64_t now)
{
    if (n < 64 || get_be(b + 61, 2) >= 255) return;   /* stepsRemoved >= 255: eldobando (9.3.2.5) */
    fm_t *f = NULL, *old = &ptp.fm[0];
    for (int i = 0; i < NFM && !f; i++)
        if (ptp.fm[i].cnt && !memcmp(ptp.fm[i].port, h->port, 10)) f = &ptp.fm[i];
    for (int i = 0; i < NFM && !f; i++)
        if (!ptp.fm[i].cnt) f = &ptp.fm[i];
        else if (ptp.fm[i].t_last < old->t_last) old = &ptp.fm[i];
    if (!f) { f = old; f->cnt = 0; }
    memcpy(f->port, h->port, 10);
    f->p1 = b[47];
    f->cls = b[48];
    f->acc = b[49];
    f->var = (uint16_t)get_be(b + 50, 2);
    f->p2 = b[52];
    memcpy(f->gm, b + 53, 8);
    f->steps = (uint16_t)get_be(b + 61, 2);
    f->logint = h->logint;
    f->t_prev = f->cnt ? f->t_last : now;
    f->t_last = now;
    if (f->cnt < 1000) f->cnt++;
    if (ptp.have_master && !memcmp(h->port, ptp.parent.port, 10)) {
        ptp.master_seen = now;                    /* timePropertiesDS a timeTransmitterbol */
        ptp.utc_offset = (int16_t)get_be(b + 44, 2);
        ptp.tp_flags = b[7] & 0x3F;
        ptp.time_source = b[63];
    }
    select_master(now);
}

/* ---- szervo ---- */

static void add_delay(int64_t d)
{
    ptp.dly[ptp.idly] = d;
    ptp.idly = (ptp.idly + 1) % 9;
    if (ptp.ndly < 9) ptp.ndly++;
    int64_t v[9];
    memcpy(v, ptp.dly, sizeof(v));
    for (int i = 1; i < ptp.ndly; i++)            /* beszuro rendezes, legfeljebb 9 elem */
        for (int j = i; j > 0 && v[j - 1] > v[j]; j--) { int64_t t = v[j]; v[j] = v[j - 1]; v[j - 1] = t; }
    ptp.delay = v[ptp.ndly / 2];
}

static void delay_resp(int64_t t4)
{
    if (!ptp.have_sync || !ptp.dreq_pending) return;
    ptp.dreq_pending = 0;
    add_delay(((ptp.t2 - ptp.t1 - ptp.c) + (t4 - ptp.t3)) / 2);
}

static void sample(int64_t t1, int64_t t2, int64_t c)
{
    if (t2 < ptp.step_guard) return;
    ptp.t1 = t1;
    ptp.t2 = t2;
    ptp.c = c;
    ptp.have_sync = 1;
    const int64_t raw = t2 - t1 - c;               /* offset + utkesleltetes */
    const int64_t off = raw - ptp.delay;
    const double dt = ptp.last_t2 ? fmin(1.0, fmax(0.0, (double)(t2 - ptp.last_t2) * 1e-9)) : 0.125;
    ptp.last_t2 = t2;

    if (ptp.state == 0) {
        ptp.x0 = raw;
        ptp.tl0 = t2;
        ptp.state = 1;
        return;
    }
    if (ptp.state == 1) {                          /* az eltolas meredeksege: az orak elterese */
        if (t2 - ptp.tl0 < 1000000000) return;
        const double drift = (double)(raw - ptp.x0) / (double)(t2 - ptp.tl0) * 1e9;
        ptp.freq = fmax(-MAX_PPB, fmin(MAX_PPB, ptp.freq - drift));
        phc_freq(ptp.freq);
        if (llabs(off) > STEP_FIRST_NS) phc_step(off);
        ptp.state = 2;
        ptp.t_lock = ptp.dev = 0;
        ptp.outl = 0;
        return;
    }

    const double a = fabs((double)off);
    if (ptp.dev > 0 && a > fmax(OUTLIER_NS, 6.0 * ptp.dev) && ptp.outl < 4) {
        ptp.outl++;                                /* egy-egy kiugro (szoftveres GM) nem szamit */
        return;
    }
    ptp.outl = 0;
    if (a > STEP_NS) {
        phc_step(off);
        ptp.dev = 0;
        set_state((long)off, 0);
        return;
    }
    ptp.dev = ptp.dev > 0 ? ptp.dev + (a - ptp.dev) / 16.0 : a;

    /* PI, kritikus csillapitas: kp = 1/tau, ki = 1/(4 tau^2); az integralt (frekvencia) ppb-ben */
    ptp.t_lock += dt;
    const double tau = TAU_FAST + (TAU_SLOW - TAU_FAST) * fmin(1.0, ptp.t_lock / TAU_RAMP);
    ptp.freq = fmax(-MAX_PPB, fmin(MAX_PPB, ptp.freq - (double)off * dt / (4.0 * tau * tau)));
    phc_freq(ptp.freq - (double)off / tau);
    set_state((long)off, 1);

    const int64_t now = esp_timer_get_time();
    if (g_verbose && now >= ptp.next_log) {
        ptp.next_log = now + 1000000;
        printf("PTP: offset %+7lld ns, %s %lld ns, frekvencia %+.1f ppb, szoras %.0f ns\n",
               (long long)off, ptp.p2p ? "linkkesleltetes" : "utkesleltetes", (long long)ptp.delay,
               ptp.freq, ptp.dev);
    }
}

/* ---- uzenetek ---- */

static void handle(const uint8_t *b, size_t n, int event, const struct sockaddr_in *from)
{
    hdr_t h;
    int64_t t;
    const int64_t now = esp_timer_get_time();
    if (parse_hdr(b, n, &h) || h.dom != ptp.domain || !memcmp(h.port, ptp.me, 8)) return;
    if (h.type == MANAGEMENT) {
        if (!event) ptp_mgmt_handle(b, n, from);
        return;
    }
    if (ptp.disabled) return;

    if (ptp.p2p) {                                /* peer delay: a szomszeddal, nem a timeTransmitterrel */
        switch (h.type) {
        case PDELAY_REQ:
            if (event && n >= 54 && rx_ts(PDELAY_REQ, h.seq, &t)) pdelay_respond(&h, t);
            return;
        case PDELAY_RESP:
            if (!event || n < 54 || ptp.pd_state != 1 || h.seq != ptp.pd_seq || memcmp(b + 44, ptp.me, 10) ||
                !rx_ts(PDELAY_RESP, h.seq, &ptp.pd_t4))
                return;
            if (h.flags & 0x02) {                 /* ketlepeses valaszolo: Follow_Up jon */
                ptp.pd_t2 = ts_ns(b + 34);
                ptp.pd_corr = h.corr;
                memcpy(ptp.pd_peer, h.port, 10);
                ptp.pd_state = 2;
            } else {                              /* egylepeses: a fordulasi ido a correctionFieldben */
                ptp.pd_state = 0;
                if (ptp.pd_t1 >= ptp.step_guard) add_delay((ptp.pd_t4 - ptp.pd_t1 - h.corr) / 2);
            }
            return;
        case PDELAY_RESP_FU:
            if (n < 54 || ptp.pd_state != 2 || h.seq != ptp.pd_seq || memcmp(b + 44, ptp.me, 10) ||
                memcmp(h.port, ptp.pd_peer, 10))
                return;
            ptp.pd_state = 0;
            if (ptp.pd_t1 >= ptp.step_guard)      /* 11.4.3: ((t4 - t1) - (t3 - t2) - korrekciok) / 2 */
                add_delay(((ptp.pd_t4 - ptp.pd_t1) - (ts_ns(b + 34) - ptp.pd_t2) - ptp.pd_corr - h.corr) / 2);
            return;
        }
    }
    if (h.type == ANNOUNCE) { announce(&h, b, n, now); return; }
    if (!ptp.have_master || memcmp(h.port, ptp.parent.port, 10)) return;

    switch (h.type) {
    case SYNC:
        if (!event || n < 44 || !rx_ts(SYNC, h.seq, &t)) break;
        ptp.sync_log = h.logint;
        if (h.flags & 0x02) {                      /* twoStepFlag: Follow_Up jon */
            ptp.sync_seq = h.seq;
            ptp.sync_t2 = t;
            ptp.sync_corr = h.corr;
            ptp.sync_wait = 1;
        } else
            sample(ts_ns(b + 34), t, h.corr);
        break;
    case FOLLOW_UP:
        if (n >= 44 && ptp.sync_wait && h.seq == ptp.sync_seq) {
            ptp.sync_wait = 0;
            sample(ts_ns(b + 34), ptp.sync_t2, ptp.sync_corr + h.corr);
        }
        break;
    case DELAY_RESP:
        if (!ptp.p2p && n >= 54 && !memcmp(b + 44, ptp.me, 10) && h.seq == ptp.dreq_seq) {
            ptp.dreq_log = h.logint < -4 ? -4 : h.logint > 5 ? 5 : h.logint;
            delay_resp(ts_ns(b + 34) - h.corr);
        }
        break;
    }
}

static void *ptp_thread(void *arg)
{
    (void)arg;
    static uint8_t b[512];
    while (g_run) {
        fd_set rs;
        FD_ZERO(&rs);
        FD_SET(g_fd_ev, &rs);
        FD_SET(g_fd_gen, &rs);
        struct timeval tv = { 0, 50000 };
        int nf = g_fd_ev > g_fd_gen ? g_fd_ev : g_fd_gen;
        if (select(nf + 1, &rs, NULL, NULL, &tv) > 0) {
            struct sockaddr_in from;
            socklen_t fl = sizeof(from);
            ssize_t n;
            if (FD_ISSET(g_fd_ev, &rs) && (n = recvfrom(g_fd_ev, b, sizeof(b), 0, (struct sockaddr *)&from, &fl)) > 0)
                handle(b, (size_t)n, 1, &from);
            fl = sizeof(from);
            if (FD_ISSET(g_fd_gen, &rs) && (n = recvfrom(g_fd_gen, b, sizeof(b), 0, (struct sockaddr *)&from, &fl)) > 0)
                handle(b, (size_t)n, 0, &from);
        }
        const int64_t now = esp_timer_get_time();
        select_master(now);
        if (ptp.disabled) continue;
        if (ptp.p2p) {
            if (now >= ptp.pd_next) {
                send_pdelay_req();
                ptp.pd_next = now + interval_us(ptp.log_pdelay);
            }
        } else if (ptp.have_master && ptp.state >= 1 && now >= ptp.dreq_next) {
            send_delay_req();                      /* 1588 9.5.11.2: veletlenszeru idokoz */
            ptp.dreq_next = now + (int64_t)(interval_us(ptp.dreq_log) * (0.5 + (esp_random() % 1000) / 1000.0));
        }
    }
    return NULL;
}

static int ptp_socket(uint16_t port)
{
    int fd = socket(AF_INET, SOCK_DGRAM, 0), one = 1;
    if (fd < 0) return -1;
    unsigned char ttl = 1;                         /* a management valaszok a linken maradnak */
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    setsockopt(fd, IPPROTO_IP, IP_MULTICAST_TTL, &ttl, sizeof(ttl));
    struct sockaddr_in sa = { .sin_family = AF_INET, .sin_port = htons(port), .sin_addr.s_addr = htonl(INADDR_ANY) };
    struct ip_mreq m = { .imr_multiaddr.s_addr = htonl(PTP_GROUP), .imr_interface.s_addr = htonl(INADDR_ANY) };
    struct ip_mreq p = { .imr_multiaddr.s_addr = htonl(PDELAY_GROUP), .imr_interface.s_addr = htonl(INADDR_ANY) };
    if (bind(fd, (struct sockaddr *)&sa, sizeof(sa)) < 0 ||
        setsockopt(fd, IPPROTO_IP, IP_ADD_MEMBERSHIP, &m, sizeof(m)) < 0 ||
        setsockopt(fd, IPPROTO_IP, IP_ADD_MEMBERSHIP, &p, sizeof(p)) < 0) {
        close(fd);
        return -1;
    }
    return fd;
}

int ptp_start(const char *iface, int domain, int external, long lock_ns, int verbose)
{
    (void)iface;
    if (external) {
        fprintf(stderr, "PTP: kulso ptp4l ESP32-n nem ertelmezett\n");
        return -1;
    }
    const double freq = ptp.freq;                  /* a tanult oraelteres megmarad */
    char ud[sizeof(ptp.user_desc)];
    memcpy(ud, ptp.user_desc, sizeof(ud));
    memset(&ptp, 0, sizeof(ptp));
    ptp.freq = freq;
    uint8_t m[6];
    net_hwaddr(m);
    const uint8_t me[10] = { m[0], m[1], m[2], 0xFF, 0xFE, m[3], m[4], m[5], 0, 1 };  /* EUI-64, port 1 */
    memcpy(ptp.me, me, sizeof(me));
    ptp.domain = domain;
#ifdef CONFIG_AES67_PTP_P2P
    ptp.p2p = 1;
#endif
    ptp.log_pdelay = CONFIG_AES67_PTP_LOG_PDELAY;
    ptp.log_announce = CONFIG_AES67_PTP_LOG_ANNOUNCE;
    ptp.ann_timeout = CONFIG_AES67_PTP_ANNOUNCE_TIMEOUT;
    ptp.priority1 = ptp.priority2 = 128;           /* A.2.2 alapertekek */
    ptp.utc_offset = 37;
    ptp.sync_log = 0x7F;
    ptp.time_source = 0xA0;                        /* INTERNAL_OSCILLATOR, amig nincs timeTransmitter */
    if (ud[0]) memcpy(ptp.user_desc, ud, sizeof(ud));
    else snprintf(ptp.user_desc, sizeof(ptp.user_desc), "%s;", net_hostname());
    g_lock_ns = lock_ns;
    g_verbose = verbose;
    set_gmid(NULL);
    set_state(0, 0);

    g_fd_ev = ptp_socket(EV_PORT);
    g_fd_gen = ptp_socket(GEN_PORT);
    g_run = 1;
    g_have_thread = g_fd_ev >= 0 && g_fd_gen >= 0 && thread_start(&g_thread, ptp_thread, NULL, 0) == 0;
    if (!g_have_thread) {
        fprintf(stderr, "PTP: a 319/320-as UDP port nem nyithato meg\n");
        ptp_stop();
        return -1;
    }
    printf("PTP: sajat timeReceiver, UDP/IPv4 %s, hardveres idobelyegzes (EMAC), domain %d, "
           "announceReceiptTimeout %u, management uzenetek\n", ptp.p2p ? "P2P" : "E2E", domain, ptp.ann_timeout);
    return 0;
}

void ptp_stop(void)
{
    g_run = 0;
    if (g_have_thread) pthread_join(g_thread, NULL);
    g_have_thread = 0;
    if (g_fd_ev >= 0) close(g_fd_ev);
    if (g_fd_gen >= 0) close(g_fd_gen);
    g_fd_ev = g_fd_gen = -1;
    set_state(0, 0);
}
