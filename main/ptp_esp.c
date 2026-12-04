/*
 * A kód mesterséges intelligencia segítségével készült. Ezt az egyetemi szabályzatnak megfelelően itt jelölöm. [AI1]
 * PTP timeReceiver ESP32-P4-re (IEEE 1588-2008, AES67 4. es A melleklet) es a media ora (5.).
 *
 * A Linuxos ptp4l megfeleloje, hardveres idobelyegzessel:
 *   - UDP/IPv4 (224.0.1.129, 319/320), delay request-response (E2E), csak timeReceiver
 *     (clockClass 255), egylepeses es ketlepeses Sync (Follow_Up), announceReceiptTimeout 3.
 *   - Idobelyegek: az EMAC IEEE 1588 oraja (PHC). Vetel: minden keret hardveres idobelyeget
 *     kap (net.c, ts4all), a 319-es portra erkezoket a ptp_rx_frame() jegyzi fel. Adas: a
 *     Delay_Req-et nyers Ethernet-keretkent kuldjuk (esp_eth_transmit_ctrl_vargs), igy a
 *     meghajto visszaadja az adasi idobelyeget. DSCP EF (46) (6.2, 1. tablazat).
 *   - Grandmaster-valasztas az Announce-ok alapjan (BMCA adathalmaz-osszehasonlitas,
 *     legalabb 2 Announce, 3 intervallum utan lejar).
 *   - Szervo: az elso ket mintabol frekvenciabecsles es (20 us felett) leptetes, utana PI
 *     kritikus csillapitassal (idoallando 1 s -> 4 s), kiugro ertekek szurese, 1 ms felett
 *     ujraleptetes. Az utheosszt (mean path delay) 9 elemu mozgo median simitja.
 *   - A media ora maga a PHC (a grandmaster idoskalaja: TAI), ahogy Linuxon a -H mod.
 */
#include "aes67.h"
#include "net.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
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

#define PTP_GROUP      0xE0000181u      /* 224.0.1.129 */
#define EV_PORT        319
#define GEN_PORT       320
#define NFM            4                /* nyilvantartott grandmaster-jeloltek */
#define NTS            32               /* vett esemenyuzenetek idobelyegei */
#define MEDIAN_N       9
#define STEP_FIRST_NS  20000
#define STEP_NS        1000000
#define OUTLIER_NS     100000.0
#define TAU_FAST       1.0
#define TAU_SLOW       4.0
#define TAU_RAMP       30.0
#define MAX_PPB        500000.0
#define DSCP_EF        (46 << 2)

enum { SYNC = 0x0, DELAY_REQ = 0x1, FOLLOW_UP = 0x8, DELAY_RESP = 0x9, ANNOUNCE = 0xB };

typedef struct {
    uint8_t  type, dom, flags;
    int64_t  corr;                      /* ns */
    uint8_t  port[10];
    uint16_t seq;
    int8_t   logint;
} hdr_t;

typedef struct {
    uint8_t  port[10], gm[8];
    uint8_t  p1, cls, acc, p2;
    uint16_t var, steps;
    int8_t   logint;
    int      cnt;
    int64_t  seen;                      /* esp_timer, us */
} fm_t;

/* a kozos API allapota (mas szalak olvassak) */
static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_t g_thread;
static volatile int g_run;
static int     g_have_thread, g_fd_ev = -1, g_fd_gen = -1;
static int     g_domain, g_verbose, g_ok;
static long    g_lock_ns, g_offset;
static int64_t g_updated;
static char    g_gmid[24];
static volatile int32_t g_ppb;           /* a PHC-ra utoljara adott korrekcio */

/* a bemeneti hook altal feljegyzett hardveres idobelyegek */
static struct { uint8_t type, dom; uint16_t seq; int64_t ns; } g_ts[NTS];
static unsigned g_ts_w;
static portMUX_TYPE g_ts_mux = portMUX_INITIALIZER_UNLOCKED;

/* protokoll- es szervoallapot: csak a PTP szal hasznalja */
static struct {
    uint8_t  me[10];
    fm_t     fm[NFM];
    int      have_master;
    uint8_t  master[10];
    uint16_t sync_seq;
    int      sync_wait;
    int64_t  sync_t2, sync_corr;
    int      have_sync;
    int64_t  t1, t2, c;                 /* utolso Sync: t2 - t1 - c = offset + utkesleltetes */
    uint16_t dreq_seq, ipid;
    int      dreq_pending;
    int64_t  t3, dreq_next;
    int8_t   dreq_log;
    int64_t  dly[MEDIAN_N], delay;
    int      ndly, idly;
    int      state;                     /* 0 nincs minta, 1 frekvenciabecsles, 2 kovetes */
    int64_t  x0, tl0, last_t2, step_guard;
    double   freq, dev, t_lock;
    int      outl;
    int64_t  next_log;
} s;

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
    s.step_guard = now;                        /* ennel korabbi idobelyeg a leptetes elotti */
    s.sync_wait = s.dreq_pending = s.have_sync = 0;
    s.last_t2 = 0;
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
        if (g_ts[i].ns && g_ts[i].type == type && g_ts[i].seq == seq && g_ts[i].dom == g_domain) {
            *ns = g_ts[i].ns;
            found = 1;
        }
    }
    taskEXIT_CRITICAL(&g_ts_mux);
    return found;
}

/* ---- uzenetek ---- */

static int64_t be(const uint8_t *p, int n)
{
    uint64_t v = 0;
    while (n--) v = v << 8 | *p++;
    return (int64_t)v;
}

static int64_t ts_ns(const uint8_t *p) { return be(p, 6) * 1000000000 + be(p + 6, 4); }

static int parse_hdr(const uint8_t *b, size_t n, hdr_t *h)
{
    if (n < 34 || (b[1] & 0x0F) != 2 || (size_t)(b[2] << 8 | b[3]) > n) return -1;
    h->type = b[0] & 0x0F;
    h->dom = b[4];
    h->flags = b[6];
    h->corr = be(b + 8, 8) >> 16;                 /* correctionField: ns * 2^16 */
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

/* Delay_Req nyers keretkent (multicast, TTL 1, DSCP EF), a hardveres adasi idobelyeggel. */
static void send_delay_req(void)
{
    uint8_t f[14 + 20 + 8 + 44] = { 0x01, 0x00, 0x5E, 0x00, 0x01, 0x81 };
    uint8_t *ip = f + 14, *udp = ip + 20, *p = udp + 8;
    const uint32_t src = net_ip();
    if (!src) return;
    net_hwaddr(f + 6);
    f[12] = 0x08;
    ip[0] = 0x45;
    ip[1] = DSCP_EF;
    ip[3] = 20 + 8 + 44;
    s.ipid++;
    ip[4] = (uint8_t)(s.ipid >> 8);
    ip[5] = (uint8_t)s.ipid;
    ip[8] = 1;
    ip[9] = 17;
    memcpy(ip + 12, &src, 4);                     /* mar halozati bajtsorrendben */
    const uint32_t dst = htonl(PTP_GROUP);
    memcpy(ip + 16, &dst, 4);
    const uint16_t cs = ip_sum(ip, 20);
    ip[10] = (uint8_t)(cs >> 8);
    ip[11] = (uint8_t)cs;
    udp[0] = udp[2] = EV_PORT >> 8;
    udp[1] = udp[3] = EV_PORT & 0xFF;
    udp[5] = 8 + 44;                              /* UDP ellenorzo osszeg: 0 (IPv4-en megengedett) */
    p[0] = DELAY_REQ;
    p[1] = 2;
    p[3] = 44;
    p[4] = (uint8_t)g_domain;
    memcpy(p + 20, s.me, 10);
    s.dreq_seq++;
    p[30] = (uint8_t)(s.dreq_seq >> 8);
    p[31] = (uint8_t)s.dreq_seq;
    p[32] = 1;
    p[33] = 0x7F;

    eth_mac_time_t ts = { 0 };
    s.dreq_pending = 0;
    if (esp_eth_transmit_ctrl_vargs(net_eth(), &ts, 2, f, (uint32_t)sizeof(f)) == ESP_OK &&
        (ts.seconds || ts.nanoseconds)) {
        s.t3 = (int64_t)ts.seconds * 1000000000 + ts.nanoseconds;
        s.dreq_pending = s.t3 >= s.step_guard;
    }
}

/* ---- grandmaster-valasztas (BMCA adathalmaz-osszehasonlitas, egyszerusitve) ---- */

static int better(const fm_t *a, const fm_t *b)
{
    if (a->p1 != b->p1) return a->p1 < b->p1;
    if (a->cls != b->cls) return a->cls < b->cls;
    if (a->acc != b->acc) return a->acc < b->acc;
    if (a->var != b->var) return a->var < b->var;
    if (a->p2 != b->p2) return a->p2 < b->p2;
    int c = memcmp(a->gm, b->gm, 8);
    if (c) return c < 0;
    if (a->steps != b->steps) return a->steps < b->steps;
    return memcmp(a->port, b->port, 10) < 0;
}

static void reset_servo(void)
{
    s.state = 0;
    s.have_sync = s.sync_wait = s.dreq_pending = 0;
    s.ndly = s.idly = 0;
    s.delay = 0;
    s.last_t2 = 0;
    set_state(0, 0);
}

static void select_master(int64_t now)
{
    const fm_t *best = NULL;
    for (int i = 0; i < NFM; i++) {
        fm_t *f = &s.fm[i];
        int li = f->logint < -3 ? -3 : f->logint > 4 ? 4 : f->logint;
        if (f->cnt && now - f->seen > (int64_t)(3 * 1e6 * pow(2.0, li))) f->cnt = 0;
        if (f->cnt >= 2 && (!best || better(f, best))) best = f;
    }
    if (best && s.have_master && !memcmp(best->port, s.master, 10)) {
        set_gmid(best->gm);                       /* a grandmaster a port mogott valtozhat */
        return;
    }
    if (best) {
        char gm[24];
        memcpy(s.master, best->port, 10);
        s.have_master = 1;
        set_gmid(best->gm);
        ptp_gmid(gm, sizeof(gm));
        printf("PTP: legjobb grandmaster %s (prioritas1 %u, clockClass %u), domain %d\n",
               gm, best->p1, best->cls, g_domain);
        reset_servo();
        s.dreq_next = now;
    } else if (s.have_master) {
        fprintf(stderr, "PTP: FIGYELEM: a grandmaster Announce-ai elmaradtak (timeout)\n");
        s.have_master = 0;
        set_gmid(NULL);
        reset_servo();
    }
}

static void announce(const hdr_t *h, const uint8_t *b, size_t n, int64_t now)
{
    if (n < 64 || be(b + 61, 2) >= 255) return;
    fm_t *f = NULL, *old = &s.fm[0];
    for (int i = 0; i < NFM && !f; i++)
        if (s.fm[i].cnt && !memcmp(s.fm[i].port, h->port, 10)) f = &s.fm[i];
    for (int i = 0; i < NFM && !f; i++)
        if (!s.fm[i].cnt) f = &s.fm[i];
        else if (s.fm[i].seen < old->seen) old = &s.fm[i];
    if (!f) { f = old; f->cnt = 0; }
    memcpy(f->port, h->port, 10);
    f->p1 = b[47];
    f->cls = b[48];
    f->acc = b[49];
    f->var = (uint16_t)be(b + 50, 2);
    f->p2 = b[52];
    memcpy(f->gm, b + 53, 8);
    f->steps = (uint16_t)be(b + 61, 2);
    f->logint = h->logint;
    f->seen = now;
    f->cnt++;
    select_master(now);
}

/* ---- szervo ---- */

static void delay_resp(int64_t t4)
{
    if (!s.have_sync || !s.dreq_pending) return;
    s.dreq_pending = 0;
    s.dly[s.idly] = ((s.t2 - s.t1 - s.c) + (t4 - s.t3)) / 2;
    s.idly = (s.idly + 1) % MEDIAN_N;
    if (s.ndly < MEDIAN_N) s.ndly++;
    int64_t v[MEDIAN_N];
    memcpy(v, s.dly, sizeof(v));
    for (int i = 1; i < s.ndly; i++)               /* beszuro rendezes, legfeljebb 9 elem */
        for (int j = i; j > 0 && v[j - 1] > v[j]; j--) { int64_t t = v[j]; v[j] = v[j - 1]; v[j - 1] = t; }
    s.delay = v[s.ndly / 2];
}

static void sample(int64_t t1, int64_t t2, int64_t c)
{
    if (t2 < s.step_guard) return;
    s.t1 = t1;
    s.t2 = t2;
    s.c = c;
    s.have_sync = 1;
    const int64_t raw = t2 - t1 - c;               /* offset + utkesleltetes */
    const int64_t off = raw - s.delay;
    const double dt = s.last_t2 ? fmin(1.0, fmax(0.0, (double)(t2 - s.last_t2) * 1e-9)) : 0.125;
    s.last_t2 = t2;

    if (s.state == 0) {
        s.x0 = raw;
        s.tl0 = t2;
        s.state = 1;
        return;
    }
    if (s.state == 1) {                            /* az eltolas meredeksege: az orak elterese */
        if (t2 - s.tl0 < 1000000000) return;
        const double drift = (double)(raw - s.x0) / (double)(t2 - s.tl0) * 1e9;
        s.freq = fmax(-MAX_PPB, fmin(MAX_PPB, s.freq - drift));
        phc_freq(s.freq);
        if (llabs(off) > STEP_FIRST_NS) phc_step(off);
        s.state = 2;
        s.t_lock = s.dev = 0;
        s.outl = 0;
        return;
    }

    const double a = fabs((double)off);
    if (s.dev > 0 && a > fmax(OUTLIER_NS, 6.0 * s.dev) && s.outl < 4) {
        s.outl++;                                  /* egy-egy kiugro (szoftveres GM) nem szamit */
        return;
    }
    s.outl = 0;
    if (a > STEP_NS) {
        phc_step(off);
        s.dev = 0;
        set_state((long)off, 0);
        return;
    }
    s.dev = s.dev > 0 ? s.dev + (a - s.dev) / 16.0 : a;

    /* PI, kritikus csillapitas: kp = 1/tau, ki = 1/(4 tau^2); az integralt (frekvencia) ppb-ben */
    s.t_lock += dt;
    const double tau = TAU_FAST + (TAU_SLOW - TAU_FAST) * fmin(1.0, s.t_lock / TAU_RAMP);
    s.freq = fmax(-MAX_PPB, fmin(MAX_PPB, s.freq - (double)off * dt / (4.0 * tau * tau)));
    phc_freq(s.freq - (double)off / tau);
    set_state((long)off, 1);

    const int64_t now = esp_timer_get_time();
    if (g_verbose && now >= s.next_log) {
        s.next_log = now + 1000000;
        printf("PTP: offset %+7lld ns, utkesleltetes %lld ns, frekvencia %+.1f ppb, szoras %.0f ns\n",
               (long long)off, (long long)s.delay, s.freq, s.dev);
    }
}

static void handle(const uint8_t *b, size_t n, int event)
{
    hdr_t h;
    const int64_t now = esp_timer_get_time();
    if (parse_hdr(b, n, &h) || h.dom != g_domain || !memcmp(h.port, s.me, 10)) return;
    if (h.type == ANNOUNCE) { announce(&h, b, n, now); return; }
    if (!s.have_master || memcmp(h.port, s.master, 10)) return;

    int64_t t;
    switch (h.type) {
    case SYNC:
        if (!event || n < 44 || !rx_ts(SYNC, h.seq, &t)) break;
        if (h.flags & 0x02) {                      /* twoStepFlag: Follow_Up jon */
            s.sync_seq = h.seq;
            s.sync_t2 = t;
            s.sync_corr = h.corr;
            s.sync_wait = 1;
        } else
            sample(ts_ns(b + 34), t, h.corr);
        break;
    case FOLLOW_UP:
        if (n >= 44 && s.sync_wait && h.seq == s.sync_seq) {
            s.sync_wait = 0;
            sample(ts_ns(b + 34), s.sync_t2, s.sync_corr + h.corr);
        }
        break;
    case DELAY_RESP:
        if (n >= 54 && !memcmp(b + 44, s.me, 10) && h.seq == s.dreq_seq) {
            s.dreq_log = h.logint < -4 ? -4 : h.logint > 5 ? 5 : h.logint;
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
            ssize_t n;
            if (FD_ISSET(g_fd_ev, &rs) && (n = recv(g_fd_ev, b, sizeof(b), 0)) > 0) handle(b, (size_t)n, 1);
            if (FD_ISSET(g_fd_gen, &rs) && (n = recv(g_fd_gen, b, sizeof(b), 0)) > 0) handle(b, (size_t)n, 0);
        }
        const int64_t now = esp_timer_get_time();
        select_master(now);
        if (s.have_master && s.state >= 1 && now >= s.dreq_next) {
            send_delay_req();                      /* 1588 9.5.11.2: veletlenszeru idokoz */
            s.dreq_next = now + (int64_t)(1e6 * pow(2.0, s.dreq_log) * (0.5 + (esp_random() % 1000) / 1000.0));
        }
    }
    return NULL;
}

static int ptp_socket(uint16_t port)
{
    int fd = socket(AF_INET, SOCK_DGRAM, 0), one = 1;
    if (fd < 0) return -1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in sa = { .sin_family = AF_INET, .sin_port = htons(port), .sin_addr.s_addr = htonl(INADDR_ANY) };
    struct ip_mreq m = { .imr_multiaddr.s_addr = htonl(PTP_GROUP), .imr_interface.s_addr = htonl(INADDR_ANY) };
    if (bind(fd, (struct sockaddr *)&sa, sizeof(sa)) < 0 ||
        setsockopt(fd, IPPROTO_IP, IP_ADD_MEMBERSHIP, &m, sizeof(m)) < 0) {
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
    const double freq = s.freq;                    /* a tanult oraelteres megmarad */
    memset(&s, 0, sizeof(s));
    s.freq = freq;
    uint8_t m[6];
    net_hwaddr(m);
    const uint8_t me[10] = { m[0], m[1], m[2], 0xFF, 0xFE, m[3], m[4], m[5], 0, 1 };  /* EUI-64, port 1 */
    memcpy(s.me, me, sizeof(me));
    g_domain = domain;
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
    printf("PTP: sajat timeReceiver, UDP/IPv4 E2E, hardveres idobelyegzes (EMAC), domain %d\n", domain);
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
