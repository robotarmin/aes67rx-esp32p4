/*
 * A kód mesterséges intelligencia segítségével készült. Ezt az egyetemi szabályzatnak megfelelően itt jelölöm. [AI1]
 * I2S kimenet (PCM5102A DAC) ESP32-P4-en, a PTP media orahoz kotott lejatszassal (AES67 5., 7.4).
 *
 * A stream S pozicioju mintaja a DAC-on a t(S) = S + off + L idopontban szol (media ora
 * mintaban), L a link offset, off PTP modban 0.
 *
 * Idozites: az I2S DMA nbuf darab, egyenkent `frames` keretes puffert jatszik korbe. Amikor
 * egy puffer elfogyott (on_sent megszakitas, esp_timer idobelyeggel), az a tobbi nbuf-1
 * puffer utan szol ujra: ezt a feladat tolti meg, es pontosan tudja, mikor szolal meg az
 * elso keret. A kimenet 32 bites Philips I2S, 2 csatorna; BCK = 64 fs, a PCM5102A sajat
 * PLL-je allitja elo a rendszerorat (SCK a GND-re kotve).
 *
 * Orakovetes (CONFIG_AES67_I2S_APLL_TUNE, alapeset): az I2S ora az APLL-bol jon, es az APLL
 * frekvenciajat hangoljuk ugy, hogy a DAC pontosan a media ora (PTP) uteme szerint jatsszon: a
 * mintakat valtozatlanul (bitpontosan) adjuk ki, resampler nincs. Elorecsatolas: a PTP szervo
 * altal a PHC-ra adott frekvenciakorrekcio (ugyanarrol a 40 MHz-es kristalyrol jar mindketto),
 * a maradek fazishibat PI szabalyozo kezeli. Az APLL tortreszes osztoja ~1,5 ppm lepesu; a
 * kozbulso ertekeket hibavisszacsatolasos ditherrel allitjuk elo (~5 ms-onkent frissitve).
 * Kikapcsolva: 32 pontos Kaiser-ablakos sinc resampler, mint Linuxon (+/- 1000 ppm).
 *
 * Link offset: automatikus modban a mert ertekekbol (kimeneti puffer + csomagido + atvitel +
 * jitter + tartalek); kesve erkezo csomagnal no. Az indulas utani elso masodpercek atviteli
 * kiugrasa miatt SETTLE_S utan egyszer, lassan (1000 ppm) csokkenhet a mert ertekre, utana
 * allando (7.4). 20 ms-nal nagyobb hiba vagy kesve toltott puffer: ujraszinkron.
 * Kimeneti c. csatorna = stream (c mod N). csatornaja.
 */
#include "aes67.h"
#include "net.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "driver/i2s_std.h"
#include "esp_attr.h"
#include "esp_cache.h"
#include "esp_timer.h"
#include "soc/rtc.h"
#include "hal/clk_tree_ll.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define OCH          2            /* PCM5102A: sztereo */
#define MAX_CORR     1000e-6
#define TAU_FAST     1.0
#define TAU_SLOW     5.0
#define TAU_RAMP     20.0
#define TAU_FILT     0.5
#define RESYNC_MS    20.0
#define MAX_LINK_MS  200.0
#define LINK_SLEW    1000e-6      /* a link offset valtozasa legfeljebb 1000 ppm (1,7 cent) */
#define GRACE_S      5.0
#define SETTLE_S     8.0          /* ekkorra az indulasi 2 s-os meresi blokkok kiesnek */
#define STARTUP_S    3.0          /* elso indulas: ennyi ideig csak merunk (atviteli kiugras) */
#define APLL_EVERY   8            /* APLL frissites minden 8. periodusban */
#define TAPS         32
#define HALF         (TAPS / 2)
#define PHASES       256
#define BETA         9.0

typedef struct { void *buf; int64_t t_us; } dma_evt_t;

struct audio {
    jb_t       *jb;
    i2s_chan_handle_t tx;
    QueueHandle_t q;
    uint32_t    rate;
    unsigned    ich, nval;            /* stream csatornak; ebbol ennyit kell szamolni */
    size_t      frames, nbuf, bytes;  /* DMA puffer: keret, darab, bajt */
    double      lead_us;              /* puffer vege (on_sent) -> az ujratoltott puffer elso kerete */
    double      link_req, link_ms;
    int         apll, settled;
    uint32_t    apll_odiv;
    double      apll_n0, apll_acc;    /* nevleges szorzo * 65536; dither maradek */
    int32_t     apll_last;
    int32_t    *src;
    size_t      src_cap;
    float      *tab, *val;
    pthread_t   th;
    volatile int run;
    int         have_thread, enabled;
    pthread_mutex_t lock;
    audio_stats_t st;
};

static double bessel_i0(double x)
{
    double s = 1.0, t = 1.0;
    for (int k = 1; k < 60 && t > s * 1e-17; k++) {
        t *= (x / (2.0 * k)) * (x / (2.0 * k));
        s += t;
    }
    return s;
}

static float *make_table(void)
{
    float *tab = malloc(sizeof(float) * (PHASES + 1) * TAPS);
    if (!tab) return NULL;
    for (int ph = 0; ph <= PHASES; ph++)
        for (int j = 0; j < TAPS; j++) {
            double d = (double)(j - (HALF - 1)) - (double)ph / PHASES;
            double w = 1.0 - (d / HALF) * (d / HALF);
            double sn = fabs(d) < 1e-12 ? 1.0 : sin(M_PI * d) / (M_PI * d);
            tab[ph * TAPS + j] = w <= 0.0 ? 0.0f : (float)(sn * bessel_i0(BETA * sqrt(w)) / bessel_i0(BETA));
        }
    return tab;
}

/* ---- APLL ---- */

/* Az I2S meghajto altal beallitott APLL nevleges erteke: f = xtal * N / 65536 / ((o_div+2)*2),
 * N = (4 + sdm2) * 65536 + sdm1 * 256 + sdm0. A frekvencia N-nel aranyos. */
static void apll_init(audio_t *a)
{
    uint32_t odiv, s0, s1, s2;
    clk_ll_apll_get_config(&odiv, &s0, &s1, &s2);
    a->apll_odiv = odiv;
    a->apll_last = (int32_t)(s2 << 16 | s1 << 8 | s0);
    a->apll_n0 = 4.0 * 65536 + a->apll_last;
    a->apll_acc = 0;
    printf("I2S: APLL %.6f MHz, hangolva a PTP orahoz (bitpontos kimenet, resampler nelkul)\n",
           (double)rtc_clk_xtal_freq_get() * a->apll_n0 / 65536.0 / ((odiv + 2) * 2));
}

/* rel: a nevleges frekvencia szorzoja (1 + korrekcio) */
static void apll_set(audio_t *a, double rel)
{
    double want = a->apll_n0 * rel - 4.0 * 65536 + a->apll_acc;
    int32_t v = (int32_t)lround(want);
    a->apll_acc = want - v;
    if (v == a->apll_last || v < 0 || v >= 64 << 16) return;
    /* Csak a tortreszes oszto regiszterei: a clk_ll_apll_set_config SDM_STOP lepese minden
     * irasnal kb. 50 us-ra kikapcsolja a tortreszt (-8 % frekvencia), ami 5 ms-onkent irva
     * -840 ppm atlagos eltolast es fazisugrast okozott (mert, 2026-12-04). Igy az SDM
     * folyamatosan fut, az uj ertek azonnal ervenyes (mert: parancs = mert frekvencia +/- 1 ppm). */
    REGI2C_WRITE_MASK(I2C_APLL, I2C_APLL_DSDM2, (uint32_t)v >> 16);
    REGI2C_WRITE_MASK(I2C_APLL, I2C_APLL_DSDM1, ((uint32_t)v >> 8) & 0xFF);
    REGI2C_WRITE_MASK(I2C_APLL, I2C_APLL_DSDM0, (uint32_t)v & 0xFF);
    a->apll_last = v;
}

/* ---- DMA ---- */

/* DMA megszakitas: egy puffer elfogyott, a feladat ujratoltheti */
static IRAM_ATTR bool on_sent(i2s_chan_handle_t h, i2s_event_data_t *e, void *ctx)
{
    (void)h;
    audio_t *a = ctx;
    dma_evt_t ev = { e->dma_buf, esp_timer_get_time() };
    BaseType_t woken = pdFALSE;
    xQueueSendFromISR(a->q, &ev, &woken);
    return woken == pdTRUE;
}

static void flush(audio_t *a, void *buf)
{
    esp_cache_msync(buf, a->bytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
}

static void silence(audio_t *a, void *buf)
{
    memset(buf, 0, a->bytes);
    flush(a, buf);
}

/* A media ora (PTP) vagy a helyi ora mintaban, egesz es tortresz (a kvantalasi zaj nelkul). */
static int64_t now_samples(const audio_t *a, int mode, double *frac)
{
    int64_t ns = mode == JB_PTP ? ptp_now_ns() : -1;
    if (ns < 0) ns = esp_timer_get_time() * 1000;
    const int64_t sec = ns / 1000000000, rem = ns % 1000000000;
    const int64_t sub = rem * (int64_t)a->rate;          /* < 1e9 * 96000, elfer */
    *frac = (double)(sub % 1000000000) * 1e-9;
    return sec * a->rate + sub / 1000000000;
}

/* Automatikus link offset: a feltoltott puffer a teljes DMA-gyurun at szol (nbuf puffer,
 * resamplerrel annak fel ablaka is), plusz 0,1 ms feladat-kesleltetes; ehhez egy csomagnyi
 * ido, a mert legnagyobb atvitel, a jitter szerinti tartalek es 0,25 ms; 0,25 ms-ra kerekitve.
 * Ha keves, a kesve erkezo csomagok 1 ms-onkent emelik (audio_thread). */
static double auto_link(const audio_t *a, const jb_stats_t *js)
{
    double out = ((double)a->nbuf * a->frames + (a->apll ? 0 : TAPS)) * 1000.0 / a->rate + 0.1;
    double pkt = (js->pkt_frames ? js->pkt_frames : a->rate / 1000) * 1000.0 / a->rate;
    double L = out + pkt + js->transit_ms + fmax(0.25, 3.0 * js->jitter_ms) + 0.25;
    return fmin(ceil(L * 4.0) / 4.0, MAX_LINK_MS);
}

/* Egy puffer kitoltese a pos poziciotol, r aranyban (APLL modban r = 1, egesz pozicio). */
static uint64_t fill(audio_t *a, int32_t *out, int64_t pos_i, double pos_f, double r)
{
    if (a->apll) {
        int missing = jb_read(a->jb, pos_i, a->frames, a->src);
        for (size_t i = 0; i < a->frames; i++)
            for (unsigned c = 0; c < OCH; c++)
                out[i * OCH + c] = (int32_t)((uint32_t)a->src[i * a->ich + c % a->ich] << 8);
        return (uint64_t)missing;
    }
    const size_t need = (size_t)ceil(a->frames * r + pos_f) + TAPS + 1;
    int missing = jb_read(a->jb, pos_i - (HALF - 1), need, a->src);
    double p = pos_f + (HALF - 1);
    for (size_t i = 0; i < a->frames; i++, p += r) {
        size_t k = (size_t)p;
        double fp = (p - (double)k) * PHASES;
        int ph = (int)fp < PHASES ? (int)fp : PHASES - 1;
        float fa = (float)(fp - ph);
        const float *c0 = &a->tab[ph * TAPS], *c1 = c0 + TAPS;
        const int32_t *s = &a->src[(k - (HALF - 1)) * a->ich];
        for (unsigned c = 0; c < a->nval; c++) {
            float s0 = 0, s1 = 0;
            for (int j = 0; j < TAPS; j++) {
                float v = (float)s[j * a->ich + c];
                s0 += v * c0[j];
                s1 += v * c1[j];
            }
            a->val[c] = s0 + (s1 - s0) * fa;
        }
        for (unsigned c = 0; c < OCH; c++) {
            long q = lrintf(a->val[c % a->ich]);
            q = q > 8388607 ? 8388607 : q < -8388608 ? -8388608 : q;
            out[i * OCH + c] = (int32_t)((uint32_t)q << 8);
        }
    }
    return (uint64_t)missing;
}

static void *audio_thread(void *arg)
{
    audio_t *a = arg;
    const double rate = a->rate, dt = a->frames / rate;
    int synced = 0, first = 1, mode = JB_PTP;
    unsigned tick = 0;
    uint32_t gen = 0;
    int64_t pos_i = 0, off0 = 0;   /* a puffer elejen szolo stream-pozicio egesz resze; eltolas */
    double pos_f = 0, offd = 0;
    double L = 0, ratio = 1, icorr = 0, ef = 0, t_sync = 0, t_win = 0, r = 1;
    uint64_t late0 = 0, resyncs = 0, missing = 0, xruns = 0;
    int64_t ready_since = 0;       /* az elso indulas elotti meresi ido kezdete */
    dma_evt_t ev;

    while (a->run) {
        if (xQueueReceive(a->q, &ev, pdMS_TO_TICKS(200)) != pdTRUE) {
            synced = 0;
            continue;
        }
        const int64_t deadline = ev.t_us + (int64_t)a->lead_us;   /* ekkor szol az elso keret */
        jb_stats_t js;
        jb_stats(a->jb, &js);
        if (js.ready && first && !ready_since) ready_since = ev.t_us;
        if (!js.ready || (first && ev.t_us - ready_since < (int64_t)(STARTUP_S * 1e6))) {
            if (!js.ready) ready_since = 0;
            synced = 0;
            silence(a, ev.buf);
            pthread_mutex_lock(&a->lock);
            a->st.synced = 0;
            pthread_mutex_unlock(&a->lock);
            continue;
        }
        if (esp_timer_get_time() > deadline - 50) {  /* mar szol: nem irunk bele */
            xruns += synced;                          /* indulaskor a sorban maradt esemenyek nem szamitanak */
            synced = 0;
            continue;
        }

        if (synced && js.gen != gen) synced = 0;
        if (!synced) mode = js.mode;
        double frac;
        const int64_t t0 = esp_timer_get_time();
        const int64_t now = now_samples(a, mode, &frac);
        const int64_t t1 = esp_timer_get_time();
        const double ahead = ((double)deadline - 0.5 * (double)(t0 + t1)) * rate * 1e-6 + frac;

        if (synced) {
            /* hiba = a puffer elejen szolo pozicio - cel = pos - (most + ahead - off - L) */
            double err = (double)(pos_i - now + off0) + pos_f - ahead + offd + L;
            if (fabs(err) > RESYNC_MS * rate / 1000.0) synced = 0;
            else {
                t_sync += dt;
                const double tau = TAU_FAST + (TAU_SLOW - TAU_FAST) * fmin(1.0, t_sync / TAU_RAMP);
                ef += (err - ef) * dt / TAU_FILT;
                icorr = fmax(-MAX_CORR, fmin(MAX_CORR, icorr + ef * dt / (4.0 * tau * tau * rate)));
                ratio = 1.0 + fmax(-MAX_CORR, fmin(MAX_CORR, -(ef / (rate * tau) + icorr)));

                if ((t_win += dt) >= 1.0) {
                    t_win = 0;
                    if (a->link_req <= 0 && t_sync >= GRACE_S && js.late > late0) {
                        /* kesve erkezo csomagok: a link offset novelese */
                        double nl = fmin(MAX_LINK_MS, fmax(a->link_ms + 1.0, auto_link(a, &js)));
                        if (nl > a->link_ms) {
                            int hard = nl - a->link_ms > 5.0;
                            a->link_ms = nl;
                            fprintf(stderr, "audio: kesve erkezo csomagok, link offset: %.1f ms%s\n",
                                    nl, hard ? " (ujraszinkron)" : "");
                            if (hard) synced = 0;
                        }
                    } else if (a->link_req <= 0 && !a->settled && t_sync >= SETTLE_S) {
                        /* egyszeri beallas: az indulasi meres kiugrasa mar nincs az ablakban */
                        a->settled = 1;
                        double nl = auto_link(a, &js);
                        if (nl < a->link_ms - 0.5) {
                            printf("audio: link offset %.1f -> %.1f ms (a mert atvitel szerint)\n",
                                   a->link_ms, nl);
                            a->link_ms = nl;
                        }
                    }
                    late0 = js.late;
                }
            }
        }
        if (!synced) {
            if (a->link_req > 0) a->link_ms = a->link_req;
            else a->link_ms = fmax(a->link_ms, auto_link(a, &js));
            L = a->link_ms * rate / 1000.0;
            mode = js.mode;
            off0 = js.off;
            offd = 0;
            const double start = (double)(now - off0) - L + ahead;
            pos_i = (int64_t)floor(start + (a->apll ? 0.5 : 0.0));
            pos_f = a->apll ? 0.0 : start - (double)pos_i;
            ef = t_sync = t_win = 0;
            ratio = 1.0 - icorr;           /* a tanult elteres megmarad */
            resyncs += !first;
            first = 0;
            gen = js.gen;
            late0 = js.late;
            synced = 1;
        }

        /* a link offset es az erkezesi modu eltolas valtozasat elorecsatoljuk */
        double move = 0, L0 = L, step = LINK_SLEW * a->frames;
        L += fmax(-step, fmin(step, a->link_ms * rate / 1000.0 - L));
        move -= L - L0;
        if (js.off != off0) {
            double tgt = (double)(js.off - off0), o0 = offd;
            if (fabs(tgt - offd) > RESYNC_MS * rate / 1000.0) { synced = 0; silence(a, ev.buf); continue; }
            offd += (tgt - offd) * dt / 2.0;
            move -= offd - o0;
        }
        r = fmax(1.0 - 2 * MAX_CORR, fmin(1.0 + 2 * MAX_CORR, ratio + move / a->frames));

        if (a->apll) {
            /* r > 1: gyorsabban kell fogyasztani -> gyorsabb DAC ora; PTP-ben a PHC korrekcioja
             * (ugyanaz a kristaly) elorecsatolva */
            if (tick++ % APLL_EVERY == 0)
                apll_set(a, r * (mode == JB_PTP ? 1.0 + ptp_freq_ppb() * 1e-9 : 1.0));
            missing += fill(a, ev.buf, pos_i, 0.0, 1.0);
            pos_i += (int64_t)a->frames;
            jb_release(a->jb, pos_i);
        } else {
            const size_t need = (size_t)ceil(a->frames * r + pos_f) + TAPS + 1;
            if (need > a->src_cap) { synced = 0; silence(a, ev.buf); continue; }
            missing += fill(a, ev.buf, pos_i, pos_f, r);
            double adv = pos_f + a->frames * r;
            pos_i += (int64_t)floor(adv);
            pos_f = adv - floor(adv);
            jb_release(a->jb, pos_i - HALF);
        }
        flush(a, ev.buf);
        if (esp_timer_get_time() > deadline) {    /* kesve keszult el: reszben a regi adat szolt */
            xruns++;
            synced = 0;
        }

        pthread_mutex_lock(&a->lock);
        a->st.synced = synced;
        a->st.link_ms = L * 1000.0 / rate;
        a->st.err_us = ef / rate * 1e6;
        a->st.ppm = (r - 1.0) * 1e6;
        a->st.xruns = xruns;
        a->st.resyncs = resyncs;
        a->st.missing = missing;
        pthread_mutex_unlock(&a->lock);
    }
    return NULL;
}

audio_t *audio_start(jb_t *jb, uint32_t rate, uint8_t channels, const char *dev, double link_ms)
{
    (void)dev;
    audio_t *a = calloc(1, sizeof(*a));
    if (!a) return NULL;
    a->jb = jb;
    a->rate = rate;
    a->ich = channels;
    a->nval = channels < OCH ? channels : OCH;
    a->link_req = link_ms;
    a->nbuf = CONFIG_AES67_I2S_BUFS;
#ifdef CONFIG_AES67_I2S_APLL_TUNE
    a->apll = 1;
#endif
    pthread_mutex_init(&a->lock, NULL);
    a->q = xQueueCreate(a->nbuf + 2, sizeof(dma_evt_t));
    if (!a->q) goto fail;

    /* a puffer a 64 B-os cache-sorhoz igazodik (8 B/keret): 8 tobbszorose */
    size_t want = (size_t)CONFIG_AES67_I2S_FRAMES * rate / 48000;
    i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    cc.dma_desc_num = a->nbuf;
    cc.dma_frame_num = want < 16 ? 16 : (want + 4) / 8 * 8;
    i2s_std_config_t sc = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(rate),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = CONFIG_AES67_I2S_BCK_GPIO,
            .ws   = CONFIG_AES67_I2S_WS_GPIO,
            .dout = CONFIG_AES67_I2S_DOUT_GPIO,
            .din  = I2S_GPIO_UNUSED,
        },
    };
    sc.clk_cfg.clk_src = I2S_CLK_SRC_APLL;        /* pontos 64 fs bitora, kis jitter, hangolhato */
    i2s_event_callbacks_t cb = { .on_sent = on_sent };
    i2s_chan_info_t info = { 0 };
    esp_err_t e = i2s_new_channel(&cc, &a->tx, NULL);
    if (e == ESP_OK) e = i2s_channel_init_std_mode(a->tx, &sc);
    if (e == ESP_OK) e = i2s_channel_get_info(a->tx, &info);
    if (e != ESP_OK) {
        fprintf(stderr, "audio: I2S hiba: %s\n", esp_err_to_name(e));
        goto fail;
    }
    a->bytes = info.total_dma_buf_size / a->nbuf;  /* a meghajto altal tenylegesen foglalt meret */
    a->frames = a->bytes / (OCH * sizeof(int32_t));
    a->lead_us = (double)(a->nbuf - 1) * a->frames * 1e6 / rate;
    a->src_cap = (size_t)(a->frames * (1.0 + 2 * MAX_CORR)) + TAPS + 8;
    a->src = calloc(a->src_cap * a->ich, sizeof(int32_t));
    a->val = calloc(a->ich, sizeof(float));
    a->tab = a->apll ? NULL : make_table();
    if (!a->src || !a->val || (!a->apll && !a->tab)) goto fail;
    e = i2s_channel_register_event_callback(a->tx, &cb, a);
    if (e == ESP_OK) e = i2s_channel_enable(a->tx);
    if (e != ESP_OK) {
        fprintf(stderr, "audio: I2S hiba: %s\n", esp_err_to_name(e));
        goto fail;
    }
    a->enabled = 1;
    printf("I2S: BCK GPIO%d, LRCK GPIO%d, DIN GPIO%d; 32 bit Philips, %u Hz, %u csatorna, "
           "DMA %u x %u keret (%.2f ms)\n", CONFIG_AES67_I2S_BCK_GPIO, CONFIG_AES67_I2S_WS_GPIO,
           CONFIG_AES67_I2S_DOUT_GPIO, (unsigned)rate, OCH, (unsigned)a->nbuf, (unsigned)a->frames,
           a->nbuf * a->frames * 1000.0 / rate);
    if (a->apll) apll_init(a);
    else printf("I2S: resampler a PTP orahoz (bitpontos APLL-hangolas kikapcsolva)\n");
    if (a->ich != OCH)
        printf("I2S: a stream %u csatornas, a DAC %u: lekepezes (c mod %u)\n", a->ich, OCH, a->ich);
    a->run = 1;
    a->have_thread = thread_start(&a->th, audio_thread, a, 70) == 0;
    if (a->have_thread) return a;
fail:
    a->run = 0;
    audio_stop(a);
    return NULL;
}

void audio_stop(audio_t *a)
{
    if (!a) return;
    a->run = 0;
    if (a->have_thread) pthread_join(a->th, NULL);
    if (a->apll && a->enabled) {                  /* nevleges APLL vissza */
        a->apll_acc = 0;
        apll_set(a, 1.0);
    }
    if (a->enabled) i2s_channel_disable(a->tx);
    if (a->tx) i2s_del_channel(a->tx);
    if (a->q) vQueueDelete(a->q);
    free(a->src); free(a->val); free(a->tab);
    pthread_mutex_destroy(&a->lock);
    free(a);
}

void audio_get_stats(audio_t *a, audio_stats_t *out)
{
    pthread_mutex_lock(&a->lock);
    *out = a->st;
    pthread_mutex_unlock(&a->lock);
}
