/*
 * A kód mesterséges intelligencia segítségével készült. Ezt az egyetemi szabályzatnak megfelelően itt jelölöm. [AI1]
 * A PTP kliens (ptp_esp.c) es a management (ptp_mgmt.c) kozos belso allapota.
 * Mindkettot kizarolag a PTP szal hasznalja.
 */
#ifndef PTP_PRIV_H
#define PTP_PRIV_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <sys/socket.h>

#define PTP_GROUP      0xE0000181u      /* 224.0.1.129: minden uzenet, kiveve a peer delay-t */
#define PDELAY_GROUP   0xE000006Bu      /* 224.0.0.107: peer delay (1588 D.3) */
#define EV_PORT        319
#define GEN_PORT       320
#define NFM            4                /* nyilvantartott idegen timeTransmitterek */

enum {                                  /* messageType (1588 13.3.2.2) */
    SYNC = 0x0, DELAY_REQ = 0x1, PDELAY_REQ = 0x2, PDELAY_RESP = 0x3,
    FOLLOW_UP = 0x8, DELAY_RESP = 0x9, PDELAY_RESP_FU = 0xA, ANNOUNCE = 0xB,
    SIGNALING = 0xC, MANAGEMENT = 0xD,
};
enum {                                  /* portState (1588 8.2.5.3.1) */
    PS_INITIALIZING = 1, PS_FAULTY, PS_DISABLED, PS_LISTENING, PS_PRE_MASTER, PS_MASTER,
    PS_PASSIVE, PS_UNCALIBRATED, PS_SLAVE,
};

typedef struct {                        /* idegen timeTransmitter (foreignMasterDS) */
    uint8_t  port[10], gm[8];
    uint8_t  p1, cls, acc, p2;
    uint16_t var, steps;
    int8_t   logint;
    int      cnt;
    int64_t  t_last, t_prev;            /* az utolso ket Announce erkezese (esp_timer, us) */
} fm_t;

typedef struct {
    /* beallitasok (menuconfig, management) */
    uint8_t  me[10];                    /* portIdentity: EUI-64 + port 1 */
    int      domain, p2p, disabled;
    int8_t   log_announce, log_pdelay;
    uint8_t  ann_timeout, priority1, priority2;
    char     user_desc[64];

    /* timeTransmitter-valasztas */
    fm_t     fm[NFM];
    int      have_master;
    fm_t     parent;                    /* a kivalasztott timeTransmitter adatai */
    int64_t  master_seen;
    int16_t  utc_offset;                /* a timeTransmitter Announce-abol (timePropertiesDS) */
    uint8_t  tp_flags, time_source;

    /* Sync, E2E es P2P kesleltetes */
    uint16_t sync_seq;
    int8_t   sync_log;                  /* a timeTransmitter Sync-intervalluma (logMessageInterval) */
    int      sync_wait, have_sync;
    int64_t  sync_t2, sync_corr;
    int64_t  t1, t2, c;                 /* utolso Sync: t2 - t1 - c = offset + utkesleltetes */
    uint16_t dreq_seq, ipid;
    int      dreq_pending;
    int64_t  t3, dreq_next;
    int8_t   dreq_log;
    uint16_t pd_seq;
    int      pd_state;                  /* 0 nincs, 1 Pdelay_Resp-re var, 2 Follow_Up-ra var */
    int64_t  pd_t1, pd_t2, pd_t4, pd_corr, pd_next;
    uint8_t  pd_peer[10];
    int64_t  dly[9], delay;             /* mean path delay (E2E) vagy peer delay (P2P), median */
    int      ndly, idly;

    /* szervo */
    int      state;                     /* 0 nincs minta, 1 frekvenciabecsles, 2 kovetes */
    int64_t  x0, tl0, last_t2, step_guard;
    double   freq, dev, t_lock;
    int      outl;
    int64_t  next_log;
} ptp_state_t;

extern ptp_state_t ptp;
extern int g_fd_gen;

int  ptp_port_state(void);
void ptp_port_reset(void);              /* timeTransmitter-valasztas es szervo ujrakezdese */
void ptp_mgmt_handle(const uint8_t *b, size_t n, const struct sockaddr_in *from);

/* big-endian mezok */
static inline void put16(uint8_t *p, uint32_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
static inline void put32(uint8_t *p, uint32_t v) { put16(p, v >> 16); put16(p + 2, v); }
static inline void put64(uint8_t *p, uint64_t v) { put32(p, (uint32_t)(v >> 32)); put32(p + 4, (uint32_t)v); }
static inline void put_ts(uint8_t *p, int64_t ns)            /* Timestamp: 48 bit s, 32 bit ns */
{
    const uint64_t sec = (uint64_t)(ns / 1000000000);
    put16(p, (uint32_t)(sec >> 32));
    put32(p + 2, (uint32_t)sec);
    put32(p + 6, (uint32_t)(ns % 1000000000));
}
static inline int64_t get_be(const uint8_t *p, int n)
{
    uint64_t v = 0;
    while (n--) v = v << 8 | *p++;
    return (int64_t)v;
}

/* PTP fejlec (1588 13.3), a sajat portIdentity-vel */
static inline void ptp_header(uint8_t *p, uint8_t type, uint16_t len, uint8_t flags0, uint16_t seq,
                              uint8_t control, int8_t logint, int64_t corr_ns)
{
    memset(p, 0, 34);
    p[0] = type;
    p[1] = 2;
    put16(p + 2, len);
    p[4] = (uint8_t)ptp.domain;
    p[6] = flags0;
    put64(p + 8, (uint64_t)(corr_ns * 65536));
    memcpy(p + 20, ptp.me, 10);
    put16(p + 30, seq);
    p[32] = control;
    p[33] = (uint8_t)logint;
}

#endif
