/*
 * A kód mesterséges intelligencia segítségével készült. Ezt az egyetemi szabályzatnak megfelelően itt jelölöm. [AI1]
 * PTP management uzenetek (IEEE 1588-2008 15. fejezet; AES67 A.2.1, A.2.3).
 *
 * Fogadas: a 320-as porton, a celzott portIdentity a mienk vagy a helyettesito (csupa 1).
 * Valasz: a 224.0.1.129:320 csoportra (DSCP 0, TTL 1), es ha a keres nem a 320-as portrol
 * jott (pl. kozvetlen eszkoz), a kuldonek unicastban is.
 *
 *   GET:     NULL_MANAGEMENT, CLOCK_DESCRIPTION (profileIdentity 00-0B-5E-00-01-00, A.2.1),
 *            USER_DESCRIPTION, DEFAULT/CURRENT/PARENT/TIME_PROPERTIES/PORT_DATA_SET, PRIORITY1/2,
 *            DOMAIN, SLAVE_ONLY, LOG_ANNOUNCE_INTERVAL, ANNOUNCE_RECEIPT_TIMEOUT,
 *            LOG_SYNC_INTERVAL, VERSION_NUMBER, TIME, CLOCK_ACCURACY, UTC/TRACEABILITY/
 *            TIMESCALE_PROPERTIES, DELAY_MECHANISM, LOG_MIN_PDELAY_REQ_INTERVAL
 *   SET:     USER_DESCRIPTION, PRIORITY1/2, LOG_ANNOUNCE_INTERVAL (0-4),
 *            ANNOUNCE_RECEIPT_TIMEOUT (2-10), LOG_MIN_PDELAY_REQ_INTERVAL (0-5)
 *   COMMAND: ENABLE_PORT, DISABLE_PORT
 * Minden masra MANAGEMENT_ERROR_STATUS (NOT_SUPPORTED, NOT_SETABLE, NO_SUCH_ID, ...).
 */
#include "aes67.h"
#include "net.h"
#include "ptp_priv.h"

#include <stdio.h>
#include <arpa/inet.h>
#include <sys/socket.h>

enum { GET = 0, SET = 1, RESPONSE = 2, COMMAND = 3, ACKNOWLEDGE = 4 };
enum { TLV_MANAGEMENT = 0x0001, TLV_ERROR = 0x0002 };
enum {                                  /* managementErrorId (1588 15.5.4.4) */
    ERR_RESPONSE_TOO_BIG = 0x0001, ERR_NO_SUCH_ID = 0x0002, ERR_WRONG_LENGTH = 0x0003,
    ERR_WRONG_VALUE = 0x0004, ERR_NOT_SETABLE = 0x0005, ERR_NOT_SUPPORTED = 0x0006,
};
enum {                                  /* managementId (1588 15.5.2.3, 40. tablazat) */
    NULL_MANAGEMENT = 0x0000, CLOCK_DESCRIPTION = 0x0001, USER_DESCRIPTION = 0x0002,
    SAVE_IN_NON_VOLATILE_STORAGE = 0x0003, RESET_NON_VOLATILE_STORAGE = 0x0004, INITIALIZE = 0x0005,
    FAULT_LOG = 0x0006, FAULT_LOG_RESET = 0x0007,
    DEFAULT_DATA_SET = 0x2000, CURRENT_DATA_SET = 0x2001, PARENT_DATA_SET = 0x2002,
    TIME_PROPERTIES_DATA_SET = 0x2003, PORT_DATA_SET = 0x2004, PRIORITY1 = 0x2005,
    PRIORITY2 = 0x2006, DOMAIN = 0x2007, SLAVE_ONLY = 0x2008, LOG_ANNOUNCE_INTERVAL = 0x2009,
    ANNOUNCE_RECEIPT_TIMEOUT = 0x200A, LOG_SYNC_INTERVAL = 0x200B, VERSION_NUMBER = 0x200C,
    ENABLE_PORT = 0x200D, DISABLE_PORT = 0x200E, TIME = 0x200F, CLOCK_ACCURACY = 0x2010,
    UTC_PROPERTIES = 0x2011, TRACEABILITY_PROPERTIES = 0x2012, TIMESCALE_PROPERTIES = 0x2013,
    UNICAST_NEGOTIATION_ENABLE = 0x2014, PATH_TRACE_LIST = 0x2015, PATH_TRACE_ENABLE = 0x2016,
    GRANDMASTER_CLUSTER_TABLE = 0x2017, UNICAST_MASTER_TABLE = 0x2018,
    UNICAST_MASTER_MAX_TABLE_SIZE = 0x2019, ACCEPTABLE_MASTER_TABLE = 0x201A,
    ACCEPTABLE_MASTER_TABLE_ENABLED = 0x201B, ACCEPTABLE_MASTER_MAX_TABLE_SIZE = 0x201C,
    ALTERNATE_MASTER = 0x201D, ALTERNATE_TIME_OFFSET_ENABLE = 0x201E,
    ALTERNATE_TIME_OFFSET_NAME = 0x201F, ALTERNATE_TIME_OFFSET_MAX_KEY = 0x2020,
    ALTERNATE_TIME_OFFSET_PROPERTIES = 0x2021,
    TRANSPARENT_CLOCK_DEFAULT_DATA_SET = 0x4000, TRANSPARENT_CLOCK_PORT_DATA_SET = 0x4001,
    PRIMARY_DOMAIN = 0x4002, DELAY_MECHANISM = 0x6000, LOG_MIN_PDELAY_REQ_INTERVAL = 0x6001,
};

static const uint8_t PROFILE_ID[6] = { 0x00, 0x0B, 0x5E, 0x00, 0x01, 0x00 };   /* AES67 A.2.1 */

/* PTPText: hossz + szoveg; visszaadja a beirt bajtokat */
static size_t put_text(uint8_t *p, const char *s)
{
    size_t n = strlen(s);
    if (n > 255) n = 255;
    p[0] = (uint8_t)n;
    memcpy(p + 1, s, n);
    return n + 1;
}

static void put_quality_self(uint8_t *p)          /* clockQuality: timeReceiver-only ora */
{
    p[0] = 255;                                   /* clockClass */
    p[1] = 0xFE;                                  /* clockAccuracy: ismeretlen */
    put16(p + 2, 0xFFFF);                         /* offsetScaledLogVariance */
}

/* GET adatmezo. > 0: hossz, < 0: -hibakod. */
static int get_data(uint16_t id, uint8_t *d)
{
    uint8_t mac[6];
    char txt[96];
    size_t n = 0;
    const int64_t off = ptp_offset();
    switch (id) {
    case NULL_MANAGEMENT:
        return 0;
    case CLOCK_DESCRIPTION: {
        const uint32_t ip = net_ip();
        net_hwaddr(mac);
        put16(d, 0x8000);                         /* clockType: ordinary clock */
        n = 2 + put_text(d + 2, "IEEE 802.3");
        put16(d + n, 6);
        memcpy(d + n + 2, mac, 6);
        n += 8;
        put16(d + n, 1);                          /* networkProtocol: UDP/IPv4 */
        put16(d + n + 2, 4);
        memcpy(d + n + 4, &ip, 4);
        n += 8;
        memcpy(d + n, mac, 3);                    /* manufacturerIdentity: az OUI */
        d[n + 3] = 0;
        n += 4;
        snprintf(txt, sizeof(txt), ";aes67rx-esp32p4;%02X%02X%02X%02X%02X%02X",
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
        n += put_text(d + n, txt);
        n += put_text(d + n, ";ESP-IDF " IDF_VER ";aes67rx-esp32p4");
        n += put_text(d + n, ptp.user_desc);
        memcpy(d + n, PROFILE_ID, 6);
        return (int)(n + 6);
    }
    case USER_DESCRIPTION:
        return (int)put_text(d, ptp.user_desc);
    case DEFAULT_DATA_SET:
        d[0] = 0x03;                              /* TSC (ketlepeses) | SO (timeReceiver-only) */
        d[1] = 0;
        put16(d + 2, 1);                          /* numberPorts */
        d[4] = ptp.priority1;
        put_quality_self(d + 5);
        d[9] = ptp.priority2;
        memcpy(d + 10, ptp.me, 8);
        d[18] = (uint8_t)ptp.domain;
        d[19] = 0;
        return 20;
    case CURRENT_DATA_SET:
        put16(d, ptp.have_master ? ptp.parent.steps + 1u : 0);
        put64(d + 2, (uint64_t)(off * 65536));
        put64(d + 10, (uint64_t)(ptp.delay * 65536));
        return 18;
    case PARENT_DATA_SET:
        memcpy(d, ptp.have_master ? ptp.parent.port : ptp.me, 10);
        d[10] = 0;                                /* PS: nincs szulo-statisztika */
        d[11] = 0;
        put16(d + 12, 0xFFFF);                    /* observedParentOffsetScaledLogVariance */
        put32(d + 14, 0x7FFFFFFF);                /* observedParentClockPhaseChangeRate */
        if (ptp.have_master) {
            d[18] = ptp.parent.p1;
            d[19] = ptp.parent.cls;
            d[20] = ptp.parent.acc;
            put16(d + 21, ptp.parent.var);
            d[23] = ptp.parent.p2;
            memcpy(d + 24, ptp.parent.gm, 8);
        } else {
            d[18] = ptp.priority1;
            put_quality_self(d + 19);
            d[23] = ptp.priority2;
            memcpy(d + 24, ptp.me, 8);
        }
        return 32;
    case TIME_PROPERTIES_DATA_SET:
        put16(d, (uint16_t)ptp.utc_offset);
        d[2] = ptp.tp_flags;
        d[3] = ptp.time_source;
        return 4;
    case PORT_DATA_SET:
        memcpy(d, ptp.me, 10);
        d[10] = (uint8_t)ptp_port_state();
        d[11] = (uint8_t)(ptp.p2p ? 0x7F : ptp.dreq_log);
        put64(d + 12, ptp.p2p ? (uint64_t)(ptp.delay * 65536) : 0);
        d[20] = (uint8_t)ptp.log_announce;
        d[21] = ptp.ann_timeout;
        d[22] = (uint8_t)ptp.sync_log;
        d[23] = ptp.p2p ? 2 : 1;                  /* delayMechanism: E2E 1, P2P 2 */
        d[24] = (uint8_t)ptp.log_pdelay;
        d[25] = 2;                                /* versionNumber */
        return 26;
    case PRIORITY1:                d[0] = ptp.priority1; d[1] = 0; return 2;
    case PRIORITY2:                d[0] = ptp.priority2; d[1] = 0; return 2;
    case DOMAIN:                   d[0] = (uint8_t)ptp.domain; d[1] = 0; return 2;
    case SLAVE_ONLY:               d[0] = 1; d[1] = 0; return 2;
    case LOG_ANNOUNCE_INTERVAL:    d[0] = (uint8_t)ptp.log_announce; d[1] = 0; return 2;
    case ANNOUNCE_RECEIPT_TIMEOUT: d[0] = ptp.ann_timeout; d[1] = 0; return 2;
    case LOG_SYNC_INTERVAL:        d[0] = (uint8_t)ptp.sync_log; d[1] = 0; return 2;
    case VERSION_NUMBER:           d[0] = 2; d[1] = 0; return 2;
    case CLOCK_ACCURACY:           d[0] = 0xFE; d[1] = 0; return 2;
    case DELAY_MECHANISM:          d[0] = ptp.p2p ? 2 : 1; d[1] = 0; return 2;
    case LOG_MIN_PDELAY_REQ_INTERVAL: d[0] = (uint8_t)ptp.log_pdelay; d[1] = 0; return 2;
    case TIME: {
        const int64_t ns = ptp_now_ns();
        if (ns < 0) return -ERR_NOT_SUPPORTED;
        put_ts(d, ns);
        return 10;
    }
    case UTC_PROPERTIES:
        put16(d, (uint16_t)ptp.utc_offset);
        d[2] = ptp.tp_flags & 0x07;               /* LI_61, LI_59, UTCV */
        d[3] = 0;
        return 4;
    case TRACEABILITY_PROPERTIES:  d[0] = ptp.tp_flags & 0x30; d[1] = 0; return 2;
    case TIMESCALE_PROPERTIES:     d[0] = ptp.tp_flags & 0x08; d[1] = ptp.time_source; return 2;
    case SAVE_IN_NON_VOLATILE_STORAGE: case RESET_NON_VOLATILE_STORAGE: case INITIALIZE:
    case FAULT_LOG: case FAULT_LOG_RESET: case ENABLE_PORT: case DISABLE_PORT:
    case UNICAST_NEGOTIATION_ENABLE: case PATH_TRACE_LIST: case PATH_TRACE_ENABLE:
    case GRANDMASTER_CLUSTER_TABLE: case UNICAST_MASTER_TABLE: case UNICAST_MASTER_MAX_TABLE_SIZE:
    case ACCEPTABLE_MASTER_TABLE: case ACCEPTABLE_MASTER_TABLE_ENABLED:
    case ACCEPTABLE_MASTER_MAX_TABLE_SIZE: case ALTERNATE_MASTER: case ALTERNATE_TIME_OFFSET_ENABLE:
    case ALTERNATE_TIME_OFFSET_NAME: case ALTERNATE_TIME_OFFSET_MAX_KEY:
    case ALTERNATE_TIME_OFFSET_PROPERTIES: case TRANSPARENT_CLOCK_DEFAULT_DATA_SET:
    case TRANSPARENT_CLOCK_PORT_DATA_SET: case PRIMARY_DOMAIN:
        return -ERR_NOT_SUPPORTED;
    default:
        return -ERR_NO_SUCH_ID;
    }
}

/* SET: 0 = ok (a valasz az uj ertek GET-je), < 0: -hibakod */
static int set_data(uint16_t id, const uint8_t *v, size_t n)
{
    switch (id) {
    case NULL_MANAGEMENT:
        return 0;
    case USER_DESCRIPTION:
        if (n < 1 || n < 1u + v[0]) return -ERR_WRONG_LENGTH;
        if (v[0] >= sizeof(ptp.user_desc)) return -ERR_WRONG_VALUE;
        memcpy(ptp.user_desc, v + 1, v[0]);
        ptp.user_desc[v[0]] = 0;
        return 0;
    case PRIORITY1: case PRIORITY2: case LOG_ANNOUNCE_INTERVAL: case ANNOUNCE_RECEIPT_TIMEOUT:
    case LOG_MIN_PDELAY_REQ_INTERVAL:
        if (n < 2) return -ERR_WRONG_LENGTH;
        break;
    default: {
        uint8_t tmp[160];
        const int r = get_data(id, tmp);         /* letezo, de nem allithato vagy nem tamogatott */
        return r < 0 ? r : -ERR_NOT_SETABLE;
    }
    }
    const int8_t s = (int8_t)v[0];
    switch (id) {
    case PRIORITY1: ptp.priority1 = v[0]; return 0;
    case PRIORITY2: ptp.priority2 = v[0]; return 0;
    case LOG_ANNOUNCE_INTERVAL:
        if (s < 0 || s > 4) return -ERR_WRONG_VALUE;     /* A.2.2: 0..4 */
        ptp.log_announce = s;
        return 0;
    case ANNOUNCE_RECEIPT_TIMEOUT:
        if (v[0] < 2 || v[0] > 10) return -ERR_WRONG_VALUE;  /* A.2.2: 2..10 */
        ptp.ann_timeout = v[0];
        return 0;
    default:                                      /* LOG_MIN_PDELAY_REQ_INTERVAL */
        if (s < 0 || s > 5) return -ERR_WRONG_VALUE;     /* A.2.2: 0..5 */
        ptp.log_pdelay = s;
        return 0;
    }
}

static int command(uint16_t id)
{
    switch (id) {
    case NULL_MANAGEMENT:
        return 0;
    case ENABLE_PORT:
        if (ptp.disabled) printf("PTP: port engedelyezve (management)\n");
        ptp.disabled = 0;
        return 0;
    case DISABLE_PORT:
        if (!ptp.disabled) printf("PTP: port letiltva (management)\n");
        ptp.disabled = 1;
        ptp_port_reset();
        return 0;
    default: {
        uint8_t tmp[160];
        const int r = get_data(id, tmp);
        return r == -ERR_NO_SUCH_ID ? r : -ERR_NOT_SUPPORTED;
    }
    }
}

static void reply(const uint8_t *r, size_t len, const struct sockaddr_in *from)
{
    struct sockaddr_in to = { .sin_family = AF_INET, .sin_port = htons(GEN_PORT),
                              .sin_addr.s_addr = htonl(PTP_GROUP) };
    sendto(g_fd_gen, r, len, 0, (struct sockaddr *)&to, sizeof(to));
    if (from && ntohs(from->sin_port) != GEN_PORT)
        sendto(g_fd_gen, r, len, 0, (const struct sockaddr *)from, sizeof(*from));
}

void ptp_mgmt_handle(const uint8_t *b, size_t n, const struct sockaddr_in *from)
{
    static const uint8_t all1[8] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    if (n < 54) return;
    const uint8_t *target = b + 34;
    const uint16_t tport = (uint16_t)get_be(target + 8, 2);
    if ((memcmp(target, ptp.me, 8) && memcmp(target, all1, 8)) || (tport != 1 && tport != 0xFFFF)) return;
    const int action = b[46] & 0x0F;
    if (action != GET && action != SET && action != COMMAND) return;
    if (get_be(b + 48, 2) != TLV_MANAGEMENT) return;
    const size_t tlen = (size_t)get_be(b + 50, 2);
    if (tlen < 2 || 52 + tlen > n) return;
    const uint16_t id = (uint16_t)get_be(b + 52, 2);
    const uint8_t *val = b + 54;
    const size_t vlen = tlen - 2;

    uint8_t r[48 + 4 + 2 + 200];
    int dl, err = 0;
    if (action == COMMAND) {
        err = command(id);
        dl = 0;
    } else {
        if (action == SET) err = set_data(id, val, vlen);
        dl = err ? err : get_data(id, r + 54);
        if (dl < 0) err = dl;
    }
    const uint16_t seq = (uint16_t)get_be(b + 30, 2);
    size_t len;
    if (err) {                                    /* MANAGEMENT_ERROR_STATUS (15.5.4) */
        put16(r + 48, TLV_ERROR);
        put16(r + 50, 10);
        put16(r + 52, (uint32_t)-err);
        put16(r + 54, id);
        memset(r + 56, 0, 6);                     /* reserved + ures displayData + kiegeszites */
        len = 48 + 4 + 10;
    } else {
        if (dl & 1) r[54 + dl++] = 0;             /* paros hossz (15.5.2.1) */
        put16(r + 48, TLV_MANAGEMENT);
        put16(r + 50, (uint32_t)(2 + dl));
        put16(r + 52, id);
        len = 48 + 4 + 2 + (size_t)dl;
    }
    ptp_header(r, MANAGEMENT, (uint16_t)len, 0, seq, 4, 0x7F, 0);
    memcpy(r + 34, b + 20, 10);                   /* targetPortIdentity: a kerdezo */
    r[44] = (uint8_t)(b[44] - b[45]);             /* startingBoundaryHops */
    r[45] = b[45];                                /* boundaryHops */
    r[46] = action == COMMAND ? ACKNOWLEDGE : RESPONSE;
    r[47] = 0;
    reply(r, len, from);
}
