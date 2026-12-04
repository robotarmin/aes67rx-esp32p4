/*
 * A kód mesterséges intelligencia segítségével készült. Ezt az egyetemi szabályzatnak megfelelően itt jelölöm. [AI1]
 * ESP32-P4: Ethernet (belso EMAC + IP101 PHY), es a PTP-hez szukseges also szintu elerés.
 */
#ifndef NET_H
#define NET_H

#include <stdint.h>
#include "esp_eth.h"
#include "esp_eth_mac_esp.h"

int             net_start(void);       /* Ethernet + IP-cim (DHCP vagy statikus); 0 = ok */
esp_eth_handle_t net_eth(void);
esp_eth_mac_t  *net_mac(void);         /* a PTP hardveres ora (PHC) ezen keresztul erheto el */
void            net_hwaddr(uint8_t mac[6]);
uint32_t        net_ip(void);          /* halozati bajtsorrend, 0 = nincs cim */
const char     *net_hostname(void);

/* ptp_esp.c: a PTP ora (PHC) ns-ban (-1 = nem olvashato), es a PHC-ra adott frekvencia-
 * korrekcio ppb-ben (ugyanarrol a kristalyrol jar az I2S APLL is) */
int64_t ptp_now_ns(void);
int32_t ptp_freq_ppb(void);

/* ptp_esp.c: minden vett keret a hardveres idobelyeggel, mielott az lwIP megkapja */
void ptp_rx_frame(const uint8_t *frame, uint32_t len, const eth_mac_time_t *ts);

#endif
