/*
 * A kód mesterséges intelligencia segítségével készült. Ezt az egyetemi szabályzatnak megfelelően itt jelölöm. [AI1]
 * ESP32-P4 Ethernet: belso EMAC (RMII) + IP101GRI PHY, lwIP (esp_netif).
 *
 * Az EMAC alapbeallitasa (ETH_ESP32_EMAC_DEFAULT_CONFIG) pont a Waveshare ESP32-P4-NANO
 * bekotese: MDC GPIO31, MDIO GPIO52, REF_CLK GPIO50 (50 MHz a PHY-tol), TX_EN 49,
 * TXD0/1 34/35, CRS_DV 28, RXD0/1 29/30; a PHY cime 1, a reset GPIO51.
 *
 * PTP: az EMAC IEEE 1588 orajat (PHC) itt inditjuk, es minden vett keretre hardveres
 * idobelyeget kerunk (ts4all: az EMAC magatol csak az L2-es PTP-kereteket belyegezne, az
 * AES67 viszont UDP/IPv4-et hasznal). A bemeneti utat atvesszuk: a keret eloszor a
 * ptp_rx_frame()-hez megy (idobelyeg), utana valtozatlanul az lwIP-hez.
 */
#include "net.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_eth_phy_ip101.h"

#define BIT_LINK 1
#define BIT_IP   2

static esp_eth_handle_t   s_eth;
static esp_eth_mac_t     *s_mac;
static esp_netif_t       *s_netif;
static EventGroupHandle_t s_ev;
static uint8_t            s_hw[6];
static char               s_host[32] = "aes67rx-p4";

esp_eth_handle_t net_eth(void) { return s_eth; }
esp_eth_mac_t *net_mac(void) { return s_mac; }
void net_hwaddr(uint8_t mac[6]) { memcpy(mac, s_hw, 6); }
const char *net_hostname(void) { return s_host; }

uint32_t net_ip(void)
{
    esp_netif_ip_info_t ip;
    return s_netif && esp_netif_get_ip_info(s_netif, &ip) == ESP_OK ? ip.ip.addr : 0;
}

static esp_err_t eth_input(esp_eth_handle_t h, uint8_t *buf, uint32_t len, void *priv, void *info)
{
    (void)h;
    ptp_rx_frame(buf, len, info);
    return esp_netif_receive((esp_netif_t *)priv, buf, len, NULL);
}

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (base == ETH_EVENT && id == ETHERNET_EVENT_CONNECTED) {
        eth_speed_t sp = ETH_SPEED_10M;
        eth_duplex_t dx = ETH_DUPLEX_HALF;
        esp_eth_ioctl(s_eth, ETH_CMD_G_SPEED, &sp);
        esp_eth_ioctl(s_eth, ETH_CMD_G_DUPLEX_MODE, &dx);
        printf("Ethernet: link fel, %s Mbit/s, %s duplex\n", sp == ETH_SPEED_100M ? "100" : "10",
               dx == ETH_DUPLEX_FULL ? "full" : "half");
        xEventGroupSetBits(s_ev, BIT_LINK);
    } else if (base == ETH_EVENT && id == ETHERNET_EVENT_DISCONNECTED) {
        fprintf(stderr, "Ethernet: FIGYELEM: link le\n");
        xEventGroupClearBits(s_ev, BIT_LINK);
    } else if (base == IP_EVENT && id == IP_EVENT_ETH_GOT_IP) {
        const ip_event_got_ip_t *e = data;
        printf("Ethernet: IP " IPSTR ", maszk " IPSTR ", atjaro " IPSTR "\n", IP2STR(&e->ip_info.ip),
               IP2STR(&e->ip_info.netmask), IP2STR(&e->ip_info.gw));
        xEventGroupSetBits(s_ev, BIT_IP);
    }
}

int net_start(void)
{
    s_ev = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, on_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, on_event, NULL));

    eth_mac_config_t mac_cfg = ETH_MAC_DEFAULT_CONFIG();
    eth_esp32_emac_config_t emac_cfg = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    eth_phy_config_t phy_cfg = ETH_PHY_DEFAULT_CONFIG();
    phy_cfg.phy_addr = CONFIG_AES67_ETH_PHY_ADDR;
    phy_cfg.reset_gpio_num = CONFIG_AES67_ETH_PHY_RST_GPIO;
    s_mac = esp_eth_mac_new_esp32(&emac_cfg, &mac_cfg);
    esp_eth_phy_t *phy = esp_eth_phy_new_ip101(&phy_cfg);
    esp_eth_config_t cfg = ETH_DEFAULT_CONFIG(s_mac, phy);
    if (!s_mac || !phy || esp_eth_driver_install(&cfg, &s_eth) != ESP_OK) {
        fprintf(stderr, "Ethernet: a meghajto nem indithato (PHY cim/reset, menuconfig)\n");
        return -1;
    }
    esp_eth_ioctl(s_eth, ETH_CMD_G_MAC_ADDR, s_hw);
    snprintf(s_host, sizeof(s_host), "aes67rx-p4-%02x%02x%02x", s_hw[3], s_hw[4], s_hw[5]);

    esp_netif_config_t ncfg = ESP_NETIF_DEFAULT_ETH();
    esp_netif_inherent_config_t base = ESP_NETIF_INHERENT_DEFAULT_ETH();
    static esp_netif_ip_info_t ip;
    const int fixed = CONFIG_AES67_STATIC_IP[0] != 0;
    if (fixed) {                       /* statikus cim: DHCP kliens nelkul, a cim a letrehozaskor */
        ip.ip.addr = esp_ip4addr_aton(CONFIG_AES67_STATIC_IP);
        ip.netmask.addr = esp_ip4addr_aton(CONFIG_AES67_STATIC_MASK);
        ip.gw.addr = CONFIG_AES67_STATIC_GW[0] ? esp_ip4addr_aton(CONFIG_AES67_STATIC_GW) : 0;
        base.flags = (esp_netif_flags_t)(base.flags & ~ESP_NETIF_DHCP_CLIENT);
        base.ip_info = &ip;
        ncfg.base = &base;
    }
    s_netif = esp_netif_new(&ncfg);
    esp_netif_set_hostname(s_netif, s_host);
    ESP_ERROR_CHECK(esp_netif_attach(s_netif, esp_eth_new_netif_glue(s_eth)));
    /* az esp_netif_attach a sajat bemeneti fuggvenyet allitotta be; a mienk ele kerul */
    ESP_ERROR_CHECK(esp_eth_update_input_path_info(s_eth, eth_input, s_netif));
    ESP_ERROR_CHECK(esp_eth_start(s_eth));

    eth_mac_ptp_config_t ptp_cfg = ETH_MAC_ESP_PTP_DEFAULT_CONFIG();
    if (esp_eth_mac_ptp_enable(s_mac, &ptp_cfg) != ESP_OK || esp_eth_mac_enable_ts4all(s_mac, true) != ESP_OK) {
        fprintf(stderr, "Ethernet: a hardveres PTP ora nem indithato\n");
        return -1;
    }
    printf("Ethernet: MAC %02x:%02x:%02x:%02x:%02x:%02x, %s, PTP ora: EMAC (%" PRIu32 " ns felbontas)\n",
           s_hw[0], s_hw[1], s_hw[2], s_hw[3], s_hw[4], s_hw[5], fixed ? "statikus IP" : "DHCP",
           esp_eth_mac_get_ts_resolution(s_mac));

    const EventBits_t need = fixed ? BIT_LINK : BIT_IP;
    for (int s = 0; !(xEventGroupWaitBits(s_ev, need, pdFALSE, pdTRUE, pdMS_TO_TICKS(10000)) & need); s += 10)
        fprintf(stderr, "Ethernet: %d s ota varunk %s (kabel? router?)\n", s + 10,
                fixed ? "linkre" : "IP-cimre (DHCP)");
    if (fixed) printf("Ethernet: IP %s (statikus)\n", CONFIG_AES67_STATIC_IP);
    return 0;
}
