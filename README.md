# aes67rx-esp32p4

AES67-2023 vevő ESP32-P4-re (Waveshare ESP32-P4-NANO), PCM5102A I2S DAC-cal. A Linuxos [aes67rx](https://github.com/robotarmin/projekt) vevő portja: az SDP/SAP-, RTP- és jitterpuffer-kód onnan származik, a PTP-kliens, a hálózat és a hangkimenet ESP32-specifikus.

## Fordítás és feltöltés

```bash
. ~/esp/esp-idf/export.sh                      # ESP-IDF >= 6.0 (v6.1.1-gyel tesztelve)
idf.py set-target esp32p4                      # csak egyszer; v1.x chiphez lásd sdkconfig.rev_v1
idf.py menuconfig                              # "AES67 vevo": stream, link offset, lábak, IP
idf.py -p /dev/ttyACM0 flash monitor           # fordít, feltölt, utána mutatja a naplót
```

- A `monitor` megnyitáskor újraindítja a panelt. Kilépés: Ctrl+], újraindítás: Ctrl+T, majd Ctrl+R.
- Az `sdkconfig.defaults` csak akkor számít, ha még nincs `sdkconfig`; utána a menuconfig az irányadó.
- Ha a feltöltés nem indul el: BOOT gomb nyomva, RESET megnyom, újra.

## Működés

- **Hálózat:** a panel Ethernet-portja (IP101GRI, RMII), DHCP vagy statikus IP.
- **PTP:** saját timeReceiver (UDP/IPv4, domain az SDP szerint) az EMAC hardveres időbélyegeivel; a médiaóra maga az EMAC PTP-órája.
  - Késleltetésmérés: delay request-response (E2E, alapeset) vagy peer-to-peer (P2P, menuconfig). Egy linken csak az egyik működhet: P2P-hez a grandmaster is P2P-ben fusson (ptp4l: `-P` vagy `delay_mechanism P2P`). P2P-ben a szomszéd Pdelay_Req-jére is válaszol.
  - timeTransmitter-választás az IEEE 1588-2008 9.3 szerint (jelöltség: 2 Announce 4 intervallumon belül; adathalmaz-összehasonlítás stepsRemoved-del és topológiával; announceReceiptTimeout 2–10, menuconfig).
  - Management üzenetek (15. fejezet): GET a fő adathalmazokra (DEFAULT/CURRENT/PARENT/TIME_PROPERTIES/PORT_DATA_SET, CLOCK_DESCRIPTION az AES67 profilazonosítóval 00-0B-5E-00-01-00 stb.), SET néhány beállításra, ENABLE/DISABLE_PORT. Lekérdezés a laptopról (root kell a ptp4l írható socketjéhez): `sudo pmc -u -b 1 -d 0 'GET CURRENT_DATA_SET'`.
- **Kimenet:** I2S, 32 bit, 2 csatorna, DMA 3 × 32 keret (2 ms). Az I2S-órát adó APLL a PTP-órához van hangolva, így a minták változatlanul, resampler nélkül szólnak (a resampleres mód a menuconfigban visszakapcsolható).
- **Link offset:** automatikusan a mért értékekből (a laptopos PipeWire-adóval 4,5 ms), vagy fix érték a menuconfigban.
- **Vétel:** L16/L24, 44,1/48/96 kHz, 1–64 csatorna (a DAC-ra az első kettő), tetszőleges packet time. Az lwIP IGMPv2-t tud, ezért SSM nélkül csatlakozik.
- **Forrás:** `sap`, `sap:név` vagy `sdp` (a `main/stream.sdp` a firmware-be fordítva).

A napló másodpercenkénti `RX …` sora: `lost/late` elveszett és késő csomagok, `L` link offset, `err` a lejátszás hibája a médiaórához, `xrun` kimeneti alulcsordulás, `PTP` az óra eltérése a grandmastertől.

## PCM5102A bekötése (NANO P1 tüskesor)

| PCM5102A | ESP32-P4-NANO | P1 tüske |
|----------|---------------|----------|
| VIN      | 5V            | 2        |
| GND      | GND           | 14       |
| BCK      | GPIO20        | 13       |
| LCK      | GPIO21        | 15       |
| DIN      | GPIO22        | 16       |
| SCK      | GND           | 20       |

Az SCK földre kötésével a DAC a BCK-ból, saját PLL-lel állítja elő a rendszerórát. A modul hátoldali jumperei: FLT = L, DEMP = L, XSMT = H (különben néma), FMT = L (I2S). A GPIO 7–13, 37–38 és 53 foglalt (I2C, ES8311 kodek, UART0, erősítő).

 <sub>A kód mesterséges intelligencia segítségével készült. Ezt az egyetemi szabályzatnak megfelelően itt jelölöm. [AI1]</sub>
