# aes67rx-esp32p4

AES67 vevő ESP32-P4-re (Waveshare ESP32-P4-NANO + PCM5102A), hardveres PTP-vel. A Linuxos [aes67rx](https://github.com/robotarmin/projekt) portja.

```bash
idf.py set-target esp32p4 && idf.py menuconfig    # "AES67 vevo" menü
idf.py -p /dev/ttyACM0 flash monitor
```

PCM5102A: BCK → GPIO20, LCK → GPIO21, DIN → GPIO22, SCK → GND, VIN → 5V.

<sub>A kód mesterséges intelligencia segítségével készült. Ezt az egyetemi szabályzatnak megfelelően itt jelölöm. [AI1]</sub>
