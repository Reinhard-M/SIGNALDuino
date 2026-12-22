# SIGNALDuino uC v4.2.3 (development version) for Maple Mini and ESP32 with multi cc1101 and xFSK support

### Getting started

System to receive digital signals and provide them to other systems for demodulation.

Firmware files  are in https://github.com/Ralf9/SIGNALDuino/releases

Compile it or use the and have fun.  
- If you are using the Arduino IDE, you have to copy the folder "SIGNALduinoAdv" with its contents into your sketch folder and edit the file compile_config.h 
 - If you use LAN, you need the Ethernet Library
 - If you use the ESP32, you need the WifiManager by tablatronix/tzapu
- If you are using platformio, you have to copy the files "extra_script.py", "platformio.ini" and the folder "SIGNALduinoAdv" with its contents into your project folder. 

### Fork Reinhard-M: 4.2.3-wMBusFix

Dieser Zweig (`dev-r423_cc1101`) entspricht Ralf9s 4.2.3 mit folgenden Ergänzungen:

- **wM-Bus-Fix** in `mbus.h`: Der Empfänger wird nicht mehr neu gestartet, solange ein Paket läuft. Vorher gingen dadurch je Stick 30–50 % der Telegramme ohne Meldung verloren.
- **Befehl `B`**: `BR` startet den Stick neu, `BS` springt in den STM32-ROM-Bootloader am Debug-Port (USART1). So kann ein Stick hinter einer seriellen Bridge per `stm32flash` aktualisiert werden.
- **Schutz der Bänke vor Störzeichen**: Die Rücksetzbefehle werden nur noch in exakt dieser Form angenommen: `e0` bis `e9` (Bank auf Werkseinstellung) und `eC` (gesamte Konfiguration). Ein `e` ohne Bank-Nummer oder mit weiteren Zeichen wird mit `e ignored, use e<0-9>` abgelehnt. Hintergrund: Am LAN156 wurde Bank 1 zweimal (11/2026 und 18.12.2026) kurz nach Neustarts der Tasmota-Bridge auf Werkseinstellung zurückgesetzt, ohne dass ein solcher Befehl gesendet worden war.
- **wM-Bus-Diagnose**: Zu jedem Telegramm die Frequenzablage `F=`, verworfene Pakete als `MNE`-Zeile; Rausch-Syncs unter −85 dBm werden nicht gemeldet.
- **Fix Paketlänge**: Telegramme mit L = 33, 64, 95, 126, … (L − 3 = 31·k + 30) wurden beim Auslesen immer verworfen, ohne Meldung. Ursache: Die Statusbytes am Paketende lösten die FIFO-Schwelle aus und wurden als Daten gelesen.
- **Diagnose stiller Verluste**: Pakete, die bisher ohne jede Meldung verloren gingen, werden gemeldet: `MNE;E=6` (der CC1101 hat ein Paket empfangen, ohne dass die Firmware den Sync bemerkt hat; nur bei gültigem Längenbyte, dazu `M=` MARCSTATE und `X=` Zahl der Rauschfälle) und `MNE;E=7` (Abbruch beim Auslesen, `B=` restliche Bytes). `MN`- und `MNE`-Zeilen enthalten zusätzlich `G=`, die längste Pause der Hauptschleife zwischen zwei Abfragen des Funkmoduls in µs.
- **Diagnose Paketanfang (Träger ohne Sync)**: Im Zustand „warte auf Sync“ wird bei jeder Abfrage das Statusregister `PKTSTATUS` gelesen. Erkennt der CC1101 einen Träger (Carrier Sense), aber kein Sync-Wort, bevor der Träger wieder verschwindet, und lag der Pegel über −85 dBm, meldet die Firmware `MNE;E=8` mit `D=` Dauer in µs, `P=` Anzahl Abfragen mit Träger, `R=` höchstem Pegel und `X=` Zahl der schwächeren Fälle. `MN`-Zeilen enthalten zusätzlich `C=`, die Zeit vom ersten Bemerken des Trägers bis zum Sync in µs (`C=0`: Träger erst zusammen mit dem Sync bemerkt). Die Auflösung entspricht der Schleifenpause `G`; am Empfangsablauf ändert sich nichts.

Bei jedem Push auf diesen Zweig baut GitHub Actions die Firmware und legt ein Release `v4.2.3-wMBusFix-<Nummer>` an:

Die Dateinamen enthalten die Buildnummer des Releases (`-B<Nummer>`) und das Datum (`JJMMTT`), z. B. `Maple_sduino_serial_423wMBusFix-B25_261220.bin` aus Release „Build 25“.

| Datei | für |
|---|---|
| `Maple_sduino_USB_…bin` | Maple-SIGNALduino am USB (z. B. USB-Sduino) |
| `Maple_cul_USB_…bin` | Maple am USB mit CC1101 in CUL-Belegung (SPI an Pin 4/5/6, CS an Pin 7) |
| `Maple_sduino_serial_…bin` | Maple-SIGNALduino an einer seriellen Bridge (z. B. LAN156) |
| `Maple_sduino_LAN_…bin` | Maple-SIGNALduino mit W5500-LAN (z. B. LAN134); gebaut mit STM32-Core 2.9.0 aus GitHub, weil die Firmware mit Core 3.0.0 nicht läuft |

Erkennt der Stick nach dem Flashen kein Funkmodul (`V` zeigt `R: a-`, die Meldung lautet `detect A: timeout, no cc1101`), passt die Belegung nicht. Dann die jeweils andere Variante (sduino ↔ cul) flashen.

#### Flashen am PC mit dfu-util (Maple-Bootloader 2.0)

Den Maple per USB an den PC anschließen. Das gilt auch für die serielle und die LAN-Variante, denn der Bootloader arbeitet immer über USB.

```
dfu-util -w -d 1eaf:0003 -a 2 -D Maple_sduino_USB_423wMBusFix-B25_261220.bin -R
```

Danach die Reset-Taste am Maple drücken. `-w` wartet, bis der Bootloader erscheint (er ist nach einem Reset nur etwa 1,5 s aktiv). Nach `Download done.` startet der Stick mit der neuen Firmware.

- `-d 1eaf:0003` – USB-Kennung des Maple-Bootloaders
- `-a 2` – Flash ab 0x08002000 (Bereich hinter dem Bootloader)
- `-R` – Stick nach dem Schreiben neu starten

Klappt das Timing nicht: die Taste **BUT** gedrückt halten, kurz **RESET** drücken und BUT erst loslassen, wenn die LED dauerhaft schnell blinkt. Dann bleibt der Bootloader aktiv, bis geflasht wird. Mit `dfu-util -l` lässt sich prüfen, ob `[1eaf:0003] … alt=2` sichtbar ist.

Hinweis: Mit dem ersten Flashen ändert sich der USB-Name des Sticks (z. B. von `MAPLEMINI_F103CB` auf `MAPLE_MINI_B20`). Programme, die den Port über `/dev/serial/by-id/…` öffnen, brauchen dann den neuen Namen.

### Using SIGNALDuino in FHEM

If you want to use the SIGNALDuino with FHEM, you can use it directly from FHEM. No need to compile any sourecode.
You find more Information here: https://wiki.fhem.de/wiki/Maple-SignalDuino  
https://forum.fhem.de/index.php/topic,106278.0.html

### Tested microcontrollers

* STM32 F103CBT6 (Maple Mini, bootloader v2.0)
* ESP32 (DEVKIT V1, D1 mini) 

### Signal from my device ist not detected

We have a pattern detection engine, that detect serval signal types. May not all, but most of them.

