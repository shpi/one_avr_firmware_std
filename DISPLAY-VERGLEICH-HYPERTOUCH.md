# SHPI ONE und HyperTouch 4.0: Display-Unterschiede

Stand: 04.12.2026. Hier steht, was belegt ist und was nicht. Nichts davon ist auf Hardware gemessen.

## Quellen

| Inhalt | Quelle |
|---|---|
| Chip-Datenblatt | ILI9806E Datasheet V0.92 (ILI Technology) |
| Panel HyperTouch | Spezifikation TXW397017S4-AS (Tianxianwei, 06-27-2018) |
| Panel ONE | Unterlagen TXW397035S5-AS (2019-04-13), nur mechanische Zeichnung |
| HyperTouch-Init | HyperTouch-Treiber `driver/hypertouch40.c` (github.com/lutzh86/hypertouch) |
| HyperTouch-Overlays | `overlays/hypertouch40{,-kms}.dts` (github.com/lutzh86/hypertouch) |
| HyperTouch-Konfiguration | `install.sh` (github.com/lutzh86/hypertouch) |
| HyperTouch-Stückliste | HyperTouch-Stückliste (Fertigung) |
| ONE-Init | `main.c` in diesem Repository (v2.2) |
| Alte ONE-Firmware (0x7C00) | Builds 2020-08-28 bis 2020-10-09 (Historie dieses Repositorys) |
| GitHub-Firmware 2020 | Build vom 2020-10-27 (Commit `c97eea6` in diesem Repository) |
| ONE-Schaltplan | `shpi-one-rev-b.sch` (EAGLE) |
| ONE-Stückliste | `hp2-revB-bom.xls` (FH12-45S, Ethernet: ONE rev-b) |
| HyperPixel-4.0-Init (Pimoroni) | github.com/pimoroni/hyperpixel4, `dist/hyperpixel4-init`: Binärdatei `8abebc10fb` (2018), Python-Tabelle `fd685940b8` (2019), Neufassung `b5130bc67d` (23.07.2020) |
| HyperPixel 4.0 unter KMS | Raspberry-Pi-Kernel rpi-6.12.y: `drivers/gpu/drm/panel/panel-ilitek-ili9806e-spi.c` (2022), `vc4-kms-dpi-hyperpixel4-overlay.dts` |
| Backlight-Treiber | Datenblatt AL3050 (Diodes Inc.) |

Es gibt in beiden Fällen dasselbe Treiber-IC, dieselbe Auflösung und identische Timings. Die Panel-Teilenummern unterscheiden sich: TXW397035S5 beim ONE, TXW397017S4 beim HyperTouch. Nach Angabe von SHPI ist es dasselbe Panel. Elektrisch ist das nicht geprüft.

## Die wichtigsten Unterschiede

### 1. Serienwiderstände in den DPI-Leitungen (belegt)

| Board | Widerstand | Beleg |
|---|---|---|
| ONE rev-b | **604 Ω** in jeder DPI-Leitung (R19–R47): PCLK (R47), DE (R46), HSYNC (R45), VSYNC (R44) und alle 18 Datenleitungen | Schaltplan und Stückliste `hp2-revB-bom.xls`: „R19 … R51, 33×, 604ohm“ |
| HyperTouch | **33 Ω**, 24 Stück | Stückliste |
| Zero (anderes Panel) | 330 Ω plus Ferrite | Stückliste v36 |

Abschätzung, nicht gemessen; die Eingangskapazität steht nicht im Datenblatt:
- Bei etwa 10 pF Last ergeben 604 Ω eine Zeitkonstante von ungefähr 6 ns. Die Flanke von 10 auf 90 % dauert dann etwa 13 ns.
- Eine halbe Taktperiode dauert bei 32 MHz 15,6 ns.
- Mit 33 Ω liegt die Flanke unter 1 ns.

Beim ONE sind die Flanken also fast so lang wie eine halbe Periode. Der Zeitraum, in dem die Daten gültig sind, wird knapp. Er hängt dann von Bauteiltoleranzen, Leitungslänge und Temperatur ab.

**Das ist der stärkste Kandidat dafür, dass ONEs unterschiedlich sauber laufen und so empfindlich auf die Taktflanke reagieren. Beim HyperTouch mit demselben Panel tritt das nicht auf.**

### 2. Hardware-Reset des Panels (belegt beim ONE, unbekannt beim HyperTouch)

- Beim ONE hängt RESX am Netz `RESET_ARDUINO`. Daran hängen auch der AVR-Reset, Pi-GPIO11, ISP und die Resets von Funkmodul und Z-Wave. Es gibt einen 10-kΩ-Pull-up auf 3,3 V und keinen Kondensator.
- Beim Einschalten ist RESX also high. Das ist im Datenblatt „Case 1“ (Kap. 7.1): Danach muss ein Hardware-Reset folgen, sonst ist die Funktion nicht garantiert. Der AVR zieht seinen eigenen Reset nicht.
- Einen Reset gibt es nur, wenn der Pi GPIO11 zieht. Das passiert nur bei der Ersterkennung und beim Flashen des AVR (`avr_reset_via_gpio` in `shpi_local_premount.sh`), nicht bei normalen Starts.
- Beim HyperTouch ist das unbekannt. Es gibt keinen Schaltplan. Die Stückliste enthält 1 µF und 1 MΩ, vielleicht ein RC-Reset. Der Treiber setzt keinen Reset.

### 3. Zeitpunkt und Ablauf der Initialisierung

| | ONE (AVR v2.2) | HyperTouch |
|---|---|---|
| Wer initialisiert | AVR direkt nach dem Einschalten (ca. 100 ms) | Kernel-Treiber beim Booten |
| DPI-Signal während der Init | **noch keins**, der Pi bootet erst | läuft schon, bei Legacy startet es die Firmware |
| SPI | AVR mit 5 V über 74HC125 (an 3,3 V) auf 3,3 V, ca. 1 MHz; MOSI und SCK auch am Funkmodul | Pi-GPIO 18/26/27 direkt, ca. 125 kHz |
| CS | **gemeinsam mit dem Backlight-Steuerpin** (AL3050 CTRL) | eigener Pin, Backlight an GPIO19 |
| Wartezeiten | 100 ms Start, 200 ms nach Sleep-Out, 200 ms nach Display-On | gleich |
| Backlight | geht nach der Init an, also noch vor dem Pi-Bild; Panel-Inhalt ohne gültiges Signal ist sichtbar | separat |
| Neu-Init beim Pi-Neustart | nein, der AVR läuft weiter | ja, beim Laden des Treibers |

Folgen:
- Beim ONE sieht man nach dem Einschalten das Panel ohne gültiges Signal, bis der Pi DPI liefert. Das kann wie eine „unsaubere Init“ aussehen.
- Während der SPI-Init sieht der AL3050 die CS-Pulse an seinem Steuereingang. Ein mögliches Flackern der Helligkeit in dieser Phase ist nicht geprüft.

### 4. Taktflanke (Register 0x21, Bit DPL, gegen das Taktinvertieren des Pi)

| | 0x21 | DPL | Pi legacy | Pi KMS |
|---|---|---|---|---|
| HyperTouch | 0x0F | 1 (fallend) | `0x7f016` (nicht invertiert) | `pixelclk-active=1` |
| ONE 2026.12.04-2 | 0x0D | 0 (steigend) | `0x06F216` (invertiert) | `pixclk-invert` |
| Pimoroni HyperPixel 4.0 (ab 2020, Pi-Kernel) | 0x0D | 0 (steigend) | `0x7f216` (invertiert) | `DRM_BUS_FLAG_PIXDATA_DRIVE_NEGEDGE` |
| alte ONE-Firmware (0x7C00) | 0x09 | 0 | wie oben | |

- Logisch sind beide Paare gleichwertig.
- Mit den langsamen Flanken beim ONE (Punkt 1) kann der Spielraum je nach Flanke trotzdem verschieden sein. Nur eine Messung oder ein Test klärt das.
- Bitbelegung von 0x21 laut Datenblatt 4.4.5: Bit 3 VSPL, Bit 2 HSPL, Bit 1 DPL, Bit 0 EPL.
  - 0x09: VS high, HS low
  - 0x0D: VS high, HS high
  - 0x0F: VS high, HS high, Daten bei fallender Flanke
- Register 0x20 wird nie gesetzt, also gilt der DE-Modus (Datenblatt 4.4.4). **Ob der Controller HSYNC/VSYNC im DE-Modus auswertet, dokumentiert das Datenblatt nicht.** „Spielt keine Rolle“ ist daher nicht belegt.
- Belegt ist: HyperPixel 4.0 und HyperTouch 4.0 laufen mit HS/VS-Polaritäten, die nicht zu ihrem 0x21 passen.
  - Beim HyperPixel unter KMS steht das Panel auf 0x0D (high), der Pi gibt HS/VS aktiv-low aus. Der Treiber setzt dafür NHSYNC/NVSYNC, `vc4_dpi.c` macht daraus HSYNC_INVERT/VSYNC_INVERT.
  - Beim HyperTouch unter KMS steht das Panel auf 0x0F (high), das Overlay setzt hsync-active 0 und vsync-active 0.
- Raspberry-Pi-Doku zu `dpi_output_format` (Fassung 2022):
  - Bit 9 = 1: „RGB Data changes on falling edge and is stable at rising edge“. Das passt zu DPL=0.
  - Bits 16/17/18 = 1: HSYNC/VSYNC/DE „inverted“ gegenüber dem Standard.
  - KMS (`vc4-kms-dpi-generic`): `hsync-invert` = HS aktiv-low, `vsync-invert` = VS aktiv-low, `pixclk-invert` = Daten bei fallender Flanke.

## Init-Tabelle im Detail

Die aktuelle ONE-Firmware (v2.2, 2026.12.04-2) und HyperTouch unterscheiden sich nur in 0x21 (0x0D gegen 0x0F). Die alte 0x7C00-Firmware weicht zusätzlich ab:

| Register | alt (0x7C00) | v2.2 / HyperTouch | Bedeutung laut Datenblatt |
|---|---|---|---|
| P1 0x21 | 0x09 | 0x0D / 0x0F | Polaritäten, siehe oben |
| P1 0x43 | 0x09 | 0x84 | alt: VGH-Clamp aus (Werkswert). Neu: VGH-Clamp an, 12,5 V |
| P1 0x44 | 0x07 | 0x84 | alt: VGL-Clamp aus. Neu: VGL-Clamp an, −9,0 V (Werkswert 0x86: an, −10 V) |
| P1 0x53 | 0x6D | 0x77 | VCOM −1,550 V gegen −1,675 V (Werkswert 0x6F: −1,575 V) |
| P1 0x57 | (Werkswert 0x20) | 0x60 | Schwelle der Unterspannungserkennung 2,0 V gegen 2,4 V. Das Panel hängt beim ONE an 3,3 V |
| P6 0x54 | (Werkswert 0x11) | 0x13 | GIP-Quelle GOUT_VGHO = VGH in beiden Fällen; zusätzlich Bit 1 gesetzt, nicht dokumentiert |
| Ende | 0x29, 0x13 | 0x29 | 0x13 (Normal Display On) ist nach Sleep-Out ohnehin aktiv |

Clamp und VCOM betreffen Gate-Spannung und Flackern bzw. Kontrast, nicht die Übertragung der Daten. Die Werte aus v2.2 sind die des HyperTouch und laufen dort sauber.

## Spannungen im Detail (Stand 05.12.2026)

Alle Werte sind aus dem ILI9806E-Datenblatt umgerechnet. Die Pumpenspannungen sind rechnerische Leerlaufwerte bei VCI = 3,3 V, nicht gemessen.

### Herkunft der Tabellen

Es gibt nur zwei Wertesätze, „alt“ und „neu“. Außer 0x21 sind die Tabellen innerhalb eines Satzes Byte für Byte gleich.

| Init | Satz | 0x21 | Pi-Takt |
|---|---|---|---|
| Pimoroni HyperPixel 4.0, 2018 bis Juli 2020 | alt | 0x09 | `0x7f216`, invertiert |
| ONE-Firmware 0x7C00 | alt | 0x09 | invertiert |
| Pimoroni HyperPixel 4.0 ab 23.07.2020 („fixes and tweaks for a happier screen“, PR #84/#86) | neu | 0x0D | `0x7f216`, invertiert |
| Raspberry-Pi-Kernel `pimoroni,hyperpixel4` und `txw,txw397017s2` | neu | 0x0D | `DRIVE_NEGEDGE`, entspricht invertiert |
| ONE GitHub-Firmware 2020 (Raspbian-Images) | neu | 0x0D | `0x07F216` |
| ONE 2026.12.04-2 | neu | 0x0D | `0x06F216` |
| HyperTouch, ONE v2.2 bis 2026.12.04-1 | neu | 0x0F | nicht invertiert bzw. `0x7f016` |

- Die alte ONE-Firmware hat also die Werte von Pimoroni 2018 übernommen. Seit 2026.12.04-2 entspricht der ONE in Init und Taktflanke genau dem HyperPixel 4.0.
- Pimoronis Kommentare in der Fassung von 2020:
  - zu 0x53=0x77: „doesn't match sample code“
  - zu 0x57=0x60: „in sample code, but not in our original code“
  - Das VCOM von −1,675 V ist demnach Pimoronis eigener Wert, nicht der aus dem Hersteller-Beispielcode.
  - Die Kommentare zu 0x43/0x44 beschreiben noch die alten Werte (Clamp aus), obwohl 0x84 den Clamp einschaltet.
  - Der Kommentar „enable VGL_REG“ zu Seite 7, 0x17=0x22 stimmt nicht: 0x22 ist der Werkswert, VGLREG_EN ist 0.
- In der Pimoroni-Fassung von 2019 steht `WAIT = 120/100000` s, also 1,2 ms statt 120 ms nach Sleep-Out. Seit 2020 sind es 200 ms.

### In allen Tabellen gleich

| Spannung | Register | Wert |
|---|---|---|
| VCI, IOVCC (Versorgung) | – | ONE: 3,3-V-Netz des Pi (Schaltplan). HyperTouch: kein Regler in der Stückliste, vermutlich auch 3,3 V. HyperPixel: kein Schaltplan |
| DDVDH / DDVDL | 0x40=0x10, 0x41=0x55 | 2×VCI = 6,6 V, begrenzt auf **+5,6 V / −5,6 V** (Werkswert ±5,0 V) |
| VCL | Seite 7, 0x06, nicht gesetzt | −1×VCI, begrenzt auf **−3,0 V** |
| VREG1OUT / VREG2OUT (Gamma-Referenz) | 0x50/0x51=0x78, Seite 7 0x18=0x1D | **+4,500 V / −4,500 V**. Werkswert: ausgeschaltet |
| Gate-Low-Quelle | Seite 6 0x53=0x10, Seite 7 0x17=0x22 | VGL; VGL_REG bleibt aus |
| Seite 7: 0x02, 0x26, 0xE1 | – | nicht dokumentiert, überall gleich |

Grenzwerte:
- Panel TXW397017S4: VCI 2,6–3,3 V (typisch 2,8 V), IOVCC 1,65–3,3 V (typisch 1,8 V).
- ILI9806E: VCI bis 3,6 V.
- Mit 3,3 V laufen also ONE und vermutlich HyperTouch am oberen Rand der Panel-Spezifikation, aber innerhalb der Chip-Grenzen.

### Unterschiede

| Spannung | alt (Pimoroni 2018, ONE 0x7C00) | neu (Pimoroni 2020, HyperTouch, ONE heute) | Werkswert nach HW-Reset | Erlaubter Bereich |
|---|---|---|---|---|
| VGH (Gate an) | 0x43=0x09: Clamp aus, ≈ **+16,8 V** (2·DDVDH − DDVDL) | 0x43=0x84: Clamp an, **+12,5 V** | Clamp aus | 8 bis 18 V |
| VGL (Gate aus) | 0x44=0x07: Clamp aus, ≈ **−11,9 V** (DDVDL + VCL − VCI) | 0x44=0x84: Clamp an, **−9,0 V** | Clamp an, −10,0 V | −8 bis −18 V |
| VGH − VGL | ≈ 28,7 V | 21,5 V | | < 32 V |
| VCOM | 0x53=0x6D: **−1,550 V** | 0x53=0x77: **−1,675 V** | 0x6F: −1,575 V | 0 bis −4 V, Schritt 12,5 mV |
| Unterspannungserkennung (LVD, Werkseinstellung an) | 0x57 nicht gesetzt: 2,0 V | 0x57=0x60: **2,4 V**, Vcore 1,50 V | 2,0 V | |
| Gate-High-Quelle | Seite 6 0x54 nicht gesetzt: VGH | 0x54=0x13: VGH, dazu undokumentiertes Bit 1 | VGH | |

Wirkung nach allgemeinem a-Si-TFT-Verhalten; für dieses Panel ist nichts davon gemessen:
- **VGH** schaltet die Pixel-Transistoren durch. 12,5 V statt etwa 16,8 V lässt weniger Reserve beim Laden der Pixel, besonders bei Kälte. Reicht die Reserve nicht, wird das Bild blasser und es entsteht Übersprechen.
- **VGL** sperrt die Transistoren. −9 V statt etwa −11,9 V lässt mehr Leckstrom zu. Das zeigt sich eher bei Wärme als Flimmern. Dafür werden die Transistoren weniger belastet.
- **VCOM** muss genau in der Mitte der Pixelspannungen liegen. Liegt es daneben, gibt es Flimmern mit halber Bildrate und Nachbilder bzw. Einbrennen. Der optimale Wert hängt vom Panel-Typ und von der Charge ab. Zwischen alt und neu liegen 125 mV (10 Stufen). Für das ONE-Panel TXW397035S5 gibt es keinen Herstellerwert, die Unterlagen enthalten nur die Mechanik.
- **LVD** spricht bei 2,4 V statt 2,0 V an. Bei 3,3 V Versorgung bleiben 0,9 V Abstand.
- Die Power-Register ändern sich laut Datenblatt bei einem Software-Reset nicht („S/W Reset: No Change“). Ein Vergleich verschiedener Werte braucht deshalb einen Neustart ohne Strom oder einen Hardware-Reset.

Einordnung:
- Die Spannungen bestimmen die Bildqualität: Kontrast, Flimmern, Nachbilder. Ob Pixeldaten richtig ankommen, hängt von ihnen nicht ab.
- Verrutschte Pixel, falsche Farben oder Zittern sprechen deshalb für das Signal (Punkt 1 und 4).
- Flimmern, Nachbilder oder ein blasses Bild sprechen für den Wechsel von „alt“ auf „neu“.
- Auf dem HyperPixel 4.0 liefen beide Sätze: bis 2020 „alt“, seitdem „neu“.

### Backlight

| | Panel-Spezifikation | ONE | HyperTouch |
|---|---|---|---|
| LED-Kette | 8 LEDs in Reihe, 22,4–25,6 V bei 15 mA | | |
| Treiber | | AL3050 an 5 V | AL3050 |
| Strom | 15 mA (Messbedingung) | R3 = 8 Ω (Stückliste 8,2 Ω): 200 mV / 8,2 Ω ≈ **24 mA** | 8,06 Ω: ≈ **25 mA** |
| Überspannungsabschaltung AL3050 | | 27 / 28,2 / 30 V (min/typ/max) | gleich |

- Beide Boards betreiben das Backlight mit etwa dem 1,6-Fachen des Stroms aus der Panel-Spezifikation.
- Bei 25 mA liegt die Kettenspannung über den 22,4–25,6 V, die für 15 mA angegeben sind. Wie weit, steht nicht in der Spezifikation.
- Bei einem Panel am oberen Rand kann der Abstand zur Abschaltschwelle von mindestens 27 V knapp werden (Abschätzung). Schaltet der AL3050 ab, geht das Backlight aus.
- Das betrifft den HyperTouch genauso, ist also kein Unterschied des ONE.

## Pi-Konfiguration

| | ONE (Yocto) | HyperTouch |
|---|---|---|
| dpi_output_format | 0x06F216 | 0x7f016; Unterschied: Bit 9 (Takt invertieren) und Bit 16 (HSYNC) |
| Timing | `dpi_timings` 480x800, 32 MHz, im `[0x…]`-Block | gleich |
| Zusätzlich unter [all] | Zero-Werte: `hdmi_timings` 800x480, `dpi_output_format`, `framebuffer` 800x480 | nichts davon |
| Farbtiefe | Standard (16 Bit, RGB565) | `framebuffer_depth=32` |
| Drehung | `display_rotate=3` | `display_lcd_rotate` |
| Pinmux DPI | Alt2, ohne Pull, GPIO0–9, 12–17, 20–25 | gleich |

Die 16-Bit-Farbtiefe beim ONE kann Farbverläufe stufig machen. Mit dem Signalproblem hat das nichts zu tun.

## Offen und nicht verifiziert

- Ob die Panels TXW397035S5 und TXW397017S4 elektrisch gleich sind.
- Der RESX-Anschluss beim HyperTouch (kein Schaltplan vorhanden).
- Die tatsächlich bestückten Widerstände auf den ONEs, die nicht sauber laufen. Das sollte man am Board messen.
- Ob die Pi-Firmware beim ONE `hdmi_timings` aus [all] oder `dpi_timings` aus dem `[0x…]`-Block nimmt. Das Bild hat die richtige Geometrie, also vermutlich `dpi_timings`.

## Testvorschläge (nichts davon umgesetzt)

1. **Hardware:** Auf einem schlechten ONE R47 (PCLK) messen und versuchsweise durch 33 Ω ersetzen, dann R44–R46 und die Datenleitungen. Das wäre der direkteste Test für Punkt 1.
2. **Software, ohne Hardware-Eingriff:** Den Pixeltakt senken. Das Panel erlaubt 16,6–41,7 MHz und 54–66 Hz. Zum Beispiel VSYNC-Breite 113 auf wenige Zeilen kürzen und den Takt auf etwa 28 MHz senken. Das verlängert jede halbe Periode um gut 2 ns.
3. **Firmware:** Am Anfang der Init-Tabelle einen Software-Reset senden (0x01, danach Wartezeit). Das ersetzt den fehlenden Hardware-Reset nur teilweise.
4. Den AVR das Backlight erst einschalten lassen, wenn der Pi DPI liefert (über I2C). Nachteil: Fällt der Pi aus, bleibt das Display dunkel.
5. `framebuffer_depth=32` beim ONE.
