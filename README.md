# SHPI.one Basic ATmega32u4 Firmware

Basic firmware v2.2 for ATmega32u4 as I2C-Slave (FW_VERSION = 0x03)

- communication only over I2C (USB free for CULFW)
- backlight control
- LCD setup
- control relays
- control internal blower fan
- control LED
- read sensors and more
- uses counter0 for VENT PWM

## prerequisites
A SHPI.one with GCC and DFU-programmer installed.
```bash
sudo apt-get install dfu-programmer gcc-avr binutils-avr avr-libc
```


## Getting Started

Download GIT folder on your SHPI.one:
```bash
git clone https://github.com/shpi/one_avr_firmware_std.git
```


## I2C example commands

For running command on console, u need to disable CRC check.

Disable CRC check

```bash
i2cset -y 2 0x2A 0xFE 0x00             

```

Read relay 1 status

```bash
i2cget -y 2 0x2A 0x0D             

```
it should return :
```
0x00   // or 0xFF, depending relay 1 status 
```

If response consists more bytes, use

```bash
i2cget -y 2 0x2A    

```
to read one more byte.




## Compile & flash

To compile and flash:

```bash
cd one_avr_firmware_std
make all
# Flash only after choosing the correct board and checking the image.
# sudo make flash
```

Please restart after flashing, to avoid touchscreen issues.


## I2C commands


|Function                |Read addr        |Write addr        |Bytes|Interpretation           |Range                                                                                      |
|------------------------|-----------------|------------------|-----|-------------------------|-------------------------------------------------------------------------------------------|
|Range                   |0x01-0x7F        |0x80-0xFF         |     |                         |                                                                                           |
|                        |                 |                  |     |                         |                                                                                           |
|A0 (GD0 CC1101)   |0x00             |                  |2    |10bit in 2 Byte, LOW→HIGH|0 -1023                                                                                    |
|A1 (MICS CO)            |0x01             |                  |2    |10bit in 2 Byte, LOW→HIGH|0 -1023                                                                                    |
|A2 (MICS No2)           |0x02             |                  |2    |10bit in 2 Byte, LOW→HIGH|0 -1023                                                                                    |
|A3 (MICS NH3            |0x03             |                  |2    |10bit in 2 Byte, LOW→HIGH|0 -1023                                                                                    |
|A4 (MP503)              |0x04             |                  |2    |10bit in 2 Byte, LOW→HIGH|0 -1023                                                                                    |
|A5 (NTC 10K)            |0x05             |                  |2    |10bit in 2 Byte, LOW→HIGH|0 -1023                                                                                    |
|A7 (ACS712)             |0x06             |                  |2    |10bit in 2 Byte, LOW→HIGH|0 -1023                                                                                    |
|BACKLIGHT_LEVEL         |0x07             |0x87              |1    |1 Byte                   |0-31                                                                                       | 
|VENT_RPM                |0x08             |                  |2    |2 Byte                   |UPM                                                                                        |
|VCC ATmega              |0x09             |                  |2    |2 Byte                   |in Millivolts                                                                              |
|Internal Temp ATmega    |0x0A             |                  |2    |2 Byte                   |degree celsius                                                                             |
|FREERAM ATmega                |0x0B             |                  |2    |2 Byte                   |in Bytes                                                                                   |
|LED_COLOR               |0x0C             |              |3    |3 Byte                   |R, G, B → 0-254,0-254,0-254                                                                |
|Relay1                  |0x0D             |0x8D              |1    |1 Byte                   |0x00=off,  0xFF=on                                                                         |
|Relay2                  |0x0E             |0x8E              |1    |1 Byte                   |0x00=off,  0xFF=on                                                                         |
|Relay3                  |0x0F             |0x8F              |1    |1 Byte                   |0x00=off,  0xFF=on                                                                         |
|D13 / PC7               |0x10             |0x90              |1    |1 Byte                   |0x00=low, 0xFF=high; Zero prototype: heater gate (low=on), else test point; never resets the Pi |
|HWB (5Vheat gasheater)         |0x11             |0x91              |1    |1 Byte                   |0x00=off, 0xFF=on                                                                          |
|Buzzer                  |0x12             |0x92              |1    |1 Byte                   |0x00=off, 0x01=click (25 us pulse), 0xFF=on                                                        |
|VENT_PWM                |0x13             |0x93              |1    |1 Byte                   |0=max speed, ..., 253=minimum,254=autominimum, 255=off                                     |
|LED_COLOR_R             |0x14             |0x94  set R color |1    |1 Byte                   |0 – 255                                                                                    |
|LED_COLOR_G             |0x15             |0x95  set G color |1    |1 Byte                   |0 – 255                                                                                    |
|LED_COLOR_B             |0x16             |0x96  set B color |1    |1 Byte                   |0 – 255                                                                                    |
|A7_AVG (AC RMS) |0x17| |2|LOW→HIGH|RMS ADC counts; 0xffff = unavailable in v2.2|
|DISPLAY CONTROLLER      |0x18             |0x98              |1    |1 Byte                   |0x00=off, 0xFF=on                                                                          |
|ALL PIXEL ON / OFF      |0x19             |0x99              |1    |1 Byte                   |0x00=off, 0x01=normal , 0xFF=on                                                                          |
|PANEL VGH (test branch) |0x1A             |0x9A              |1    |1 Byte                   |ILI9806E page 1 reg 0x43: bit 7 clamp on, bits 3:0 level; default 0x84 = 12.5 V |
|PANEL VGL (test branch) |0x1B             |0x9B              |1    |1 Byte                   |ILI9806E page 1 reg 0x44: bit 7 clamp on, bits 3:0 level; default 0x84 = -9.0 V |
|PANEL VCOM (test branch)|0x1C             |0x9C              |1    |1 Byte                   |ILI9806E page 1 reg 0x53: 0x00-0xC9; default 0x77 = -1.675 V |
|RESET CAUSE (test branch)|0x26            |                  |1    |1 Byte                   |MCUSR at start: 1 power-on, 2 external (reset pin / Pi GPIO11), 4 brown-out, 8 watchdog |
|WATCHDOG                |0x20             |0xA0              |1    |1 Byte                   |0x00=off, 0x01=LED indication; hard-reset modes rejected                  |
|RGB led control position|0x21             |0xA1              |1    |1 Byte                   |0x00=LOGO, 0x01=signal LED                                                                 |
|LED_COUNT |0x22| |1|1 Byte|Number of addressable LEDs (v2.1+)|
|HEATER_CONTROL |0x23|0xA3|1|1 Byte|0 = disabled, 255 = board-approved heater control (v2.1+)|
|FAN_FAULT |0x24| |1|1 Byte|0 = no fault/off, 1 = missing tach (v2.2)|
|CURRENT_STATUS |0x25| |1|1 Byte|Bit 0 valid, bit 1 acquisition fault (v2.2)|
|DFU BOOT                    |                 |0xFD              |1    |1 Command                |0xFF=DFU active                                                                            |
|CRC CHECK                  |0x7e             |0xFE              |1    |1 Byte                   |0x00=off, 0xFF=on                                                                          |
|FW_VERSION              |0x7F             |                  |1    |1 Byte                   |0xFF=Pre 2.0, 0x01=2.0, 0x02=2.1, 0x03=2.2                                                                     |  









## Protocol v2.1 corrections

- `0x22` reads the onboard LED count (one byte plus CRC).
- `0x23` reads heater-control availability (`0x00` disabled, `0xFF` enabled).
- `0xA3` configures heater control (`0xFF` enables the PE2 output, `0x00`
  releases it). The kernel uses this only with the production-board device-tree
  property `shpi,gasheater-control`. Never enable this on a Zero prototype:
  PE2/HWB is connected directly to ground there.
- `0x91` switches the heater only when control is available. `0x00` turns the
  heater off; `0xFF` turns it on. This does not disconnect the sensing supply.
- Accepted writes return the computed command/data CRC. Rejected writes return
  its bitwise complement, including corrupt CRCs and invalid LED positions.
- DFU waits for the acknowledgement transaction to finish before entering the
  bootloader. Display writes also acknowledge; register `0x19` reads pixel mode.
- Documented legacy hard-reset watchdog modes and the timed D13 reset were not
  implemented. They are now rejected instead of silently accepting them.

The heater setting is volatile and readings require the heater and appropriate
sensor warm-up. Zero defaults to input-only PE2 for prototype compatibility;
production control is enabled by the kernel's board configuration. One retains
its existing heater-output startup configuration.

Build both images from the repository root with
`python3 tools/build_avr_firmware.py`; `--check` verifies that the source builds,
firmware-directory images and installer root images agree without flashing.

## License

This project is licensed under the GPL v3 license.

## Protocol v2.2 fan supervision

- `0x24` returns fan fault (`0` normal/off, `1` no tach feedback while enabled).
  The kernel exposes it as `fan1_fault`. Requested PWM remains readable at
  `0x13`; a temporary boost does not change the requested value.
- Switching from off (`255`) to any running setting immediately applies full
  power for one second. Automatic mode (`254`) then starts at duty `210`;
  manual mode restores its requested duty.
- Two seconds without any falling tach edge mark a fault and trigger a
  one-second full-power retry. There are at most three boosts per unresolved
  stall episode, including the initial off-to-on boost, with two seconds of
  observation between boosts. Scheduling uses actual Timer0 elapsed ticks and
  runs when the main loop services its half-second fan interval.
- After the retry budget is exhausted, manual mode retains the requested duty;
  automatic mode holds full power because missing tach feedback cannot safely
  regulate airflow. The fault remains visible. No additional retry pulses are
  generated until two seconds of consecutive sample windows with tach activity,
  or an explicit off/on command. An isolated pulse does not reset the budget.
- Repeated writes or changes between running modes do not clear the fault or
  replenish retries. Off immediately cancels any boost, clears the fault and
  prevents stall detection, allowing application-controlled sampling pauses.

This detects missing tach feedback, which may also mean a disconnected tach
wire; it does not prove adequate airflow or diagnose the motor electrically.
The timings and existing assumption of two tach edges per revolution require
validation with the fitted fan. No hardware flashing or timing validation is
performed by the host regression tests.

## AC current measurement (v2.2)

Register `0x17` now reports the RMS of the sampled AC component, in ADC counts:
`sqrt(mean(x*x) - mean(x)*mean(x))`. This removes the ACS712 DC bias and no
longer assumes a sinusoidal waveform. It does not measure DC current or power.

Timer1 compare B triggers 400 ADC samples at 2 kHz (200 ms per window), with
AVCC reference and a 125 kHz ADC clock. Timer0 fan PWM is unchanged. The next
absolute Timer1 compare is scheduled in the ADC ISR; arithmetic division and
square root run in main. Other sensor channels are sampled between windows,
so their refresh is approximately four times per second under normal load.
The main loop retains its 2 ms pacing during acquisition. Backlight setup
and brightness pulses wait until acquisition stops, so the ADC ISR cannot
stretch their pulses. A pending brightness ramp completes at normal loop speed
before the next acquisition starts; display updates can therefore delay the
next current measurement. Fan control and LED updates continue during sampling.

`0x25` is a one-byte status: bit 0 = completed valid measurement, bit 1 =
acquisition fault. Startup has neither bit set. Register `0x17` returns `0xffff`
when invalid. Clipped ADC samples (0 or 1023), an ISR that misses its next
sampling deadline, or a missing ADC interrupt invalidate the window; the next
complete good window clears the fault. A previous good result remains readable
while the next window is being sampled. The ADC ISR deadline check assumes
interrupt masking remains shorter than one Timer1 wrap (32.768 ms); the existing
LED and protocol handlers are substantially shorter. Missing interrupts are
also checked by main, subject to its execution latency.

This is a sampled AC RMS measurement, not a calibrated broadband meter. The
2 kHz rate has a 1 kHz Nyquist limit; out-of-band signals can alias, and very
narrow current pulses can be missed. Accuracy depends on the board's analog
filter, ACS712 variant, ADC reference and calibration. The kernel still uses
185 mV/A for the ACS712-5A conversion. Verify known resistive and nonsinusoidal
loads on the actual board before relying on absolute current accuracy.

Hardware register setup follows the [ATmega16U4/32U4 datasheet,
sections 24.3, 24.4 and 24.9](https://ww1.microchip.com/downloads/en/DeviceDoc/Atmel-7766-8-bit-AVR-ATmega16U4-32U4_Datasheet.pdf).
Host tests cover sine, square, pulse and DC-offset inputs, clipping, arithmetic
bounds, timer wrap and timeout recovery. They do not replace electrical timing
or calibration tests.

## One / One Ethernet LCD initialization (v2.2)

`main.hex` in this repository is the image shipped with SHPI release
2026.12.04-2 (SHA256 `e0e4317b4872d4e8101f08db2d9f136da6aad1c4d90d123a01d8309aaa590a06`).

Page 1 register `0x21` (DISCTRL2) receives `0x0D` (encoded as `0x10D` in the
9-bit command/data stream): VSPL=1, HSPL=1, DPL=0 (pixel data fetched at the
rising PCLK edge), EPL=1. This is the value used by the Pimoroni HyperPixel 4.0
(same TXW 3.97" ILI9806E panel family, Raspberry Pi kernel driver
`panel-ilitek-ili9806e-spi`) and by the 2020-10-27 build.

The Pi must invert the pixel clock: legacy `dpi_output_format` bit 9
("RGB data changes on falling edge and is stable at rising edge") or KMS
`pixclk-invert`. The SHPI image writes `dpi_output_format=0x06F216` (legacy)
or `dtparam=hsync-invert,vsync-invert,pixclk-invert` (KMS). DPL and the Pi
pixel-clock edge must always change together.

| 0x21 | Used by | Pi pixel clock |
|------|---------|----------------|
| `0x09` | One builds up to 2020-10-11, including the 0x7C00 builds (see below) | inverted |
| `0x0D` | this firmware, 2020-10-27 build, HyperPixel 4.0 | inverted |
| `0x0F` | HyperTouch 4.0 | not inverted |

The panel runs in DE mode (page 1 register `0x20` is not written). The
ILI9806E datasheet does not document whether HSYNC/VSYNC are evaluated in DE
mode; HyperPixel 4.0 and HyperTouch 4.0 run with HS/VS polarities that differ
from their `0x21` setting.

Power settings (page 1), identical to HyperPixel 4.0 since July 2020 and to
HyperTouch 4.0: VGH clamp 12.5 V (`0x43=0x84`), VGL clamp -9.0 V
(`0x44=0x84`), VCOM -1.675 V (`0x52=0x00`, `0x53=0x77`), low-voltage
detection 2.4 V (`0x57=0x60`). The 2020-08 builds used the older Pimoroni
values (VGH/VGL clamps off, VCOM -1.550 V). The derivation is in
[DISPLAY-VERGLEICH-HYPERTOUCH.md](DISPLAY-VERGLEICH-HYPERTOUCH.md) (German).

The AVR waits 200 ms after Sleep-Out and another 200 ms after Display-On,
before initializing the backlight. The existing 100 ms startup settle remains.

Image data uses the Pi's parallel DPI interface; this is not a MIPI-DSI driver.
The One AVR retains its own serial LCD pins (PD4 chip-select, PB2 data, PB1
clock). HyperTouch's Raspberry Pi GPIO18/26/27 assignments and its Goodix
module load-order workaround are not copied onto this different board.
Protocol version stays `3`; no I2C register or command changed. The Zero panel
initialization is unchanged. Host tests check the actual startup command/wait
ordering; electrical display and cold/warm boot validation remains necessary.

## Test branch `test/vgh-vgl-vcom`

This branch is for display tests only; it is not used by any SHPI release.
FW_VERSION stays `0x03`; the LCD init table is unchanged (`0x21=0x0D`,
VGH/VGL/VCOM as in 2026.12.04-2).

- `0x9A`/`0x9B`/`0x9C` write page 1 registers `0x43` (VGH), `0x44` (VGL) and
  `0x53` (VCOM, `0x52` stays 0) of the running panel. Reads `0x1A`/`0x1B`/`0x1C`
  return the last values sent. Values reset to the defaults at every AVR start.
- Invalid values are rejected (inverted CRC): VGH/VGL with bits 6:4 set, VCOM
  above `0xC9` (-2.700 V; datasheet 4.4.26 requires VCOM >= VCL + 0.3 V, VCL
  is clamped to -3.0 V). Writes are also rejected until the startup init has
  finished.
- The registers are sent from the main loop, between current measurement
  windows. The LCD chip select (PD4) is also the AL3050 backlight control,
  so the backlight is re-initialized afterwards (as after `0x98`/`0x99`): it
  briefly returns to full brightness and ramps back to the set level.
- `0x26` returns the reset cause (MCUSR) captured before `main()`; `0` means
  it was already cleared (for example by a bootloader that ran first). The
  watchdog is now disabled at that point: after a watchdog reset it would
  otherwise keep running with its 16 ms timeout and `setup()` could not finish.

Voltages (page 1, datasheet ILI9806E V0.92):

| Setting | VGH `0x9A` | VGL `0x9B` | VCOM `0x9C` |
|---------|-----------|-----------|-------------|
| current (HyperPixel 4.0 since 2020-07, HyperTouch 4.0) | `0x84` 12.5 V | `0x84` -9.0 V | `0x77` -1.675 V |
| old One builds up to 2020-10-11, HyperPixel 4.0 until 2020-07 | `0x09` clamp off, ~16.8 V | `0x07` clamp off, ~-11.9 V | `0x6D` -1.550 V |

VGH clamp levels: `0x80` 10.5 V to `0x8F` 18.0 V in 0.5 V steps. VGL clamp
levels: `0x80` -7.0 V to `0x8F` -15.5 V (see datasheet 4.4.20; steps are not
uniform). VCOM: `0x01` = -0.200 V, then -12.5 mV per step. The unclamped
values follow from the charge pumps (`0x40`-`0x42`) and are not measured.

With CRC enabled (default after the kernel driver probe), a write is
`command value crc8(command, value)` (CRC-8, polynomial 0x07, init 0). The
kernel driver owns address `0x2A`, hence `-f`:

```sh
crc8() { c=0; for b in "$@"; do c=$(( c ^ b )); i=0; while [ $i -lt 8 ]; do if [ $(( c & 0x80 )) -ne 0 ]; then c=$(( ((c << 1) ^ 0x07) & 0xff )); else c=$(( (c << 1) & 0xff )); fi; i=$(( i + 1 )); done; done; printf '0x%02x\n' "$c"; }
one_panel() { i2cset -f -y 2 0x2A "$1" "$2" "$(crc8 "$1" "$2")" i; }

# old voltage set
one_panel 0x9A 0x09; one_panel 0x9B 0x07; one_panel 0x9C 0x6D
# current voltage set
one_panel 0x9A 0x84; one_panel 0x9B 0x84; one_panel 0x9C 0x77
# read back
i2cget -f -y 2 0x2A 0x1C
```

Precomputed CRCs: `0x9A 0x84 0xF6`, `0x9A 0x09 0x5C`, `0x9B 0x84 0xE3`,
`0x9B 0x07 0x63`, `0x9C 0x77 0x5F`, `0x9C 0x6D 0x19`. Bus `2` is the One's AVR
bus in the examples above; check with `i2cdetect` if it differs.

## DFU bootloader jump

Command `0xFD 0xFF` jumps to the ATmega32U4 DFU bootloader at byte address
`0x7000` (4 KB boot section), after disabling the watchdog, USB, timers and
interrupts. With CRC enabled it waits until the host has read the
acknowledgement.

One firmware builds from 2020-08-28 to 2020-10-09 jumped to `0x7C00` and left
the watchdog running; a DFU command makes them loop in resets (white LEDs)
until power-off. The current tree contains no build with that jump; older
commits in the history still do, so do not flash old revisions.
Never send `0xFD` to a board that still runs one of them: they answer reads of
`0xA0`/`0xA1` with `0xFF`, fixed builds return the CRC (`0x69`/`0x6E`). Update
such boards with HWB pulled to GND during power-on, which starts the DFU
bootloader directly.

### Matching One boot configuration and touch

`initramfs/tools/shpi_local_premount.sh::write_model_config()` writes the One
and One Ethernet display settings into the serial-specific `config.txt` block.
The KMS path uses 480x800 at 32 MHz, RGB666 CPADHI, `hsync-invert`,
`vsync-invert` and `pixclk-invert` (`pixelclk-active=0`).
The legacy path uses `dpi_output_format=0x06F216` (pixel clock inverted) and
explicit `dpi_timings`.
`configs/config_one.txt` supplies the matching KMS template.

Both One overlays retain GT911 nodes at 0x14 and 0x5d on GPIO26. Their IRQ type
is unspecified in DT so the responding controller's configuration determines
the trigger. The absent address must not reconfigure the shared IRQ. Display
rotation and touch-axis settings are unchanged. Update the AVR image and boot
configuration/overlays together; a known-model fast boot does not rewrite an
existing config block automatically.
