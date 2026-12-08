# Doso firmware 0.20

For the ESP32-C3 SuperMini, wired as in [docs/wiring.md](../docs/wiring.md). One file: [`bean_doser/bean_doser.ino`](bean_doser/bean_doser.ino).

## Flashing

**Arduino IDE**

1. Install the ESP32 board package and the **U8g2** library (olikraus).
2. Board: `ESP32C3 Dev Module`. Set **USB CDC On Boot: Enabled**.
3. Open `bean_doser/bean_doser.ino`, plug the ESP32 in over USB-C with the doser's switch **off**, and upload.

**PlatformIO**

```
cd firmware
pio run -t upload
```

The first upload goes by cable. After that, updates can go over Wi-Fi (below), which matters because the USB port is not reachable once the unit is closed.

## Using it

| Knob | Does |
| --- | --- |
| Turn | Set the dose in 0.1 g steps |
| Press | Start, or stop a running dose |
| Double press | Next of three saved presets |
| Hold | Menu |

The idle screen shows the weight left in the hopper and how many doses of the current preset that is, with a battery symbol on top.

**Menu**

| Entry | Does |
| --- | --- |
| Calibrate | Two steps: empty hopper, then a known weight (20 to 500 g, dial in its value). Hands off while it measures |
| Zero empty hopper | Re-zeroes with the hopper empty |
| Purge | Runs the disc to empty the hopper or check direction |
| Scale test | Live reading with the motor off. Tap the hopper: the number must come back |
| Update (Wi-Fi) | Firmware update without a cable |
| Back | |

## How it doses

The hopper, disc and motor sit on the load cell, so the dose is the weight the hopper has lost.

1. Weigh the hopper at rest.
2. Turn the disc a planned number of pockets at full speed: as many as can go without passing the target, judged from what a pocket has been delivering.
3. Stop, switch the motor off (its drive current disturbs the load cell), wait until the scale is steady, weigh. The dose is only ever counted from these weights at rest.
4. Repeat until the hopper has lost the dose to within half a bean.

**Stalls.** Nothing is judged while the disc turns. Only when four pockets in a row have delivered under a quarter of what they should does it act: back up a pocket and a half and carry on; if that keeps failing, back up further with a few shakes; only then turn round and dose the other way. A burst that delivers resets this. After six rescues in a row with nothing delivered it stops and asks for help.

**Learning.** Grams per pocket, its spread and the weight of a bean are learned and kept across power cycles. New beans take a dose or two to settle.

## Update over Wi-Fi

Menu > **Update (Wi-Fi)**. The motor is switched off and the doser becomes its own Wi-Fi access point, `Doso-update`. Nothing about your home network is stored.

- **Change the password first.** `OTA_PASS` near the top of the sketch is a published default.
- **Browser:** in the Arduino IDE choose Sketch > Export Compiled Binary. Join `Doso-update`, open `http://192.168.4.1`, choose the plain `.bin` file (not `bootloader` or `partitions`), Upload. The doser restarts by itself.
- **Arduino IDE:** while joined to `Doso-update`, the port list shows a network port `doso`.
- **Leaving:** press the knob, or wait 10 minutes.
- If an upload fails, the old firmware stays in place.
- Needs a partition scheme with two app slots (the default "4MB with spiffs" has them).

This mode has had little testing on hardware. Keep the cable route available until it has worked once on your unit.

## Settings at the top of the sketch

| Setting | Default | Meaning |
| --- | --- | --- |
| `DIR_FORWARD` | 1 | Set to 0 if Purge carries beans up the front half of the disc |
| `BATTERY_SENSE` | 1 | 0 hides the battery symbol when no divider is fitted |
| `FAST_RPM` | 30 | Burst speed. Raise it if the motor has torque to spare |
| `SLOW_RPM` | 20 | Speed of short and rescue moves |
| `HX_SPS` | 10 | 80 if you set the HX711 RATE jumper |
| `TILTED_HOPPER` | 1 | Leave at 1 for the hopper in this repository |
| `BAFFLE` | 0 | Leave at 0: this hopper runs without a baffle |
| `OTA_PASS` | `dosoupdate` | Wi-Fi update password. Change it |

## Dose report

With a serial monitor open at 115200 baud, every dose ends with a block between `=== DOSE REPORT ===` and `=== END ===`: target and counted weight, time spent turning and weighing, bursts, pockets turned and grams per pocket, rescues, knocks on the scale, and what was learned. Type `?` while idle for the current status.

## License

[PolyForm Noncommercial 1.0.0](LICENSE): free for personal, non-commercial use. Selling this firmware, or devices or kits that run it, is not allowed. See the [License section](../README.md#license) of the main README.
