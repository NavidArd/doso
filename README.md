<p align="center">
  <img src="docs/img/banner.jpg" alt="Doso, the DIY intelligent coffee bean doser" width="100%">
</p>

# Doso

<p align="center">
  <a href="LICENSE"><img src="https://img.shields.io/badge/use-personal%20%26%20non--commercial-orange" alt="Personal and non-commercial use only"></a>
  <a href="LICENSES/CC-BY-NC-SA-4.0.txt"><img src="https://img.shields.io/badge/hardware%20%26%20docs-CC%20BY--NC--SA%204.0-lightgrey" alt="Hardware and docs: CC BY-NC-SA 4.0"></a>
  <a href="firmware/LICENSE"><img src="https://img.shields.io/badge/firmware-PolyForm%20Noncommercial%201.0.0-lightgrey" alt="Firmware: PolyForm Noncommercial 1.0.0"></a>
</p>

<p align="center">
  <a href="https://www.youtube.com/watch?v=0MSMV0SRoiM"><b>▶ Watch the build video on YouTube</b></a>
</p>

**A 3D-printed coffee bean doser that weighs every dose.** Fill the hopper, turn the knob to 18 g, press. Doso counts beans out one pocket at a time, weighs what has left the hopper, and stops when the dose is there.

It runs on a battery, fits on a kitchen counter, and is built from nine printed parts and about ten off-the-shelf electronics modules.

<p align="center">
  <img src="docs/img/doso-on-the-desk.jpg" alt="The first Doso on the workbench" width="49%">
  <img src="docs/img/doso-top-down.jpg" alt="Doso dosing into a jar, seen from above" width="49%">
</p>

| | |
| --- | --- |
| **Size** | 119 mm across, about 167 mm tall |
| **Hopper** | about 240 cm³, roughly 100 g of beans |
| **Dose** | set in 0.1 g steps, three presets |
| **Power** | 1200 mAh Li-Po, charged over USB-C |
| **Controller** | ESP32-C3 SuperMini, firmware 0.20 |
| **Status** | working prototype (see [Status](#status)) |

## How it works

<p align="center">
  <img src="docs/img/how-it-doses.jpg" alt="Section through the hopper: beans pool at the low side of a tilted disc" width="80%">
</p>

- **A tilted disc.** The disc lies on a plate tilted 45 degrees. Beans pool at its low side. Each of the 12 pockets lifts a bean out of the pool, carries it up the slope and drops it through a hole at the top, down a chute and out of the centre of the base.
- **It weighs what is left.** The hopper, disc, motor and chute sit together on a 1 kg load cell. The shell, screen, battery and electronics do not touch them. The dose is the weight the hopper has lost.
- **It weighs at rest.** The disc turns in bursts. After each burst the motor is switched off, the scale settles, and only then is the weight read.
- **It learns your beans.** The firmware keeps a running figure for what one pocket delivers and sizes each burst from it, so the last burst lands close to the target.
- **It gets itself unstuck.** If several pockets in a row deliver nothing, it backs up, shakes, and if needed doses in the other direction.

<p align="center">
  <img src="docs/img/exploded.jpg" alt="Exploded view of the printed parts" width="80%">
</p>

## Build one

| Step | Where |
| --- | --- |
| 1. Buy the parts and print the files | [Build guide](docs/build-guide.md) · [Print profile on MakerWorld](https://makerworld.com/en/models/3712349-doso-diy-coffee-bean-doser-that-weighs-every-dose) |
| 2. Wire it | [Wiring](docs/wiring.md) |
| 3. Flash and calibrate | [Firmware](firmware/README.md) |

| Folder | Contents |
| --- | --- |
| [`print/`](print) | STL files, already turned to their print orientation. Also on [MakerWorld](https://makerworld.com/en/models/3712349-doso-diy-coffee-bean-doser-that-weighs-every-dose) with a ready print profile |
| [`cad/`](cad) | The same parts as STEP, in assembled position, for editing |
| [`firmware/`](firmware) | Arduino / PlatformIO sketch for the ESP32-C3 |
| [`docs/`](docs) | Build guide, wiring diagram, pictures |

## Status

Doso is a working prototype, built once.

- **Measured on the first unit:** three 18 g doses in a row read 18 g on Doso and 18.1 to 18.2 g on a separate coffee scale. A dose takes about a minute.
- **Not yet printed in this exact form:** the base in `print/` has one change since the first unit was built (a wall around the load cell was removed because it blocked two of the screen screws). The stand and grinder adapter in `print/optional/` were drawn for an earlier, 15 mm shorter base and have not been printed.
- **Known limits:** the scale reading drifts if the motor cable or the trim ring presses on the hopper, and Wi-Fi update mode has been compiled but had little testing on hardware.

## The video

Doso is the first build on the **Coffee Loop** YouTube channel: DIY builds you can print and wire yourself.

**[I Got Tired of Weighing Coffee, So I Built This](https://www.youtube.com/watch?v=0MSMV0SRoiM)**: the whole build in 14 minutes, from the first sketch to the first accurate dose.

<p>
  <a href="https://www.youtube.com/watch?v=0MSMV0SRoiM"><img src="docs/img/coffee-loop.jpg" alt="Watch the Doso build video on the Coffee Loop channel" width="260"></a>
</p>

More builds on the [Coffee Loop channel](https://www.youtube.com/channel/UCS1kTFpaqIJRF7ua2t98Aow).

## License

Doso is free for **personal, non-commercial use**. Build one, change it, print parts for a friend, and share your changes with credit to this project. **Selling it is not allowed**: no units, kits, printed parts, boards or firmware, modified or not, and no use in a commercial product or service.

| Part | License |
| --- | --- |
| Firmware ([`firmware/`](firmware)) | [PolyForm Noncommercial 1.0.0](firmware/LICENSE) |
| CAD, print files, docs and images | [CC BY-NC-SA 4.0](LICENSES/CC-BY-NC-SA-4.0.txt) |

The name **Doso** and the Doso logo are not covered by either license. Call your build "based on Doso", but do not name or brand your own product or listing "Doso". [`LICENSE`](LICENSE) has the details and [`REUSE.toml`](REUSE.toml) maps every file to its license.

Want to sell something based on Doso? [Get in touch](https://github.com/NavidArd) first. Want to contribute? See [CONTRIBUTING.md](CONTRIBUTING.md).

© 2026 Navid
