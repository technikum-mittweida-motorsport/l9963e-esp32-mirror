# Contributing to l9963e-esp32

This repository is the ESP32 port of [l9963e-lib](https://gitlab.com/tm-motorsport/l9963e-lib) (SPI, esp_timer, GPIOs and the `L9963E::Esp32Chain` class). The general rules (license of contributions, sign-off, safety-relevant
changes, commit style, conduct) are the same as for the library:
**[l9963e-lib CONTRIBUTING.md](https://gitlab.com/tm-motorsport/l9963e-lib/-/blob/main/CONTRIBUTING.md)**.
The short version and what is special here:

## Ways to help

- **Bug**: open an issue with the *Bug* template (board, framework, pins, chain, log).
- **Hardware report**: results from your bench are welcome as an issue; driver-level results
  go to the [l9963e-lib issues](https://gitlab.com/tm-motorsport/l9963e-lib/-/issues).
- **Code**: fork, branch off `main`, one topic per merge request, fill in the template.

## Checks

```sh
# every board / framework the CI builds
for b in esp32-s3-devkitc-1 esp32dev; do for f in arduino espidf; do
  pio ci examples/basic --lib . --board $b --project-option "framework=$f"
  pio ci examples/ring  --lib . --board $b --project-option "framework=$f"
done; done
```

## Rules for this repository

- The port uses only ESP-IDF drivers, so it works under Arduino and ESP-IDF; keep it that way.
- Every control pin may be `HARDWIRED`; new pins must allow that too.
- Changes to the driver itself (frames, registers, measurement, balancing) belong in
  [l9963e-lib](https://gitlab.com/tm-motorsport/l9963e-lib), not here.
- Bump `version` in `library.json` and the pinned `l9963e-lib` tag only in a release.

## License of contributions

GPL-3.0-or-later, inbound = outbound (see [LICENSE](LICENSE) and [LICENSE-TMM.md](LICENSE-TMM.md)).
Sign your commits off (`git commit -s`, [Developer Certificate of Origin](https://developercertificate.org/)).
New files start with the SPDX lines (`SPDX-FileCopyrightText: <year> <your name>`,
`SPDX-License-Identifier: GPL-3.0-or-later`); existing copyright lines stay.

## Contact

Issues and merge requests on [gitlab.com/tm-motorsport/l9963e-esp32](https://gitlab.com/tm-motorsport/l9963e-esp32).
Maintainer: Moritz Kockert, Formula Student Team TMM (Technikum Mittweida Motorsport).
