# nano_robot

Camera NanoTank on a Seeed Studio XIAO ESP32S3 Sense: a palm-sized tracked robot that streams video and sound over WiFi and is driven from a web page served by the board itself.

- [docs/build-guide.html](docs/build-guide.html): full build guide (parts, printing, wiring, assembly, firmware, driving) as a single page with the photos built in; open it in any browser
- [docs/build-guide.md](docs/build-guide.md): the same guide's source. After editing it, run `python3 docs/build_html.py` to rebuild the HTML page.
- `nanotank/`: firmware, version 1.0.2 (see `nanotank/version.h` and [CHANGELOG.md](CHANGELOG.md))
- `cad/`: 3D print files

Before you flash the firmware, change `AP_PASSWORD` and `OTA_PASSWORD` at the top of `nanotank/nanotank.ino`. Both default to `nanotank`.

## Credits

- The NanoTank build and print files are by [陳亮 (moononournation)](https://www.instructables.com/member/%E9%99%B3%E4%BA%AE): [Camera NanoTank on Instructables](https://www.instructables.com/Camera-NanoTank/) and [XIAO NanoTank on Thingiverse](https://www.thingiverse.com/thing:5994079).
- The NanoTank idea is from [@ushineko3n](https://twitter.com/ushineko3n/status/1490627407963095041).
- The `nanotank` firmware is a rewrite inspired by the author's [FSBrowserPlus](https://github.com/moononournation/FSBrowserPlus).

## License

This repository mixes code and adapted creative work, so its parts have different licenses:

| Part | License |
| --- | --- |
| Firmware (`nanotank/`) and `docs/build_html.py` | [MIT](LICENSE) |
| Build guide and photos (`docs/`) | CC BY-NC-SA 4.0, see [docs/LICENSE.md](docs/LICENSE.md) |
| Print files (`cad/`) | CC BY-NC-SA, see [cad/LICENSE.txt](cad/LICENSE.txt) and [cad/MODIFICATIONS.md](cad/MODIFICATIONS.md) |

The guide and print files are non-commercial and share-alike: you may share and adapt them for non-commercial use, with credit, under the same license.
