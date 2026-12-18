# PrintSim

A 3D print simulator for Klipper printers. Tuned for the Elegoo Neptune 4 Max with OrcaSlicer / PrusaSlicer G-code.

PrintSim reads a sliced G-code file and plays the print back layer by layer in 3D. It predicts print time, shows where the part sags or warps, and checks the hotend flow limit.

## Screenshots

![Layer-by-layer 3D view colored by feature type](docs/screenshots/feature.png)

*Layer-by-layer 3D view, colored by feature type.*

![Sag and droop view, exaggerated 5x](docs/screenshots/sag.png)

*Sag / droop view with 5x exaggeration. Red lines show where overhangs droop.*

![Warp lift view, exaggerated 8x](docs/screenshots/warp.png)

*Warp lift view with 8x exaggeration. Corners lift as the part grows.*

![Speed view](docs/screenshots/speed.png)

*Speed view, colored by toolhead speed.*

![First-layer view from the top](docs/screenshots/first-layer.png)

*First layer from the top, colored by first-layer squish.*

## Features

- **Printer profiles** - reads settings from the G-code itself (most slicers embed the whole config), from a slicer profile (`.ini` / Orca `.json`), from Klipper's `printer.cfg`, or live from the printer over the network (Moonraker, port 7125).
- **Bed mesh view** - reads the mesh from the printer or `printer.cfg` and shows how the first layer lands on the real bed, with Klipper's mesh fade.
- **Layer-by-layer 3D playback** - color the print by feature type, sag, support class, warp lift, total deformation, speed, flow, layer time, fan, first-layer squish, or print order.
- **Time estimate** - follows Klipper's motion planner (acceleration and square corner velocity).
- **Physics model** - unsupported overhangs and bridges sag, heat build-up on fast layers makes it worse, sagged layers carry up into the next ones, corners lift (warping) as the part grows, and the hotend's flow limit is checked.
- **Live printer connection** - download G-code from the printer and read its settings over Moonraker.
- **Headless mode** - render a PNG and print a text report without opening a window.

## Quick start (Windows)

1. Download `PrintSim-Setup.bat` from the [Releases](../../releases) page.
2. Double-click it. It installs Python 3.12 if needed, then copies PrintSim to `%LOCALAPPDATA%\PrintSim`.
3. Start **PrintSim** from the Desktop or Start menu.
4. Drop a `.gcode` file onto the window, or right-click a `.gcode` file and choose **Simulate with PrintSim**.

The installer does not need admin rights. It adds a Start menu shortcut, a Desktop shortcut, a "Simulate with PrintSim" context menu entry for `.gcode` / `.gco` files, and an entry in Settings > Apps > Installed apps.

See [docs/USAGE.md](docs/USAGE.md) for controls and options.

## Run from source

```bash
python print_sim.py part.gcode
```

Requirements: Python 3.10+ and Tk. On first run, PrintSim installs `numpy`, `pillow` and `tkinterdnd2` automatically if they are missing.

To run headless:

```bash
python print_sim.py part.gcode --render out.png --mode sag --exaggerate 5 --report
```

## Command line options

| Option | What it does |
| --- | --- |
| `gcode` | G-code file to open |
| `--profile FILE` | Load a `.ini`, `.json` or `printer.cfg` profile (repeatable) |
| `--printer IP` | Read settings and bed mesh from a printer over Moonraker |
| `--api-key KEY` | API key for the printer, if it needs one |
| `--render FILE.png` | Headless mode: write a PNG instead of opening the window |
| `--mode NAME` | Color mode keyword: `feature`, `sag`, `support`, `warp`, `speed`, `flow`, ... |
| `--layer N` | Layer to show (1-based; 0 = last layer) |
| `--exaggerate N` | Exaggerate deformation on screen |
| `--mesh-exaggerate N` | Exaggerate the bed mesh on screen |
| `--view NAME` | Camera view: `iso`, `front`, `side`, `top`, `below` |
| `--size WxH` | Render size, default `1600x1000` |
| `--report` | Print the findings report |
| `--material NAME` | Filament material (`auto` by default) |
| `--mesh-mode NAME` | Bed mesh handling: `auto`, `applied`, `not applied` |

## Controls

- **Mouse:** left-drag = orbit, right-drag (or Shift+left-drag) = pan, wheel = zoom.
- **Keys:** Up/Down = layer, Space = play/pause, Home/End = first/last layer.

## Supported file types

- G-code: `.gcode`, `.gco` (text G-code). Binary G-code (`.bgcode`) is not supported.
- G-code with embedded slicer config (PrusaSlicer, OrcaSlicer, Cura-style headers).
- Slicer profiles: `.ini`, Orca `.json`.
- Klipper config: `printer.cfg`.

## Uninstall

Open Settings > Apps > Installed apps, find **PrintSim**, and choose Uninstall. Or run:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File "$env:LOCALAPPDATA\PrintSim\uninstall.ps1"
```

## Disclaimer

PrintSim is an estimate tool. Print results depend on your printer, filament and settings. Always check the real print and your printer's safety limits.

## License

MIT License. See [LICENSE](LICENSE).
