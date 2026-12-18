# Command line reference

```
python print_sim.py [gcode] [options]
```

## Positional arguments

| Name | Description |
| --- | --- |
| `gcode` | G-code file to open (optional) |

## Options

| Option | Default | Description |
| --- | --- | --- |
| `--profile FILE` | none | Load a `.ini`, `.json` or `printer.cfg` profile. Can be given more than once. |
| `--printer IP` | none | Connect to a printer at this IP over Moonraker (port 7125). |
| `--api-key KEY` | empty | API key for the printer connection. |
| `--render FILE.png` | none | Headless mode. Write a PNG and exit. |
| `--mode NAME` | `feature` | Color mode keyword. Matches the start of a color mode name. |
| `--layer N` | `0` | Layer to show. 1-based. 0 means the last layer. |
| `--exaggerate N` | `1.0` | Scale deformation on screen. |
| `--mesh-exaggerate N` | `1.0` | Scale bed mesh height on screen. |
| `--view NAME` | `iso` | Camera view: `iso`, `front`, `side`, `top`, `below`. |
| `--size WxH` | `1600x1000` | Render size in pixels. |
| `--report` | off | Print the findings report to the console. |
| `--material NAME` | `auto` | Filament material. |
| `--mesh-mode NAME` | `auto` | Bed mesh handling: `auto`, `applied`, `not applied`. |

## Color mode keywords

- `feature` - feature type
- `sag` - sag / droop
- `support` - support class
- `warp` - warp lift
- `deform` - total deformation
- `speed` - speed
- `flow` - volumetric flow
- `layer` - layer time
- `fan` - fan percent
- `first` - first-layer squish
- `order` - print order

## Examples

Render the last layer, colored by sag, with 5x exaggeration, and print the report:

```bash
python print_sim.py part.gcode --render out.png --mode sag --exaggerate 5 --report
```

Render the first layer from the front:

```bash
python print_sim.py part.gcode --render first.png --layer 1 --view front
```

Read live settings and the bed mesh from a printer:

```bash
python print_sim.py part.gcode --printer 192.168.1.50
```
