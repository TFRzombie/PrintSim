# Printer and slicer compatibility

## Printers

PrintSim is tuned for the **Elegoo Neptune 4 Max** running Klipper.

It works with any Klipper printer that exposes the Moonraker API on port 7125 for live settings, G-code download and bed mesh data.

Without a live connection, PrintSim still works from the G-code config block, a slicer profile or a `printer.cfg` file.

## Slicers

- **OrcaSlicer** - recommended. Its `.json` profiles and embedded config are read.
- **PrusaSlicer** - its embedded config and `.ini` profiles are read.
- **Cura** - reads Cura-style G-code headers. For full settings, load a profile file.

## Materials

PrintSim has built-in material tables for common filaments, including PLA, PETG, ABS, ASA and TPU. It uses these for temperatures, sag and warp behavior, and density (for filament length and weight estimates).

Use `--material` to force a material, or let PrintSim pick it from the G-code.

## File formats

| Format | Supported |
| --- | --- |
| `.gcode` (text) | Yes |
| `.gco` (text) | Yes |
| `.bgcode` (binary) | No |
| Slicer `.ini` | Yes |
| Orca `.json` | Yes |
| Klipper `printer.cfg` | Yes |
