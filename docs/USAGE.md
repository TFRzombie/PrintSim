# Using PrintSim

## Screenshots

| Feature type | Sag / droop (5x) |
| --- | --- |
| ![Feature type](screenshots/feature.png) | ![Sag](screenshots/sag.png) |

| Warp lift (8x) | Speed |
| --- | --- |
| ![Warp](screenshots/warp.png) | ![Speed](screenshots/speed.png) |

![First layer](screenshots/first-layer.png)

*First layer from the top, colored by first-layer squish.*

## Open a G-code file

You can open a file in four ways:

1. Double-click `print_sim.py` (or the PrintSim shortcut) and use **File > Open G-code**.
2. Drop a `.gcode` file onto the PrintSim window.
3. Drop a `.gcode` file onto the PrintSim shortcut.
4. Right-click a `.gcode` file in Explorer and choose **Simulate with PrintSim**.

## Load printer settings

PrintSim gets settings from these sources, in order of priority:

1. Your printer over the network (**Connect printer**, Moonraker on port 7125).
2. A profile file you load (**Load profile file**): `.ini`, Orca `.json`, or Klipper `printer.cfg`.
3. The config block embedded in the G-code (PrusaSlicer and OrcaSlicer embed it).
4. Built-in defaults.

## View the simulation

- **Orbit:** left-drag.
- **Pan:** right-drag, or Shift+left-drag.
- **Zoom:** mouse wheel.
- **Change layer:** Up / Down keys.
- **Play or pause:** Space.
- **First or last layer:** Home / End.

Use the layer slider and the play button to step through the print.

## Color modes

The color mode box changes what the colors mean:

| Mode | Shows |
| --- | --- |
| Feature type | Walls, infill, supports, bridges and so on |
| Sag / droop (mm) | How far lines droop |
| Support class | Supported, overhang, bridge, cantilever, floating |
| Warp lift (mm) | How far corners lift |
| Total deformation (mm) | Sag plus warp |
| Speed (mm/s) | Toolhead speed |
| Volumetric flow (mm³/s) | Extrusion flow rate |
| Layer time (s) | Time spent on each layer |
| Fan (%) | Part cooling fan speed |
| First-layer squish | How much the first layer is pressed into the bed |
| Print order (time) | When each part of the print is laid down |

## Findings report

PrintSim lists findings on the right side. Each finding has a level:

- Info (blue)
- Warning (yellow)
- Risk (red)

Use **Export report (.txt)** to save the report.

## Bed mesh

Load the bed mesh from the printer or `printer.cfg`. The mesh view shows where the first layer is too squished or too high, with Klipper's mesh fade applied.

You can exaggerate the mesh height with the spin box under the mesh view.
