# How PrintSim works

PrintSim is one Python file, `print_sim.py`. It is split into these parts:

1. **Printer profile** - material table, defaults and profile keys.
2. **Bed mesh** - Klipper mesh parsing and lookup.
3. **Live printer** - Moonraker API client and local network discovery.
4. **G-code parser** - reads moves, layers, features, temperatures and the embedded slicer config.
5. **Motion planner** - Klipper-style junction speed, acceleration and time estimate.
6. **Physics** - support and overhang checks, bridges, cantilevers, sag, layer inheritance, warping and bed mesh offset.
7. **Renderer** - software 3D renderer: point splatting, z-buffer and deferred shading.
8. **Bed mesh heatmap** - image for the mesh tab.
9. **Pipeline helper** - runs the analysis and makes the report.
10. **GUI** - Tkinter window.

## Example renders

![Feature type](screenshots/feature.png)

*Feature type view.*

![Sag](screenshots/sag.png)

*Sag / droop view with 5x exaggeration.*

## Physics model

- Each extrusion line is checked against the layer below.
- Lines hanging past the edge droop.
- Fully unsupported runs are bridges (anchored at both ends), cantilevers (one end) or floating.
- Sag grows with less fan, hotter nozzle, short layer time and material type.
- About half of a layer's sag carries up into the next layer.
- Warping comes from shrinkage. It is worse far from the center and with weak bed adhesion.
- The flow check compares volumetric flow against the hotend limit.

## Renderer

The renderer uses NumPy only. It projects the extrusion samples to the screen, keeps a z-buffer, fills gaps, and shades from the depth buffer. No GPU is needed.

## Dependencies

- `numpy` - math and rendering
- `pillow` - PNG export and icon generation
- `tkinter` - GUI (ships with Python)
- `tkinterdnd2` - optional drag and drop
