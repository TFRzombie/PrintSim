# Troubleshooting

## The installer says it cannot find Python

Install Python 3.12 from python.org. Tick **Add python.exe to PATH** during setup. Then run the installer again.

## A library fails to install

Open a terminal and run:

```bash
python -m pip install --user numpy pillow tkinterdnd2
```

If that fails, check your internet connection and try again.

## The window does not open

1. Open `%LOCALAPPDATA%\PrintSim\printsim.log` and read the last lines.
2. Run the app from a terminal to see the error:

   ```bash
   python "%LOCALAPPDATA%\PrintSim\print_sim.py"
   ```

## Binary G-code is not supported

Files ending in `.bgcode` are compressed. PrintSim cannot read them.

Open the file in your slicer and export normal text G-code (`.gcode`) instead.

## Printer connection fails

- Check the printer is on and on the same network as your PC.
- Check the IP address and port. Moonraker uses port 7125.
- If your printer has an API key set, enter it in the connection tab.
- Use **Find printers** to scan your local network.

## Bed mesh looks wrong

- Check the mesh mode setting (`auto`, `applied`, `not applied`).
- Make sure the profile matches the printer.
- Load the mesh from `printer.cfg` if the live connection is not available.

## File dialog asks which app to use

Right-click the `.gcode` file, choose **Open with**, and pick PrintSim. If you installed PrintSim with the installer, you can also use **Simulate with PrintSim**.
