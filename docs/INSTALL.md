# Installing PrintSim

## Requirements

- Windows 10 or Windows 11
- Python 3.10 or newer with Tk
- Internet access for the first install (to fetch libraries)

## Run the installer

1. Download `PrintSim-Setup.bat` from the Releases page.
2. Double-click it.
3. Wait for it to finish. It opens PrintSim at the end.

The installer:

- Finds Python 3.10+ or installs Python 3.12 for your user with `winget`.
- Copies PrintSim to `%LOCALAPPDATA%\PrintSim`.
- Installs `numpy`, `pillow` and `tkinterdnd2`.
- Creates a Desktop shortcut and a Start menu shortcut.
- Adds **Simulate with PrintSim** to the right-click menu for `.gcode` and `.gco` files.
- Adds an entry in Settings > Apps > Installed apps.

The installer does not need admin rights. It writes only to your user folder and `HKCU` registry keys.

## What gets installed

```
%LOCALAPPDATA%\PrintSim\
  print_sim.py      the app
  printsim.ico      the icon
  uninstall.ps1     the uninstaller
  printsim.log      log file, written when there is no console
```

## Uninstall

Use Settings > Apps > Installed apps > PrintSim > Uninstall.

Or run:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File "$env:LOCALAPPDATA\PrintSim\uninstall.ps1"
```

## Manual install

If you do not want to run the installer:

1. Install Python 3.10+ from python.org and tick **Add python.exe to PATH**.
2. Install the libraries:

   ```bash
   python -m pip install numpy pillow tkinterdnd2
   ```

3. Run the app:

   ```bash
   python print_sim.py
   ```
