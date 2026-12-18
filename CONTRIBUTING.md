# Contributing to PrintSim

Thanks for helping. Here are a few simple rules.

## Reporting bugs

Open an issue and include:

- Your printer model and slicer.
- The PrintSim version (shown in the window title).
- The exact steps to reproduce the bug.
- The error text or a screenshot, if you can.
- A small G-code sample that shows the problem, if possible.

## Suggesting features

Open an issue and describe:

- What you want to do.
- Why the current behavior is not enough.
- Any printer or slicer details that matter.

## Code changes

1. Keep the app in one file: `print_sim.py`.
2. Keep it free of extra dependencies unless they are really needed.
3. Test with a real G-code file from at least one slicer.
4. Describe what you changed and why in the pull request.

## Installer changes

The installer is `PrintSim-Setup.bat`. It embeds `print_sim.py` as a base64 payload. If you change the script, update the payload in the installer too.

## License

By contributing, you agree that your work is released under the MIT License.
