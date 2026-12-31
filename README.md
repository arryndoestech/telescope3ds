# Telescope3DS

Play your 3DS games on the real console from the comfort of your PC, via Wi-Fi.

## Setup

You need a New 3DS or New 2DS with Luma 13.0 or newer, and Python installed on your computer.

1. Get the files from the [latest release](https://github.com/arryndoestech/telescope3ds/releases/latest).
   Install `telescope3ds.cia` with FBI, or copy `telescope3ds.3dsx` to the folder `3ds` on the SD card.
2. Open **Telescope3DS** on the console. The first time, it may offer to turn on Luma's option "Enable loading
   external FIRMs and modules" and to restart the console: press **X**, then open it again.
3. The server is running now; you can close the app and play. Open the app again each time you have switched the
   console off.
4. On the computer:

   ```
   python3 -m venv venv
   ./venv/bin/pip install pygame-ce
   ./venv/bin/python streaming.py
   ```

   The next time, only the last line is needed.
   On Windows, use `python` instead of `python3` and `venv\Scripts\`
   instead of `./venv/bin/`.

If the console is not found, add `--ip` and the address that the app shows.

## Controls

| Computer | Console |
|---|---|
| W A S D / arrow keys | circle pad / D-pad (**F3** swaps them) |
| Shift + arrow keys | C-stick |
| L, K, I, J | A, B, X, Y |
| Q, E / 1, 3 | L, R / ZL, ZR |
| Return, Backspace, Home | START, SELECT, HOME |
| Mouse on the bottom screen | stylus |

Controller input is also supported  
**H** opens the settings  
**Shift+H** shows button mappings  
More options:
`./venv/bin/python streaming.py --help`.

![The settings of the viewer](docs/settings.png)

If remote control is not available, turn off InputRedirection in Luma's Rosalina menu.

## Building

Run `make`. You need [devkitPro](https://devkitpro.org/wiki/Getting_Started) (devkitARM, libctru) and
[makerom](https://github.com/3DSGuy/Project_CTR).

## Credits and license

[GPL version 3](LICENSE) or later. Contains changed code from [Luma3DS](https://github.com/LumaTeam/Luma3DS) (Aurora
Wright, TuxSH and contributors; input hooks mainly by Stary). The app follows
[3ds-recorder](https://github.com/BolgarMaxym97/3ds-recorder) by BolgarMaxym97
([MIT](docs/LICENSE-3ds-recorder.txt)). Inspired by
[Byebyesky's streaming fork](https://github.com/Byebyesky/Luma3DS-Streaming-Fork).
