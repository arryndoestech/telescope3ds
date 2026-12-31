# Telescope3DS

Watch, hear and control a **New 3DS / New 2DS** on your computer over Wi-Fi, on an unmodified
[Luma3DS](https://github.com/LumaTeam/Luma3DS).

> **There is no password.** While the server is running, anyone on the same network can watch and control the
> console.

## Setup

You need Luma3DS 13.0 or newer on the SD card, and Python 3 on the computer.

1. Hold **SELECT** while switching the console on, turn on **"Enable loading external FIRMs and modules"** and
   press **START**.
2. Get the files from the [latest release](https://github.com/arryndoestech/telescope3ds/releases/latest).
   Install `telescope3ds.cia` with FBI, or copy `telescope3ds.3dsx` to the folder `3ds` on the SD card.
3. Open **Telescope3DS** on the console. This starts the server; you can then close the app and play. Do this
   again each time you have switched the console off.
4. On the computer:

   ```
   python3 -m pip install pygame-ce
   python3 streaming.py
   ```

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

Game controllers work, too. **H** opens the settings, **Shift+H** shows all buttons. More options:
`python3 streaming.py --help`.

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
