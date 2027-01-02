# Telescope3DS

Play your 3DS games on the real console from the comfort of your PC, via Wi-Fi.

![Telescope3DS in a web browser](docs/web-viewer.png)

## Setup

You need a New 3DS or New 2DS with Luma 13.0 or newer, and any device with a web browser in the same network.

1. On the console, open FBI, choose **Remote Install** > **Scan QR Code** and scan this:

   ![QR code for FBI](docs/install-qr.png)

   Or get the files from the [latest release](https://github.com/arryndoestech/telescope3ds/releases/latest):
   install `telescope3ds.cia` with FBI, or copy `telescope3ds.3dsx` to the folder `3ds` on the SD card.
2. Open **Telescope3DS** on the console. The first time, it may offer to turn on Luma's option "Enable loading
   external FIRMs and modules" and to restart the console: press **X**, then open it again.
3. The server is running now. Open the address that the app shows (like `http://192.168.178.20`) in your browser.

You can close the app and play. Open it again each time you have switched the console off.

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
On touch screens there are on-screen buttons  
**H** opens the settings  
**Shift+H** shows button mappings and lets you change them

For more settings (automatic quality, smooth motion, status texts and so on) add `/expert` to the address, like
`http://192.168.178.20/expert`. In `streaming.py` the option `--expert` does the same.

If remote control is not available, turn off InputRedirection in Luma's Rosalina menu.

## Image format

The settings have a format for each screen:

| Format | |
|---|---|
| H.264 | by far the smallest for 3D games and moving maps, but the most work for the console; the default for the top screen |
| JPEG+ | larger, but less work for the console; the default for the bottom screen |
| automatic | only for the top screen: JPEG+, or H.264 while the Wi-Fi is too slow for it |

## Desktop viewer

`streaming.py` does the same as the web page in a window of its own. It needs Python:

```
python3 -m venv venv
./venv/bin/pip install pygame-ce av
./venv/bin/python streaming.py
```

The next time, only the last line is needed. (`av` is for the format H.264 and can be left out.)
On Windows, use `python` instead of `python3` and `venv\Scripts\` instead of `./venv/bin/`.

If the console is not found, add `--ip` and the address that the app shows, without `http://`.
More options: `./venv/bin/python streaming.py --help`.

## Building

Run `make`. You need [devkitPro](https://devkitpro.org/wiki/Getting_Started) (devkitARM, libctru) and
[makerom](https://github.com/3DSGuy/Project_CTR).

## Credits and license

[GPL version 3](LICENSE) or later. Contains changed code from [Luma3DS](https://github.com/LumaTeam/Luma3DS) (Aurora
Wright, TuxSH and contributors; input hooks mainly by Stary). The H.264 encoder uses parts of
[minih264](https://github.com/lieff/minih264) ([CC0](module/codecs/third_party/minih264/LICENSE)). The codecs that are only
for comparison (`module/bench`) contain code from libwebp and the WebM Project, and tables from FFmpeg. The app follows
[3ds-recorder](https://github.com/BolgarMaxym97/3ds-recorder) by BolgarMaxym97
([MIT](docs/LICENSE-3ds-recorder.txt)). Inspired by
[Byebyesky's streaming fork](https://github.com/Byebyesky/Luma3DS-Streaming-Fork).
