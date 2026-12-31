# Telescope3DS

Watch, hear and control a **New Nintendo 3DS / New 2DS** on your computer, over Wi-Fi, while you play.
It runs on an unmodified [Luma3DS](https://github.com/LumaTeam/Luma3DS).

- Both screens, next to each other, stacked or in two windows
- The console's sound
- Remote control with keyboard, mouse (as the stylus) and game controllers; the console's own buttons
  keep working
- The picture quality adapts to the speed of the Wi-Fi

It has two parts: an app for the console that starts a small background module, and `streaming.py`, the viewer
for the computer.

> **There is no password.** While the server is running, anyone on the same network can watch and control the
> console. Stop it in the app when you are on a network you don't trust.

## What you need

- A New 3DS, New 3DS XL or New 2DS XL. The old models are not supported.
- Luma3DS 13.0 or newer, started from the SD card (tested with 13.5)
- The Homebrew Launcher, or a CIA installer such as FBI
- A computer on the same network with Python 3 and [pygame-ce](https://pyga.me). It has been used on macOS
  and Linux.

## Setup

**On the console**

1. Install the app, one of the two is enough:
   - `telescope3ds.3dsx`: copy it to the folder `3ds` on the SD card. It appears in the Homebrew Launcher.
   - `telescope3ds.cia`: install it with FBI or a similar tool. It appears on the HOME menu.
2. Hold **SELECT** while switching the console on, turn on **"Enable loading external FIRMs and modules"** and
   press **START**.
3. Start **Telescope3DS**. It copies its module to the SD card if it is missing or from another version, starts
   the server and shows the console's address. You can close the app and play.

**On the computer**

```
python3 -m pip install pygame-ce
python3 streaming.py
```

The viewer searches the network for the console. If it does not find it, use the address that the app shows, for
example `python3 streaming.py --ip 192.168.1.20`.

After switching the console on, open the app once to start the server again; it does not start by itself. In
the app, **A** stops and starts it. To update, install the new version of the app and open it.

If the sound mode of the console is Surround, switch it to Stereo for the best sound (System Settings > Other
Settings > Sound).

## Using the viewer

**H** or the gear (move the mouse to the top of the top screen) opens the settings, **Shift+H** shows the button
mapping, **Esc** closes them or quits.

![The settings](docs/settings.png)

| Computer | Console |
|---|---|
| W A S D | circle pad |
| Arrow keys | D-pad |
| Shift + arrow keys | C-stick |
| L, K, I, J | A, B, X, Y |
| Q, E | L, R |
| 1, 3 | ZL, ZR |
| Return, Backspace, Home | START, SELECT, HOME |
| Mouse on the bottom screen | stylus |

These are places on a US keyboard; other layouts use the keys at the same places. Controllers use the buttons
at the same places as on the console, the left stick is the circle pad and the right stick the C-stick.
**F3** swaps the D-pad and the circle pad, **Tab** turns remote control off and on.

The settings that rarely need a change (automatic quality, smooth motion, core 2, UDP, status texts) appear with
`--expert`.

Everything can also be set on the command line, see `python3 streaming.py --help` (all options:
`python3 streaming.py --expert --help`). Some examples:

```
python3 streaming.py --screens top      # only the top screen
python3 streaming.py --no-control       # only watch
python3 streaming.py --swap-dpad        # D-pad and circle pad swapped
python3 streaming.py --bottom-fps 15    # leaves more room for the top screen
```

## If something does not work

- **The app shows a red message:** it says what is missing. If the module option was turned on but the message
  stays, restart the console.
- **The picture is blurred or not smooth:** this is nearly always the Wi-Fi. Move the console closer to the
  router, or lower the frame rate limits in the settings.
- **"Remote control is not available":** InputRedirection is probably on. Turn it off in Luma's Rosalina menu.
  Don't switch InputRedirection on while you use the remote control here.
- **The viewer does not find the console or cannot connect:** check that the app says "running" and that both
  devices are on the same network (guest networks often separate them). Try `--ip` with the address that the app
  shows. Only one viewer can be connected at a time. On a Mac, the terminal needs the permission "Local Network"
  (System Settings > Privacy & Security).
- **No sound in an old homebrew program:** programs that use the old sound hardware (CSND) directly are not
  heard.

## Removing it

Stop the server in the app. Delete `/3ds/telescope3ds.3dsx` from the SD card, or the title Telescope3DS with FBI or
in the System Settings, and then `/luma/sysmodules/0004013000006A02.cxi`.

## Building

You need [devkitPro](https://devkitpro.org/wiki/Getting_Started) with the 3DS tools (devkitARM, libctru) and
[makerom](https://github.com/3DSGuy/Project_CTR) in the `PATH`. `make` creates `telescope3ds.3dsx` and
`telescope3ds.cia`.

| Folder | |
|---|---|
| `app/` | The homebrew app. It contains the module, installs and starts it. |
| `module/` | The system module: captures and encodes the screens, sends sound, receives input. |
| `streaming.py` | The viewer. |

The network protocol is described at the top of `module/source/streamer.c`.

Worth knowing before changing the module:

- Luma loads modules by title ID, hence the file name `0004013000006A02.cxi`. The process is called `telescop`:
  names have at most 8 characters.
- For remote control it patches the running `hid` and `ir` modules. The patches must be gone before the module
  ends, otherwise the console crashes.
- Screen, sound and Wi-Fi hardware must not be touched while the console sleeps: it freezes. All such code is
  between `hwEnter()` and `hwLeave()`.
- The module writes nothing to the SD card.

## Credits and license

Telescope3DS began as a modification of [Luma3DS](https://github.com/LumaTeam/Luma3DS) (Aurora Wright, TuxSH and
contributors) and contains code from it, among others the network code and InputRedirection, whose hooks were
mainly written by Stary. The files taken from Luma3DS have been changed. Screen streaming built into Luma3DS was
done before in [Byebyesky's fork](https://github.com/Byebyesky/Luma3DS-Streaming-Fork). The way the app
starts and stops the module and the settings for the CIA follow [3ds-recorder](https://github.com/BolgarMaxym97/3ds-recorder) by
BolgarMaxym97 ([MIT license](docs/LICENSE-3ds-recorder.txt)).

The project as a whole is under the [GNU GPL version 3](LICENSE) or, at your option, any later version. Some
files also allow other licenses, see their headers. It comes without any warranty.

This project is not connected with Nintendo or the Luma3DS team.
