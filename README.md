# N70\_MiSTer

Play Java and Symbian phone games on a MiSTer, on the **Nokia N70**'s own firmware.

<p align="center">
  <img src="preview.png" width="400" alt="The N70's home screen on a CRT monitor">
</p>

**The phone:** 176×208 screen; Java ME with MIDP 2.0, CLDC 1.1 and M3G 3D
(JSR 184); Symbian apps for S60 2nd Edition.

N70\_MiSTer is a DE10-Nano core that boots the stock N70 operating system
(S60 2nd Edition FP3, Symbian OS 8.1a):

* the phone's ARM code runs natively on the second Cortex-A9 core, under a small
bare-metal monitor;
* the FPGA and Linux programs on the first core stand in for the phone's
hardware.

The approach follows [NGage-MiSTer](https://github.com/nortido/NGage-MiSTer).

> **A hobby project, shared as it is.** It runs well on a real MiSTer, but
> there's no warranty and no promise of support, fixes or new features. **Feel
> free to fork it** and take it in any direction you like. Built with AI.

## Features

**Phone**

* Boots the stock 5.1003 firmware to the home screen, with the phone's own
startup, clock and first-start setup.
* Virtual SIM, with signal bars that follow the MiSTer's network link.
* Selectable or simulated battery, including charging.
* CPU speed limit: the real handset's speed, up to +200%, or unlimited.

**Screen and controls**

* The phone's 176×208 screen is scanned out by the FPGA at 320×240 / 15 kHz, for
HDMI or analog video.
* USB keyboard support, including typing into text fields.
* Vibration, on gamepads that have it.

**Sound and video**

* Ringtones, MIDI, WAV, MP3, AAC, AMR and key tones.
* Optional accelerated Java audio for a better J2ME experience: MIDI is rendered with the
firmware's own instrument bank, and sampled formats are decoded on Linux.
* RealPlayer video playback.

**Storage and network**

* Memory card (E:) as an ordinary MiSTer folder for your games, music and
videos.
* Persistent phone state: the C: drive, the clock and the license key that
installed Java games need.
* Internet access for the phone's browser and apps over the MiSTer's connection.
The browser dates from 2005, so many sites won't load, and it shouldn't be
trusted with anything private.

## Required firmware

No Nokia firmware is included or distributed. You need two RM-84 (N70) package
files for **V 5.1003.3.0.1**: `.C0` and **one** language pack.

|File|Size (bytes)|SHA-256|
|-|-:|-|
|`RM84_51003301.C0`|30,833,821|`b74582bd8052906ae9d7b22a53b6b01a86b574fb11493da70a3099bc4776af4f`|

Every pack has English, plus:

|Pack: `RM84_51003301`|Languages|
|-|-|
|`.V01`|French, German, Spanish, Italian, Portuguese|
|`.V02`|French, German, Italian, Turkish, Dutch|
|`.V03`|Swedish, Danish, Norwegian, Finnish, Icelandic|
|`.V04`|German, Russian, Estonian, Latvian, Lithuanian|
|`.V05`|German, Russian, Ukrainian, Hungarian, Bulgarian, Romanian|
|`.V06`|German, Hungarian, Czech, Slovak, Polish|
|`.V07`|German, Croatian, Slovenian, Serbian, Greek|
|`.V08`|French, German, Spanish, Arabic|
|`.V09`|French, Russian, Romanian, Arabic, Hebrew|

`.V21` to `.V29` are the same languages for the Music Edition, which has other
themes. All of them have run on a MiSTer.

Put `.C0` and your pack in `/media/fat/games/N70/firmware/`. On the first start
the core converts them (the OSD shows **Preparing firmware** for about a
minute), then boots the phone. After that you can delete the two package files,
but keep the three made there from them (`ape.bin`, `core.rom`,
`n70patch.bin`).

`firmware` and `memcard` can also be on a USB drive,
in `games/N70/`. If both drives have firmware, the
USB drive is used.

The conversion turns keypad tones off in the General profile, so key presses
don't click over game sound. Turn them back on in Profiles > General >
Personalise.

If something goes wrong:

|OSD message|Meaning|
|-|-|
|**Firmware files missing**|The files are not in `games/N70/firmware`.|
|**Wrong firmware**|A file is damaged or not from V 5.1003.3.0.1.|

A failed conversion is logged in `/tmp/n70fw.log`.

## Installing

1. Copy everything in `releases/` to the root of the SD card (`/media/fat/`), or
unpack the release archive there.
2. Add these lines to the end of `/media/fat/MiSTer.ini`:

   ```ini
   [N70]
   main=MiSTer_n70
   ```

3. Put the firmware files in `/media/fat/games/N70/firmware/`.
4. Start N70 from the Phone menu.

`MiSTer_n70` is the stock MiSTer main program with one addition: when the N70
core loads, it starts the N70 controller, which boots the phone and serves the
menu options. Other cores keep using the stock `MiSTer`. It's built from a
fixed [Main\_MiSTer](https://github.com/MiSTer-devel/Main_MiSTer) commit (source
in `hps/main/`), so MiSTer updates don't change it.
This is an unofficial build: please report problems to this project, not to
MiSTer.

If something goes wrong, attach the logs (`/tmp/n70*.log`) to your report. Copy
them before you power off, because `/tmp` is cleared.

## OSD options

|Option|Values (default first)|What it does|
|-|-|-|
|Aspect ratio|Original, Full screen|How the picture is shaped on screen.|
|Scale|Normal, V-Integer, Narrower HV-Integer, Wider HV-Integer|HDMI integer scaling.|
|J2ME JIT|On, Off|**On** compiles Java games as they run, like a real N70. **Off** does not. Applies the next time you start a Java game.|
|J2ME timing|Original, Fine|**Original** gives Java games a clock that ticks every 15–16 ms, like a real N70. **Fine** ticks every 1 ms.|
|J2ME audio|Symbian, Accelerated|Java sound through the phone's own path, or on the Linux core. Applies the next time you start a Java game.|
|SIM card|Inserted, Removed|Applies at the next boot or **Restart phone**. Without a SIM the phone starts in the Offline profile.|
|CPU speed|Limited, +50%, +100%, +200%, Unlimited|How fast the phone's code may run. Applies live. For a faster start the phone boots uncapped; the limit applies a minute later.|
|Battery|7 bars … 0 bars, Simulate, Charging|The battery the phone sees. Simulate drains one bar every ten minutes; Charging adds one every 30 seconds.|
|Use keyboard as|Keyboard, Gamepad|**Keyboard** types text and works the phone (see [Controls](#controls)). **Gamepad**: only the keys you set in **Define buttons** do anything.|
|Reinsert memory card||Makes the phone read the card folder again.|
|Restart phone||Reboots the phone.|
|Shutdown and exit||Switches the phone off, finishes all saves and returns to the MiSTer menu.|

## Controls

Gamepad buttons can be remapped with MiSTer's **Define buttons**. A USB keyboard's
keys can be set there too, for **Use keyboard as: Gamepad**.

|Phone key|Default button|Keyboard|
|-|-|-|
|D-pad / OK|D-pad / A|Arrows / Enter|
|Left soft key, right soft key|X, B|F1, F2|
|Clear|Y|Backspace|
|Call, End|L, Select|F5, Esc|
|Menu, Edit|Start, R|F3, F4|
|`*`, `#`, 0–9|none; assign them in **Define buttons**|numeric keypad: 0–9, `*`, and `/` for `#`|

Many Java games use the number keys, so assign the ones your game needs.

The rest of a USB keyboard types text: letters, the top row's digits and
punctuation (US layout, with Shift and Caps Lock).

F12 always opens the MiSTer menu.

## Saves and the memory card

**Saves** are in `/media/fat/saves/N70/` and are written while the phone runs:

|File|What it holds|
|-|-|
|`nand.raw`|The C: drive: settings and installed applications. Keep the original 66 MiB raw format.|
|`clock.txt`|The phone's clock.|
|`wallet.bin`|The key installed Java games are licensed with.|

Saving is safe against power cuts: at most the last moments are lost. Choose
**Shutdown and exit** first when you can.

Keep your own backups of `/media/fat/saves/N70/`, and always copy the whole
folder.

**The memory card (E:)** is the folder `/media/fat/games/N70/memcard`:

* Copy JARs, music and videos into it at any time.
* While the phone runs, the card is reinserted by itself a few seconds after the
last change. Like a real card swap, **that closes all open applications, so
don't copy files while you're playing**.
* What the phone writes appears as ordinary files when the card is reinserted
and when you leave the core.

To install a Java game, open its JAR on the phone in File manager (memory card)
and follow the prompts. It then appears in **My own**. If the game came with a
`.jad` file, copy that too.

## What it does not do

* No calls, SMS or MMS. The virtual network only sends the Internet settings
message, for first-time setup.
* No camera, Bluetooth, infrared, USB or FM radio.
* Key and DTMF tones are generated by the monitor, because the modem's tone
generator is not emulated. Their pitch is an estimate.

## Building

You need Quartus Prime 17.0, devkitARM, the [Arm GNU
toolchain](https://developer.arm.com/downloads/-/gnu-a) 10.2
(`arm-none-linux-gnueabihf`), and Linux or WSL (Ubuntu 24.04) with
`gcc-arm-linux-gnueabihf`, `g++-arm-linux-gnueabihf`, git, curl, make, cmake,
meson, ninja, pkg-config, dpkg and Python 3. The Arm GNU toolchain builds `MiSTer_n70`, to
match stock Main; Ubuntu's compiler builds the other Linux programs.

1. Run `fpga/build.sh` with `QUARTUS` set to Quartus's `bin64` folder, or
compile `fpga/N70.qpf` in Quartus.
2. Set `N70_MAIN_TC` to the Arm GNU toolchain's `bin` folder, and `N70_WORK` to
a Linux directory without spaces in its path. Run `hps/release.sh` (on Windows
from Git Bash, which runs the Linux steps in WSL). It downloads the other
sources at pinned versions, builds everything, assembles the SD card's files in
`releases/` and packs them into a zip there.

## Repository layout

|Path||
|-|-|
|`fpga/`|MiSTer FPGA core|
|`hps/`|monitor (`mon/`), Linux controller (`ctl/`), its helpers for sound and video (`dec/`), Java audio (`midi/`) and the Internet (`net/`), what they share (`common/`), MiSTer\_n70 (`main/`)|
|`releases/`|the files to copy to the SD card|
|`tools/`|firmware preparation, which the MiSTer runs on first start|

## License

N70\_MiSTer is licensed under the GNU General Public License v3.0 or later
([LICENSE](LICENSE)). Code taken from other projects keeps its original license;
see [NOTICE.md](NOTICE.md) for the third-party components, the firmware
disclaimer and trademarks.

Nokia and N70 are trademarks of Nokia Corporation; Java and J2ME are trademarks
of Oracle; other names belong to their owners. This project is not affiliated
with or endorsed by any of them. Details are in [NOTICE.md](NOTICE.md).

