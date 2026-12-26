# Licensing and Legal Notices

## 1. Project license

Copyright (C) 2026 PrimeRetroGamer and contributors.

N70_MiSTer is free software: you may redistribute it and/or modify it under the terms of the
GNU General Public License as published by the Free Software Foundation, either version 3 of the
License, or (at your option) any later version (SPDX: `GPL-3.0-or-later`). The full text is in
[`LICENSE`](LICENSE) and [`LICENSES/GPL-3.0-or-later.txt`](LICENSES/GPL-3.0-or-later.txt).

Unless a file states otherwise, every file in this repository is covered by that license. A file
that carries its own copyright notice, license header or `SPDX-License-Identifier` is governed by
the terms stated in that file.

## 2. Third-party components

This project incorporates, adapts, links against or is built with works of third parties. **Each
such work remains the property of its respective copyright holders and continues to be governed
exclusively by its own original license.** Nothing in this repository, and no license granted for
the project as a whole, shall be construed as relicensing, sublicensing, or otherwise altering the
terms under which any third-party work is made available. Where the project license and a
third-party license differ, the third-party license prevails with respect to that third-party
work. All copyright notices, license headers and attributions found in third-party files are
retained as received and must not be removed.

### 2.1 Included in this repository

| Component | Location | Copyright | License |
|---|---|---|---|
| NGage-MiSTer (https://github.com/nortido/NGage-MiSTer; hybrid ARM core approach, monitor boot and trap entry, CP15 and load/store emulation, CPU1 control, FAT builder, audio player) | adapted in `hps/mon/start.S`, `hps/mon/vectors.S`, `hps/mon/link.ld`, `hps/mon/cp15*`, `hps/mon/armcond.h`, `hps/mon/ldst.*`, `hps/ctl/cpu1.*`, `hps/ctl/n70_fat*`, `hps/common/n70_platform.h`, `fpga/rtl/n70_audio_play.sv` | NGage-MiSTer authors | GPL-3.0-or-later |
| qembian (https://github.com/emgfc/qembian; most of the fixed modem answers) | adapted in `hps/mon/modem.c` | qembian contributors | MIT ([text](LICENSES/MIT-qembian.txt)) |
| AXI-3 to AXI4-Lite adapter, from BigMig | `fpga/sys/h2f_axi3_to_lite.v` | Ruben Aparicio | GPL-3.0-or-later |
| MiSTer framework (Template_MiSTer `sys/`, commit d6324f2, https://github.com/MiSTer-devel/Template_MiSTer) | `fpga/sys/` | Sorgelig and the MiSTer-devel contributors, as stated per file | GPL-2.0-or-later or GPL-3.0-or-later as stated per file; files that state none, under the framework's own license, GPL-2.0 ([GPL-2.0](LICENSES/GPL-2.0-or-later.txt), [GPL-3.0](LICENSES/GPL-3.0-or-later.txt)) |
| MiSTer SD card module | `fpga/sys/sd_card.sv` | as stated in the file | LGPL-3.0-or-later ([text](LICENSES/LGPL-3.0-or-later.txt)) |
| Avalon scaler (ascal) | `fpga/sys/ascal.vhd` | TEMLIB 2018-2020 | permissive notice in the file header |
| Intel/Altera PLL megafunction output | `fpga/rtl/pll/`, `fpga/sys/pll*` except `pll_hdmi_adj.vhd` | Intel Corporation / Altera Corporation | Altera's megafunction notice or the Intel Program License Subscription Agreement, as stated in the file headers |
| FreeBSD `newfs_msdos` boot code bytes | `hps/ctl/n70_fat.c` | Robert Nordier | BSD-2-Clause ([text](LICENSES/BSD-2-Clause-newfs_msdos.txt)) |
| Patches to NeoBAE | `hps/midi/neobae-*.patch` | modifications to NeoBAE; see 2.2 | LGPL-3.0-or-later, as modifications of an LGPL-3.0 work |

`fpga/sys/` is the upstream framework with `fpga/sys.patch` applied: a blue OSD (`osd.v`), drawn on the whole raster on
analog video (`sys_top.v`), and, under the `N70_HYBRID` macro (`sys_top.v`, `sysmem.sv`, `emu_ports.vh`), the
HPS-to-FPGA bridge, two interrupt lines to the ARM and a status sideband for the N70 core.

### 2.2 Not included in source form; fetched and linked when building the Linux programs

The source of these works is not in this repository. The build scripts
(`hps/dec/build.sh`, `hps/dec/build_video.sh`, `hps/dec/build_amr.sh`, `hps/net/build.sh`,
`hps/midi/build_ffmpeg.sh`, `hps/release.sh`, `hps/main/build.sh`) fetch them at the versions given below
and in `hps/main/UPSTREAM`, with SHA-256 checksums or commit pins in the build scripts. The libraries are statically linked into `n70midid`,
`n70aud`, `n70vid` and `n70net`; Main_MiSTer is the base of `MiSTer_n70`.
These binaries are distributed in `releases/` and in the release archive (section 2.3). Anyone who distributes them must comply
with each license below, including providing the corresponding source code and license texts.

| Component | Copyright | License |
|---|---|---|
| NeoBAE (zefie), commit `5ab1df2` | zefie; original miniBAE (c) 2009 Beatnik, Inc; DLS code ported from RetroDLS (c) 2026 Magstic | NeoBAE modifications LGPL-3.0-or-later ([text](LICENSES/LGPL-3.0-or-later.txt)); Beatnik miniBAE BSD-3-Clause ([text](LICENSES/BSD-3-Clause-Beatnik-miniBAE.txt)); RetroDLS MIT ([text](LICENSES/MIT-RetroDLS.txt)) |
| Sun G.711/G.721/G.723 reference code (part of NeoBAE, linked into `n70midid`) | Sun Microsystems, Inc. | unrestricted use notice ([text](LICENSES/Sun-G72x.txt)) |
| adpcm-xq (NeoBAE submodule, linked into `n70midid`) | David Bryant | BSD-3-Clause ([text](LICENSES/BSD-3-Clause-adpcm-xq.txt)) |
| FFmpeg 7.1.5, audio build in `n70midid` | the FFmpeg developers | configured with `--enable-version3`: LGPL-3.0-or-later ([text](LICENSES/LGPL-3.0-or-later.txt)) |
| FFmpeg 7.1.5, decoder build in `n70aud` and `n70vid` | the FFmpeg developers | LGPL-2.1-or-later ([text](LICENSES/LGPL-2.1-or-later.txt)); this software is based in part on the work of the Independent JPEG Group |
| FAAD2 2.11.1 (in `n70aud`) | M. Bakker and contributors; code from FAAD2 is copyright (c) Nero AG, www.nero.com | GPL-2.0-or-later ([text](LICENSES/GPL-2.0-or-later.txt)) |
| minimp3, commit `48e3a08` (in `n70aud`) | lieff | CC0-1.0 ([text](LICENSES/CC0-1.0-minimp3.txt)) |
| OpenCORE AMR 0.1.6 (in `n70midid` and `n70aud`) | PacketVideo, the Android Open Source Project and contributors | Apache-2.0 ([text](LICENSES/Apache-2.0.txt), [notice](LICENSES/OpenCORE-AMR-NOTICE.txt)) |
| libslirp 4.9.8 (in `n70net`) | Danny Gasparovski, The Regents of the University of California, Fabrice Bellard, Red Hat and others | BSD-3-Clause and MIT ([text](LICENSES/BSD-3-Clause-MIT-libslirp.txt)) |
| GLib 2.74.6, Debian 2.74.6-2+deb12u9 (in `n70net`) | the GLib authors | LGPL-2.1-or-later ([text](LICENSES/LGPL-2.1-or-later.txt)); other terms for parts as listed in [GLib-copyright.txt](LICENSES/GLib-copyright.txt) |
| PCRE2 10.42, Debian 10.42-1 (in `n70net`) | University of Cambridge; Zoltan Herczeg (sljit) | BSD-3-Clause with the binary library exception; sljit BSD-2-Clause ([text](LICENSES/PCRE2-copyright.txt)) |
| GNU C Library 2.39, Ubuntu cross toolchain (in `n70ctl`, `n70midid`, `n70aud`, `n70vid`, `n70net`) | Free Software Foundation and the glibc contributors | LGPL-2.1-or-later ([text](LICENSES/LGPL-2.1-or-later.txt)); other terms for parts as listed in [glibc-copyright.txt](LICENSES/glibc-copyright.txt) |
| GCC runtime libraries (libgcc, libstdc++) | Free Software Foundation | GPL-3.0 with the GCC Runtime Library Exception; no conditions on the programs linked with them |
| Main_MiSTer (base of `MiSTer_n70`), with the code compiled into it (libchdr, dr_flac, miniz, Zstandard, sxmlc, x86 support, UEF reader, LZMA SDK, libco, MD5) | Sorgelig and the MiSTer-devel contributors; each part's authors | GPL-3.0 ([text](LICENSES/GPL-3.0-or-later.txt)); libchdr, miniz, Zstandard, sxmlc and x86 support BSD or MIT ([texts](LICENSES/Main_MiSTer-libraries.txt)); UEF reader MPL-2.0 ([text](LICENSES/MPL-2.0.txt)); the others public domain. imlib2, FreeType, libpng, zlib, bzip2 and BlueZ are the MiSTer's own shared libraries, not included |

### 2.3 Binaries in `releases/` and in a release

| File | Built from | Contains |
|---|---|---|
| `_Phone/N70_<date>.rbf` | `fpga/` | this project and the components of 2.1 that are in `fpga/` |
| `MiSTer_n70` | Main_MiSTer at `hps/main/UPSTREAM`, `hps/main/n70.patch`, `hps/main/support/n70/` | Main_MiSTer and its libraries (2.2) |
| `games/N70/bin/n70mon.bin` | `hps/mon/` | this project, the NGage-MiSTer code and the qembian modem answers of 2.1 |
| `games/N70/bin/n70ctl` | `hps/ctl/` | this project, the NGage-MiSTer code of 2.1, the GNU C Library |
| `games/N70/bin/n70aud` | `hps/dec/` | this project, FFmpeg (decoder build), FAAD2, minimp3, OpenCORE AMR, the GNU C Library |
| `games/N70/bin/n70vid` | `hps/dec/` | this project, FFmpeg (decoder build), the GNU C Library |
| `games/N70/bin/n70midid` | `hps/midi/` | this project, NeoBAE with this project's patches, adpcm-xq, the Sun G.72x code, FFmpeg (audio build), OpenCORE AMR, the GNU C Library |
| `games/N70/bin/n70net` | `hps/net/` | this project, libslirp, GLib, PCRE2, the GNU C Library |
| `games/N70/bin/*.py` | `tools/` | this project |
| `games/N70/licenses/` | `LICENSE`, `NOTICE.md`, `LICENSES/` | this notice and every license text it names |

The corresponding source of each binary is this repository at the same commit together with the
third-party versions named in 2.2; `hps/release.sh` rebuilds them. `hps/release_sources.sh` collects all
of it, each component checked against its pinned commit or checksum, into `N70_sources_<date>.tar`,
which is published next to every release.

## 3. Firmware, software and content of others

This repository does **not** contain, and its authors do not distribute, any Nokia firmware, ROM
image, operating system, application, game, sound bank, font or other copyrighted content of
Nokia Corporation, Symbian Ltd., their licensors, or any game publisher. The software in this
repository requires firmware that the user must lawfully obtain and supply. Users are solely
responsible for ensuring that they hold all rights required to possess and use any firmware,
software or content they load. Memory addresses, register descriptions and short code patterns
referenced in the source code serve solely to achieve interoperability with such
independently obtained firmware.

## 4. Trademarks

Nokia, N70 and N-Gage are trademarks or registered trademarks of Nokia
Corporation. Symbian and S60 are trademarks of their respective owners. Java and J2ME are
trademarks of Oracle and/or its affiliates. MiSTer and DE10-Nano are names of their respective
projects and owners. All other trademarks are the property of their respective owners. They are
used here for identification only. This project is not affiliated with, sponsored by, or endorsed
by any of these owners.

## 5. Disclaimer of warranty and limitation of liability

THIS SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT
NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
NON-INFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM,
DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT
OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE, INCLUDING ANY
LOSS OF DATA OR DAMAGE TO HARDWARE. Sections 15 and 16 of the GNU General Public License apply in
full. The terms of each third-party license regarding warranty and liability apply to its
respective component.
