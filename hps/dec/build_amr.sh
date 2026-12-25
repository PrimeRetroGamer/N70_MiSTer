#!/bin/bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Build only the OpenCORE decoders used by both N70 audio paths.
set -eu
amr=$(cd "$1" && pwd)
mkdir -p "$2"
o=$(cd "$2" && pwd)
cxx=${N70_LINUX_CXX:-arm-linux-gnueabihf-g++}
ar=${N70_LINUX_AR:-arm-linux-gnueabihf-ar}
mkdir -p "$o/include/opencore-amrnb" "$o/include/opencore-amrwb"
cp "$amr/amrnb/interf_dec.h" "$amr/amrnb/interf_enc.h" "$o/include/opencore-amrnb/"
cp "$amr/amrwb/dec_if.h" "$amr/amrwb/if_rom.h" "$o/include/opencore-amrwb/"
base=$amr/opencore/codecs_v2/audio/gsm_amr
nb=(-I"$amr/oscl" -I"$base/amr_nb/dec/src" -I"$base/amr_nb/common/include" -I"$base/amr_nb/dec/include"
    -I"$base/common/dec/include" -I"$base/amr_nb/enc/src")
wb=(-I"$amr/oscl" -I"$base/amr_wb/dec/src" -I"$base/amr_wb/dec/include" -I"$base/common/dec/include" -I"$amr/amrwb")
objs=()
n=0
while IFS= read -r f; do
    n=$((n+1))
    "$cxx" -O2 -fno-exceptions -fno-rtti -DDISABLE_AMRNB_ENCODER "${nb[@]}" -c "$f" -o "$o/nb$n.o"
    objs+=("$o/nb$n.o")
done < <(ls "$amr/amrnb/wrapper.cpp" "$base/amr_nb/dec/src/"*.cpp "$base/amr_nb/common/src/"*.cpp |
    grep -v -e decoder_gsm_amr -e pvgsmamrdecoder -e /bits2prm -e /copy.cpp -e /div_32 \
        -e /l_abs -e /r_fft -e /vad1 -e /vad2)
"$ar" rcs "$o/libopencore-amrnb.a" "${objs[@]}"
objs=()
n=0
while IFS= read -r f; do
    n=$((n+1))
    "$cxx" -O2 -fno-exceptions -fno-rtti "${wb[@]}" -c "$f" -o "$o/wb$n.o"
    objs+=("$o/wb$n.o")
done < <(ls "$amr/amrwb/wrapper.cpp" "$base/amr_wb/dec/src/"*.cpp |
    grep -v -e /decoder_amr_wb.cpp -e pvamrwbdecoder_api)
"$ar" rcs "$o/libopencore-amrwb.a" "${objs[@]}"
