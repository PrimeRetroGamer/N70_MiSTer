#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Build the optional Linux Internet bridge for armhf. Requires Meson, Ninja,
# pkg-config, dpkg-deb, curl and an arm-linux-gnueabihf cross compiler.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
out=${N70_OUT:-$(cd "$here/.." && pwd)/build}
mkdir -p "$out/net-deps"
cd "$out/net-deps"
out=$(cd .. && pwd)
cc=${N70_LINUX_CC:-arm-linux-gnueabihf-gcc}
ar=${N70_LINUX_AR:-arm-linux-gnueabihf-ar}

fetch() {
    path=$1
    digest=$2
    file=${path##*/}
    if [ ! -f "$file" ]; then
        curl -fL --retry 2 -o "$file.part" "https://ftp.debian.org/debian/pool/main/$path"
        printf '%s  %s\n' "$digest" "$file.part" | sha256sum -c -
        mv "$file.part" "$file"
    fi
    printf '%s  %s\n' "$digest" "$file" | sha256sum -c -
}

glib=libglib2.0-dev_2.74.6-2+deb12u9_armhf.deb
pcre=libpcre2-dev_10.42-1_armhf.deb
slirp=libslirp_4.9.8.orig.tar.bz2
fetch "g/glib2.0/$glib" c40d2bbff2f758a39ef2432468146b7e29af36e3cde349577e6e229a085fd752
fetch "p/pcre2/$pcre" 878fdc77ee6ee3d11ada53c98bf576294c207e25bbb19c167b23917081277790
fetch "libs/libslirp/$slirp" f801d68e0d296fea5df3bb450e5462f187d0a0c0ed9de9e49e4293007c012d2d
prefix="$PWD/armhf"
libdir="$prefix/usr/lib/arm-linux-gnueabihf"
mkdir -p "$prefix"
dpkg-deb -x "$glib" "$prefix"
dpkg-deb -x "$pcre" "$prefix"
src=libslirp-v4.9.8
test -d "$src" || tar -xf "$slirp"
if [ ! -f armhf.ini ]; then
    cat > armhf.ini <<EOF
[binaries]
c = '$cc'
ar = '$ar'
pkg-config = 'pkg-config'
[host_machine]
system = 'linux'
cpu_family = 'arm'
cpu = 'cortex-a9'
endian = 'little'
[properties]
sys_root = '$prefix'
pkg_config_libdir = '$libdir/pkgconfig'
EOF
fi
test -f slirp-arm/build.ninja ||
    meson setup slirp-arm "$src" --cross-file armhf.ini --default-library=static --buildtype=release
meson compile -C slirp-arm slirp
"$cc" -static -O2 -Wall -Wextra -Werror -I "$here/../common" \
    -I "$src/src" -I slirp-arm -o "$out/n70net" "$here/n70net.c" \
    slirp-arm/libslirp.a "$libdir/libglib-2.0.a" "$libdir/libpcre2-8.a" -lm -pthread
