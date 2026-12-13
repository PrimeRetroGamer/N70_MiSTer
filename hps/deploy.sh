# SPDX-License-Identifier: GPL-3.0-or-later
# Build the monitor, controller and Linux helpers and copy them to the MiSTer.
# Windows: run from Git Bash; n70ctl is built in WSL (Ubuntu-24.04 with arm-linux-gnueabihf-gcc).
set -eu
here=$(cd "$(dirname "$0")" && pwd)
host=${N70_HOST:-mister}
midid=${N70_MIDID:-$here/build/n70midid}
if [ -n "${N70_MIDID:-}" ] && [ ! -x "$midid" ]; then
    echo "N70_MIDID is missing or not executable: $midid" >&2
    exit 1
fi
dir=${N70_DIR:-/media/fat/games/N70}
PATH=/c/devkitPro/devkitARM/bin:$PATH bash "$here/mon/build.sh"
if command -v arm-linux-gnueabihf-gcc >/dev/null; then
    bash "$here/ctl/build.sh"
    bash "$here/ctl/build_aud.sh"
    bash "$here/ctl/build_net.sh"
else
    wsl -d "${N70_WSL:-Ubuntu-24.04}" -- bash -c "cd \"\$(wslpath '$(cygpath -m "$here")')\" && bash ctl/build.sh && bash ctl/build_aud.sh && bash ctl/build_net.sh"
fi
ssh "$host" "mkdir -p $dir/bin"
# Upload the whole set before replacing anything. Install helpers before the launcher.
for file in n70mon.bin n70ctl n70aud n70vid n70net; do
    scp -q "$here/build/$file" "$host:$dir/bin/$file.new"
done
ssh "$host" "cd '$dir/bin' && chmod +x n70ctl.new n70aud.new n70vid.new n70net.new && \
    mv -f n70aud.new n70aud && mv -f n70vid.new n70vid && mv -f n70net.new n70net && \
    mv -f n70mon.bin.new n70mon.bin && mv -f n70ctl.new n70ctl"
# the watcher turns the firmware package into ape.bin, core.rom and n70patch.bin with these
for tool in n70fw.py fpsx.py xzip.py mkpatch.py; do
    scp -q "$here/../tools/$tool" "$host:$dir/bin/$tool"
done
ssh "$host" "cd '$dir/bin' && chmod +x n70fw.py fpsx.py xzip.py mkpatch.py"
if [ -x "$midid" ]; then
    scp -q "$midid" "$host:$dir/bin/n70midid.new"
    ssh "$host" "chmod +x $dir/bin/n70midid.new && mv -f $dir/bin/n70midid.new $dir/bin/n70midid"
else
    echo "n70midid was not deployed. Set N70_MIDID to the built helper for accelerated Java audio." >&2
fi
echo "deployed to $host:$dir"
