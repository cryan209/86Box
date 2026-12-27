#!/bin/sh
# Build a private libslirp for slow modem links. Requires Meson, Ninja,
# pkg-config and GLib. Pass the destination prefix and the 4.9.7 archive.
set -eu
if [ "$#" != 2 ]; then
    echo "Usage: $0 prefix libslirp-v4.9.7.tar.gz" >&2
    exit 2
fi
script_dir=$(cd "$(dirname "$0")" && pwd)
archive=$2
digest=$(shasum -a 256 < "$archive" | cut -d' ' -f1)
if [ "$digest" != d2567fa06a6357c7755d61c67293b2c0bf069b3f2173bde6b76cf768529a1938 ]; then
    echo "Expected the GitLab libslirp v4.9.7 source archive" >&2
    exit 1
fi
mkdir -p "$1"
prefix=$(cd "$1" && pwd)
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
tar -xzf "$archive" -C "$work"
source_dir=$work/libslirp-v4.9.7
patch -d "$source_dir" -p1 < "$script_dir/libslirp-4.9.7-darwin-fin.diff"
meson setup "$work/build" "$source_dir" --prefix "$prefix" --libdir lib --buildtype release
meson compile -C "$work/build"
meson test -C "$work/build" --print-errorlogs
meson install -C "$work/build"
