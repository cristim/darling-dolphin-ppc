#!/usr/bin/env bash
# Copyright (C) 2026 Lubos Dolezel
# SPDX-License-Identifier: GPL-2.0-or-later
#
# Builds a small Debian 13 (trixie) amd64 sysroot in <dir>, enough to cross-compile this library and its
# tests with clang (Tools/x86_64-linux-gnu.cmake) and to run them under qemu-x86_64-static -L <dir>.
# Every package is pinned by version and SHA256, and fetched from a fixed snapshot of the Debian
# archive, because deb.debian.org drops superseded versions. Needs curl, ar, tar, xz and sha256sum.
# <dir> must be absent, empty, or a sysroot this script made (the files are pruned and relinked).

set -euo pipefail

if [ $# -ne 1 ]; then
	echo "usage: $0 <sysroot-dir>" >&2
	exit 2
fi
sysroot=$1
mirror=https://snapshot.debian.org/archive/debian/20261201T000000Z
marker=.dolphin-ppc-x86_64-sysroot

# pool path, SHA256
packages='
pool/main/g/glibc/libc6_2.41-12+deb13u5_amd64.deb b59b0625cd1a791375d40dab23a4d5d3d0641e3d0a773501becdc3725b7f99cf
pool/main/g/glibc/libc6-dev_2.41-12+deb13u5_amd64.deb 858f4d477cc39324f3c6582cdebcf38928fb385bb17b40518c77a7dccd296428
pool/main/l/linux/linux-libc-dev_6.12.117-1_all.deb 8b4848725a2705e5b1612f2135c44300716690ba762368ab87df127e9a5ed416
pool/main/g/gcc-14/libgcc-s1_14.2.0-19_amd64.deb 3c71917b490d1a17aed43196a2787a256ecf060526cdb20216a74bedc061b150
pool/main/g/gcc-14/libgcc-14-dev_14.2.0-19_amd64.deb ca6f2d36d96b19b3eb71405b0b80134d8c89380b02204a2512e5c58ceb090628
pool/main/g/gcc-14/libstdc++6_14.2.0-19_amd64.deb ab1fa05837aa7a92aae748fd07a18a35f7d18bb4a71c4724fe2bbf0e32089de0
pool/main/g/gcc-14/libstdc++-14-dev_14.2.0-19_amd64.deb 4b962fac5f1af0bd8b1b3f97e0f47b9d8e9a79e88802143f00ebfbd78ad87a7b
pool/main/f/fmtlib/libfmt10_10.1.1+ds1-4_amd64.deb da77a5254e5c7cdac6ecf6f8f21a9cc93d64392765f0f0a4dd06805238950fbe
pool/main/f/fmtlib/libfmt-dev_10.1.1+ds1-4_amd64.deb c084df80e2842bc57157e8def529f4ca6bc8743d005550b56a5ef96c9bc92f0f
'

mkdir -p "$sysroot"
sysroot=$(cd "$sysroot" && pwd -P)
if [ ! -e "$sysroot/$marker" ] && [ -n "$(ls -A "$sysroot")" ]; then
	echo "$sysroot is not empty and was not made by this script; use a new directory" >&2
	exit 1
fi
rm -f "$sysroot/$marker"
debs=$(mktemp -d)
trap 'rm -rf "$debs"' EXIT

while read -r path sha; do
	[ -n "$path" ] || continue
	deb=$debs/$(basename "$path")
	curl -sSfL -o "$deb" "$mirror/$path"
	echo "$sha  $deb" | sha256sum -c --quiet -
	# The data member is data.tar.xz for every package pinned above.
	ar p "$deb" data.tar.xz | tar -xJ -C "$sysroot"
done <<< "$packages"

# Not needed to compile or run dynamically linked tests: documentation, locales, charset converters,
# debug info, static libraries, the sanitizer and OpenMP libraries, the kernel headers of other
# architectures and of kernel subsystems no code here includes.
rm -rf "$sysroot/usr/share" "$sysroot/usr/lib/debug" "$sysroot/usr/lib/x86_64-linux-gnu/gconv" \
	"$sysroot/usr/lib/gcc/x86_64-linux-gnu/14"/lib{asan,tsan,lsan,ubsan,hwasan,gomp,itm,quadmath,atomic}* "$sysroot/usr/lib/gcc/x86_64-linux-gnu/14"/{libstdc++.a,libsupc++.a} \
	"$sysroot/usr/include"/{drm,sound,rdma,mtd,misc,xen,video}
find "$sysroot/usr/lib/x86_64-linux-gnu" -maxdepth 1 -name '*.a' ! -name libc_nonshared.a -delete
find "$sysroot/usr/include" -mindepth 1 -maxdepth 1 -name '*-linux-*' ! -name x86_64-linux-gnu -exec rm -rf {} +
find "$sysroot/usr/lib/linux/uapi" -mindepth 1 -maxdepth 1 ! -name x86 -exec rm -rf {} +

# The merged-usr links that Debian's base-files package normally provides.
ln -sfn usr/lib "$sysroot/lib"
ln -sfn usr/lib64 "$sysroot/lib64"

# qemu and lld resolve an absolute symlink target against the host's root, not the sysroot, so make
# every such link relative.
while IFS= read -r link; do
	target=$(readlink "$link")
	case $target in
	/*)
		rel=$(realpath -m --relative-to="$(dirname "$link")" "$sysroot$target")
		ln -sfn "$rel" "$link"
		;;
	esac
done < <(find "$sysroot" -type l)

if [ -n "$(find "$sysroot" -xtype l -print -quit)" ]; then
	echo "dangling symlinks left in $sysroot:" >&2
	find "$sysroot" -xtype l >&2
	exit 1
fi
touch "$sysroot/$marker"
du -sh --apparent-size "$sysroot"
