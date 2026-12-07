#!/bin/sh
# Copyright (C) 2026 Lubos Dolezel
# SPDX-License-Identifier: GPL-2.0-or-later
#
# Checks that every file listed in Tools/upstream-files.txt is still byte-identical
# to the Dolphin file it was imported from (manifest lines: "<path> <git blob sha1>").
# With --upstream <dir>, also checks the listed blob ids against a Dolphin checkout.
set -eu

REV=ab643b93f698f8d5b26b491db6e408d83edf33b1
upstream=
if [ $# -eq 2 ] && [ "$1" = "--upstream" ]; then
	upstream=$2
elif [ $# -ne 0 ]; then
	echo "usage: $0 [--upstream <dolphin checkout>]" >&2
	exit 2
fi

cd "$(dirname "$0")/.."
bad=0
count=0
while read -r path want || [ -n "$path" ]; do
	case $path in ''|'#'*) continue ;; esac
	count=$((count + 1))
	if [ ! -f "$path" ]; then
		echo "MISSING: $path" >&2
		bad=1
		continue
	fi
	have=$(git hash-object -- "$path")
	if [ "$have" != "$want" ]; then
		echo "MODIFIED: $path (blob $have, manifest $want)" >&2
		bad=1
	fi
	if [ -n "$upstream" ]; then
		up=$(git -C "$upstream" rev-parse "$REV:$path")
		if [ "$up" != "$want" ]; then
			echo "NOT UPSTREAM: $path (manifest $want, upstream $up)" >&2
			bad=1
		fi
	fi
done < Tools/upstream-files.txt

if [ $count -eq 0 ]; then
	echo "no entries in Tools/upstream-files.txt" >&2
	exit 1
fi
if [ $bad -ne 0 ]; then
	exit 1
fi
echo "all $count files in Tools/upstream-files.txt match${upstream:+ $REV}"
