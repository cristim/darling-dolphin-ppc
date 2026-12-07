#!/bin/sh
# Copyright (C) 2026 Lubos Dolezel
# SPDX-License-Identifier: GPL-2.0-or-later
#
# Checks that every file listed in Tools/upstream-trimmed.txt differs from its Dolphin
# original only by deleted lines (manifest lines: "<path> <upstream git blob sha1>").
# Usage: check-deletions-only.sh --upstream <dolphin checkout>
set -eu

REV=ab643b93f698f8d5b26b491db6e408d83edf33b1
if [ $# -ne 2 ] || [ "$1" != "--upstream" ]; then
	echo "usage: $0 --upstream <dolphin checkout>" >&2
	exit 2
fi
upstream=$2

cd "$(dirname "$0")/.."
bad=0
count=0
while read -r path blob || [ -n "$path" ]; do
	case $path in ''|'#'*) continue ;; esac
	count=$((count + 1))
	if [ ! -f "$path" ] || [ ! -r "$path" ]; then
		echo "MISSING OR UNREADABLE: $path" >&2
		bad=1
		continue
	fi
	up=$(git -C "$upstream" rev-parse "$REV:$path" 2>/dev/null || true)
	if [ "$up" != "$blob" ]; then
		echo "NOT UPSTREAM: $path (manifest $blob, upstream ${up:-none})" >&2
		bad=1
		continue
	fi
	# diff exits 0 or 1 for "same" or "different" and 2 on trouble. -d makes it find a minimal
	# diff, so that a file that is a subsequence of the original shows no added lines.
	rc=0
	out=$(git -C "$upstream" cat-file blob "$blob" | diff -d - "$path") || rc=$?
	if [ "$rc" -gt 1 ]; then
		echo "DIFF FAILED: $path (status $rc)" >&2
		bad=1
		continue
	fi
	# In normal diff output every line starting with ">" is an added or changed line.
	added=$(printf '%s\n' "$out" | grep -c '^>' || true)
	if [ "$added" -ne 0 ]; then
		echo "ADDED OR CHANGED LINES: $path ($added)" >&2
		bad=1
	fi
done < Tools/upstream-trimmed.txt

if [ $count -eq 0 ]; then
	echo "no entries in Tools/upstream-trimmed.txt" >&2
	exit 1
fi
if [ $bad -ne 0 ]; then
	exit 1
fi
echo "all $count files in Tools/upstream-trimmed.txt only delete lines of the upstream original"
