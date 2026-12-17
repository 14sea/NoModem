#!/bin/bash
# SPDX-License-Identifier: AGPL-3.0-or-later
# quick_ab.sh <build A> <build B> [holds each=1] [runs a hold=3]: the sockets example, holds in turns A B A B ...
# (fly.sh, 150 s a run), then example_split.py per arm. Short checks: a lever that matters shows here.
LAB=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); ROOT=$(cd "$LAB/../.." && pwd)
cd "$ROOT" || exit 1
A=$1; B=$2; N=${3:-1}; R=${4:-3}; da=(); db=()
for i in $(seq $N); do
	for arm in A B; do
		b=$A; [ $arm = B ] && b=$B
		before=$(ls -d $ROOT/.build/runs/fly_* | sort | tail -1)
		bash $LAB/fly.sh $b $R 150 > /tmp/quick_ab_$arm.log 2>&1
		d=$(ls -d $ROOT/.build/runs/fly_* | sort | tail -1)
		[ "$d" = "$before" ] && { echo "$arm: no new flight dir"; continue; }
		echo "$arm $b $d $(grep -a 'restored' /tmp/quick_ab_$arm.log | tail -1)"
		[ $arm = A ] && da+=($d) || db+=($d)
	done
done
for arm in A B; do
	[ $arm = A ] && set -- "${da[@]}" || set -- "${db[@]}"
	echo "=== $arm"; .venv/bin/python -I $LAB/example_split.py "$@" 2>&1 | grep -E 'runs; steps|time to the TCP|failed sign-ins by|link ends'
	grep -a -h 'lowest free heap' $(for d in "$@"; do ls $d/run*.log; done) | grep -o 'lowest [0-9]* bytes' | sort | head -1
done
