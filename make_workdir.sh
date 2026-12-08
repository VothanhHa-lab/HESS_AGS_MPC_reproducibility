#!/bin/sh
# Assemble a flat run directory: original V12 simulator + R1 revision scripts + R2 extension scripts.
# Usage: sh make_workdir.sh  ->  creates ./run ; then: cd run && python3 <script>.py
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$HERE/run"
cp "$HERE"/1_original_simulator_V12/*.py "$HERE"/1_original_simulator_V12/*.csv "$HERE/run/"
cp -r "$HERE"/1_original_simulator_V12/results_verified "$HERE"/1_original_simulator_V12/results_full "$HERE/run/"
cp "$HERE"/2_revision_R1/*.py "$HERE/run/"; cp -r "$HERE"/2_revision_R1/cycles_extra "$HERE/run/"
mkdir -p "$HERE/run/results_revision"; cp "$HERE"/2_revision_R1/results_revision/*.csv "$HERE/run/results_revision/" 2>/dev/null || true
cp "$HERE"/3_revision_R2/*.py "$HERE/run/"
mkdir -p "$HERE/run/results_r2"; cp "$HERE"/3_revision_R2/results_r2/all_runs.jsonl "$HERE/run/results_r2/"
# gzipped per-step logs are read by pandas directly; uncompress those the figure script expects by name
for f in "$HERE"/run/results_full/*.csv.gz; do [ -e "$f" ] && gunzip -kf "$f"; done
echo "run directory ready: $HERE/run"
