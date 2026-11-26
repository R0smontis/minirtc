#!/bin/bash
# Build the loss-recovery simulation harness.
#
# The production NackRequester + histogram objects are compiled from the exact
# vendored sources under before/inc (snapshotted from minirtc commit e43123a).
# The candidate under test (sender RTX suppression window) is a RUNTIME
# parameter of the harness — argv[2] as a percentage of RTT — so no separate
# compiled variant is needed. See README.md.
set -e
cd "$(dirname "$0")"
mkdir -p build
clang++ -std=c++17 -O2 -I before/inc -c before/inc/nack_requester.cc -o build/nack_before.o
clang++ -std=c++17 -O2 -I before/inc -c before/inc/histogram.cc -o build/hist_before.o
clang++ -std=c++17 -O2 -I before/inc recovery_sim.cpp build/nack_before.o build/hist_before.o -o build/recovery_sim
echo "built build/recovery_sim"
