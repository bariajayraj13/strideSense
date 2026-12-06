#!/usr/bin/env bash
# Compiles the SHIPPING SlamGraphOptimizer.java together with a tiny SessionData stub and runs the simulation.
# Usage: bash sim/run_sim.sh [output_dir] [trials]
set -e
cd "$(dirname "$0")/.."
OUT="${1:-datasets/synthetic}"
TRIALS="${2:-30}"
rm -rf sim/build && mkdir -p sim/build
# Use javac if present, otherwise the compiler module bundled in the JRE.
if command -v javac >/dev/null 2>&1; then JAVAC="javac"; else JAVAC="java -m jdk.compiler/com.sun.tools.javac.Main"; fi
$JAVAC -d sim/build sim/stub/com/stridesense/app/SessionData.java \
      app/src/main/java/com/stridesense/app/SlamGraphOptimizer.java sim/SlamSimulation.java
java -cp sim/build com.stridesense.app.SlamSimulation "$OUT" "$TRIALS"
