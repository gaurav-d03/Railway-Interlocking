#!/bin/sh
# Proves that the generated crossing station and the hand-written
# interlocking_top are equivalent: same outputs for every input sequence.
cd "$(dirname "$0")/.."
YOSYS=${YOSYS:-$(command -v yosys || command -v yowasp-yosys)}
GEN=${1:-rtl/gen/crossing.v}
COMMON="rtl/sync_2ff.v rtl/point_ctrl.v rtl/route_ctrl.v"
PREP="proc; flatten; opt_clean; async2sync"
mkdir -p build
"$YOSYS" -p "
  read_verilog $COMMON rtl/interlocking_top.v; hierarchy -top interlocking_top; $PREP; design -stash gold
  read_verilog $COMMON $GEN;                   hierarchy -top crossing;         $PREP; design -stash gate
  design -copy-from gold -as gold interlocking_top
  design -copy-from gate -as gate crossing
  equiv_make gold gate equiv
  hierarchy -top equiv; opt -share_all
  equiv_simple -undef; equiv_induct -undef
  equiv_status -assert" > build/equiv.log 2>&1
if [ $? = 0 ]; then grep "Of those cells" build/equiv.log | tail -1; echo "EQUIVALENT"
else tail -5 build/equiv.log; echo "NOT PROVED EQUIVALENT"; exit 1; fi
