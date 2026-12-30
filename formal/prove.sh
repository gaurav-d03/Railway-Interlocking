#!/bin/sh
# Proves properties for all time by k-induction, then checks reachability.
#   pip install yowasp-yosys z3-solver     (a native yosys works too, but use
#                                           this z3: old ones run out of memory)
#
#   prove.sh TOP COVER_DEPTH FILE...       TOP is the module to prove
#
# The safety proof uses the real timer values. The reachability check uses
# short ones, because it has to walk through the waiting time step by step.
cd "$(dirname "$0")/.."
TOP=$1; DEPTH=$2; shift 2
YOSYS=${YOSYS:-$(command -v yosys || command -v yowasp-yosys)}
SMTBMC=${SMTBMC:-$(command -v yosys-smtbmc || command -v yowasp-yosys-smtbmc)}
B=build/formal_$TOP; mkdir -p $B
model() {   # output file, extra yosys commands
    "$YOSYS" -q -p "read_verilog -formal -sv -DFORMAL -Iformal -Iformal/gen $FILES; $2
        prep -flatten -top $TOP; async2sync; dffunmap; write_smt2 -wires $1" || { echo "$TOP: model build FAILED"; exit 1; }
}
run() {     # label, model, smtbmc options
    L=$1; M=$2; shift 2
    "$SMTBMC" -s z3 --noprogress "$@" $M > $B/log 2>&1
    if grep -q "Status: PASSED" $B/log; then echo "  $L passed"
    else grep -iE "assert failed|unreached|error|Status" $B/log | sort -u | head -5; echo "  $L FAILED"; exit 1; fi
}
FILES=$*
SHORT="chparam -set POINT_TIMEOUT 4 -set RELEASE_TIME 3 $TOP;"
case $TOP in vote_*) SHORT="";; esac
model $B/full.smt2 ""
model $B/short.smt2 "$SHORT"
echo "$TOP"
run "Base case (first cycles after reset)" $B/full.smt2 -t 8
run "Induction (every later cycle)       " $B/full.smt2 -i -t 3
run "Reachability (cover points)         " $B/short.smt2 -c -t $DEPTH
echo "  PROVED"
