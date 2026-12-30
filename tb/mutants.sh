#!/bin/sh
# Breaks the design in one place at a time and checks that a test and a proof
# each notice. A check that never fails proves nothing. "Caught" counts only a
# failed check, not a broken build.
cd "$(dirname "$0")/.."
M=build/mut
survived=0
mutant() {   # core|vote, name, file, sed expression
    rm -rf $M; mkdir -p $M; cp rtl/*.v $M/
    sed -i.bak "$4" $M/$3; rm -f $M/*.bak
    if cmp -s $M/$3 rtl/$3; then echo "mutation did not apply: $2"; exit 1; fi
    LIB="$M/sync_2ff.v $M/point_ctrl.v $M/route_ctrl.v $M/interlocking_top.v"
    if [ $1 = core ]; then
        iverilog -g2005-sv -o $M/sim $LIB tb/tb_interlocking.v || exit 1
        ./formal/prove.sh interlocking_top 24 $LIB > $M/formal.log 2>&1
    else
        iverilog -g2005-sv -o $M/sim $LIB $M/vote_2oo3.v $M/interlocking_2oo3.v tb/tb_2oo3.v || exit 1
        ./formal/prove.sh vote_2oo3 8 $M/vote_2oo3.v > $M/formal.log 2>&1
    fi
    vvp -n $M/sim > $M/sim.log
    s=missed; grep -q "FAIL" $M/sim.log && s=caught
    f=missed; grep -q "Assert failed" $M/formal.log && f=caught
    grep -q "build FAILED" $M/formal.log && { echo "build broken: $2"; exit 1; }
    [ $s$f = missedmissed ] && survived=1
    printf "%-50s sim: %-7s proof: %s\n" "$2" $s $f
}
T=interlocking_top.v; R=route_ctrl.v; P=point_ctrl.v; V=vote_2oo3.v
mutant core "No conflict check when locking a route"     $T 's/& ~|(CONF & route_locked)//'
mutant core "One wrong entry in the conflict table"      $T "s/conflicts = 8'b0111_1110/conflicts = 8'b0101_1110/"
mutant core "Overlap track left out of arrivals"         $T "s/need_clear = 6'b0_1_0_1_1_0/need_clear = 6'b0_0_0_1_1_0/"
mutant core "Overlap points not checked"                 $T 's/w_n & e_n}/w_n}/'
mutant core "Green shown without the next signal"        $T 's/(proceed\[0\] & proceed\[4\])/proceed[0]/'
mutant core "Exit ignores a train still running in"      $T 's/tc\[MT\] & (west_free | ~route_locked\[0\])/tc[MT]/'
# Two independent guards stop this one, so both have to be removed.
mutant core "Points can start under a train"             $T "s/first\[i\] & path_clear\[i\]/first[i]/; s/zone_clear(tc\[.T\])/zone_clear(1'b1)/"
mutant core "Signal ignores point detection"             $R 's/& path_clear & points_ok & ~cancel/\& path_clear \& ~cancel/'
mutant core "Signal ignores track circuits"              $R 's/& path_clear & points_ok & ~cancel/\& points_ok \& ~cancel/'
mutant core "No approach locking"                        $R 's/approach_clear ? IDLE : TIMED/IDLE/'
mutant core "Release timer one tick short"               $R 's/timer == RELEASE_TIME - 1/timer == RELEASE_TIME - 2/'
mutant core "Route releases without the full sequence"   $R 's/bridged & entry_clear & !dest_clear/entry_clear/'
mutant core "Signal re-clears by itself after a fault"   $R 's/state <= HELD;$/state <= SETTING;/'
mutant core "Overlap let go as soon as the train arrives" $R 's/HAS_OVERLAP ? OVERLAP : IDLE/IDLE/'
mutant core "Held overlap does not keep routes out"      $T 's/& ~|(OVER & overlap)//'
mutant core "Reversed throw believes late detection"     $P 's/ | driving)/)/; s/driving ? SETTLE : /0 ? SETTLE : /'
mutant core "Lost detection raises no fault"             $P 's/else if (called & ~in_place)/else if (0)/'
mutant vote "Voter always trusts channel A"              $V 's/if (ab | ac) y = a;/if (1) y = a;/'
mutant vote "Faulty channel is never excluded"           $V "s/healthy <= {ac | bc, ab | bc, ab | ac};/healthy <= 3'b111;/"
mutant vote "Shutdown is not permanent"                  $V "s/down    <= 1'b1;/down    <= 1'b0;/"
[ $survived = 0 ] && echo "EVERY MUTANT CAUGHT" || { echo "SOME MUTANTS SURVIVED"; exit 1; }
