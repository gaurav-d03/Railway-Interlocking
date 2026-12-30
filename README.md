# Railway Interlocking

A railway route interlocking in Verilog, with a formal proof of its safety.

An interlocking decides when points may move and when signals may clear, so
that two trains are never given conflicting paths. This one controls a two-line
crossing station on a single-track railway. It comes with:

- a formal proof of its safety rules
- a 2-out-of-3 voting version that survives the failure of any one channel
- a generator that builds the Verilog and the proof for other stations
- a demo for the Digilent Basys 3 FPGA board

```
                          S5 <|          |> S3
               ,--------------- MT (main) ---------------.
   WEST  S1 |>/                                           \<| S2  EAST
   == AT ===< WT                                        ET >=== BT ==
              \                                           /
               '--------------- LT (loop) ---------------'
                          S6 <|          |> S4
```

| Route | Signal | Movement     | Points (N = main, R = loop) | Must be clear      |
|:-----:|:------:|--------------|-----------------------------|--------------------|
| 0     | S1     | West to Main | W = N, E = N                | WT, MT, overlap ET |
| 1     | S1     | West to Loop | W = R, E = R                | WT, LT, overlap ET |
| 2     | S2     | East to Main | E = N, W = N                | ET, MT, overlap WT |
| 3     | S2     | East to Loop | E = R, W = R                | ET, LT, overlap WT |
| 4     | S3     | Main to East | E = N                       | ET, BT             |
| 5     | S4     | Loop to East | E = R                       | ET, BT             |
| 6     | S5     | Main to West | W = N                       | WT, AT             |
| 7     | S6     | Loop to West | W = R                       | WT, AT             |

Routes that can be set together:

- **Run-through:** 0+4, 1+5, 2+6, 3+7. One train arrives and leaves on the same
  line without stopping. On the main line the arrival signal shows green.
- **Parallel departures:** 4+7, 5+6. Two trains leave in opposite directions.

## What it does

- **Route locking:** a route locks only if its tracks are clear and no
  conflicting route is locked. Its points, overlap included, are set and held.
- **Point detection:** a signal clears only when its points are proven in
  position with the motor off. Points that jam, stop part way or lose detection
  raise a fault.
- **Track locking:** points cannot start to move under a train.
- **Approach locking:** cancelling a signal that a nearby train may have seen
  turns it red at once but holds the route for a set time. For a departure
  signal, "nearby" includes a train still running in towards it.
- **Sequential release:** a route releases only after the train is seen on the
  point zone, then on both sections, then on the destination alone.
- **Overlap holding:** a train that has just arrived may still be moving, so the
  points beyond its line stay locked for the release time, or until it leaves.
  It can be given the signal to carry on at once.
- **Fail-safe coding:** 0 means "occupied" or "not detected" on every trackside
  input, and red is `00`. A broken wire or a reset gives danger.

## Files

| Path                              | Contents                                    |
|-----------------------------------|---------------------------------------------|
| `rtl/interlocking_top.v`          | Control table, route locking, aspects       |
| `rtl/route_ctrl.v`                | State machine for one route                 |
| `rtl/point_ctrl.v`                | Motor, detection and timeout for one point  |
| `rtl/sync_2ff.v`                  | Synchroniser for trackside inputs           |
| `rtl/vote_2oo3.v`                 | Voter that excludes a faulty channel        |
| `rtl/interlocking_2oo3.v`         | Three interlockings behind the voter        |
| `tools/gen_station.py`, `layouts/` | Station generator and its inputs           |
| `rtl/gen/`, `formal/gen/`         | Generated stations and their properties     |
| `fpga/`                           | Basys 3 top level, pins and Vivado script   |
| `tb/`                             | Testbenches and injected bugs               |
| `formal/`                         | Safety properties and proof scripts         |

## Running it

```sh
sudo apt install iverilog make python3    # simulation and generator
pip install yowasp-yosys z3-solver        # proofs (use a virtual environment)

make test      # all simulations
make proof     # all proofs
make mutants   # injected bugs
make wave      # waveform for GTKWave, in build/interlocking.vcd
```

A native `yosys` works too, but take `z3` from pip either way. The 4.8.12
version packaged by Ubuntu can run out of memory on the main proof.

## Verification

**Simulation.** Thirteen scenarios with moving trains and injected faults, all 56
ordered pairs of routes, then 200,000 random cycles. Monitors that see only the
trackside check for unsafe signals on every clock.

**Formal proof.** Proved by k-induction, so they hold in every reachable state,
with the default timer values:

| Rule | Statement                                                             |
|:----:|-----------------------------------------------------------------------|
| P0   | Conflicting routes are never locked together                          |
| P1   | Conflicting signals are never off together                            |
| P2   | A signal is off only if every track it needs is clear                 |
| P3   | A signal is off only if its points are detected and at rest           |
| P4   | A point motor is never driven both ways                               |
| P5   | Points never start to move under a train, a locked route or a held overlap |
| P6   | A green arrival signal means the next signal is green                 |
| P7   | Cancelling in front of a train never releases the route at once       |
| P8   | A held overlap admits no route but the onward departure of that train |
| R1   | A route releases only if the train has passed, or no train was near, or the signal has been red for the full release time |
| R2   | A route in use never releases while its point zone is occupied        |
| R3   | A signal clears at most once for each route setting                   |
| R4   | An overlap is held after an arrival until the line is clear or the full release time has passed |
| W1   | Points that have been called are moving, detected in place, or in fault |
| W2   | A throw can be reversed at any moment, whatever the detection says    |
| V1   | With one channel broken in any way, the voted output is still correct |
| V2   | One broken channel never stops the system                             |
| V3   | A shutdown lasts until reset                                          |
| V4   | A channel that gives one wrong answer is excluded on the next clock   |

V1 also covers a second failure after the first channel has been excluded: the
output is then correct or the system shuts down.

**Injected bugs.** `make mutants` breaks the design in 20 ways, one at a time.
The simulation and the proof each catch all 20.

## Voting

Three complete interlockings run side by side. The voter compares every output
and the state of every route. If one channel disagrees it is excluded, and the
other two carry on as long as they agree exactly. Otherwise every signal goes
to red and the motors stop, until reset. In simulation, 300 of 300 single
faults were masked and 300 of 300 double faults ended in a safe shutdown.

## Generating other stations

```sh
python3 tools/gen_station.py layouts/three_line.json
```

A layout file names the lines, tracks and signals, and says how the points lie
to reach each line. The script works out the routes, conflicts, overlaps and
safety properties. It handles stations with any number of parallel lines
between two ends, each end having one point zone.

- `crossing`: the station above. The result is proved equivalent to the
  hand-written `interlocking_top.v` (`make equiv`).
- `three_line`: three lines, 12 routes, four sets of points. Checked by proof
  and reachability only, with no testbench of its own.

## FPGA demo

```sh
vivado -mode batch -source fpga/build.tcl     # writes build/fpga_top.bit
```

| Control        | Use                                                             |
|----------------|-----------------------------------------------------------------|
| Switches 0-5   | A train on AT, WT, MT, LT, ET, BT                               |
| Switches 6, 7  | Jam the W points, jam the E points                              |
| Switches 10-12 | Break channel A, B, C                                           |
| Switches 13-15 | Route number, 0 to 7 (switch 15 is the 4s bit)                  |
| Buttons        | Centre: set route. Down: cancel route. Up: reset                |
| LEDs 0-5       | Track occupied                                                  |
| LEDs 6, 7      | W and E points: off = normal, on = reverse, blinking = moving   |
| LEDs 8-15      | Route 0 to 7 locked                                             |
| Display        | Signals that are off: `1y` yellow, `1L` yellow into the loop, `1G` green, `----` all red, `FAIL` shut down |
| Dots           | From the right: channel A, B, C excluded, then points fault     |

A good first demo: set route 0, then route 4. The display shows `1G3G`. Run a
train through with switches 0, 1, 2, 4 and 5, always putting the next one on
before taking the last one off. Then break a channel and do it again.

After a train arrives and stops, a route that needs the points beyond it is
refused for 15 seconds, while the overlap is held.

**Status:** simulated, and synthesised for the Artix-7 with Yosys at about 1,850
of 20,800 LUTs. It has not yet been built in Vivado or run on a board, so
timing at the board's 100 MHz clock is still to be confirmed. As a rough guide,
the same design placed and routed on a Lattice ECP5 reached about 90 MHz in the
slowest speed grade and 120 MHz in the fastest.

## Limits

This is a learning project, not a certified system.

- The voter, clock, reset and final output register are not duplicated, so a
  fault there is not covered. Real systems use separate hardware channels.
- The proofs use inputs after the synchronisers. A change on the track takes a
  few more clocks to reach the signals.
- The proof covers one core and the voter separately. The complete voted system
  is checked by simulation.
- Block working with neighbouring stations, flank protection and manual point
  operation are left out.
