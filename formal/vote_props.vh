// Voter properties. a, b and c are free inputs, so a "broken" channel may do
// anything at all on every cycle. `good` is what a correct channel would say.
(* anyconst *) reg [1:0] first;    // which channel breaks first
(* anyconst *) reg [1:0] second;   // which one may break after that
(* anyseq *)   reg [WIDTH-1:0] good;

wire [WIDTH-1:0] ch0 = a, ch1 = b, ch2 = c;
wire first_out = !healthy[first];  // the first bad channel has been excluded

reg f_past = 1'b0;                 // last cycle was out of reset, and in it:
reg f_ok, f_odd;                   //   `ok` was high; the bad channel was wrong
always @(posedge clk) begin
    f_past <= rst_n;
    f_ok   <= ok;
    f_odd  <= (first == 0 ? ch0 : first == 1 ? ch1 : ch2) != good;
end

initial assume (!rst_n);

always @(*) begin
    assume (first < 3 && second < 3 && first != second);
    // The third channel never breaks. The second one is correct until the
    // first has been excluded, and may do anything afterwards.
    if (0 != first && (0 != second || !first_out)) assume (ch0 == good);
    if (1 != first && (1 != second || !first_out)) assume (ch1 == good);
    if (2 != first && (2 != second || !first_out)) assume (ch2 == good);
end

always @(*) if (rst_n) begin
    // V1. The output is always the correct value, or `ok` is low.
    v1_never_wrong: assert (!ok | y == good);
    // V2. One broken channel never stops the system.
    v2_one_fault:   assert (ok | first_out);
    // V3. A shutdown is permanent until reset.
    v3_latched:     assert (!(f_past & !f_ok & ok));
    // V4. A channel that gives one wrong answer is excluded on the next clock.
    v4_excluded:    assert (!(f_past & f_odd) | first_out);
    // Helper invariants for induction.
    h_third:  assert (healthy[2'd3 - first - second]);
    h_second: assert (healthy[second] | first_out);
    h_latch:  assert (!(f_past & !f_ok) | down);
    h_down:   assert (!down | first_out);
end

always @(*) if (rst_n) begin
    c_all_good: cover (ok & healthy == 3'b111);
    c_excluded: cover (ok & first_out);
    c_shutdown: cover (!ok);
end
