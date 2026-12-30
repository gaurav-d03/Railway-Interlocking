// Release rules, included inside route_ctrl when FORMAL is defined.
//
// An observer watches the route from outside, using only its inputs, `locked`
// and `proceed`. It records what has happened since the route was locked, and
// checks that every release had a valid reason.

reg  f_past = 1'b0;            // a clock has passed since reset
reg  f_locked, f_given, f_cancel, f_app, f_entry, f_dest;   // last cycle
reg  given;                    // a proceed aspect has been shown to a driver
reg  both;                     // train seen on entry and destination together
reg  was_off, used;            // signal has gone back to red since it cleared
reg  [TW-1:0] red_ticks;       // unbroken ticks at red with the entry clear
reg           f_overlap;       // overlap held last cycle
reg  [TW-1:0] held_ticks;      // ticks for which the overlap has been held

always @(posedge clk or negedge rst_n)
    if (!rst_n) begin
        f_past <= 1'b0; f_locked <= 1'b0; f_given <= 1'b0;
        given  <= 1'b0; both     <= 1'b0; red_ticks <= {TW{1'b0}};
        was_off <= 1'b0; used <= 1'b0;
        f_cancel <= 1'b0; f_app <= 1'b0; f_entry <= 1'b0; f_dest <= 1'b0;
        f_overlap <= 1'b0; held_ticks <= {TW{1'b0}};
    end else begin
        f_past   <= 1'b1;
        f_locked <= locked;          f_given <= given | proceed;
        f_cancel <= cancel;          f_app   <= approach_clear;
        f_entry  <= entry_clear;     f_dest  <= dest_clear;
        was_off  <= proceed;
        used     <= locked & (used | (was_off & !proceed));
        given    <= locked & (given | proceed);
        both     <= locked & !proceed & (both | (!entry_clear & !dest_clear));
        if (!locked | proceed | !entry_clear)
            red_ticks <= {TW{1'b0}};
        else if (tick & red_ticks != RELEASE_TIME)
            red_ticks <= red_ticks + 1'b1;
        f_overlap <= overlap;
        if (!overlap)
            held_ticks <= {TW{1'b0}};
        else if (tick & held_ticks != RELEASE_TIME)
            held_ticks <= held_ticks + 1'b1;
    end

wire f_release = f_past & f_locked & !locked;

always @(*) if (rst_n) begin
    // R1. Once a driver has been given a proceed aspect, the route releases
    //     only for one of three reasons.
    r1_release: assert (!(f_release & f_given)
        | (both & f_entry & !f_dest)          // the whole train has passed
        | (f_cancel & f_app & f_entry)        // cancelled, no train near
        | (red_ticks == RELEASE_TIME)         // red for the full release time
        );
    // R2. A route never releases while a train is on its point zone, unless
    //     no driver was ever given the signal.
    r2_zone: assert (!(f_release & f_given) | f_entry);

    // R3. One clearance, one train: once a signal has gone back to danger it
    //     cannot clear again until its route has been released and set afresh.
    r3_once: assert (!(used & proceed));

    // R4. A route with an overlap that releases behind an arriving train keeps
    //     the overlap until the line is clear or the full time has passed.
    r4_start: assert (!(HAS_OVERLAP & f_release & f_given & both)
        | overlap | (red_ticks == RELEASE_TIME));
    r4_hold:  assert (!(f_past & f_overlap & !overlap)
        | f_dest | (held_ticks == RELEASE_TIME));
    r4_only:  assert (!overlap | (HAS_OVERLAP & !locked & !proceed));

    // Helper invariants tying the observer to the state machine, needed for
    // induction. They are proved along with everything else.
    h_setting: assert (state != SETTING | !given);
    h_timer:   assert (state != TIMED | (timer < RELEASE_TIME & red_ticks >= timer));
    h_bridged: assert (!(state == OCCUPIED & bridged) | both);
    h_both:    assert (!(both & given & locked) | state == OCCUPIED | state == TIMED);
    h_used:    assert (!used | (state != SETTING & state != CLEARED));
    h_ticks:   assert (red_ticks <= RELEASE_TIME);
    h_overlap: assert (state != OVERLAP | (timer < RELEASE_TIME & held_ticks == timer));
    h_state:   assert (state <= OVERLAP);
end

always @(*) if (rst_n) begin
    c_timed:   cover (f_release & f_given & !both & !f_cancel);
    c_passage: cover (f_release & f_given & both);
end
