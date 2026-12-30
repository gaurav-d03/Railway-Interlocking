// Point rules, included inside point_ctrl when FORMAL is defined.
//
// An observer remembers the last call and what was seen one clock ago.

reg f_past = 1'b0;              // a clock has passed since reset
reg f_known, f_want_r;          // a call has been made, and which way
reg f_lost;                     // last cycle: called, motor off, not in place
reg f_turned;                   // last cycle: called while the motor was running

always @(posedge clk or negedge rst_n)
    if (!rst_n) begin
        f_past  <= 1'b0; f_known  <= 1'b0; f_want_r <= 1'b0;
        f_lost  <= 1'b0; f_turned <= 1'b0;
    end else begin
        f_past   <= 1'b1;
        f_turned <= (call_n ^ call_r) & zone_clear & (motor_n | motor_r);
        if (call_n | call_r) begin
            f_known  <= 1'b1;
            f_want_r <= call_r;
            f_lost   <= 1'b0;
        end else
            f_lost <= f_known & !motor_n & !motor_r
                    & !(f_want_r ? (raw_r & !raw_n) : (raw_n & !raw_r));
    end

always @(*) if (rst_n) begin
    // W1. Points that have been called are moving, detected in place, or in
    //     fault. They are never left part way without a fault being raised.
    w1_no_silent_stop: assert (!f_lost | fault);
    // W2. A call made during a throw always runs the motor the way called,
    //     whatever the detection says at that moment.
    w2_turned: assert (!f_turned | (f_want_r ? motor_r : motor_n));
    // Helper invariants for induction.
    h_called: assert (called == f_known);
    h_target: assert (!f_known | target_r == f_want_r);
    h_settle: assert (settle <= SETTLE);
end

always @(*) if (rst_n) c_turned: cover (f_past & f_turned);
