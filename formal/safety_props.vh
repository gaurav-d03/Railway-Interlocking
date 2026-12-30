// Safety properties, included inside interlocking_top when FORMAL is defined.
//
// They are written from the station layout (which signals must never be off
// together, which way the points must lie), not from the RTL's conflict table,
// so a mistake in that table shows up as a failed proof. Rules about a single
// route (release, one clearance per train) are in route_props.vh.

wire s1_off = (s1 != RED), s2_off = (s2 != RED), s3_off = (s3 != RED);
wire s4_off = (s4 != RED), s5_off = (s5 != RED), s6_off = (s6 != RED);
wire s1_m = s1_off & !s1_loop, s1_l = s1_off & s1_loop;
wire s2_m = s2_off & !s2_loop, s2_l = s2_off & s2_loop;

// History needed by the "over time" properties.
reg f_valid = 1'b0;                 // at least one clock out of reset has passed
reg f_w_mn, f_w_mr, f_e_mn, f_e_mr; // motors, one cycle ago
reg f_w_clear, f_e_clear;           // point zones, one cycle ago
reg f_w_locked, f_e_locked;         // any route or overlap over these points, one cycle ago
reg [7:0] f_locked, f_given, f_cancel, f_near, f_done;
reg [7:0] given;                    // signal has shown proceed for this setting

// Is a train close enough to be relying on this route's signal?
wire main_from_w = route_locked[0] & !(tc[AT] & tc[WT]);
wire loop_from_w = route_locked[1] & !(tc[AT] & tc[WT]);
wire main_from_e = route_locked[2] & !(tc[BT] & tc[ET]);
wire loop_from_e = route_locked[3] & !(tc[BT] & tc[ET]);
wire [7:0] near = {!tc[LT] | loop_from_e, !tc[MT] | main_from_e,
                   !tc[LT] | loop_from_w, !tc[MT] | main_from_w,
                   !tc[BT], !tc[BT], !tc[AT], !tc[AT]};

always @(posedge clk) begin
    f_valid    <= rst_n;
    f_w_mn     <= w_motor_n;   f_w_mr <= w_motor_r;
    f_e_mn     <= e_motor_n;   f_e_mr <= e_motor_r;
    f_w_clear  <= tc[WT];      f_e_clear <= tc[ET];
    f_w_locked <= |(route_locked & 8'b1100_1111) | overlap[2] | overlap[3];
    f_e_locked <= |(route_locked & 8'b0011_1111) | overlap[0] | overlap[1];
    f_locked   <= route_locked;
    f_cancel   <= route_cancel;
    f_near     <= near;
    // A route releasing by itself on this very cycle: the train has arrived
    // (OCCUPIED) or the time has run out (TIMED). R1 covers both.
    f_done     <= {route_state[23:21] == 3 | route_state[23:21] == 5, route_state[20:18] == 3 | route_state[20:18] == 5,
                   route_state[17:15] == 3 | route_state[17:15] == 5, route_state[14:12] == 3 | route_state[14:12] == 5,
                   route_state[11:9]  == 3 | route_state[11:9]  == 5, route_state[8:6]   == 3 | route_state[8:6]   == 5,
                   route_state[5:3]   == 3 | route_state[5:3]   == 5, route_state[2:0]   == 3 | route_state[2:0]   == 5};
end
always @(posedge clk or negedge rst_n)
    if (!rst_n) begin given <= 8'd0; f_given <= 8'd0; end
    else begin
        given   <= route_locked & (given | proceed);
        f_given <= given | proceed;
    end

initial assume (!rst_n);

always @(*) if (rst_n) begin
    // P0. Conflicting routes are never locked together. Allowed: nothing, one
    //     route, a run-through (arrive and leave on the same line, same
    //     direction), or two departures from different lines in opposite
    //     directions.
    p0_locks: assert ((route_locked & (route_locked - 8'd1)) == 8'd0 ||
                      route_locked == 8'b0001_0001 || route_locked == 8'b0010_0010 ||
                      route_locked == 8'b0100_0100 || route_locked == 8'b1000_1000 ||
                      route_locked == 8'b1001_0000 || route_locked == 8'b0110_0000);

    // P1. Conflicting signals are never off together.
    p1_opposing: assert (!(s1_off & s2_off));
    p1_s1_main:  assert (!(s1_m & (s4_off | s5_off | s6_off)));  // only S3 may join
    p1_s1_loop:  assert (!(s1_l & (s3_off | s5_off | s6_off)));  // only S4 may join
    p1_s2_main:  assert (!(s2_m & (s3_off | s4_off | s6_off)));  // only S5 may join
    p1_s2_loop:  assert (!(s2_l & (s3_off | s4_off | s5_off)));  // only S6 may join
    p1_east_end: assert (!(s3_off & s4_off));   // both lead through E points
    p1_west_end: assert (!(s5_off & s6_off));   // both lead through W points
    p1_main:     assert (!(s3_off & s5_off));   // one line, two directions
    p1_loop:     assert (!(s4_off & s6_off));

    // P2. A signal is off only if every track it leads over is clear.
    p2_s1: assert (!s1_off | (tc[WT] & tc[ET] & (s1_loop ? tc[LT] : tc[MT])));
    p2_s2: assert (!s2_off | (tc[WT] & tc[ET] & (s2_loop ? tc[LT] : tc[MT])));
    p2_s3: assert (!(s3_off | s4_off) | (tc[ET] & tc[BT]));
    p2_s5: assert (!(s5_off | s6_off) | (tc[WT] & tc[AT]));

    // P3. A signal is off only if its points, overlap included, are detected
    //     in the right position, on one contact only, with the motor stopped.
    p3_w_n: assert (!(s1_m | s2_m | s5_off) | (w_raw_n & !w_raw_r & !w_motor_n & !w_motor_r));
    p3_w_r: assert (!(s1_l | s2_l | s6_off) | (w_raw_r & !w_raw_n & !w_motor_n & !w_motor_r));
    p3_e_n: assert (!(s1_m | s2_m | s3_off) | (e_raw_n & !e_raw_r & !e_motor_n & !e_motor_r));
    p3_e_r: assert (!(s1_l | s2_l | s4_off) | (e_raw_r & !e_raw_n & !e_motor_n & !e_motor_r));

    // P4. A motor is never driven both ways at once.
    p4_w: assert (!(w_motor_n & w_motor_r));
    p4_e: assert (!(e_motor_n & e_motor_r));

    // P5. Points never start to move under a train, a locked route or a held
    //     overlap.
    if (f_valid) begin
        p5_w: assert (!((w_motor_n & !f_w_mn) | (w_motor_r & !f_w_mr)) | (f_w_clear & !f_w_locked));
        p5_e: assert (!((e_motor_n & !f_e_mn) | (e_motor_r & !f_e_mr)) | (f_e_clear & !f_e_locked));
    end

    // P6. The aspect code is always legal, and an arrival signal shows green
    //     only on the main line with the next signal green as well.
    p6_code: assert (s1 != 2'b11 && s2 != 2'b11 && s3 != 2'b11 &&
                     s4 != 2'b11 && s5 != 2'b11 && s6 != 2'b11);
    p6_s1:   assert (s1 != GREEN | (!s1_loop & s3 == GREEN));
    p6_s2:   assert (s2 != GREEN | (!s2_loop & s5 == GREEN));

    // P7. Approach locking: cancelling a signal that a nearby train may have
    //     seen never releases the route at once. How long it then stays
    //     locked is rule R1 in route_props.vh.
    if (f_valid) p7_near: assert ((f_locked & f_given & f_near & f_cancel & ~route_locked & ~f_done) == 8'd0);

    // P8. While an overlap is held for a train that has just arrived, no route
    //     is locked through it except the onward departure of that train. How
    //     long it is held is rule R4 in route_props.vh.
    p8_w_main: assert (!overlap[0] | !(|route_locked[3:0] | route_locked[5]));  // E held N
    p8_w_loop: assert (!overlap[1] | !(|route_locked[3:0] | route_locked[4]));  // E held R
    p8_e_main: assert (!overlap[2] | !(|route_locked[3:0] | route_locked[7]));  // W held N
    p8_e_loop: assert (!overlap[3] | !(|route_locked[3:0] | route_locked[6]));  // W held R
end

// Helper invariant that makes P7 provable by induction.
genvar k;
generate
    for (k = 0; k < 8; k = k + 1) begin : g_help
        always @(*) if (rst_n)
            assert (!(given[k] & route_locked[k]) | route_state[3*k +: 3] != 3'd1);
    end
endgenerate

// Reachability: without these, a design that never clears a signal would pass.
always @(*) if (rst_n) begin
    c_s1_through: cover (s1 == GREEN);
    c_s2_through: cover (s2 == GREEN);
    c_s1_loop:    cover (s1_l & s4_off);
    c_s2_loop:    cover (s2_l & s6_off);
    c_parallel_main_e_loop_w: cover (s3_off & s6_off);
    c_parallel_loop_e_main_w: cover (s4_off & s5_off);
    c_overlap_onward: cover (overlap[0] & s3_off);  // may leave at once
end
