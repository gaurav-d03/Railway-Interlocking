// Self-checking testbench: simulated points, simulated trains, injected faults,
// and a random phase, with safety checks running on every clock edge.
//
//   +vcd          dump build/interlocking.vcd
//   +seed=N       seed for the random phase
`timescale 1ns/1ps
module tb_interlocking;
    localparam POINT_TIMEOUT = 40, RELEASE_TIME = 30, POINT_TRAVEL = 12;
    localparam AT = 0, WT = 1, MT = 2, LT = 3, ET = 4, BT = 5;
    localparam W_M = 0, W_L = 1, E_M = 2, E_L = 3, M_E = 4, L_E = 5, M_W = 6, L_W = 7;
    localparam [1:0] RED = 0, YELLOW = 1, GREEN = 2;

    reg clk = 0, rst_n = 0;
    always #5 clk = ~clk;

    reg  [7:0] req = 0, cancel = 0;
    reg  [5:0] occ = 0;             // 1 = train on the track section
    reg  [5:0] tc_fail = 0;         // 1 = track circuit failed
    wire       w_mn, w_mr, e_mn, e_mr, s1_loop, s2_loop, w_fault, e_fault;
    wire [1:0] s1, s2, s3, s4, s5, s6;
    wire [7:0] locked, rejected;

    // ------------------------------------------------ point machine models
    // pos runs from 0 (Normal) to POINT_TRAVEL (Reverse).
    integer w_pos = 0, e_pos = 0;
    reg w_jam = 0, e_jam = 0, w_det_fail = 0, e_det_fail = 0;
    always @(posedge clk) begin
        if (!w_jam) begin
            if (w_mr && w_pos < POINT_TRAVEL) w_pos <= w_pos + 1;
            if (w_mn && w_pos > 0)            w_pos <= w_pos - 1;
        end
        if (!e_jam) begin
            if (e_mr && e_pos < POINT_TRAVEL) e_pos <= e_pos + 1;
            if (e_mn && e_pos > 0)            e_pos <= e_pos - 1;
        end
    end
    wire w_n = (w_pos == 0) & !w_det_fail, w_r = (w_pos == POINT_TRAVEL) & !w_det_fail;
    wire e_n = (e_pos == 0) & !e_det_fail, e_r = (e_pos == POINT_TRAVEL) & !e_det_fail;

    interlocking_top #(.POINT_TIMEOUT(POINT_TIMEOUT), .RELEASE_TIME(RELEASE_TIME)) dut (
        .clk(clk), .rst_n(rst_n), .tick(1'b1), .route_req(req), .route_cancel(cancel),
        .track_clear(~(occ | tc_fail)),
        .w_det_n(w_n), .w_det_r(w_r), .e_det_n(e_n), .e_det_r(e_r),
        .w_motor_n(w_mn), .w_motor_r(w_mr), .e_motor_n(e_mn), .e_motor_r(e_mr),
        .s1(s1), .s2(s2), .s3(s3), .s4(s4), .s5(s5), .s6(s6),
        .s1_loop(s1_loop), .s2_loop(s2_loop),
        .route_locked(locked), .route_rejected(rejected),
        .w_fault(w_fault), .e_fault(e_fault), .route_state()
    );

    // --------------------------------------------------------- scoreboard
    integer checks = 0, errors = 0, errors_before = 0;
    task check(input cond, input [8*64-1:0] what);
        begin
            checks = checks + 1;
            if (cond !== 1'b1) begin
                errors = errors + 1;
                if (errors <= 10) $display("  FAIL @%0t: %0s", $time, what);
            end
        end
    endtask

    // ------------------------------------------------- always-on monitors
    // These look at the trackside only, never inside the interlocking.
    // Inputs reach it through two flops, so conditions are compared with
    // their value two clocks ago.
    reg [5:0] bad1 = 0, bad2 = 0, bad3 = 0;
    integer w1 = 0, w2 = 0, e1 = 0, e2 = 0;
    reg wd1 = 0, wd2 = 0, ed1 = 0, ed2 = 0;     // points detected at all
    always @(posedge clk) begin
        bad1 <= occ | tc_fail;  bad2 <= bad1;  bad3 <= bad2;
        w1 <= w_pos; w2 <= w1;  e1 <= e_pos; e2 <= e1;
        wd1 <= w_n | w_r; wd2 <= wd1;  ed1 <= e_n | e_r; ed2 <= ed1;
    end
    wire [5:0] off = {s6 != RED, s5 != RED, s4 != RED, s3 != RED, s2 != RED, s1 != RED};
    integer n_off;
    reg w_run = 0, e_run = 0;
    reg [5:0] seen_off = 0;
    integer parallel = 0, through = 0;
    always @(negedge clk) if (rst_n) begin
        n_off = off[0] + off[1] + off[2] + off[3] + off[4] + off[5];
        // Two signals may be off only for a run-through (S1+S3, S1+S4, S2+S5,
        // S2+S6, same line) or for parallel departures (S3+S6, S4+S5).
        check(n_off <= 1 || off == 6'b100100 || off == 6'b011000
              || (off == 6'b000101 && !s1_loop) || (off == 6'b001001 && s1_loop)
              || (off == 6'b010010 && !s2_loop) || (off == 6'b100010 && s2_loop),
              "conflicting signals off together");
        if (off == 6'b100100 || off == 6'b011000) parallel = parallel + 1;
        if (s1 == GREEN || s2 == GREEN) through = through + 1;
        check(s1 != GREEN || (s3 == GREEN && !s1_loop), "S1 green without S3 green");
        check(s2 != GREEN || (s5 == GREEN && !s2_loop), "S2 green without S5 green");
        seen_off = seen_off | off;
        if (off[0]) check(!bad2[WT] && !bad2[ET] && !bad2[s1_loop ? LT : MT] && w2 == (s1_loop ? POINT_TRAVEL : 0) && e2 == w2, "S1 off over an unsafe path");
        if (off[1]) check(!bad2[WT] && !bad2[ET] && !bad2[s2_loop ? LT : MT] && e2 == (s2_loop ? POINT_TRAVEL : 0) && w2 == e2, "S2 off over an unsafe path");
        if (off[2]) check(!bad2[ET] && !bad2[BT] && e2 == 0,            "S3 off over an unsafe path");
        if (off[3]) check(!bad2[ET] && !bad2[BT] && e2 == POINT_TRAVEL, "S4 off over an unsafe path");
        if (off[4]) check(!bad2[WT] && !bad2[AT] && w2 == 0,            "S5 off over an unsafe path");
        if (off[5]) check(!bad2[WT] && !bad2[AT] && w2 == POINT_TRAVEL, "S6 off over an unsafe path");
        if (off[0] | off[1] | off[4] | off[5]) check(wd2, "signal off without W point detection");
        if (off[0] | off[1] | off[2] | off[3]) check(ed2, "signal off without E point detection");
        // Points must not begin to move with a train on them.
        if ((w_mn | w_mr) & !w_run) check(!bad3[WT], "W points started under a train");
        if ((e_mn | e_mr) & !e_run) check(!bad3[ET], "E points started under a train");
        w_run = w_mn | w_mr;  e_run = e_mn | e_mr;
        check(!(w_mn & w_mr) && !(e_mn & e_mr), "motor driven both ways");
    end

    // -------------------------------------------------------------- helpers
    task automatic wait_clk(input integer n); begin repeat (n) @(posedge clk); #1; end endtask
    task press(input integer r);
        begin req = 8'd1 << r; wait_clk(1); req = 0; end
    endtask
    task pull(input integer r);
        begin cancel = 8'd1 << r; wait_clk(1); cancel = 0; end
    endtask
    task settle; wait_clk(POINT_TRAVEL + 10); endtask

    // Move a train from section a through zone z to section b, tail last.
    task automatic run_train(input integer a, input integer z, input integer b);
        begin
            occ[z] = 1; wait_clk(8);
            occ[a] = 0; wait_clk(8);
            occ[b] = 1; wait_clk(8);
            occ[z] = 0; wait_clk(8);
        end
    endtask

    task finish_scenario(input [8*64-1:0] name);
        begin
            $display("  %-60s %0s", name, (errors == errors_before) ? "ok" : "FAILED");
            errors_before = errors;
        end
    endtask

    task fresh;     // repair everything, empty the station, reset
        begin
            occ = 0; tc_fail = 0; w_jam = 0; e_jam = 0; w_det_fail = 0; e_det_fail = 0;
            req = 0; cancel = 0; rst_n = 0; wait_clk(3); rst_n = 1; wait_clk(4);
        end
    endtask

    integer seed, seed0, n, t0, k, a, z, b;
    integer clears = 0;
    reg [5:0] off_d = 0;
    initial begin
        if ($test$plusargs("vcd")) begin
            $dumpfile("build/interlocking.vcd");
            $dumpvars(0, tb_interlocking);
        end
        if (!$value$plusargs("seed=%d", seed)) seed = 1;
        seed0 = seed;

        $display("Directed scenarios");
        // 1 ---------------------------------------------------------------
        fresh;
        check(off == 0 && locked == 0, "not at danger after reset");
        occ[AT] = 1; press(W_M); settle;
        check(s1 == YELLOW && !s1_loop, "S1 did not clear for main");
        occ[WT] = 1; wait_clk(4);
        check(s1 == RED, "S1 still off behind the train");
        run_train(AT, WT, MT);
        check(locked == 0, "route not released after arrival");
        press(M_E); settle;
        check(s3 == GREEN, "S3 did not clear");
        run_train(MT, ET, BT);
        check(locked == 0, "route not released after departure");
        finish_scenario("1. Train arrives on main and departs east");

        // 2 ---------------------------------------------------------------
        fresh;
        occ[AT] = 1; press(W_L); settle;
        check(s1 == YELLOW && s1_loop && w_pos == POINT_TRAVEL, "S1 did not clear for loop");
        run_train(AT, WT, LT);
        occ[BT] = 1; press(E_M); wait_clk(1);
        check(locked == 0, "second train let in while the overlap was held");
        wait_clk(RELEASE_TIME); press(E_M); settle;
        check(s2 == YELLOW && !s2_loop, "S2 did not clear for main");
        run_train(BT, ET, MT);
        press(L_E); press(M_W); settle;
        check(s4 == GREEN && s5 == GREEN, "parallel departures not allowed");
        fork
            run_train(LT, ET, BT);
            run_train(MT, WT, AT);
        join
        check(locked == 0 && occ == 6'b100001, "crossing did not complete");
        finish_scenario("2. Two trains cross, then depart both ways at once");

        // 3 ---------------------------------------------------------------
        for (n = 0; n < 8; n = n + 1) begin
            fresh; press(n); settle;
            check(locked == (8'd1 << n), "route did not lock");
            for (k = 0; k < 8; k = k + 1)
                if (k != n) begin
                    press(k);
                    if ((n >= 4 && k >= 4 && n + k == 11) || n == k + 4 || k == n + 4) begin
                        check(rejected == 0 && locked[k], "compatible route refused");
                        pull(k);
                    end else
                        check(rejected == (8'd1 << k) && locked == (8'd1 << n), "conflicting route accepted");
                end
        end
        finish_scenario("3. All 56 route pairs: only compatible ones accepted");

        // 4 ---------------------------------------------------------------
        fresh;
        press(W_M); settle; pull(W_M); wait_clk(1);
        check(s1 == RED && locked == 0, "no immediate release with approach clear");
        occ[AT] = 1; wait_clk(3); press(W_M); settle;
        check(s1 == YELLOW, "S1 did not clear again");
        pull(W_M); t0 = 0;
        while (locked[W_M] && t0 < 200) begin
            check(s1 == RED, "S1 off during timed release");
            wait_clk(1); t0 = t0 + 1;
        end
        check(t0 >= RELEASE_TIME && t0 <= RELEASE_TIME + 2, "wrong approach locking time");
        finish_scenario("4. Cancel: at once if approach clear, timed if occupied");

        // 5 ---------------------------------------------------------------
        fresh;
        press(W_M); settle;
        tc_fail[MT] = 1; wait_clk(3);
        check(s1 == RED, "S1 stayed off with a failed track circuit");
        tc_fail[MT] = 0; settle;
        check(s1 == RED && locked[W_M], "S1 cleared by itself after the fault");
        finish_scenario("5. Track circuit fails under a clear signal");

        // 6 ---------------------------------------------------------------
        fresh;
        w_jam = 1; press(W_L); wait_clk(POINT_TIMEOUT + 10);
        check(w_fault && !w_mr && s1 == RED, "jammed points not handled");
        w_jam = 0; pull(W_L); wait_clk(2); press(W_L); settle;
        check(!w_fault && s1 == YELLOW && s1_loop, "no recovery after jam cleared");
        w_det_fail = 1; wait_clk(3);
        check(s1 == RED, "S1 stayed off with point detection lost");
        finish_scenario("6. Points jam, recover, then lose detection");

        // 7 ---------------------------------------------------------------
        fresh;
        press(W_M); settle;
        tc_fail[WT] = 1; wait_clk(6); tc_fail[WT] = 0; settle;
        check(s1 == RED && locked[W_M], "a flickering track circuit released the route");
        finish_scenario("7. Flickering track circuit does not release the route");

        // 8 ---------------------------------------------------------------
        fresh;
        occ[WT] = 1; wait_clk(3);
        press(W_L); wait_clk(5);
        check(!w_mr && !w_mn && w_pos == 0 && locked == 0, "points moved under a train");
        finish_scenario("8. Points will not move under a train");

        // 9 ---------------------------------------------------------------
        fresh;
        press(W_M); settle;
        check(s1 == YELLOW, "S1 not yellow before the exit is set");
        press(M_E); settle;
        check(s1 == GREEN && s3 == GREEN, "no green for a run-through");
        occ[AT] = 1; wait_clk(8);
        occ[WT] = 1; wait_clk(8); occ[AT] = 0; wait_clk(8);
        check(s1 == RED && s3 == GREEN, "wrong aspects behind the running train");
        occ[MT] = 1; wait_clk(8); occ[WT] = 0; wait_clk(8);
        check(locked == (8'd1 << M_E), "arrival route not released behind the train");
        occ[ET] = 1; wait_clk(8); occ[MT] = 0; wait_clk(8);
        occ[BT] = 1; wait_clk(8); occ[ET] = 0; wait_clk(8);
        check(locked == 0, "departure route not released");
        finish_scenario("9. Train runs through on green without stopping");

        // 10 --------------------------------------------------------------
        fresh;
        press(W_M); settle; press(M_E); settle;
        occ[AT] = 1; wait_clk(4);              // driver has now seen S1 green
        pull(M_E); wait_clk(1);
        check(s3 == RED && s1 == YELLOW, "S1 did not drop to yellow");
        check(locked[M_E], "exit route released in front of a running train");
        wait_clk(RELEASE_TIME + 3);
        check(!locked[M_E] && s1 == YELLOW, "exit route never released");
        finish_scenario("10. Exit cancelled in front of a running train");

        // 11 --------------------------------------------------------------
        fresh;
        press(L_E); settle;                    // leaves E points reversed
        pull(L_E); wait_clk(2);
        check(e_pos == POINT_TRAVEL && locked == 0, "setup failed");
        press(W_M);
        while (e_pos != 0 && s1 == RED) wait_clk(1);
        check(s1 == RED, "S1 cleared before the overlap points were right");
        settle;
        check(s1 == YELLOW && e_pos == 0, "overlap points not set");
        press(W_L); wait_clk(2);
        check(!e_mr && !w_mr, "locked points were called");
        finish_scenario("11. Points in the overlap are set and locked too");

        // 12 --------------------------------------------------------------
        for (n = 0; n < 4; n = n + 1) begin     // each arrival route in turn
            fresh;
            a = n < 2 ? AT : BT;  z = n < 2 ? WT : ET;  b = n[0] ? LT : MT;
            occ[a] = 1; press(n); settle;
            occ[z] = 1; wait_clk(8); occ[a] = 0; wait_clk(8); occ[b] = 1; wait_clk(8);
            occ[z] = 0; t0 = 0;
            while (locked[n]) wait_clk(1);
            check(locked == 0, "arrival route not released");
            // Ask over and over for the departure that would move the overlap
            // points: line b's neighbour, out of the far end.
            while (!locked[n ^ 5] && t0 < 200) begin
                check(!w_mn && !w_mr && !e_mn && !e_mr, "overlap points moved behind an arrival");
                press(n ^ 5); t0 = t0 + 1;
            end
            check(t0 >= RELEASE_TIME && t0 <= RELEASE_TIME + 2, "wrong overlap holding time");
            settle; check(off == (6'b000100 << (n ^ 5) - 4), "departure did not clear after the overlap");

            // The arrived train itself may go on at once.
            fresh;
            occ[a] = 1; press(n); settle;
            run_train(a, z, b); press(n + 4); wait_clk(2);
            check(off == (6'b000100 << n), "onward departure held up by its own overlap");
            // Once it has gone, nothing is held any more.
            z = n < 2 ? ET : WT;  a = n < 2 ? BT : AT;
            run_train(b, z, a); occ = 0; wait_clk(4);
            press(n ^ 1); wait_clk(1);
            check(locked == (8'd1 << (n ^ 1)), "overlap still held after the train had left");
        end
        finish_scenario("12. Overlap stays held until the arrived train has stopped");

        // 13 --------------------------------------------------------------
        for (n = 0; n < 2 * POINT_TRAVEL + 8; n = n + 1) begin
            fresh;
            press(n[0] ? W_M : W_L); settle; pull(n[0] ? W_M : W_L); wait_clk(4);
            press(n[0] ? W_L : W_M); wait_clk(n / 2);          // throw begins
            pull(n[0] ? W_L : W_M); press(n[0] ? W_M : W_L);   // and is reversed
            wait_clk(2 * POINT_TRAVEL + 20);
            check(s1 == YELLOW && s1_loop == !n[0] && w_pos == (n[0] ? 0 : POINT_TRAVEL) && e_pos == w_pos,
                  "points left part way after a reversed throw");
        end
        fresh; press(W_M); settle;
        check(!w_fault, "fault shown on good points");
        w_det_fail = 1; wait_clk(4);
        check(w_fault && !e_fault && s1 == RED, "lost detection raised no fault");
        finish_scenario("13. Throw reversed at any moment; lost detection is a fault");

        // Random phase -----------------------------------------------------
        fresh;
        for (n = 0; n < 200000; n = n + 1) begin
            req    = ($random(seed) & 7) == 0 ? (8'd1 << ($random(seed) & 7)) : 8'd0;
            cancel = ($random(seed) & 31) == 0 ? (8'd1 << ($random(seed) & 7)) : 8'd0;
            if (($random(seed) & 31) == 0) begin
                k = $unsigned($random(seed)) % 6;  occ[k] = ($random(seed) & 3) == 0;
            end
            if (($random(seed) & 255) == 0) begin
                k = $unsigned($random(seed)) % 6;  tc_fail[k] = ($random(seed) & 7) == 0;
            end
            if (($random(seed) & 511) == 0) w_jam = ($random(seed) & 7) == 0;
            if (($random(seed) & 511) == 0) e_jam = ($random(seed) & 7) == 0;
            if (($random(seed) & 255) == 0) w_det_fail = ($random(seed) & 7) == 0;
            if (($random(seed) & 255) == 0) e_det_fail = ($random(seed) & 7) == 0;
            wait_clk(1);
            if (off & ~off_d) clears = clears + 1;
            off_d = off;
        end
        check(seen_off == 6'b111111, "random phase never cleared some signal");
        check(clears > 100, "random phase cleared too few signals");
        $display("Random phase, seed %0d", seed0);
        $display("  200000 cycles, signals cleared %0d times, parallel %0d cycles, run-through %0d cycles", clears, parallel, through);
        check(through > 0 && parallel > 0, "random phase never reached a paired move");

        $display("%0d checks, %0d errors", checks, errors);
        $display("%0s", errors == 0 ? "ALL TESTS PASSED" : "TESTS FAILED");
        $finish;
    end
endmodule
