// Tests the voting wrapper against a single healthy interlocking.
//
// Phase 1  no faults: the two must match on every clock. Then a throw of the
//          points is reversed at every moment: they must still arrive, and S1
//          must never be off with the points out of place.
// Phase 2  one channel breaks, in one of two ways: its outputs are corrupted,
//          or a bit of its internal state flips. The outputs must not change.
// Phase 3  a second channel breaks: outputs must be correct or all safe, and
//          the system must shut down and stay down.
`timescale 1ns/1ps
module tb_2oo3;
    localparam PT = 20, RT = 15, TRAVEL = 6;
    reg clk = 0, rst_n = 0;
    always #5 clk = ~clk;

    reg  [7:0] req = 0, cancel = 0;
    reg  [5:0] occ = 0;
    reg  [2:0] brk = 0;
    wire [35:0] y, g;
    wire [2:0]  healthy;
    wire        down;

    // Points follow the voted outputs.
    integer wp = 0, ep = 0;
    wire wn = y[35], wr = y[34], en = y[33], er = y[32];
    always @(posedge clk) begin
        if (wr && wp < TRAVEL) wp <= wp + 1; else if (wn && wp > 0) wp <= wp - 1;
        if (er && ep < TRAVEL) ep <= ep + 1; else if (en && ep > 0) ep <= ep - 1;
    end

    interlocking_2oo3 #(.POINT_TIMEOUT(PT), .RELEASE_TIME(RT)) dut (
        .clk(clk), .rst_n(rst_n), .tick(1'b1), .route_req(req), .route_cancel(cancel),
        .track_clear(~occ), .w_det_n(wp == 0), .w_det_r(wp == TRAVEL),
        .e_det_n(ep == 0), .e_det_r(ep == TRAVEL), .break_channel(brk),
        .w_motor_n(y[35]), .w_motor_r(y[34]), .e_motor_n(y[33]), .e_motor_r(y[32]),
        .s1(y[31:30]), .s2(y[29:28]), .s3(y[27:26]), .s4(y[25:24]), .s5(y[23:22]), .s6(y[21:20]),
        .s1_loop(y[19]), .s2_loop(y[18]), .w_fault(y[17]), .e_fault(y[16]),
        .route_locked(y[15:8]), .route_rejected(y[7:0]),
        .healthy(healthy), .shutdown(down)
    );

    // Reference: one core on the same voted inputs, output delayed two clocks.
    interlocking_top #(.POINT_TIMEOUT(PT), .RELEASE_TIME(RT)) ref_core (
        .clk(clk), .rst_n(rst_n), .tick(1'b1), .route_req(req), .route_cancel(cancel),
        .track_clear(dut.in[9:4]), .w_det_n(dut.in[3]), .w_det_r(dut.in[2]),
        .e_det_n(dut.in[1]), .e_det_r(dut.in[0]),
        .w_motor_n(g[35]), .w_motor_r(g[34]), .e_motor_n(g[33]), .e_motor_r(g[32]),
        .s1(g[31:30]), .s2(g[29:28]), .s3(g[27:26]), .s4(g[25:24]), .s5(g[23:22]), .s6(g[21:20]),
        .s1_loop(g[19]), .s2_loop(g[18]), .w_fault(g[17]), .e_fault(g[16]),
        .route_locked(g[15:8]), .route_rejected(g[7:0]), .route_state()
    );
    reg [35:0] g0 = 0, g1 = 0;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin g0 <= 0; g1 <= 0; end
        else        begin g0 <= g; g1 <= g0; end

    integer errors = 0, checks = 0, seed, n, run, busy = 0;
    integer excluded = 0, downs = 0;
    reg may_stop = 0;
    always @(negedge clk) if (rst_n) begin
        checks = checks + 1;
        if (y[31:20] != 0) busy = busy + 1;
        if (!(y === g1 || (may_stop && y === 36'd0 && down))) begin
            errors = errors + 1;
            if (errors < 6) $display("  FAIL @%0t: out %h, reference %h, healthy %b", $time, y, g1, healthy);
        end
    end

    task drive(input integer cycles);
        repeat (cycles) begin
            req    = ($random(seed) & 7)  == 0 ? 8'd1 << ($random(seed) & 7) : 8'd0;
            cancel = ($random(seed) & 31) == 0 ? 8'd1 << ($random(seed) & 7) : 8'd0;
            if (($random(seed) & 31) == 0) occ[$unsigned($random(seed)) % 6] = ($random(seed) & 3) == 0;
            @(posedge clk); #1;
        end
    endtask

    task flip(input integer ch);          // a particle strike on a route's state
        case (ch)
            0: dut.g_ch[0].u_core.g_route[2].u_route.state = dut.g_ch[0].u_core.g_route[2].u_route.state ^ 3'b001;
            1: dut.g_ch[1].u_core.g_route[0].u_route.state = dut.g_ch[1].u_core.g_route[0].u_route.state ^ 3'b010;
            2: dut.g_ch[2].u_core.g_route[7].u_route.state = dut.g_ch[2].u_core.g_route[7].u_route.state ^ 3'b100;
        endcase
    endtask

    // A signal may not be off while the points are part way.
    reg reversing = 0;
    integer strays = 0;
    always @(negedge clk) if (reversing && y[31:30] != 0 && (wp % TRAVEL != 0 || ep != wp)) strays = strays + 1;

    integer c1, c2;
    initial begin
        if (!$value$plusargs("seed=%d", seed)) seed = 1;
        repeat (3) @(posedge clk); #1 rst_n = 1;
        drive(20000);
        if (healthy != 3'b111) begin errors = errors + 1; $display("  FAIL: healthy channel excluded"); end
        $display("  Phase 1: no faults, output matches a single core    %0s", errors == 0 ? "ok" : "FAILED");

        req = 0; cancel = 0; occ = 0; repeat (100) @(posedge clk);
        c1 = errors;
        for (run = 0; run < 20; run = run + 1) begin
            rst_n = 0; repeat (3) @(posedge clk); #1 rst_n = 1; repeat (30) @(posedge clk); #1;
            req = 1; @(posedge clk); #1 req = 0; repeat (30) @(posedge clk); #1;
            cancel = 1; @(posedge clk); #1 cancel = 0; repeat (8) @(posedge clk); #1;
            reversing = 1;
            req = 2; @(posedge clk); #1 req = 0; repeat (run) @(posedge clk); #1;
            cancel = 2; @(posedge clk); #1 cancel = 0;
            req = 1; @(posedge clk); #1 req = 0; repeat (60) @(posedge clk); #1;
            reversing = 0;
            if (y[31:30] != 1 || y[19] || wp != 0 || ep != 0 || y[17:16] != 0) begin
                errors = errors + 1; $display("  FAIL: throw reversed after %0d clocks, points at %0d", run, wp);
            end
        end
        if (strays != 0) begin errors = errors + 1; $display("  FAIL: S1 off for %0d clocks with points part way", strays); end
        $display("           points reversed at any moment still arrive    %0s", errors == c1 ? "ok" : "FAILED");

        for (run = 0; run < 300; run = run + 1) begin
            may_stop = 0; brk = 0; rst_n = 0; repeat (3) @(posedge clk); #1 rst_n = 1;
            c1 = $unsigned($random(seed)) % 3;
            c2 = (c1 + 1 + ($random(seed) & 1)) % 3;
            drive(100 + ($random(seed) & 63));
            if (run & 1) flip(c1); else brk[c1] = 1;     // first fault
            drive(150);
            if (healthy == (3'b111 & ~(3'b001 << c1)) && !down) excluded = excluded + 1;
            else begin errors = errors + 1; $display("  FAIL: run %0d channel %0d, healthy %b", run, c1, healthy); end
            may_stop = 1;
            brk[c2] = 1;                                 // second fault
            drive(20);
            brk = 0;                                     // repairing must not restart it
            drive(20);
            if (down && y == 0) downs = downs + 1;
            else begin errors = errors + 1; $display("  FAIL: run %0d not shut down", run); end
        end
        $display("  Phase 2: %0d of 300 single faults masked, channel excluded", excluded);
        $display("  Phase 3: %0d of 300 double faults ended in safe shutdown", downs);
        if (busy < 1000) begin errors = errors + 1; $display("  FAIL: signals hardly ever cleared"); end
        $display("%0d checks, %0d errors", checks, errors);
        $display("%0s", errors == 0 ? "ALL TESTS PASSED" : "TESTS FAILED");
        $finish;
    end
endmodule
