// Demo of the 2-out-of-3 interlocking on a Digilent Basys 3 board.
//
//   Switches 0-5    a train on AT WT MT LT ET BT (left to right on the map)
//            6, 7   jam the W points, jam the E points
//            10-12  break channel A, B, C
//            13-15  route number, 0 to 7
//   Buttons  centre set the chosen route      down  cancel it
//            up     reset
//   LEDs     0-5    track occupied
//            6, 7   W, E points: off = normal, on = reverse, blinking = moving
//            8-15   route 0-7 locked
//   Display  signals that are off, as number and aspect, two at most:
//            "1y" yellow   "1L" yellow, into the loop   "1G" green
//            "----" all red     "FAIL" voter has shut down
//   Dots     right to left: channel A, B, C excluded; points fault
//
// There is no railway on the bench, so the points are simulated here. All
// times are in milliseconds and scaled down from real ones.
module fpga_top #(
    parameter TICK_DIV      = 100_000,   // 100 MHz / 100,000 = 1 kHz
    parameter POINT_TRAVEL  = 3_000,     // 3 s to throw the points
    parameter POINT_TIMEOUT = 8_000,     // 8 s before a points fault
    parameter RELEASE_TIME  = 15_000,    // 15 s approach locking
    parameter DEBOUNCE      = 20
) (
    input  wire        clk,
    input  wire [15:0] sw,
    input  wire        btnC, btnU, btnD,
    output wire [15:0] led,
    output reg  [6:0]  seg,              // active low, seg[0] = segment a
    output reg         dp,               // active low
    output reg  [3:0]  an                // active low, an[3] = leftmost
);
    // ------------------------------------------------------- reset and tick
    reg [3:0] por = 4'd0;                // power-on reset, counts up once
    reg [1:0] up  = 2'b11;
    reg       rst_n = 1'b0;
    always @(posedge clk) begin
        up    <= {up[0], btnU};
        por   <= por + {3'd0, ~&por};
        rst_n <= &por & ~up[1];
    end

    reg [$clog2(TICK_DIV)-1:0] div;
    reg                        tick;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            div  <= 0;
            tick <= 1'b0;
        end else begin
            tick <= (div == TICK_DIV - 1);
            div  <= (div == TICK_DIV - 1) ? 0 : div + 1'b1;
        end

    // ---------------------------------------------------------------- panel
    wire set, cancel;
    button #(.STABLE(DEBOUNCE)) u_set    (.clk(clk), .rst_n(rst_n), .tick(tick), .raw(btnC), .pressed(set));
    button #(.STABLE(DEBOUNCE)) u_cancel (.clk(clk), .rst_n(rst_n), .tick(tick), .raw(btnD), .pressed(cancel));

    wire [7:0] sel;                      // jam, break and route switches
    sync_2ff #(.WIDTH(8)) u_sel (.clk(clk), .rst_n(rst_n),
                                 .d({sw[15:10], sw[7:6]}), .q(sel));
    reg  [7:0] req, can;                 // registered, for timing
    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            req <= 8'd0;
            can <= 8'd0;
        end else begin
            req <= {7'd0, set}    << sel[7:5];
            can <= {7'd0, cancel} << sel[7:5];
        end

    // --------------------------------------------------------- interlocking
    wire       wmn, wmr, emn, emr, wn, wr, en, er, wf, ef, l1, l2, down;
    wire [1:0] s1, s2, s3, s4, s5, s6;
    wire [7:0] locked;
    wire [2:0] healthy;

    interlocking_2oo3 #(
        .POINT_TIMEOUT(POINT_TIMEOUT), .RELEASE_TIME(RELEASE_TIME)
    ) u_ixl (
        .clk(clk), .rst_n(rst_n), .tick(tick),
        .route_req(req), .route_cancel(can),
        .track_clear(~sw[5:0]),
        .w_det_n(wn), .w_det_r(wr), .e_det_n(en), .e_det_r(er),
        .break_channel(sel[4:2]),
        .w_motor_n(wmn), .w_motor_r(wmr), .e_motor_n(emn), .e_motor_r(emr),
        .s1(s1), .s2(s2), .s3(s3), .s4(s4), .s5(s5), .s6(s6),
        .s1_loop(l1), .s2_loop(l2),
        .route_locked(locked), .route_rejected(),
        .w_fault(wf), .e_fault(ef), .healthy(healthy), .shutdown(down)
    );

    demo_points #(.TRAVEL(POINT_TRAVEL)) u_w (.clk(clk), .tick(tick), .jam(sel[0]),
        .motor_n(wmn), .motor_r(wmr), .det_n(wn), .det_r(wr));
    demo_points #(.TRAVEL(POINT_TRAVEL)) u_e (.clk(clk), .tick(tick), .jam(sel[1]),
        .motor_n(emn), .motor_r(emr), .det_n(en), .det_r(er));

    // ----------------------------------------------------------------- LEDs
    reg [7:0] ms;                        // free-running, for blink and scan
    always @(posedge clk or negedge rst_n)
        if (!rst_n)    ms <= 8'd0;
        else if (tick) ms <= ms + 1'b1;

    assign led = {locked,
                  er | (~en & ms[7]), wr | (~wn & ms[7]),
                  sw[5:0]};

    // -------------------------------------------------------------- display
    localparam [6:0] BLANK = 7'h00, DASH = 7'h40, Y = 7'h6E, G = 7'h3D, L = 7'h38,
                     F = 7'h71, A = 7'h77, I = 7'h06;

    function [6:0] number(input [2:0] n);
        case (n)
            3'd1: number = 7'h06;  3'd2: number = 7'h5B;  3'd3: number = 7'h4F;
            3'd4: number = 7'h66;  3'd5: number = 7'h6D;  3'd6: number = 7'h7D;
            default: number = BLANK;
        endcase
    endfunction
    function [6:0] letter(input [1:0] aspect, input loop);
        letter = aspect[1] ? G : loop ? L : aspect[0] ? Y : BLANK;
    endfunction

    // An arrival signal goes in the left pair of digits, departures fill up.
    reg [2:0] n_l, n_r;                  // signal numbers, 0 = none
    reg [6:0] a_l, a_r;
    always @(*) begin
        n_l = 3'd0; a_l = BLANK; n_r = 3'd0; a_r = BLANK;
        if      (s1 != 0) begin n_l = 3'd1; a_l = letter(s1, l1); end
        else if (s2 != 0) begin n_l = 3'd2; a_l = letter(s2, l2); end
        else if (s3 != 0) begin n_l = 3'd3; a_l = G; end
        else if (s4 != 0) begin n_l = 3'd4; a_l = G; end
        if      (s6 != 0) begin n_r = 3'd6; a_r = G; end
        else if (s5 != 0) begin n_r = 3'd5; a_r = G; end
        else if (s4 != 0 && n_l != 3'd4) begin n_r = 3'd4; a_r = G; end
        else if (s3 != 0 && n_l != 3'd3) begin n_r = 3'd3; a_r = G; end
    end

    reg  [27:0] text;                    // four digits, leftmost first
    wire [3:0]  dots = {wf | ef, ~healthy};
    always @(*)
        if (down)                      text = {F, A, I, L};
        else if (n_l == 0 && n_r == 0) text = {4{DASH}};
        else                           text = {number(n_l), a_l, number(n_r), a_r};

    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            seg <= 7'h7F; dp <= 1'b1; an <= 4'hF;
        end else begin
            an  <= ~(4'd1 << ms[1:0]);
            seg <= ~text[7*ms[1:0] +: 7];
            dp  <= ~dots[ms[1:0]];
        end
endmodule

// Synchronises and debounces a push button. One-cycle pulse per press.
module button #(
    parameter STABLE = 20                // ticks the level must hold
) (
    input  wire clk, rst_n, tick, raw,
    output reg  pressed
);
    wire in;
    sync_2ff u_sync (.clk(clk), .rst_n(rst_n), .d(raw), .q(in));

    reg level;
    reg [$clog2(STABLE + 1)-1:0] count;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            level <= 1'b0; count <= 0; pressed <= 1'b0;
        end else begin
            pressed <= 1'b0;
            if (in == level)
                count <= 0;
            else if (tick) begin
                if (count == STABLE - 1) begin
                    level   <= in;
                    pressed <= in;
                    count   <= 0;
                end else
                    count <= count + 1'b1;
            end
        end
endmodule

// Stand-in for a point machine: takes TRAVEL ticks to move end to end.
module demo_points #(
    parameter TRAVEL = 3000
) (
    input  wire clk, tick, jam, motor_n, motor_r,
    output wire det_n, det_r
);
    reg [$clog2(TRAVEL + 1)-1:0] pos = 0;    // 0 = normal, TRAVEL = reverse
    always @(posedge clk)
        if (tick & ~jam) begin
            if (motor_r & (pos != TRAVEL)) pos <= pos + 1'b1;
            if (motor_n & (pos != 0))      pos <= pos - 1'b1;
        end
    assign det_n = (pos == 0);
    assign det_r = (pos == TRAVEL);
endmodule
