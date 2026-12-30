// Route interlocking for a two-line crossing station on a single-track railway.
//
//                          S5 <|          |> S3
//               ,--------------- MT (main) ---------------.
//   WEST  S1 |>/                                           \<| S2  EAST
//   == AT ===< WT                                        ET >=== BT ==
//              \                                           /
//               '--------------- LT (loop) ---------------'
//                          S6 <|          |> S4
//
//   Track circuits : AT WT MT LT ET BT   (1 = clear, 0 = occupied or failed)
//   Points         : W in zone WT, E in zone ET   (Normal = main, Reverse = loop)
//
//   Route  Signal  Movement        Points          Must be clear
//     0    S1      West -> Main    W = N, E = N    WT MT + overlap ET
//     1    S1      West -> Loop    W = R, E = R    WT LT + overlap ET
//     2    S2      East -> Main    E = N, W = N    ET MT + overlap WT
//     3    S2      East -> Loop    E = R, W = R    ET LT + overlap WT
//     4    S3      Main -> East    E = N           ET BT
//     5    S4      Loop -> East    E = R           ET BT
//     6    S5      Main -> West    W = N           WT AT
//     7    S6      Loop -> West    W = R           WT AT
//
//   A reception route also sets the points in its overlap, so a train that
//   overruns the next signal is not sent through points lying against it.
//   The overlap stays held for RELEASE_TIME after the train has arrived, in
//   case it is still moving, or until it has left the line.
module interlocking_top #(
    parameter POINT_TIMEOUT = 64,    // in ticks
    parameter RELEASE_TIME  = 120    // in ticks
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       tick,          // one-cycle pulse, time base for the timers

    // Signaller's panel (synchronous one-cycle pulses)
    input  wire [7:0] route_req,
    input  wire [7:0] route_cancel,

    // Trackside inputs (asynchronous)
    input  wire [5:0] track_clear,   // {BT, ET, LT, MT, WT, AT}
    input  wire       w_det_n, w_det_r,
    input  wire       e_det_n, e_det_r,

    // Trackside outputs
    output wire       w_motor_n, w_motor_r,
    output wire       e_motor_n, e_motor_r,
    output wire [1:0] s1, s2, s3, s4, s5, s6,   // aspects, coded below
    output wire       s1_loop, s2_loop,         // route indicators, lit for loop

    // Panel indications
    output wire [7:0]  route_locked,
    output reg  [7:0]  route_rejected,          // one-cycle pulse
    output wire        w_fault, e_fault,
    output wire [23:0] route_state              // three bits per route
);
    // RED is all zeros so that a reset or dead output reads as danger.
    localparam [1:0] RED = 2'b00, YELLOW = 2'b01, GREEN = 2'b10;

    localparam AT = 0, WT = 1, MT = 2, LT = 3, ET = 4, BT = 5;

    // ---------------------------------------------------------------- inputs
    wire [5:0] tc;
    wire       w_raw_n, w_raw_r, e_raw_n, e_raw_r;

    sync_2ff #(.WIDTH(10)) u_sync (
        .clk(clk), .rst_n(rst_n),
        .d({track_clear, w_det_n, w_det_r, e_det_n, e_det_r}),
        .q({tc,          w_raw_n, w_raw_r, e_raw_n, e_raw_r})
    );

    // --------------------------------------------------------- control table
    // Tracks that must be clear before and while the signal is off.
    function [5:0] need_clear(input integer r);
        case (r)                       //  BT ET LT MT WT AT
            0, 2:    need_clear = 6'b0_1_0_1_1_0;
            1, 3:    need_clear = 6'b0_1_1_0_1_0;
            4, 5:    need_clear = 6'b1_1_0_0_0_0;
            6, 7:    need_clear = 6'b0_0_0_0_1_1;
            default: need_clear = 6'b1_1_1_1_1_1;
        endcase
    endfunction

    // Routes that may not be locked together with route r (1 = conflict).
    // Everything conflicts except:
    //   - an arrival and the onward departure from the same line, which
    //     together make a run-through:              0+4  1+5  2+6  3+7
    //   - departures from different lines in opposite directions:  4+7  5+6
    function [7:0] conflicts(input integer r);
        case (r)
            0:       conflicts = 8'b1110_1111;
            1:       conflicts = 8'b1101_1111;
            2:       conflicts = 8'b1011_1111;
            3:       conflicts = 8'b0111_1111;
            4:       conflicts = 8'b0111_1110;
            5:       conflicts = 8'b1011_1101;
            6:       conflicts = 8'b1101_1011;
            7:       conflicts = 8'b1110_0111;
            default: conflicts = 8'b1111_1111;
        endcase
    endfunction

    // Held overlaps that block route r. An arrival's overlap blocks every other
    // use of the points beyond its line. Only the onward departure from the same
    // line may use them, as it needs them where they already lie.
    function [7:0] overlap_conflicts(input integer r);
        case (r)
            4:       overlap_conflicts = 8'b0000_0010;
            5:       overlap_conflicts = 8'b0000_0001;
            6:       overlap_conflicts = 8'b0000_1000;
            7:       overlap_conflicts = 8'b0000_0100;
            default: overlap_conflicts = 8'b0000_1111;
        endcase
    endfunction

    // --------------------------------------------------------- route locking
    wire [7:0] first = route_req & (~route_req + 8'd1);  // one request per cycle
    wire [7:0] grant, path_clear, points_ok, proceed;
    wire [7:0] overlap;                // arrived, overlap still held

    always @(posedge clk or negedge rst_n)
        if (!rst_n) route_rejected <= 8'd0;
        else        route_rejected <= route_req & ~grant;

    wire w_n, w_r, e_n, e_r;           // proven point positions
    assign points_ok = {w_r, w_n, e_r, e_n,
                        e_r & w_r, e_n & w_n, w_r & e_r, w_n & e_n};

    wire [7:0] entry = {tc[WT], tc[WT], tc[ET], tc[ET],
                        tc[ET], tc[ET], tc[WT], tc[WT]};
    wire [7:0] dest  = {tc[AT], tc[AT], tc[BT], tc[BT],
                        tc[LT], tc[MT], tc[LT], tc[MT]};

    // A train relies on a departure signal while it stands on the line, and
    // also while it is still running in towards it on an arrival route.
    wire west_free = tc[AT] & tc[WT];
    wire east_free = tc[BT] & tc[ET];
    wire [7:0] approach;
    assign approach[1:0] = {2{tc[AT]}};
    assign approach[3:2] = {2{tc[BT]}};
    assign approach[4]   = tc[MT] & (west_free | ~route_locked[0]);
    assign approach[5]   = tc[LT] & (west_free | ~route_locked[1]);
    assign approach[6]   = tc[MT] & (east_free | ~route_locked[2]);
    assign approach[7]   = tc[LT] & (east_free | ~route_locked[3]);

    genvar i;
    generate
        for (i = 0; i < 8; i = i + 1) begin : g_route
            localparam [5:0] NEED = need_clear(i);
            localparam [7:0] CONF = conflicts(i);
            localparam [7:0] OVER = overlap_conflicts(i);

            assign path_clear[i] = &(tc | ~NEED);
            assign grant[i]      = first[i] & path_clear[i]
                                 & ~|(CONF & route_locked)
                                 & ~|(OVER & overlap);

            route_ctrl #(
                .RELEASE_TIME(RELEASE_TIME), .HAS_OVERLAP(i < 4)
            ) u_route (
                .clk(clk), .rst_n(rst_n), .tick(tick),
                .grant(grant[i]), .cancel(route_cancel[i]),
                .approach_clear(approach[i]), .entry_clear(entry[i]),
                .dest_clear(dest[i]), .path_clear(path_clear[i]),
                .points_ok(points_ok[i]),
                .locked(route_locked[i]), .proceed(proceed[i]),
                .overlap(overlap[i]),
                .state(route_state[3*i +: 3])
            );
        end
    endgenerate

    // ---------------------------------------------------------------- points
    // Points already held by a locked route or an overlap are never called again.
    // The second half of a run-through needs them in the same position anyway.
    wire w_free = ~|(route_locked & 8'b1100_1111) & ~|overlap[3:2];
    wire e_free = ~|(route_locked & 8'b0011_1111) & ~|overlap[1:0];

    point_ctrl #(.TIMEOUT(POINT_TIMEOUT)) u_points_w (
        .clk(clk), .rst_n(rst_n), .tick(tick),
        .call_n(w_free & (grant[0] | grant[2] | grant[6])),
        .call_r(w_free & (grant[1] | grant[3] | grant[7])),
        .zone_clear(tc[WT]), .raw_n(w_raw_n), .raw_r(w_raw_r),
        .motor_n(w_motor_n), .motor_r(w_motor_r),
        .det_n(w_n), .det_r(w_r), .fault(w_fault)
    );

    point_ctrl #(.TIMEOUT(POINT_TIMEOUT)) u_points_e (
        .clk(clk), .rst_n(rst_n), .tick(tick),
        .call_n(e_free & (grant[0] | grant[2] | grant[4])),
        .call_r(e_free & (grant[1] | grant[3] | grant[5])),
        .zone_clear(tc[ET]), .raw_n(e_raw_n), .raw_r(e_raw_r),
        .motor_n(e_motor_n), .motor_r(e_motor_r),
        .det_n(e_n), .det_r(e_r), .fault(e_fault)
    );

    // --------------------------------------------------------------- signals
    // Arrival signals: GREEN  = run through, the next signal is off too
    //                  YELLOW = enter and stop at the next signal
    // The loop has a speed limit, so a train entering it never gets GREEN.
    assign s1      = (proceed[0] & proceed[4]) ? GREEN  :
                     (proceed[0] | proceed[1]) ? YELLOW : RED;
    assign s2      = (proceed[2] & proceed[6]) ? GREEN  :
                     (proceed[2] | proceed[3]) ? YELLOW : RED;
    assign s1_loop = proceed[1];
    assign s2_loop = proceed[3];
    assign s3      = proceed[4] ? GREEN : RED;
    assign s4      = proceed[5] ? GREEN : RED;
    assign s5      = proceed[6] ? GREEN : RED;
    assign s6      = proceed[7] ? GREEN : RED;

`ifdef FORMAL
    `include "safety_props.vh"
`endif
endmodule
