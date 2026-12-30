// Three interlockings in parallel behind a 2-out-of-3 voter.
//
//   trackside --> 3 synchronisers --> majority --> 3 cores --> 3 registers
//                                         trackside <-- register <-- voter <--'
//
// Each core gets the majority of the three synchronised inputs, so the cores
// see identical inputs on every cycle even if one synchroniser settles late.
// The voter compares every output and the state of every route, so a hidden
// disagreement is found before it can reach a signal.
//
// Outputs are registered, which makes them glitch-free. If fewer than two
// channels agree, all signals go to red and all motors stop, until reset.
//
// The keep attributes matter. The channels are identical, so without them a
// synthesis tool would merge all three into one and the redundancy would go.
module interlocking_2oo3 #(
    parameter POINT_TIMEOUT = 64,
    parameter RELEASE_TIME  = 120
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       tick,
    input  wire [7:0] route_req,
    input  wire [7:0] route_cancel,
    input  wire [5:0] track_clear,
    input  wire       w_det_n, w_det_r,
    input  wire       e_det_n, e_det_r,

    // Test only: 1 corrupts everything that channel says. Tie to 0 in use.
    input  wire [2:0] break_channel,

    output wire       w_motor_n, w_motor_r,
    output wire       e_motor_n, e_motor_r,
    output wire [1:0] s1, s2, s3, s4, s5, s6,
    output wire       s1_loop, s2_loop,
    output wire [7:0] route_locked,
    output wire [7:0] route_rejected,
    output wire       w_fault, e_fault,
    output reg  [2:0] healthy,           // {C, B, A}
    output reg        shutdown
);
    // ------------------------------------------------- inputs, voted bitwise
    wire [9:0] raw = {track_clear, w_det_n, w_det_r, e_det_n, e_det_r};
    wire [9:0] in_a, in_b, in_c;
    (* keep_hierarchy = "yes", DONT_TOUCH = "yes" *)
    sync_2ff #(.WIDTH(10)) u_sync_a (.clk(clk), .rst_n(rst_n), .d(raw), .q(in_a));
    (* keep_hierarchy = "yes", DONT_TOUCH = "yes" *)
    sync_2ff #(.WIDTH(10)) u_sync_b (.clk(clk), .rst_n(rst_n), .d(raw), .q(in_b));
    (* keep_hierarchy = "yes", DONT_TOUCH = "yes" *)
    sync_2ff #(.WIDTH(10)) u_sync_c (.clk(clk), .rst_n(rst_n), .d(raw), .q(in_c));
    wire [9:0] in = (in_a & in_b) | (in_a & in_c) | (in_b & in_c);

    // ----------------------------------------------------------------- cores
    localparam OW = 36;                  // trackside and panel outputs
    localparam W  = OW + 24;             // plus the state of every route
    reg  [W-1:0] v [0:2];                // registered, to split the longest path

    genvar k;
    generate
        for (k = 0; k < 3; k = k + 1) begin : g_ch
            wire       wn, wr, en, er, l1, l2, wf, ef;
            wire [1:0] a1, a2, a3, a4, a5, a6;
            wire [7:0]  lock, rej;
            wire [23:0] st;
            (* keep_hierarchy = "yes", DONT_TOUCH = "yes" *)
            interlocking_top #(
                .POINT_TIMEOUT(POINT_TIMEOUT), .RELEASE_TIME(RELEASE_TIME)
            ) u_core (
                .clk(clk), .rst_n(rst_n), .tick(tick),
                .route_req(route_req), .route_cancel(route_cancel),
                .track_clear(in[9:4]), .w_det_n(in[3]), .w_det_r(in[2]),
                .e_det_n(in[1]), .e_det_r(in[0]),
                .w_motor_n(wn), .w_motor_r(wr), .e_motor_n(en), .e_motor_r(er),
                .s1(a1), .s2(a2), .s3(a3), .s4(a4), .s5(a5), .s6(a6),
                .s1_loop(l1), .s2_loop(l2),
                .route_locked(lock), .route_rejected(rej),
                .w_fault(wf), .e_fault(ef), .route_state(st)
            );
            always @(posedge clk or negedge rst_n)
                if (!rst_n) v[k] <= {W{1'b0}};
                else        v[k] <= {st, wn, wr, en, er, a1, a2, a3, a4, a5, a6,
                                     l1, l2, wf, ef, lock, rej}
                                    ^ {W{break_channel[k]}};
        end
    endgenerate

    // ---------------------------------------------------------------- voting
    wire [W-1:0] y;
    wire         ok;
    wire [2:0]   trust;
    vote_2oo3 #(.WIDTH(W)) u_vote (
        .clk(clk), .rst_n(rst_n), .a(v[0]), .b(v[1]), .c(v[2]),
        .y(y), .ok(ok), .healthy(trust)
    );

    // All zeros is the safe state: every signal red, every motor off.
    reg [OW-1:0] out;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            out      <= {OW{1'b0}};
            healthy  <= 3'b111;
            shutdown <= 1'b0;
        end else begin
            out      <= ok ? y[OW-1:0] : {OW{1'b0}};
            healthy  <= trust;
            shutdown <= ~ok;
        end

    assign {w_motor_n, w_motor_r, e_motor_n, e_motor_r, s1, s2, s3, s4, s5, s6,
            s1_loop, s2_loop, w_fault, e_fault, route_locked, route_rejected} = out;
endmodule
