// Controller for one set of points (a turnout and its motor).
//
// call_n / call_r are one-cycle calls made when a route is locked. The motor
// runs until the points are detected in the called position, or until TIMEOUT
// ticks pass, which raises `fault` and cuts the motor. `tick` is a one-cycle
// pulse at a fixed rate, so times are real times whatever the clock speed.
//
// Track locking: a movement can only START while the point zone is clear.
// Once started, the throw is completed even if the zone becomes occupied,
// because half-thrown points are more dangerous than either end position.
//
// Reversing a throw: detection reaches this module a few clocks late, so just
// after a throw has begun it can still show the position being left. A call
// made during a throw therefore always runs the motor, and ignores detection
// for SETTLE clocks, which must be longer than that delay.
//
// Once called, points are always moving, detected in place, or in fault.
module point_ctrl #(
    parameter TIMEOUT = 64,   // in ticks
    parameter SETTLE  = 16    // in clocks
) (
    input  wire clk,
    input  wire rst_n,
    input  wire tick,
    input  wire call_n,      // call points to Normal  (main line)
    input  wire call_r,      // call points to Reverse (loop line)
    input  wire zone_clear,  // point zone track circuit, 1 = clear
    input  wire raw_n,       // detection contact: lying Normal
    input  wire raw_r,       // detection contact: lying Reverse
    output wire motor_n,
    output wire motor_r,
    output wire det_n,       // proven Normal and motor off
    output wire det_r,       // proven Reverse and motor off
    output reg  fault
);
    localparam TW = $clog2(TIMEOUT + 1);
    localparam SW = $clog2(SETTLE + 1);

    reg          driving;
    reg          target_r;
    reg          called;     // target_r is valid: called since reset
    reg [TW-1:0] timer;
    reg [SW-1:0] settle;     // clocks left before detection is believed

    // Both contacts made at once is a wiring fault, so it proves nothing.
    wire lie_n = raw_n & ~raw_r;
    wire lie_r = raw_r & ~raw_n;

    wire start_n  = call_n & ~call_r & zone_clear & (~lie_n | driving);
    wire start_r  = call_r & ~call_n & zone_clear & (~lie_r | driving);
    wire in_place = target_r ? lie_r : lie_n;

    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            driving  <= 1'b0;
            target_r <= 1'b0;
            called   <= 1'b0;
            timer    <= {TW{1'b0}};
            settle   <= {SW{1'b0}};
            fault    <= 1'b0;
        end else if (call_n | call_r) begin
            driving  <= start_n | start_r;
            target_r <= call_r;
            called   <= 1'b1;
            timer    <= {TW{1'b0}};
            settle   <= driving ? SETTLE : {SW{1'b0}};
            fault    <= 1'b0;
        end else if (driving) begin
            if (settle != 0)
                settle <= settle - 1'b1;
            if (in_place & (settle == 0))
                driving <= 1'b0;
            else if (tick & (timer == TIMEOUT - 1)) begin
                driving <= 1'b0;
                fault   <= 1'b1;
            end else if (tick)
                timer <= timer + 1'b1;
        end else if (called & ~in_place)
            fault <= 1'b1;            // out of position with the motor off

    assign motor_n = driving & ~target_r;
    assign motor_r = driving &  target_r;
    assign det_n   = lie_n & ~driving;
    assign det_r   = lie_r & ~driving;

`ifdef FORMAL
    `include "point_props.vh"
`endif
endmodule
