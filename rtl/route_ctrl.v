// Life cycle of one route, from locking to release.
//
//   IDLE --grant--> SETTING --points proven--> CLEARED --train enters--> OCCUPIED
//                                                 |                         |
//                        fault: HELD <------------+       train has left the
//                        cancel: TIMED or IDLE            point zone: OVERLAP
//                                                         or IDLE
//
// `locked` is high in every state except IDLE and OVERLAP. While it is high no
// conflicting route can be granted, so the points under this route cannot be
// called.
//
// A route with an overlap ends in OVERLAP. The route behind the train is free,
// but the train may still be rolling up to the next signal, so the track beyond
// it stays protected for RELEASE_TIME, or until the train has left the line.
module route_ctrl #(
    parameter RELEASE_TIME = 120,
    parameter HAS_OVERLAP  = 0
) (
    input  wire clk,
    input  wire rst_n,
    input  wire tick,            // timer pulse; RELEASE_TIME counts these
    input  wire grant,           // all locking conditions met: take the route
    input  wire cancel,          // signaller cancels the route
    input  wire approach_clear,  // no train close enough to be relying on the signal
    input  wire entry_clear,     // point zone just past the signal
    input  wire dest_clear,      // track the route leads to
    input  wire path_clear,      // every track the route needs, incl. overlap
    input  wire points_ok,       // points proven in this route's position
    output wire locked,
    output wire proceed,         // 1 = signal may show proceed
    output wire overlap,         // 1 = only the overlap is still held
    output reg  [2:0] state
);
    localparam IDLE     = 3'd0,
               SETTING  = 3'd1,
               CLEARED  = 3'd2,
               OCCUPIED = 3'd3,
               HELD     = 3'd4,
               TIMED    = 3'd5,
               OVERLAP  = 3'd6;

    localparam TW = $clog2(RELEASE_TIME + 1);

    reg [TW-1:0] timer;
    reg          bridged;   // train seen on entry and destination together

    // Combinational on purpose: losing any condition returns the signal to
    // danger in the same cycle, without waiting for the state to change.
    assign proceed = (state == CLEARED) & path_clear & points_ok & ~cancel;
    assign locked  = (state != IDLE) & (state != OVERLAP);
    assign overlap = (state == OVERLAP);

    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            state   <= IDLE;
            timer   <= {TW{1'b0}};
            bridged <= 1'b0;
        end else begin
            case (state)
                IDLE:
                    if (grant) state <= SETTING;

                // The signal has not cleared yet, so no driver has been given
                // authority and cancelling can release at once.
                SETTING:
                    if (cancel)                      state <= IDLE;
                    else if (points_ok & path_clear) state <= CLEARED;

                CLEARED:
                    if (!entry_clear) begin
                        state   <= OCCUPIED;
                        bridged <= 1'b0;
                    end else if (cancel) begin
                        // Approach locking: a driver who may have seen the
                        // proceed aspect needs time to stop.
                        state <= approach_clear ? IDLE : TIMED;
                        timer <= {TW{1'b0}};
                    end else if (!path_clear | !points_ok)
                        state <= HELD;

                // Sequential release: entry occupied, then entry and
                // destination together, then destination alone. One failing
                // track circuit cannot imitate that sequence.
                OCCUPIED:
                    if (!entry_clear & !dest_clear)
                        bridged <= 1'b1;
                    else if (bridged & entry_clear & !dest_clear) begin
                        state <= HAS_OVERLAP ? OVERLAP : IDLE;
                        timer <= {TW{1'b0}};
                    end else if (cancel & entry_clear) begin
                        state <= TIMED;
                        timer <= {TW{1'b0}};
                    end

                // A condition was lost while the signal was clear. Stay at
                // danger and stay locked until the signaller cancels.
                HELD:
                    if (!entry_clear) begin
                        state   <= OCCUPIED;
                        bridged <= 1'b0;
                    end else if (cancel) begin
                        state <= approach_clear ? IDLE : TIMED;
                        timer <= {TW{1'b0}};
                    end

                TIMED:
                    if (!entry_clear) begin
                        state   <= OCCUPIED;
                        bridged <= 1'b0;
                    end else if (tick & (timer == RELEASE_TIME - 1))
                        state <= IDLE;
                    else if (tick)
                        timer <= timer + 1'b1;

                OVERLAP:
                    if (dest_clear | (tick & (timer == RELEASE_TIME - 1)))
                        state <= IDLE;
                    else if (tick)
                        timer <= timer + 1'b1;

                default: state <= HELD;   // illegal encoding: fail to danger
            endcase
        end

`ifdef FORMAL
    `include "route_props.vh"
`endif
endmodule
