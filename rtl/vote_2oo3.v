// Two-out-of-three voter with channel exclusion.
//
// Three channels compute the same vector. While all three are healthy, any two
// that agree win, and the odd one out is excluded for good. With two left, they
// must agree exactly. When no agreeing pair is left the voter shuts down, and
// `ok` stays low until reset.
//
// `y` is valid only while `ok` is high; the user must force its outputs to the
// safe state when `ok` is low.
module vote_2oo3 #(
    parameter WIDTH = 60
) (
    input  wire             clk,
    input  wire             rst_n,
    input  wire [WIDTH-1:0] a, b, c,
    output reg  [WIDTH-1:0] y,
    output wire             ok,
    output reg  [2:0]       healthy      // {c, b, a}, 1 = still trusted
);
    reg down;

    // A pair counts only if both channels are still trusted.
    wire ab = (a == b) & healthy[0] & healthy[1];
    wire ac = (a == c) & healthy[0] & healthy[2];
    wire bc = (b == c) & healthy[1] & healthy[2];

    assign ok = (ab | ac | bc) & ~down;

    always @(*)
        if (ab | ac) y = a;
        else         y = b;

    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            healthy <= 3'b111;
            down    <= 1'b0;
        end else if (!ok)
            down    <= 1'b1;
        else
            healthy <= {ac | bc, ab | bc, ab | ac};

`ifdef FORMAL
    `include "vote_props.vh"
`endif
endmodule
