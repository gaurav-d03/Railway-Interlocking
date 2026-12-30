// Two-flop synchroniser for trackside contacts, which are asynchronous to clk.
// Resets to 0, which this design always reads as the unsafe value
// (track occupied, points not detected), so power-up is fail-safe.
module sync_2ff #(
    parameter WIDTH = 1
) (
    input  wire             clk,
    input  wire             rst_n,
    input  wire [WIDTH-1:0] d,
    output reg  [WIDTH-1:0] q
);
    reg [WIDTH-1:0] meta;

    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            meta <= {WIDTH{1'b0}};
            q    <= {WIDTH{1'b0}};
        end else begin
            meta <= d;
            q    <= meta;
        end
endmodule
