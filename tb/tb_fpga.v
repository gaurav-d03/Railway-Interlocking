// Works the FPGA demo the way a person would: switches, bouncing buttons, and
// reading the display back digit by digit. Times are shortened.
`timescale 1ns/1ps
module tb_fpga;
    localparam DIV = 4, TRAVEL = 60, TIMEOUT = 150, RELEASE = 200, DEB = 5;
    reg clk = 0;
    always #5 clk = ~clk;
    reg  [15:0] sw = 0;
    reg         btnC = 0, btnU = 0, btnD = 0;
    wire [15:0] led;
    wire [6:0]  seg;
    wire        dp;
    wire [3:0]  an;

    fpga_top #(.TICK_DIV(DIV), .POINT_TRAVEL(TRAVEL), .POINT_TIMEOUT(TIMEOUT),
               .RELEASE_TIME(RELEASE), .DEBOUNCE(DEB)) dut (
        .clk(clk), .sw(sw), .btnC(btnC), .btnU(btnU), .btnD(btnD),
        .led(led), .seg(seg), .dp(dp), .an(an));

    // Letter I and digit 1 look the same on seven segments, so FAIL reads FA1L.
    // Rebuild the four characters from the scanned display.
    reg [31:0] shown = "    ";
    reg [3:0]  dots = 0;
    function [7:0] char(input [6:0] s);
        case (~s)
            7'h00: char = " "; 7'h40: char = "-"; 7'h6E: char = "y"; 7'h3D: char = "G";
            7'h38: char = "L"; 7'h71: char = "F"; 7'h77: char = "A"; 7'h06: char = "1";
            7'h5B: char = "2"; 7'h4F: char = "3"; 7'h66: char = "4"; 7'h6D: char = "5";
            7'h7D: char = "6"; default: char = "?";
        endcase
    endfunction
    always @(negedge clk) case (an)
        4'b1110: begin shown[7:0]   = char(seg); dots[0] = ~dp; end
        4'b1101: begin shown[15:8]  = char(seg); dots[1] = ~dp; end
        4'b1011: begin shown[23:16] = char(seg); dots[2] = ~dp; end
        4'b0111: begin shown[31:24] = char(seg); dots[3] = ~dp; end
    endcase

    integer errors = 0;
    task ms(input integer n); begin repeat (n * DIV) @(posedge clk); #1; end endtask
    task look(input [31:0] text, input [8*40-1:0] what);
        begin
            $display("  %-40s display \"%s\"  %0s", what, shown, shown === text ? "ok" : "FAILED");
            if (shown !== text) errors = errors + 1;
        end
    endtask
    task want(input cond, input [8*40-1:0] what);
        if (cond !== 1'b1) begin errors = errors + 1; $display("  FAIL: %0s", what); end
    endtask
    // Each press bounces for a while, as a real button does.
    task press(input cancel, input [2:0] route);
        integer i;
        begin
            sw[15:13] = route; ms(2);
            for (i = 0; i < 6; i = i + 1) begin
                if (cancel) btnD = ~btnD; else btnC = ~btnC;
                repeat (3) @(posedge clk);
            end
            if (cancel) btnD = 1; else btnC = 1;
            ms(DEB + 5);
            btnC = 0; btnD = 0; ms(DEB + 5);
        end
    endtask

    initial begin
        ms(20);
        look("----", "Power on, all signals red");
        press(0, 1); want(led[9], "route 1 LED"); want(shown == "----", "cleared while points moving");
        ms(TRAVEL + 20);
        look("1L  ", "Route 1 set, west to loop");
        want(led[6] && led[7], "points LEDs");
        press(1, 1); ms(10);
        look("----", "Route 1 cancelled");
        want(led[15:8] == 0, "route LEDs after cancel");
        press(0, 0); ms(TRAVEL + 20);
        look("1y  ", "Route 0 set, west to main");
        press(0, 4); ms(10);
        look("1G3G", "Route 4 added, run-through on green");
        sw[0] = 1; ms(10); sw[1] = 1; ms(10); sw[0] = 0; ms(10);
        look("3G  ", "Train passes S1");
        sw[2] = 1; ms(10); sw[1] = 0; ms(10); sw[4] = 1; ms(10); sw[2] = 0; ms(10);
        sw[5] = 1; ms(10); sw[4] = 0; ms(10); sw[5] = 0; ms(10);
        look("----", "Train has left, everything released");
        want(led[15:8] == 0, "route LEDs after the train");
        press(0, 7); ms(TRAVEL + 20); press(0, 4); ms(TRAVEL + 20);
        look("3G6G", "Two trains may leave in parallel");
        sw[11] = 1; ms(10);
        look("3G6G", "Channel B broken, no effect");
        want(dots == 4'b0010, "channel B dot");
        sw[10] = 1; ms(10);
        look("FA1L", "Channel A broken too, shutdown");
        want(led[15:8] == 0, "route LEDs after shutdown");
        sw[11:10] = 0; ms(10);
        look("FA1L", "Repairing is not enough");
        btnU = 1; ms(5); btnU = 0; ms(20);
        look("----", "Reset recovers");
        sw[6] = 1; press(0, 0); ms(TIMEOUT + 20);
        look("----", "W points jammed, signal stays red");
        want(dots[3], "points fault dot");
        $display("%0s", errors == 0 ? "ALL TESTS PASSED" : "TESTS FAILED");
        $finish;
    end
endmodule
