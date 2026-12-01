// ============================================================================
// uart.v - 8N1 UART receiver and transmitter
// ============================================================================
module uart_rx #(
    parameter integer CLK_HZ = 48_000_000,
    parameter integer BAUD   = 115_200
) (
    input  wire       clk,
    input  wire       rst,
    input  wire       rx,
    output reg        valid,
    output reg  [7:0] data
);
    localparam integer DIV = (CLK_HZ + BAUD / 2) / BAUD;

    reg [1:0]  s = 2'b11;
    reg [15:0] cnt;
    reg [3:0]  bitn;
    reg        busy;
    reg [7:0]  sh;
    wire r = s[1];

    initial begin busy = 1'b0; valid = 1'b0; end

    always @(posedge clk) begin
        s     <= {s[0], rx};
        valid <= 1'b0;
        if (rst) begin
            busy <= 1'b0;
        end else if (!busy) begin
            if (!r) begin                     // start bit edge
                busy <= 1'b1;
                cnt  <= DIV / 2;
                bitn <= 4'd0;
            end
        end else if (cnt != 0) begin
            cnt <= cnt - 1'b1;
        end else begin
            cnt <= DIV - 1;
            if (bitn == 0) begin              // middle of start bit
                if (r) busy <= 1'b0;          // glitch
                else   bitn <= 4'd1;
            end else if (bitn <= 8) begin     // data bits, LSB first
                sh   <= {r, sh[7:1]};
                bitn <= bitn + 1'b1;
            end else begin                    // stop bit
                busy <= 1'b0;
                if (r) begin
                    valid <= 1'b1;
                    data  <= sh;
                end
            end
        end
    end
endmodule

module uart_tx #(
    parameter integer CLK_HZ = 48_000_000,
    parameter integer BAUD   = 115_200
) (
    input  wire       clk,
    input  wire       rst,
    input  wire       start,
    input  wire [7:0] data,
    output reg        tx,
    output wire       busy
);
    localparam integer DIV = (CLK_HZ + BAUD / 2) / BAUD;

    reg [9:0]  sh;
    reg [3:0]  n;
    reg [15:0] cnt;
    assign busy = (n != 0);

    initial begin tx = 1'b1; n = 4'd0; end

    always @(posedge clk) begin
        if (rst) begin
            tx <= 1'b1;
            n  <= 4'd0;
        end else if (n == 0) begin
            if (start) begin
                sh  <= {1'b1, data, 1'b0};
                n   <= 4'd11;
                cnt <= 16'd0;
            end
        end else if (cnt != 0) begin
            cnt <= cnt - 1'b1;
        end else if (n == 1) begin
            n <= 4'd0;                        // stop bit time elapsed
        end else begin
            tx  <= sh[0];
            sh  <= {1'b1, sh[9:1]};
            n   <= n - 1'b1;
            cnt <= DIV - 1;
        end
    end
endmodule
