// ============================================================================
// mon_tx.v - diagnostic output: sends a copy of each byte (wr pulse) as an
//            8N1 serial stream, for a logic analyzer's UART decoder.
//            Runs at 230400 baud by default, faster than any byte rate on
//            the instrument bus, with a 512-byte buffer for bursts. If the
//            buffer were ever full, bytes would be dropped from the copy
//            only, never from the real data path.
// ============================================================================
module mon_tx #(
    parameter integer CLK_HZ = 48_000_000,
    parameter integer BAUD   = 230_400
) (
    input  wire       clk,
    input  wire       rst,
    input  wire       wr,
    input  wire [7:0] data,
    output wire       tx
);
    wire       empty, full;
    wire [9:0] count;
    wire [7:0] rdata;
    reg        rd = 1'b0;
    fifo #(.AW(9)) u_fifo (
        .clk(clk), .rst(rst), .wr(wr), .wdata(data), .rd(rd),
        .rdata(rdata), .empty(empty), .full(full), .count(count));

    reg        start = 1'b0;
    reg  [7:0] byte_r;
    wire       busy;
    uart_tx #(.CLK_HZ(CLK_HZ), .BAUD(BAUD)) u_tx (
        .clk(clk), .rst(rst), .start(start), .data(byte_r), .tx(tx), .busy(busy));

    localparam S_IDLE = 2'd0, S_RD = 2'd1, S_GO = 2'd2, S_WAIT = 2'd3;
    reg [1:0] st = S_IDLE;
    always @(posedge clk) begin
        rd    <= 1'b0;
        start <= 1'b0;
        if (rst) st <= S_IDLE;
        else case (st)
            S_IDLE: if (!busy && !empty) begin rd <= 1'b1; st <= S_RD; end
            S_RD:   st <= S_GO;                          // FIFO read latency
            S_GO:   begin byte_r <= rdata; start <= 1'b1; st <= S_WAIT; end
            S_WAIT: if (busy) st <= S_IDLE;              // UART took the byte
        endcase
    end
endmodule
