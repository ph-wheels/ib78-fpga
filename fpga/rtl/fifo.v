// ============================================================================
// fifo.v - synchronous FIFOs (block-RAM friendly, registered read data:
//          rdata is valid the clock after rd)
//
// fifo       plain FIFO
// line_fifo  FIFO whose writes stay invisible to the reader until
//            "commit"; "unwr" removes the last uncommitted byte
//            (used for backspace while a line is being typed)
// ============================================================================
module fifo #(
    parameter integer AW = 9,
    parameter integer DW = 8
) (
    input  wire          clk,
    input  wire          rst,
    input  wire          wr,
    input  wire [DW-1:0] wdata,
    input  wire          rd,
    output reg  [DW-1:0] rdata,
    output wire          empty,
    output wire          full,
    output wire [AW:0]   count
);
    reg [DW-1:0] mem [0:(1<<AW)-1];
    reg [AW:0] wp = 0, rp = 0;
    assign count = wp - rp;
    assign empty = (wp == rp);
    assign full  = (count == (1 << AW));

    always @(posedge clk) begin
        if (wr && !full)  mem[wp[AW-1:0]] <= wdata;
        if (rd && !empty) rdata <= mem[rp[AW-1:0]];
    end
    always @(posedge clk) begin
        if (rst) begin
            wp <= 0; rp <= 0;
        end else begin
            if (wr && !full)  wp <= wp + 1'b1;
            if (rd && !empty) rp <= rp + 1'b1;
        end
    end
endmodule

module line_fifo #(
    parameter integer AW = 9
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        wr,
    input  wire [7:0]  wdata,
    input  wire        unwr,
    input  wire        commit,
    input  wire        rd,
    output reg  [7:0]  rdata,
    output wire        avail,       // committed data waiting
    output wire        full,
    output wire [AW:0] count        // includes uncommitted bytes
);
    reg [7:0] mem [0:(1<<AW)-1];
    reg [AW:0] wp = 0, cp = 0, rp = 0;
    assign count = wp - rp;
    assign avail = (cp != rp);
    assign full  = (count == (1 << AW));

    always @(posedge clk) begin
        if (wr && !full) mem[wp[AW-1:0]] <= wdata;
        if (rd && avail) rdata <= mem[rp[AW-1:0]];
    end
    always @(posedge clk) begin
        if (rst) begin
            wp <= 0; cp <= 0; rp <= 0;
        end else begin
            if (wr && !full)          wp <= wp + 1'b1;
            else if (unwr && wp != cp) wp <= wp - 1'b1;
            if (commit)               cp <= wp;
            if (rd && avail)          rp <= rp + 1'b1;
        end
    end
endmodule
