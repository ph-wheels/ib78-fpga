// ============================================================================
// inst_side.v - the IB78's half of the handshake with the instrument,
//               as seen through the 8243 ports (all bits confirmed from
//               logic analyzer captures):
//
//   P4 / P5  data byte, low / high nibble (both directions)
//   P6.0     our STROBE   : byte for the instrument on P4/P5 (active low)
//   P6.2     our READY    : we accept a line from the instrument (low)
//   P6.3     our ACK      : we took the instrument's byte (low)
//   P6.1     not connected, reads 0
//   P7.0     instrument READY : it accepts a line from us (low)
//   P7.1     instrument ACK   : it took our byte (low)
//   P7.2     instrument STROBE: byte for us in P4/P5 (low)
//
// To the instrument (one byte):
//   wait P7.0 low (start of line) and P7.1 high -> byte out, STROBE low
//   wait P7.1 low -> STROBE high -> wait P7.1 high -> next byte
// From the instrument (one byte):
//   wait P7.2 low -> take {P5,P4}, ACK low (and READY high)
//   wait P7.2 high -> ACK high
// ============================================================================
module inst_side #(
    parameter integer CLK_HZ   = 48_000_000,
    parameter integer GAP_US   = 20,     // pause before each of our handshake edges
    parameter integer TMO_MS   = 100,    // give up waiting for an ACK
    parameter integer LINE_MS  = 500     // give up waiting for the rest of a line
) (
    input  wire       clk,
    input  wire       rst,
    // 8243 port latches written by the instrument
    input  wire [3:0] p4_lat, p5_lat, p7_lat,
    // values the instrument reads
    output wire [3:0] p4_in, p5_in, p6_in, p7_in,
    // lines from the PC (line FIFO, read side)
    input  wire       lf_avail,
    output reg        lf_rd,
    input  wire [7:0] lf_rdata,
    // bytes to the PC (TX FIFO, write request)
    output reg        tx_req,
    output reg  [7:0] tx_data,
    input  wire       tx_ack,
    input  wire       tx_room,          // room for a whole line
    input  wire       listen,           // allowed to accept instrument output
    output reg        line_done,        // pulse: a full line came from the instrument
    output reg        act_out,          // pulse per byte sent to the instrument
    output reg        act_in,           // pulse per byte from the instrument
    output wire       ready_n_o,
    output wire [7:0] mon_out_byte,     // byte just sent   (valid with act_out)
    output wire [7:0] mon_in_byte       // byte just taken  (valid with act_in)
);
    localparam integer GAP  = CLK_HZ / 1_000_000 * GAP_US;
    localparam integer TMO  = CLK_HZ / 1000 * TMO_MS;
    localparam integer LTMO = CLK_HZ / 1000 * LINE_MS;
    localparam [7:0] C_LF = 8'h0A;

    wire i_ready_n = p7_lat[0];
    wire i_ack_n   = p7_lat[1];
    wire i_stb_n   = p7_lat[2];

    reg       stb_n = 1'b1, rdy_n = 1'b1, ack_n = 1'b1;
    reg [7:0] out_byte = 8'hFF;

    assign p4_in = out_byte[3:0];
    assign p5_in = out_byte[7:4];
    assign p6_in = {ack_n, rdy_n, 1'b0, stb_n};
    assign p7_in = p7_lat;
    assign ready_n_o = rdy_n;
    assign mon_out_byte = cur;
    assign mon_in_byte  = inb;

    // ------------------------------------------------ to the instrument
    localparam O_IDLE = 3'd0, O_LOAD = 3'd1, O_GET = 3'd2, O_WRDY = 3'd3,
               O_WACK = 3'd4, O_WREL = 3'd5;
    reg [2:0]  ost = O_IDLE;
    reg [7:0]  cur;
    reg        in_line = 1'b0;
    reg [24:0] ot;

    always @(posedge clk) begin
        lf_rd   <= 1'b0;
        act_out <= 1'b0;
        if (rst) begin
            ost <= O_IDLE; stb_n <= 1'b1; out_byte <= 8'hFF; in_line <= 1'b0;
        end else begin
            if (ot != {25{1'b1}}) ot <= ot + 1'b1;
            case (ost)
                O_IDLE: begin
                    stb_n <= 1'b1;
                    if (lf_avail) begin lf_rd <= 1'b1; ost <= O_LOAD; end
                end
                O_LOAD: ost <= O_GET;                  // FIFO read latency
                O_GET: begin
                    cur <= lf_rdata;
                    if (!in_line) out_byte <= 8'h00;   // "line pending", as the IB78 did
                    ot  <= 0;
                    ost <= O_WRDY;
                end
                O_WRDY: begin                           // instrument ready?
                    if ((in_line || !i_ready_n) && i_ack_n) begin
                        if (ot >= GAP) begin
                            out_byte <= cur;
                            stb_n    <= 1'b0;
                            ot       <= 0;
                            ost      <= O_WACK;
                        end
                    end else
                        ot <= 0;
                    if (in_line && ot >= LTMO)          // instrument stopped mid-line
                        in_line <= 1'b0;
                end
                O_WACK: begin                           // wait for its ACK
                    if (!i_ack_n) begin
                        if (ot >= GAP) begin
                            stb_n <= 1'b1;
                            ot    <= 0;
                            ost   <= O_WREL;
                        end
                    end else if (ot >= TMO) begin       // no ACK: retry the byte
                        stb_n   <= 1'b1;
                        in_line <= 1'b0;
                        ot      <= 0;
                        ost     <= O_WRDY;
                    end
                end
                O_WREL: begin                           // wait for ACK release
                    if (i_ack_n) begin
                        act_out <= 1'b1;
                        ot      <= 0;
                        if (cur == C_LF) begin
                            in_line  <= 1'b0;
                            out_byte <= 8'hFF;
                            ost      <= O_IDLE;
                        end else begin
                            in_line <= 1'b1;
                            if (lf_avail) begin lf_rd <= 1'b1; ost <= O_LOAD; end
                            else ost <= O_IDLE;         // (lines are committed whole)
                        end
                    end else if (ot >= TMO) begin
                        in_line <= 1'b0;
                        ot      <= 0;
                        ost     <= O_WRDY;              // resend this byte
                    end
                end
                default: ost <= O_IDLE;
            endcase
        end
    end

    // ---------------------------------------------- from the instrument
    localparam I_IDLE = 3'd0, I_CAP = 3'd1, I_PUSH = 3'd2, I_WREL = 3'd3, I_LINE = 3'd4;
    reg [2:0]  ist = I_IDLE;
    reg [7:0]  inb;
    reg [24:0] it;

    always @(posedge clk) begin
        line_done <= 1'b0;
        act_in    <= 1'b0;
        if (rst) begin
            ist <= I_IDLE; ack_n <= 1'b1; rdy_n <= 1'b1; tx_req <= 1'b0;
        end else begin
            if (it != {25{1'b1}}) it <= it + 1'b1;
            case (ist)
                I_IDLE: begin
                    ack_n <= 1'b1;
                    rdy_n <= ~(listen & tx_room);
                    if (!i_stb_n) ist <= I_CAP;
                end
                I_CAP: begin
                    inb     <= {p5_lat, p4_lat};
                    tx_data <= {p5_lat, p4_lat};
                    tx_req  <= 1'b1;
                    ist     <= I_PUSH;
                end
                I_PUSH: if (tx_ack) begin               // waits while the TX FIFO is full
                    tx_req <= 1'b0;
                    ack_n  <= 1'b0;
                    rdy_n  <= 1'b1;
                    act_in <= 1'b1;
                    it     <= 0;
                    ist    <= I_WREL;
                end
                I_WREL: if (i_stb_n) begin               // instrument released STROBE
                    ack_n <= 1'b1;
                    it    <= 0;
                    if (inb == C_LF) begin
                        line_done <= 1'b1;
                        ist       <= I_IDLE;
                    end else
                        ist <= I_LINE;
                end else if (it >= LTMO) begin
                    ack_n <= 1'b1;
                    ist   <= I_IDLE;
                end
                I_LINE: begin                            // rest of the line
                    rdy_n <= 1'b1;
                    if (!i_stb_n)      ist <= I_CAP;
                    else if (it >= LTMO) ist <= I_IDLE;
                end
                default: ist <= I_IDLE;
            endcase
        end
    end
endmodule
