// ============================================================================
// ib78_core.v - IB78 replacement: USB serial <-> instrument (8243 bus)
//
//   PC --UART--> host_rx --> line FIFO --> inst_side --> 8243 ports --> instrument
//   PC <--UART-- TX mux <-- TX FIFO <-- inst_side <-- 8243 ports <-- instrument
//
// Flow control towards the PC, both at once:
//   XON/XOFF characters  (enable XON/XOFF in the terminal program)
//   CTS# pin             (enable RTS/CTS in the terminal program)
// The PC's own XOFF pauses our output; optionally its RTS# does too.
// ============================================================================
module ib78_core #(
    parameter integer CLK_HZ        = 48_000_000,
    parameter integer BAUD          = 115_200,
    parameter         ECHO          = 0,     // echo typed characters back
    parameter         ALWAYS_LISTEN = 0,     // 0: take instrument output only as
                                             //    replies to lines sent, or after DC2
    parameter         USE_RTS       = 0,     // honour the PC's RTS# pin
    parameter integer AW            = 9,     // FIFO size 2^AW bytes (512)
    parameter integer XOFF_AT       = 256,   // bytes waiting -> send XOFF
    parameter integer XON_AT        = 64,    // bytes waiting -> send XON
    parameter integer GAP_US        = 20,
    parameter integer MON_BAUD      = 230_400  // diagnostic outputs D8/D9
) (
    input  wire       clk,
    input  wire       rst,
    // USB serial
    input  wire       uart_rx_pin,
    output wire       uart_tx_pin,
    output wire       cts_n,
    input  wire       rts_n,
    // instrument bus
    input  wire       prog_pin,
    input  wire       cs_n_pin,
    input  wire [3:0] p2_pin,
    output wire [3:0] p2_out,
    output wire       p2_oe,
    // status
    output wire       st_out,      // byte sent to instrument (pulse)
    output wire       st_in,       // byte received from instrument (pulse)
    output wire       st_hold,     // PC is being held off
    output wire       st_listen,   // ready for instrument output
    // diagnostic serial copies of the instrument traffic
    output wire       mon_to_inst,
    output wire       mon_from_inst
);
    // ------------------------------------------------ UART
    wire       rx_valid;
    wire [7:0] rx_data;
    uart_rx #(.CLK_HZ(CLK_HZ), .BAUD(BAUD)) u_rx (
        .clk(clk), .rst(rst), .rx(uart_rx_pin), .valid(rx_valid), .data(rx_data));

    reg        tx_start;
    reg  [7:0] tx_byte;
    wire       tx_busy;
    uart_tx #(.CLK_HZ(CLK_HZ), .BAUD(BAUD)) u_tx (
        .clk(clk), .rst(rst), .start(tx_start), .data(tx_byte),
        .tx(uart_tx_pin), .busy(tx_busy));

    // ------------------------------------------------ PC -> lines
    wire lf_wr, lf_unwr, lf_commit, lf_full, lf_avail, lf_rd;
    wire [7:0] lf_wdata, lf_rdata;
    wire [AW:0] lf_count;
    wire echo_wr;
    wire [7:0] echo_data;
    wire nd_set, dc2_set, dc2_clr, pc_xoff, pc_xon, char_in;

    host_rx #(.ECHO(ECHO)) u_hrx (
        .clk(clk), .rst(rst), .rx_valid(rx_valid), .rx_data(rx_data),
        .lf_wr(lf_wr), .lf_wdata(lf_wdata), .lf_unwr(lf_unwr), .lf_commit(lf_commit),
        .lf_full(lf_full), .echo_wr(echo_wr), .echo_data(echo_data),
        .new_data_set(nd_set), .dc2_set(dc2_set), .dc2_clr(dc2_clr),
        .pc_xoff(pc_xoff), .pc_xon(pc_xon), .char_in(char_in));

    line_fifo #(.AW(AW)) u_lf (
        .clk(clk), .rst(rst), .wr(lf_wr), .wdata(lf_wdata), .unwr(lf_unwr),
        .commit(lf_commit), .rd(lf_rd), .rdata(lf_rdata), .avail(lf_avail),
        .full(lf_full), .count(lf_count));

    // ------------------------------------------------ instrument -> PC FIFO
    wire       inst_req;
    wire [7:0] inst_data;
    wire       txf_full, txf_empty;
    wire [AW:0] txf_count;
    wire [7:0] txf_rdata;
    reg        txf_rd;
    wire       inst_ack = inst_req & ~echo_wr & ~txf_full;
    wire       txf_wr   = echo_wr | inst_ack;
    wire [7:0] txf_wdata = echo_wr ? echo_data : inst_data;

    fifo #(.AW(AW)) u_txf (
        .clk(clk), .rst(rst), .wr(txf_wr), .wdata(txf_wdata), .rd(txf_rd),
        .rdata(txf_rdata), .empty(txf_empty), .full(txf_full), .count(txf_count));

    wire tx_room = (txf_count <= (1 << AW) - 160);

    // ------------------------------------------------ flags
    // The IB78 let instrument output through only after the PC had sent
    // something (or after DC2). Here every line sent to the instrument
    // allows one reply line back, so a burst of commands gets all replies.
    reg [7:0] credits = 8'd0;
    reg dc2 = 1'b0, pc_paused = 1'b0;
    wire line_done;
    always @(posedge clk) begin
        if (rst) begin
            credits <= 8'd0; dc2 <= 1'b0; pc_paused <= 1'b0;
        end else begin
            if (lf_commit && !line_done && credits != 8'hFF) credits <= credits + 1'b1;
            else if (line_done && !lf_commit && credits != 0) credits <= credits - 1'b1;
            if (dc2_set) dc2 <= 1'b1;     else if (dc2_clr) dc2 <= 1'b0;
            if (pc_xoff) pc_paused <= 1'b1; else if (pc_xon) pc_paused <= 1'b0;
        end
    end
    wire listen = ALWAYS_LISTEN ? 1'b1 : (dc2 | (credits != 0));

    // ------------------------------------------------ 8243 + handshakes
    wire [3:0] p4_lat, p5_lat, p6_lat, p7_lat, p4_in, p5_in, p6_in, p7_in;
    wire wr_stb, rd_stb;
    wire [1:0] last_port;
    i8243_slave u_8243 (
        .clk(clk), .rst(rst), .prog_pin(prog_pin), .cs_n_pin(cs_n_pin),
        .p2_pin(p2_pin), .p2_out(p2_out), .p2_oe(p2_oe),
        .p4_in(p4_in), .p5_in(p5_in), .p6_in(p6_in), .p7_in(p7_in),
        .p4_lat(p4_lat), .p5_lat(p5_lat), .p6_lat(p6_lat), .p7_lat(p7_lat),
        .wr_stb(wr_stb), .rd_stb(rd_stb), .last_port(last_port));

    wire ready_n;
    wire [7:0] mon_out_byte, mon_in_byte;
    inst_side #(.CLK_HZ(CLK_HZ), .GAP_US(GAP_US)) u_inst (
        .clk(clk), .rst(rst),
        .p4_lat(p4_lat), .p5_lat(p5_lat), .p7_lat(p7_lat),
        .p4_in(p4_in), .p5_in(p5_in), .p6_in(p6_in), .p7_in(p7_in),
        .lf_avail(lf_avail), .lf_rd(lf_rd), .lf_rdata(lf_rdata),
        .tx_req(inst_req), .tx_data(inst_data), .tx_ack(inst_ack),
        .tx_room(tx_room), .listen(listen), .line_done(line_done),
        .act_out(st_out), .act_in(st_in), .ready_n_o(ready_n),
        .mon_out_byte(mon_out_byte), .mon_in_byte(mon_in_byte));

    mon_tx #(.CLK_HZ(CLK_HZ), .BAUD(MON_BAUD)) u_mon_out (
        .clk(clk), .rst(rst), .wr(st_out), .data(mon_out_byte), .tx(mon_to_inst));
    mon_tx #(.CLK_HZ(CLK_HZ), .BAUD(MON_BAUD)) u_mon_in (
        .clk(clk), .rst(rst), .wr(st_in), .data(mon_in_byte), .tx(mon_from_inst));

    // ------------------------------------------------ flow control to the PC
    localparam T_IDLE = 2'd0, T_RD = 2'd1, T_GO = 2'd2, T_WAIT = 2'd3;
    reg [1:0] tx_state = T_IDLE;
    reg hold = 1'b0, send_xoff = 1'b0, send_xon = 1'b0;
    reg [4:0] ignored = 5'd0;               // characters received while holding
    always @(posedge clk) begin
        if (rst) begin
            hold <= 1'b0; send_xoff <= 1'b0; send_xon <= 1'b0;
        end else begin
            if (!hold && lf_count >= XOFF_AT) begin
                hold <= 1'b1; send_xoff <= 1'b1; send_xon <= 1'b0; ignored <= 5'd0;
            end else if (hold && lf_count <= XON_AT) begin
                hold <= 1'b0; send_xon <= 1'b1; send_xoff <= 1'b0;
            end else if (hold && char_in) begin
                ignored <= ignored + 1'b1;
                if (ignored == 5'd31) send_xoff <= 1'b1;   // 32 more: remind the PC
            end
            if (tx_state == T_IDLE && !tx_busy) begin
                if (send_xoff)     send_xoff <= 1'b0;
                else if (send_xon) send_xon  <= 1'b0;
            end
        end
    end
    assign cts_n   = hold;
    assign st_hold = hold;
    assign st_listen = ~ready_n;

    // ------------------------------------------------ TX to the PC
    wire out_paused = pc_paused | (USE_RTS ? rts_n : 1'b0);

    always @(posedge clk) begin
        tx_start <= 1'b0;
        txf_rd   <= 1'b0;
        if (rst) tx_state <= T_IDLE;
        else case (tx_state)
            T_IDLE: if (!tx_busy) begin
                if (send_xoff) begin
                    tx_byte <= 8'h13; tx_start <= 1'b1; tx_state <= T_WAIT;
                end else if (send_xon) begin
                    tx_byte <= 8'h11; tx_start <= 1'b1; tx_state <= T_WAIT;
                end else if (!txf_empty && !out_paused) begin
                    txf_rd   <= 1'b1;
                    tx_state <= T_RD;
                end
            end
            T_RD: tx_state <= T_GO;               // FIFO read latency
            T_GO: begin
                tx_byte  <= txf_rdata;
                tx_start <= 1'b1;
                tx_state <= T_WAIT;
            end
            T_WAIT: if (tx_busy) tx_state <= T_IDLE;   // UART has taken the byte
        endcase
    end
endmodule
