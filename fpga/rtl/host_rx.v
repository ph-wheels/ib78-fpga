// ============================================================================
// host_rx.v - characters from the PC -> lines for the instrument
//
// Follows the IB78 firmware's rules where they matter:
//   XON / XOFF         pause / resume our output to the PC (not stored)
//   DC2 (12h) / SI     turn "listen to the instrument all the time" on / off
//   NUL, 80h-FFh       ignored
//   BS (08h), DEL      remove the last character of the line being typed
//   space at the start of a line   ignored
//   CR or LF           end of line: the line is sent as text + CR LF.
//                      An empty line (e.g. the LF of a CR LF pair) is ignored.
// Every character except XON/XOFF sets "new data", which lets the
// instrument's reply through (as NEW$DATA did in the original).
// ============================================================================
module host_rx #(
    parameter integer MAXLINE = 120,
    parameter         ECHO    = 0
) (
    input  wire       clk,
    input  wire       rst,
    input  wire       rx_valid,
    input  wire [7:0] rx_data,
    // line FIFO
    output reg        lf_wr,
    output reg  [7:0] lf_wdata,
    output reg        lf_unwr,
    output reg        lf_commit,
    input  wire       lf_full,
    // echo to the PC (written straight into the TX FIFO, highest priority)
    output reg        echo_wr,
    output reg  [7:0] echo_data,
    // flags
    output reg        new_data_set,
    output reg        dc2_set,
    output reg        dc2_clr,
    output reg        pc_xoff,
    output reg        pc_xon,
    output reg        char_in          // any stored/handled character
);
    localparam [7:0] C_BS = 8'h08, C_LF = 8'h0A, C_CR = 8'h0D, C_SI = 8'h0F,
                     C_XON = 8'h11, C_DC2 = 8'h12, C_XOFF = 8'h13,
                     C_SP = 8'h20, C_DEL = 8'h7F;

    localparam S_IDLE = 2'd0, S_LF = 2'd1, S_COMMIT = 2'd2;
    reg [1:0] st;
    reg [7:0] len;

    initial begin st = S_IDLE; len = 8'd0; echo_data = 8'h00; end

    always @(posedge clk) begin
        lf_wr <= 1'b0; lf_unwr <= 1'b0; lf_commit <= 1'b0; echo_wr <= 1'b0;
        new_data_set <= 1'b0; dc2_set <= 1'b0; dc2_clr <= 1'b0;
        pc_xoff <= 1'b0; pc_xon <= 1'b0; char_in <= 1'b0;
        if (rst) begin
            st  <= S_IDLE;
            len <= 8'd0;
        end else case (st)
            S_IDLE: if (rx_valid) begin
                if (rx_data == C_XOFF)      pc_xoff <= 1'b1;
                else if (rx_data == C_XON)  pc_xon  <= 1'b1;
                else begin
                    new_data_set <= 1'b1;
                    char_in      <= 1'b1;
                    if (rx_data == 8'h00 || rx_data[7]) begin
                        // ignored
                    end else if (rx_data == C_DC2) begin
                        dc2_set <= 1'b1;
                    end else if (rx_data == C_SI) begin
                        dc2_clr <= 1'b1;
                    end else if (rx_data == C_BS || rx_data == C_DEL) begin
                        if (len != 0) begin
                            lf_unwr <= 1'b1;
                            len     <= len - 1'b1;
                            if (ECHO) begin echo_wr <= 1'b1; echo_data <= C_BS; end
                        end
                    end else if (rx_data == C_CR || rx_data == C_LF) begin
                        if (len != 0) begin
                            lf_wr    <= 1'b1;
                            lf_wdata <= C_CR;
                            st       <= S_LF;
                            if (ECHO) begin echo_wr <= 1'b1; echo_data <= C_CR; end
                        end
                    end else if (rx_data == C_SP && len == 0) begin
                        // leading space ignored
                    end else if (len < MAXLINE && !lf_full) begin
                        lf_wr    <= 1'b1;
                        lf_wdata <= rx_data;
                        len      <= len + 1'b1;
                        if (ECHO) begin echo_wr <= 1'b1; echo_data <= rx_data; end
                    end
                end
            end
            S_LF: begin
                lf_wr    <= 1'b1;
                lf_wdata <= C_LF;
                if (ECHO) begin echo_wr <= 1'b1; echo_data <= C_LF; end
                st <= S_COMMIT;
            end
            S_COMMIT: begin
                lf_commit <= 1'b1;
                len       <= 8'd0;
                st        <= S_IDLE;
            end
            default: st <= S_IDLE;
        endcase
    end
endmodule
