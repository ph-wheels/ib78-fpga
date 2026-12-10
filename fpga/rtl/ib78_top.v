// ============================================================================
// ib78_top.v - Alhambra II (iCE40HX4K-TQ144) top level
//
// Pins (see ib78_alhambra2.pcf):
//   CLK        12 MHz oscillator           -> PLL -> 48 MHz
//   RX / TX    USB serial (FTDI channel 1)
//   CTS        to the PC: low = send more   RTS  from the PC (optional)
//   D0         PROG   from the instrument
//   D1..D4     P20..P23  (bidirectional)
//   D5         P2_DIR direction for an optional 74LVC245 between the
//              instrument and P20..P23: high while the FPGA drives P20..P23
//              (245 A side = FPGA, B side = instrument, DIR high = A to B).
//              Leave unconnected without a 245. (CS# is not used: it is
//              tied to GND at the 8243.)
//   D6         MON_RX copy of RX: what the PC sends      (logic analyzer)
//   D7         MON_TX copy of TX: what the FPGA sends    (logic analyzer)
//   D8         MON_TO_INST    bytes sent to the instrument      (230400 8N1)
//   D9         MON_FROM_INST  bytes received from the instrument (230400 8N1)
//   LED0  byte to instrument     LED1  byte from instrument
//   LED2  PC held off (XOFF)     LED3  ready for instrument output
//   LED7  heartbeat
// ============================================================================
module ib78_top #(
    parameter integer BAUD          = 115_200,
    parameter         ECHO          = 0,
    parameter         ALWAYS_LISTEN = 0,
    parameter         USE_RTS       = 0
) (
    input  wire       CLK,
    input  wire       RX,
    output wire       TX,
    output wire       CTS,
    input  wire       RTS,
    input  wire       PROG,
    output wire       P2_DIR,
    inout  wire [3:0] P2,
    output wire       MON_RX,
    output wire       MON_TX,
    output wire       MON_TO_INST,
    output wire       MON_FROM_INST,
    output wire [7:0] LED
);
    // ---------------------------------------------- serial monitor outputs
    assign MON_RX = RX;
    assign MON_TX = TX;

    // ---------------------------------------------- clock and reset
    wire clk, locked;
`ifdef SYNTHESIS
    SB_PLL40_CORE #(
        .FEEDBACK_PATH("SIMPLE"),
        .DIVR(4'b0000),          // 12 MHz * 64 / 16 = 48 MHz
        .DIVF(7'b0111111),
        .DIVQ(3'b100),
        .FILTER_RANGE(3'b001)
    ) u_pll (
        .REFERENCECLK(CLK), .PLLOUTCORE(), .PLLOUTGLOBAL(clk),
        .LOCK(locked), .RESETB(1'b1), .BYPASS(1'b0)
    );
`else
    assign clk = CLK;            // simulation: drive CLK at 48 MHz
    assign locked = 1'b1;
`endif

    reg [15:0] por = 16'd0;
    wire rst = ~por[15];
    always @(posedge clk)
        if (!locked) por <= 16'd0;
        else if (!por[15]) por <= por + 1'b1;

    // ---------------------------------------------- bus pins
    wire [3:0] p2_out, p2_in;
    wire       p2_oe;
`ifdef SYNTHESIS
    // explicit iCE40 I/O cells: tri-state output, plain input
    genvar g;
    generate for (g = 0; g < 4; g = g + 1) begin : g_p2
        SB_IO #(.PIN_TYPE(6'b1010_01), .PULLUP(1'b0)) u_io (
            .PACKAGE_PIN(P2[g]), .OUTPUT_ENABLE(p2_oe),
            .D_OUT_0(p2_out[g]), .D_IN_0(p2_in[g]));
    end endgenerate
`else
    assign P2 = p2_oe ? p2_out : 4'bzzzz;
    assign p2_in = P2;
`endif
    wire cs_n = 1'b0;                 // CS# is tied to GND at the 8243
    assign P2_DIR = p2_oe;            // same signal that enables the P2 outputs

    // ---------------------------------------------- core
    wire st_out, st_in, st_hold, st_listen;
    ib78_core #(.BAUD(BAUD), .ECHO(ECHO), .ALWAYS_LISTEN(ALWAYS_LISTEN),
                .USE_RTS(USE_RTS)) u_core (
        .clk(clk), .rst(rst),
        .uart_rx_pin(RX), .uart_tx_pin(TX), .cts_n(CTS), .rts_n(RTS),
        .prog_pin(PROG), .cs_n_pin(cs_n), .p2_pin(p2_in),
        .p2_out(p2_out), .p2_oe(p2_oe),
        .st_out(st_out), .st_in(st_in), .st_hold(st_hold), .st_listen(st_listen),
        .mon_to_inst(MON_TO_INST), .mon_from_inst(MON_FROM_INST));

    // ---------------------------------------------- LEDs
    reg [21:0] s0 = 0, s1 = 0;            // ~87 ms pulse stretch
    reg [25:0] hb = 0;
    always @(posedge clk) begin
        hb <= hb + 1'b1;
        if (st_out) s0 <= {22{1'b1}}; else if (s0 != 0) s0 <= s0 - 1'b1;
        if (st_in)  s1 <= {22{1'b1}}; else if (s1 != 0) s1 <= s1 - 1'b1;
    end
    assign LED = {hb[25], 3'b000, st_listen, st_hold, (s1 != 0), (s0 != 0)};
endmodule
