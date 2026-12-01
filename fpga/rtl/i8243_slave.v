// ============================================================================
// i8243_slave.v - Intel 8243 I/O expander, bus side, running on a system
//                 clock (48 MHz on the Alhambra II).
//
// The MCS-48 in the instrument drives PROG and P20-P23. Measured timing:
//   PROG low 1.7 us; command valid >= 0.3 us before PROG falls and held
//   0.2-0.3 us after; write data valid >= 0.9 us before PROG rises and held
//   >= 0.2 us after. At 48 MHz (20.8 ns) that leaves wide margins.
//
// PROG and P2 go through identical synchronizer chains, so a value taken
// from the P2 chain at the moment the PROG chain shows an edge is the bus
// value at that edge (+/- one clock).
//
// The four 8243 ports are internal: the instrument's writes land in the
// p*_lat registers, and READs return p*_in.
// ============================================================================
module i8243_slave #(
    // Wait this long after PROG falls before driving a READ result: the
    // MCS-48 keeps driving the command for ~0.3 us after the edge, and the
    // real 8243 starts driving ~0.6 us after it (from the captures).
    parameter integer DRIVE_DELAY = 24     // clocks (24 x 20.8 ns = 0.5 us)
) (
    input  wire       clk,
    input  wire       rst,
    // bus pins (asynchronous)
    input  wire       prog_pin,
    input  wire       cs_n_pin,
    input  wire [3:0] p2_pin,
    output wire [3:0] p2_out,
    output wire       p2_oe,
    // values returned to the instrument on READ
    input  wire [3:0] p4_in, p5_in, p6_in, p7_in,
    // latches written by WRITE / OR / AND
    output reg  [3:0] p4_lat, p5_lat, p6_lat, p7_lat,
    // one-clock pulses when a cycle completes
    output reg        wr_stb,
    output reg        rd_stb,
    output reg  [1:0] last_port
);
    localparam OP_READ = 2'b00, OP_WRITE = 2'b01, OP_OR = 2'b10, OP_AND = 2'b11;

    // ---- synchronizers (3 stages; stage 2/3 used for edge detection) ----
    reg [2:0] prog_sh = 3'b111;
    reg [2:0] cs_sh   = 3'b111;
    reg [3:0] p2_d1, p2_d2, p2_d3;
    always @(posedge clk) begin
        prog_sh <= {prog_sh[1:0], prog_pin};
        cs_sh   <= {cs_sh[1:0],   cs_n_pin};
        p2_d1   <= p2_pin;
        p2_d2   <= p2_d1;
        p2_d3   <= p2_d2;
    end
    // prog_sh[1] lines up with p2_d2, prog_sh[2] with p2_d3
    wire fall = prog_sh[2] & ~prog_sh[1];
    wire rise = ~prog_sh[2] & prog_sh[1];

    reg [1:0] op, port;
    reg       active;       // CS# was low at the falling edge
    reg       reading;      // READ cycle in progress
    reg [5:0] dly;          // counts up to DRIVE_DELAY

    initial begin
        p4_lat = 4'hF; p5_lat = 4'hF; p6_lat = 4'hF; p7_lat = 4'hF;
        active = 1'b0; reading = 1'b0;
    end

    reg [3:0] port_lat;
    always @(*) begin
        case (port)
            2'd0: port_lat = p4_lat;
            2'd1: port_lat = p5_lat;
            2'd2: port_lat = p6_lat;
            default: port_lat = p7_lat;
        endcase
    end

    wire [3:0] wdata = p2_d3;          // last sample before PROG rose
    reg  [3:0] newval;
    always @(*) begin
        case (op)
            OP_OR:   newval = port_lat | wdata;
            OP_AND:  newval = port_lat & wdata;
            default: newval = wdata;
        endcase
    end

    always @(posedge clk) begin
        wr_stb <= 1'b0;
        rd_stb <= 1'b0;
        if (rst) begin
            active  <= 1'b0;
            reading <= 1'b0;
            p4_lat <= 4'hF; p5_lat <= 4'hF; p6_lat <= 4'hF; p7_lat <= 4'hF;
        end else if (fall) begin
            op      <= p2_d2[3:2];     // first sample after PROG fell
            port    <= p2_d2[1:0];
            active  <= ~cs_sh[1];
            reading <= ~cs_sh[1] & (p2_d2[3:2] == OP_READ);
            dly     <= 6'd0;
        end else if (rise) begin
            reading <= 1'b0;
            if (active) begin
                last_port <= port;
                if (op == OP_READ)
                    rd_stb <= 1'b1;
                else begin
                    wr_stb <= 1'b1;
                    case (port)
                        2'd0: p4_lat <= newval;
                        2'd1: p5_lat <= newval;
                        2'd2: p6_lat <= newval;
                        2'd3: p7_lat <= newval;
                    endcase
                end
            end
            active <= 1'b0;
        end else if (reading && dly != DRIVE_DELAY) begin
            dly <= dly + 1'b1;
        end
    end

    // READ data: live value of the selected port input
    reg [3:0] rd_val;
    always @(*) begin
        case (port)
            2'd0: rd_val = p4_in;
            2'd1: rd_val = p5_in;
            2'd2: rd_val = p6_in;
            default: rd_val = p7_in;
        endcase
    end
    assign p2_out = rd_val;
    // Release the bus the moment PROG rises (raw pin), before the
    // synchronizer has seen it, so the MCS-48 never has to fight us.
    assign p2_oe  = reading & (dly == DRIVE_DELAY) & ~prog_pin;

endmodule
