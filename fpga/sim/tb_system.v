`timescale 1ns/1ps
// ============================================================================
// tb_system.v - whole design (ib78_top) against
//   - an instrument model that behaves as the logic analyzer captures show
//     (bus timing, polling, handshakes; reply delay shortened), and
//   - a PC model on the USB serial side that obeys XON/XOFF.
// ============================================================================
module tb_system;
    // ---------------------------------------------------------------- DUT
    reg  clk = 0; always #10.4167 clk = ~clk;     // 48 MHz (no PLL in simulation)
    reg  pc_tx = 1'b1;                            // PC -> DUT RX
    wire dut_tx, cts_n;
    reg  prog = 1'b1;
    reg  [3:0] p2_drv = 4'h3;
    reg  p2_en = 1'b1;
    wire [3:0] P2;
    wire [7:0] led;
    assign P2 = p2_en ? p2_drv : 4'bzzzz;
    pullup (P2[0]); pullup (P2[1]); pullup (P2[2]); pullup (P2[3]);

    wire mon_to, mon_from, p2_dir;
    ib78_top dut (.CLK(clk), .RX(pc_tx), .TX(dut_tx), .CTS(cts_n), .RTS(1'b0),
                  .PROG(prog), .P2(P2), .P2_DIR(p2_dir),
                  .MON_TO_INST(mon_to), .MON_FROM_INST(mon_from), .LED(led));

    integer errors = 0;

    // P2_DIR must follow the FPGA's output enable exactly
    integer dir_errors = 0, dir_high = 0;
    reg dir_prev = 1'b0;
    always @(posedge clk) begin
        if (p2_dir !== dut.p2_oe) dir_errors = dir_errors + 1;
        if (p2_dir && !dir_prev) dir_high = dir_high + 1;
        dir_prev = p2_dir;
    end

    // bus contention check: instrument and DUT driving at once
    always @(posedge clk)
        if (p2_en && dut.p2_oe) begin
            errors = errors + 1;
            $display("%t ERROR: bus contention on P2", $time);
        end

    // ------------------------------------------------- instrument bus cycle
    // Timing from the captures: command 0.3 us before PROG falls, held
    // 0.3 us after; PROG low 1.7 us; data set up 1.4 us before the rising
    // edge, held 0.2 us; then the MCS-48 puts its address bits back on P2.
    localparam RD = 2'd0, WR = 2'd1, OR_ = 2'd2, AN = 2'd3;
    reg [3:0] rdv;
    task bus(input [1:0] op, input [1:0] port, input [3:0] wd);
    begin
        p2_drv = {op, port}; p2_en = 1'b1;  #300;
        prog = 1'b0;                        #300;
        if (op == RD) begin
            p2_en = 1'b0;                   #1350;
            rdv = P2;                       #50;
        end else begin
            p2_drv = wd;                    #1400;
        end
        prog = 1'b1;                        #200;
        p2_drv = 4'h3; p2_en = 1'b1;        #3000;
    end
    endtask

    // --------------------------------------------------- instrument model
    reg [7:0]  inst_line [0:255];
    integer    inst_len = 0;
    reg [7:0]  got [0:8191];            // everything the instrument received
    integer    got_n = 0;
    integer    lines_in = 0;
    integer    replies_due = 0;
    reg        reply_kind [0:255];      // 1 = NFC reply, 0 = ERR
    integer    rq_w = 0, rq_r = 0;
    reg [8*17-1:0] REP_NFC, REP_ERR;
    initial begin
        REP_NFC = {"NFC  0000.     ", 8'h0D, 8'h0A};
        REP_ERR = {"ERR 06         ", 8'h0D, 8'h0A};
    end

    task inst_rx_byte;                       // instrument takes one byte
        reg [7:0] b; integer k;
    begin
        bus(RD, 2'd1, 0); b[7:4] = rdv;          // READ P5
        bus(RD, 2'd0, 0); b[3:0] = rdv;          // READ P4
        bus(AN, 2'd3, 4'hD);                     // ACK low (P7.1)
        k = 0; rdv = 4'h0;
        while (rdv[0] == 1'b0 && k < 5000) begin bus(RD, 2'd2, 0); k = k + 1; end
        if (k >= 5000) begin errors = errors + 1; $display("%t ERROR: strobe never released", $time); end
        bus(OR_, 2'd3, 4'h2);                    // ACK high
        got[got_n] = b; got_n = got_n + 1;
        inst_line[inst_len] = b; inst_len = inst_len + 1;
        if (b == 8'h0A) begin
            reply_kind[rq_w % 256] = (inst_len >= 3 && inst_line[0] == "A" &&
                                      inst_line[1] == "L" && inst_line[2] == "M");
            rq_w = rq_w + 1;
            lines_in = lines_in + 1;
            inst_len = 0;
        end
    end
    endtask

    reg [7:0] sent [0:16383];               // everything the instrument sent
    integer   sent_n = 0;
    task inst_tx_byte(input [7:0] b);        // instrument sends one byte
        integer k;
    begin
        sent[sent_n] = b; sent_n = sent_n + 1;
        bus(WR, 2'd0, b[3:0]);                   // WRITE P4
        bus(WR, 2'd1, b[7:4]);                   // WRITE P5
        bus(AN, 2'd3, 4'hB);                     // STROBE low (P7.2)
        k = 0; rdv = 4'hF;
        while (rdv[3] == 1'b1 && k < 5000) begin bus(RD, 2'd2, 0); k = k + 1; end
        if (k >= 5000) begin errors = errors + 1; $display("%t ERROR: no ACK from DUT", $time); end
        bus(OR_, 2'd3, 4'h4);                    // STROBE high
        k = 0; rdv = 4'h0;
        while (rdv[3] == 1'b0 && k < 5000) begin bus(RD, 2'd2, 0); k = k + 1; end
        if (k >= 5000) begin errors = errors + 1; $display("%t ERROR: ACK stuck low", $time); end
    end
    endtask

    integer polls, i;
    time hold_until = 0;                     // instrument busy: no receive window
    reg [8*17-1:0] rep;
    initial begin : instrument
        #1_000_000;                              // after FPGA reset
        forever begin
            while ($time < hold_until) #100_000;
            // ---- the ~84 ms cycle seen in the captures (shortened)
            bus(WR, 2'd3, 4'hF);
            bus(RD, 2'd2, 0);
            #200_000;
            bus(RD, 2'd0, 0); bus(RD, 2'd1, 0); bus(RD, 2'd2, 0);
            bus(WR, 2'd3, 4'hF);
            bus(WR, 2'd3, 4'hE);                 // ready to receive (P7.0 low)
            polls = 0;
            while (polls < 255 && $time >= hold_until) begin
                bus(RD, 2'd2, 0);
                if (rdv[0] == 1'b0) begin inst_rx_byte; polls = 0; end
                else begin polls = polls + 1; #12_500; end
            end
            bus(WR, 2'd3, 4'hF);                 // not ready
            // ---- send pending replies while the DUT is ready (P6.2 low)
            while (rq_r < rq_w) begin
                #500_000;                        // "measurement time" (shortened)
                bus(RD, 2'd2, 0);
                if (rdv[2] == 1'b0) begin
                    rep = reply_kind[rq_r % 256] ? REP_NFC : REP_ERR;
                    for (i = 16; i >= 0; i = i - 1) inst_tx_byte(rep[i*8 +: 8]);
                    rq_r = rq_r + 1;
                end else begin
                    errors = errors + 1;
                    $display("%t ERROR: DUT not ready for a reply", $time);
                    rq_r = rq_r + 1;
                end
            end
            #1_000_000;
        end
    end

    // ------------------------------------------------------------ PC model
    localparam real BIT = 1.0e9 / 115200.0;
    reg pc_stopped = 1'b0;                       // XOFF received
    integer lag = 0;                             // characters still in the USB pipeline
    integer xoff_seen = 0, xon_seen = 0;
    reg [7:0] pc_got [0:16383];
    integer   pc_n = 0;

    task pc_send(input [7:0] c);
        integer b;
    begin
        if (pc_stopped && lag > 0) lag = lag - 1; // already on its way: sent anyway
        else while (pc_stopped) #1000;
        pc_tx = 1'b0; #(BIT);
        for (b = 0; b < 8; b = b + 1) begin pc_tx = c[b]; #(BIT); end
        pc_tx = 1'b1; #(BIT);
    end
    endtask

    task pc_str(input [8*64-1:0] s);             // sends s without leading NULs
        integer k; reg started;
    begin
        started = 0;
        for (k = 63; k >= 0; k = k - 1)
            if (s[k*8 +: 8] != 0 || started) begin started = 1; pc_send(s[k*8 +: 8]); end
    end
    endtask

    // receiver on the DUT's TX
    always @(negedge dut_tx) begin : pcrx
        reg [7:0] c; integer b;
        #(BIT * 1.5);
        for (b = 0; b < 8; b = b + 1) begin c[b] = dut_tx; #(BIT); end
        if (c == 8'h13) begin if (!pc_stopped) lag = 16; pc_stopped = 1'b1; xoff_seen = xoff_seen + 1; end
        else if (c == 8'h11) begin pc_stopped = 1'b0; xon_seen = xon_seen + 1; end
        else begin pc_got[pc_n] = c; pc_n = pc_n + 1; end
    end

    // ------------------------------------------------------ monitor pins
    localparam real MBIT = 1.0e9 / 230400.0;
    reg [7:0] mto [0:16383];  integer mto_n = 0;
    reg [7:0] mfr [0:16383];  integer mfr_n = 0;
    always @(negedge mon_to) begin : rx_mto
        reg [7:0] c; integer b;
        #(MBIT * 1.5);
        for (b = 0; b < 8; b = b + 1) begin c[b] = mon_to; #(MBIT); end
        mto[mto_n] = c; mto_n = mto_n + 1;
    end
    always @(negedge mon_from) begin : rx_mfr
        reg [7:0] c; integer b;
        #(MBIT * 1.5);
        for (b = 0; b < 8; b = b + 1) begin c[b] = mon_from; #(MBIT); end
        mfr[mfr_n] = c; mfr_n = mfr_n + 1;
    end

    task check_monitors;
        integer k, bad;
    begin
        bad = 0;
        if (mto_n != got_n) bad = bad + 1;
        for (k = 0; k < got_n && k < mto_n; k = k + 1) if (mto[k] !== got[k]) bad = bad + 1;
        if (mfr_n != sent_n) bad = bad + 1;
        for (k = 0; k < sent_n && k < mfr_n; k = k + 1) if (mfr[k] !== sent[k]) bad = bad + 1;
        $display("   monitor D8: %0d bytes (instrument received %0d); monitor D9: %0d bytes (instrument sent %0d); %0d mismatch(es)",
                 mto_n, got_n, mfr_n, sent_n, bad);
        errors = errors + bad;
    end
    endtask

    // ------------------------------------------------------------- checks
    task expect_inst(input integer from, input [8*64-1:0] s, input integer len);
        integer k;
    begin
        for (k = 0; k < len; k = k + 1)
            if (got[from + k] !== s[(len - 1 - k)*8 +: 8]) begin
                errors = errors + 1;
                $display("ERROR: instrument byte %0d = %h, expected %h", from + k,
                         got[from + k], s[(len - 1 - k)*8 +: 8]);
            end
    end
    endtask

    task show_pc(input integer from, input integer to);
        integer k; reg [8*200-1:0] line;
    begin
        line = 0;
        for (k = from; k < to; k = k + 1)
            line = {line[8*199-1:0], (pc_got[k] == 8'h0D) ? "~" : (pc_got[k] == 8'h0A) ? "|" : pc_got[k]};
        $display("   PC received: \"%0s\"   (~ = CR, | = LF)", line);
    end
    endtask

    integer t0, n0, maxfill = 0, j;
    always @(posedge clk) if (dut.u_core.lf_count > maxfill) maxfill = dut.u_core.lf_count;

    initial begin : test
        $display("--- reset");
        #1_500_000;

        $display("--- 1: PC sends ALM CR LF");
        n0 = pc_n;
        pc_str("ALM"); pc_send(8'h0D); pc_send(8'h0A);
        wait (pc_n >= n0 + 17); #100_000;
        expect_inst(0, {"ALM", 8'h0D, 8'h0A}, 5);
        show_pc(n0, pc_n);
        if (lines_in != 1) begin errors = errors + 1; $display("ERROR: instrument lines = %0d", lines_in); end

        $display("--- 2: leading spaces and backspace: '  tex<BS>st' CR");
        n0 = pc_n;
        pc_str("  tex"); pc_send(8'h08); pc_str("st"); pc_send(8'h0D);
        wait (pc_n >= n0 + 17); #100_000;
        expect_inst(5, {"test", 8'h0D, 8'h0A}, 6);
        show_pc(n0, pc_n);

        $display("--- 3: 30 lines sent back to back while the instrument is busy for 40 ms");
        n0 = pc_n; t0 = got_n;
        hold_until = $time + 40_000_000;
        for (j = 0; j < 30; j = j + 1) begin
            pc_str("ALM 0123456789ABCDEFGHIJ"); pc_send(8'h0D);
        end
        wait (pc_n >= n0 + 30 * 17);
        #200_000;
        for (j = 0; j < 30; j = j + 1)
            expect_inst(t0 + j * 26, {"ALM 0123456789ABCDEFGHIJ", 8'h0D, 8'h0A}, 26);
        $display("   instrument got %0d lines in total, PC got %0d reply lines; XOFF sent %0d times, XON %0d times; line buffer peak %0d of 512 bytes",
                 lines_in, (pc_n - n0) / 17 + 2, xoff_seen, xon_seen, maxfill);
        if (xoff_seen == 0) begin errors = errors + 1; $display("ERROR: no XOFF during the flood"); end
        if (maxfill >= 512) begin errors = errors + 1; $display("ERROR: line buffer overflowed"); end
        show_pc(n0, n0 + 34);

        $display("--- 4: PC pauses the reply with XOFF");
        t0 = pc_n;
        pc_str("ALM"); pc_send(8'h0D);
        wait (pc_n >= t0 + 3);
        pc_send(8'h13);
        n0 = pc_n; #2_000_000;
        if (pc_n > n0 + 2) begin errors = errors + 1; $display("ERROR: DUT kept sending after XOFF"); end
        else $display("   %0d character(s) arrived in the 2 ms after XOFF (ok: only what was already in flight)", pc_n - n0);
        pc_send(8'h11);
        wait (pc_n >= t0 + 17); #200_000;
        show_pc(t0, pc_n);

        $display("--- 5: monitor pins carry exactly the instrument traffic");
        #3_000_000;
        check_monitors;

        $display("--- 6: P2_DIR: high %0d times (once per instrument READ), %0d mismatch(es) with the output enable",
                 dir_high, dir_errors);
        errors = errors + dir_errors;
        if (dir_high == 0) errors = errors + 1;

        $display("--- result: %0d error(s)", errors);
        $finish;
    end

    always #20_000_000 $display("   [%0d ms simulated] instrument lines %0d, PC chars %0d", $time/1000000, lines_in, pc_n);
    initial begin #2_000_000_000; $display("TIMEOUT, errors %0d", errors); $finish; end
endmodule
