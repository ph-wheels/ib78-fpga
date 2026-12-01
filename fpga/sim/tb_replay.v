`timescale 1ns/1ps
// Feeds the logic-analyzer waveform (10 MHz samples) into i8243_slave
module tb_replay;
    reg clk = 0; always #10.4167 clk = ~clk;     // 48 MHz
    reg rst = 1;
    reg prog = 1; reg [3:0] p2 = 4'hF;
    wire [3:0] p2_out; wire p2_oe;
    wire [3:0] l4, l5, l6, l7; wire ws, rs; wire [1:0] lp;
    i8243_slave u (.clk(clk), .rst(rst), .prog_pin(prog), .cs_n_pin(1'b0), .p2_pin(p2),
        .p2_out(p2_out), .p2_oe(p2_oe), .p4_in(4'hF), .p5_in(4'hF), .p6_in(4'hD), .p7_in(4'hF),
        .p4_lat(l4), .p5_lat(l5), .p6_lat(l6), .p7_lat(l7), .wr_stb(ws), .rd_stb(rs), .last_port(lp));
    reg [39:0] mem [0:200000];
    integer i, n, fd;
    initial begin
        $readmemh("replay.memh", mem);
        fd = $fopen("replay_out.txt", "w");
        #200 rst = 0;
        for (i = 0; mem[i] !== 40'bx; i = i + 1) begin
            #(mem[i][39:8] * 100);
            prog = mem[i][0]; p2 = mem[i][4:1];
        end
        #5000 $fclose(fd); $finish;
    end
    always @(posedge clk) if (u.rise && u.active) begin
        if (u.op == 2'b00) $fwrite(fd, "READ P%0d\n", u.port + 4);
        else $fwrite(fd, "%s P%0d %X\n", u.op==1 ? "WRITE" : u.op==2 ? "OR" : "AND", u.port + 4, u.wdata);
    end
endmodule
