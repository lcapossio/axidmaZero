// SPDX-License-Identifier: Apache-2.0
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
`timescale 1ns/1ps

package memp;
    localparam int MEM = 1 << 20;
    byte unsigned mem [0:MEM-1];
    int lat = 0;
    function automatic int unsigned rd32(int unsigned a);
        return {mem[a+3], mem[a+2], mem[a+1], mem[a]};
    endfunction
    function automatic void wr32(int unsigned a, int unsigned v);
        {mem[a+3], mem[a+2], mem[a+1], mem[a]} = v;
    endfunction
endpackage

// one AXI4 slave port on memp::mem (32-bit data); rgnt/wgnt: may move an
// R beat / take a W beat this clock
module mem_port #(parameter bit HAS_R = 1, parameter bit HAS_W = 1) (
    input  logic        clk, rst_n,
    input  logic [31:0] araddr, input logic [7:0] arlen, input logic arvalid, output logic arready,
    output logic [31:0] rdata, output logic [1:0] rresp, output logic rlast, output logic rvalid, input logic rready,
    input  logic [31:0] awaddr, input logic [7:0] awlen, input logic awvalid, output logic awready,
    input  logic [31:0] wdata, input logic [3:0] wstrb, input logic wlast, input logic wvalid, output logic wready,
    output logic [1:0]  bresp, output logic bvalid, input logic bready,
    output logic        rwant, input logic rgnt, input logic wgnt
);
    typedef struct { int unsigned addr; int len; int beat; int delay; } burst_t;
    burst_t arq[$], awq[$];
    int unsigned wq_data[$]; logic [3:0] wq_strb[$]; bit wq_last[$];
    typedef struct { int unsigned addr; int n; int delay; int unsigned d[256]; logic [3:0] s[256]; } bresp_t;
    bresp_t bq[$];
    assign arready = HAS_R;
    assign awready = HAS_W;
    assign wready  = HAS_W && wgnt;
    assign rresp = 2'b00;
    assign bresp = 2'b00;
    // the head of each queue, refreshed after every edge (xsim does not
    // re-evaluate continuous assignments on queue changes)
    logic r_have = 0, r_end = 0, b_have = 0;
    logic [31:0] r_word = 0;
    assign rwant  = r_have;
    assign rvalid = r_have && rgnt;
    assign rdata  = rvalid ? r_word : 32'd0;
    assign rlast  = rvalid && r_end;
    assign bvalid = b_have;
    // nonblocking: the core samples these at the same edge
    task automatic heads();
        bit h;
        h = HAS_R && arq.size() > 0 && arq[0].delay == 0;
        r_have <= h;
        if (!rvalid || rready)
            r_word <= h ? memp::rd32((arq[0].addr & ~32'h3) + 4 * arq[0].beat) : 32'd0;
        r_end  <= h && arq[0].beat == arq[0].len;
        b_have <= HAS_W && bq.size() > 0 && bq[0].delay == 0;
    endtask
    always @(posedge clk) begin
        if (!rst_n) begin
            arq.delete(); awq.delete(); wq_data.delete(); wq_strb.delete(); wq_last.delete(); bq.delete();
        end else begin
            foreach (arq[i]) if (arq[i].delay) arq[i].delay--;
            foreach (bq[i]) if (bq[i].delay) bq[i].delay--;
            if (rvalid && rready) begin
                if (arq[0].beat == arq[0].len) void'(arq.pop_front()); else arq[0].beat++;
            end
            if (bvalid && bready) begin
                for (int i = 0; i < bq[0].n; i++)
                    for (int k = 0; k < 4; k++)
                        if (bq[0].s[i][k]) memp::mem[(bq[0].addr & ~32'h3) + 4 * i + k] = bq[0].d[i][8*k +: 8];
                void'(bq.pop_front());
            end
            if (HAS_R && arvalid) arq.push_back('{araddr, arlen, 0, memp::lat});
            if (HAS_W && awvalid) awq.push_back('{awaddr, awlen, 0, 0});
            if (wvalid && wready) begin
                wq_data.push_back(wdata);
                wq_strb.push_back(wstrb);
                wq_last.push_back(wlast);
            end
            while (awq.size() > 0 && wq_data.size() >= awq[0].len + 1) begin
                bresp_t b;
                b.addr = awq[0].addr; b.n = awq[0].len + 1; b.delay = memp::lat;
                for (int i = 0; i < b.n; i++) begin
                    b.d[i] = wq_data.pop_front();
                    b.s[i] = wq_strb.pop_front();
                    if (wq_last.pop_front() != (i == b.n - 1))
                        $fatal(1, "unexpected WLAST at burst address %h beat %0d of %0d", b.addr, i, b.n);
                end
                void'(awq.pop_front());
                bq.push_back(b);
            end
        end
        heads();
    end
endmodule
