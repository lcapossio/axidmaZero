// axidmaZero - matched-burst Arty BRAM benchmark
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0


module arty_full_test_ram #(
    parameter integer WORDS_LOG2=12,
    parameter [31:0] BASE=0,
    parameter INIT=""
) (
    input wire clk, rst_n,
    input wire host_req,
    input wire clear_valid,
    input wire [31:0] clear_addr,
    output wire clear_ready,
    input wire service_r, service_w, service_a,
    output wire store_valid,
    output wire [31:0] store_addr,
    input wire [31:0] host_addr,
    output wire host_ready,
    output reg [31:0] host_data,
    input wire [31:0] araddr, awaddr, wdata,
    input wire [7:0] arlen, awlen,
    input wire [2:0] arsize, awsize,
    input wire arvalid, awvalid, wvalid, wlast, bready, rready,
    input wire [3:0] wstrb,
    output wire arready, awready, wready,
    output reg [31:0] rdata,
    output reg [1:0] rresp, bresp,
    output reg rvalid, rlast, bvalid
);
    localparam [31:0] MASK = 32'hffffffff << (WORDS_LOG2+2);
    (* ram_style = "block" *) reg [31:0] mem [0:(1 << WORDS_LOG2)-1];
    initial if (INIT != "") $readmemh(INIT, mem);

    reg r_active, w_active, w_error;
    reg [31:0] raddr, waddr;
    reg [7:0] rleft, wleft;
    reg [2:0] rsize, wsize;
    assign arready = service_a && !r_active && (!rvalid || rready);
    assign awready = service_a && !w_active && !bvalid;
    assign wready = service_w && w_active && !bvalid;
    wire write = wvalid && wready;
    assign store_valid = write;
    assign store_addr = waddr;
    wire write_ok = (waddr & MASK) == BASE;
    wire read_beat = service_r && r_active && (!rvalid || rready);
    assign clear_ready = !write;
    assign host_ready = !write && !clear_valid;
    wire host_read = host_req && host_ready;
    wire [WORDS_LOG2-1:0] a_addr = write ? waddr[WORDS_LOG2+1:2] : clear_valid ? clear_addr[WORDS_LOG2+1:2] : host_addr[WORDS_LOG2+1:2];
    integer i;
    always @(posedge clk) begin
        if ((write && write_ok) || (clear_valid && clear_ready)) begin
            for (i=0; i<4; i=i+1)
                if (clear_valid && clear_ready || wstrb[i])
                    mem[a_addr][8*i +: 8] <= write ? wdata[8*i +: 8] : 8'd0;
        end
        if (host_read)
            host_data <= mem[a_addr];
        if (read_beat)
            rdata <= mem[raddr[WORDS_LOG2+1:2]];
    end
    always @(posedge clk) begin
        if (!rst_n) begin
            r_active <= 0;
            w_active <= 0;
            w_error <= 0;
            rvalid <= 0;
            rlast <= 0;
            rresp <= 0;
            bvalid <= 0;
            bresp <= 0;
        end else begin
            if (rready) rvalid <= 0;
            if (bready) bvalid <= 0;
            if (arvalid && arready) begin
                r_active <= 1;
                raddr <= araddr;
                rleft <= arlen;
                rsize <= arsize;
            end
            if (read_beat) begin
                rvalid <= 1;
                rlast <= rleft == 0;
                rresp <= (raddr & MASK) == BASE ? 2'b00 : 2'b11;
                r_active <= rleft != 0;
                rleft <= rleft-1'b1;
                raddr <= raddr + (32'd1 << rsize);
            end
            if (awvalid && awready) begin
                w_active <= 1;
                w_error <= 0;
                waddr <= awaddr;
                wleft <= awlen;
                wsize <= awsize;
            end
            if (write) begin
                waddr <= waddr + (32'd1 << wsize);
                wleft <= wleft - 1'b1;
                w_error <= w_error || !write_ok;
                if (wlast || wleft == 0) begin
                    w_active <= 0;
                    bvalid <= 1;
                    bresp <= (w_error || !write_ok) ? 2'b11 :
                             (wlast != (wleft == 0)) ? 2'b10 : 2'b00;
                end
            end
        end
    end
endmodule
