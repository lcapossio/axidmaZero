// SPDX-License-Identifier: Apache-2.0
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
`timescale 1ns/1ps

module sg_bench;
`ifdef AXDZ_BENCH
`include "axidmazero_abi.vh"
`elsif LITE_BENCH
`include "axidmazero_lite.vh"
`endif
    logic clk = 0, rst_n = 0;
    always #5 clk = ~clk;
    longint cycles = 0;
    always @(posedge clk) cycles <= cycles + 1;

    logic [15:0] awaddr, araddr;
    logic awvalid = 0, wvalid = 0, bready = 0, arvalid = 0, rready = 0;
    logic [31:0] wdata, rdata_l;
    logic awready, wready, bvalid, arready, rvalid_l;
    logic [1:0] bresp_l, rresp_l;
    // masters
    logic [31:0] sg_araddr, sg_rdata, sg_awaddr, sg_wdata, mm_araddr, mm_rdata, s2_awaddr, s2_wdata;
    logic [7:0] sg_arlen, sg_awlen, mm_arlen, s2_awlen;
    logic [3:0] sg_wstrb, s2_wstrb;
    logic sg_arvalid, sg_arready, sg_rlast, sg_rvalid, sg_rready, sg_awvalid, sg_awready, sg_wlast, sg_wvalid, sg_wready,
          sg_bvalid, sg_bready;
    logic mm_arvalid, mm_arready, mm_rlast, mm_rvalid, mm_rready;
    logic s2_awvalid, s2_awready, s2_wlast, s2_wvalid, s2_wready, s2_bvalid, s2_bready;
    logic [1:0] sg_rresp, sg_bresp, mm_rresp, s2_bresp;
    // streams
    logic [7:0] tx_tdata, rx_tdata; logic tx_tvalid, tx_tlast, rx_tvalid, rx_tready, rx_tlast; logic [0:0] tx_tkeep;
    logic tx_tready = 1;

`ifdef AXDZ_BENCH
    axidmaz_core #(
`include "sg_params.vh"
    ) dut (
        .clk(clk), .rst_n(rst_n), .s_axil_wstrb(4'hf),
        .s_axil_awaddr(awaddr),
        .s_axil_awvalid(awvalid),
        .s_axil_awready(awready),
        .s_axil_wdata(wdata),
        .s_axil_wvalid(wvalid),
        .s_axil_wready(wready),
        .s_axil_bvalid(bvalid),
        .s_axil_bready(bready),
        .s_axil_bresp(bresp_l),
        .s_axil_araddr(araddr),
        .s_axil_arvalid(arvalid),
        .s_axil_arready(arready),
        .s_axil_rdata(rdata_l),
        .s_axil_rvalid(rvalid_l),
        .s_axil_rready(rready),
        .s_axil_rresp(rresp_l),
        .m_axis_tdata(tx_tdata),
        .m_axis_tvalid(tx_tvalid),
        .m_axis_tlast(tx_tlast),
        .m_axis_tready(tx_tready),
        .m_axis_tkeep(tx_tkeep),
        .m_axis_tuser(),
        .s_axis_tdata(rx_tdata),
        .s_axis_tvalid(rx_tvalid),
        .s_axis_tlast(rx_tlast),
        .s_axis_tready(rx_tready),
        .s_axis_tkeep(1'b1),
        .s_axis_tuser(1'b0),
        .m_axi_araddr(mm_araddr),
        .m_axi_arlen(mm_arlen),
        .m_axi_arvalid(mm_arvalid),
        .m_axi_arready(mm_arready),
        .m_axi_rdata(mm_rdata),
        .m_axi_rresp(mm_rresp),
        .m_axi_rlast(mm_rlast),
        .m_axi_rvalid(mm_rvalid),
        .m_axi_rready(mm_rready),
        .m_axi_awaddr(s2_awaddr),
        .m_axi_awlen(s2_awlen),
        .m_axi_awvalid(s2_awvalid),
        .m_axi_awready(s2_awready),
        .m_axi_wdata(s2_wdata),
        .m_axi_wstrb(s2_wstrb),
        .m_axi_wlast(s2_wlast),
        .m_axi_wvalid(s2_wvalid),
        .m_axi_wready(s2_wready),
        .m_axi_bresp(s2_bresp),
        .m_axi_bvalid(s2_bvalid),
        .m_axi_bready(s2_bready),
        .m_axi_q_araddr(sg_araddr),
        .m_axi_q_arlen(sg_arlen),
        .m_axi_q_arvalid(sg_arvalid),
        .m_axi_q_arready(sg_arready),
        .m_axi_q_rdata(sg_rdata),
        .m_axi_q_rresp(sg_rresp),
        .m_axi_q_rlast(sg_rlast),
        .m_axi_q_rvalid(sg_rvalid),
        .m_axi_q_rready(sg_rready),
        .m_axi_q_awaddr(sg_awaddr),
        .m_axi_q_awlen(sg_awlen),
        .m_axi_q_awvalid(sg_awvalid),
        .m_axi_q_awready(sg_awready),
        .m_axi_q_wdata(sg_wdata),
        .m_axi_q_wstrb(sg_wstrb),
        .m_axi_q_wlast(sg_wlast),
        .m_axi_q_wvalid(sg_wvalid),
        .m_axi_q_wready(sg_wready),
        .m_axi_q_bresp(sg_bresp),
        .m_axi_q_bvalid(sg_bvalid),
        .m_axi_q_bready(sg_bready)
    );
`elsif LITE_BENCH
    axidmaz_lite_core #(
`include "sg_params.vh"
    ) dut (
        .clk(clk), .rst_n(rst_n), .s_axil_wstrb(4'hf),
        .s_axil_awaddr(awaddr),
        .s_axil_awvalid(awvalid),
        .s_axil_awready(awready),
        .s_axil_wdata(wdata),
        .s_axil_wvalid(wvalid),
        .s_axil_wready(wready),
        .s_axil_bvalid(bvalid),
        .s_axil_bready(bready),
        .s_axil_bresp(bresp_l),
        .s_axil_araddr(araddr),
        .s_axil_arvalid(arvalid),
        .s_axil_arready(arready),
        .s_axil_rdata(rdata_l),
        .s_axil_rvalid(rvalid_l),
        .s_axil_rready(rready),
        .s_axil_rresp(rresp_l),
        .m_axis_tdata(tx_tdata), .m_axis_tkeep(tx_tkeep),
        .m_axis_tvalid(tx_tvalid),
        .m_axis_tlast(tx_tlast), .m_axis_tuser(),
        .m_axis_tready(tx_tready),
        .s_axis_tdata(rx_tdata), .s_axis_tkeep(1'b1),
        .s_axis_tvalid(rx_tvalid),
        .s_axis_tlast(rx_tlast),
        .s_axis_tready(rx_tready),
        .s_axis_tuser(1'b0),
        .m_axi_araddr(sg_araddr),
        .m_axi_arlen(sg_arlen),
        .m_axi_arvalid(sg_arvalid),
        .m_axi_arready(sg_arready),
        .m_axi_rdata(sg_rdata),
        .m_axi_rresp(sg_rresp),
        .m_axi_rlast(sg_rlast),
        .m_axi_rvalid(sg_rvalid),
        .m_axi_rready(sg_rready),
        .m_axi_awaddr(sg_awaddr),
        .m_axi_awlen(sg_awlen),
        .m_axi_awvalid(sg_awvalid),
        .m_axi_awready(sg_awready),
        .m_axi_wdata(sg_wdata),
        .m_axi_wstrb(sg_wstrb),
        .m_axi_wlast(sg_wlast),
        .m_axi_wvalid(sg_wvalid),
        .m_axi_wready(sg_wready),
        .m_axi_bresp(sg_bresp),
        .m_axi_bvalid(sg_bvalid),
        .m_axi_bready(sg_bready)
    );
    assign mm_arvalid = 1'b0;
    assign mm_rready = 1'b0;
    assign s2_awvalid = 1'b0;
    assign s2_wvalid = 1'b0;
    assign s2_bready = 1'b0;
`else
    axi_dma_0 dut (
`ifdef MCDMA_BENCH
        .s_axi_lite_aclk(clk), .s_axi_aclk(clk), .axi_resetn(rst_n),
        .s_axi_lite_awaddr(awaddr[11:0]), .s_axi_lite_araddr(araddr[11:0]),
        .s_axis_s2mm_tuser(16'd0), .s_axis_s2mm_tid(8'd0), .s_axis_s2mm_tdest(4'd0),
`else
        .s_axi_lite_aclk(clk), .m_axi_sg_aclk(clk), .m_axi_mm2s_aclk(clk), .m_axi_s2mm_aclk(clk), .axi_resetn(rst_n),
        .s_axi_lite_awaddr(awaddr[9:0]), .s_axi_lite_araddr(araddr[9:0]),
`endif
        .s_axi_lite_awvalid(awvalid), .s_axi_lite_awready(awready),
        .s_axi_lite_wvalid(wvalid), .s_axi_lite_wready(wready), .s_axi_lite_wdata(wdata),
        .s_axi_lite_bresp(bresp_l), .s_axi_lite_bvalid(bvalid), .s_axi_lite_bready(bready),
        .s_axi_lite_arvalid(arvalid), .s_axi_lite_arready(arready),
        .s_axi_lite_rvalid(rvalid_l), .s_axi_lite_rready(rready), .s_axi_lite_rdata(rdata_l), .s_axi_lite_rresp(rresp_l),
        .m_axi_sg_awaddr(sg_awaddr), .m_axi_sg_awlen(sg_awlen), .m_axi_sg_awsize(), .m_axi_sg_awburst(), .m_axi_sg_awprot(),
        .m_axi_sg_awcache(), .m_axi_sg_awvalid(sg_awvalid), .m_axi_sg_awready(sg_awready), .m_axi_sg_wdata(sg_wdata),
        .m_axi_sg_wstrb(sg_wstrb), .m_axi_sg_wlast(sg_wlast), .m_axi_sg_wvalid(sg_wvalid), .m_axi_sg_wready(sg_wready),
        .m_axi_sg_bresp(sg_bresp), .m_axi_sg_bvalid(sg_bvalid), .m_axi_sg_bready(sg_bready),
        .m_axi_sg_araddr(sg_araddr), .m_axi_sg_arlen(sg_arlen), .m_axi_sg_arsize(), .m_axi_sg_arburst(), .m_axi_sg_arprot(),
        .m_axi_sg_arcache(), .m_axi_sg_arvalid(sg_arvalid), .m_axi_sg_arready(sg_arready), .m_axi_sg_rdata(sg_rdata),
        .m_axi_sg_rresp(sg_rresp), .m_axi_sg_rlast(sg_rlast), .m_axi_sg_rvalid(sg_rvalid), .m_axi_sg_rready(sg_rready),
        .m_axi_mm2s_araddr(mm_araddr), .m_axi_mm2s_arlen(mm_arlen), .m_axi_mm2s_arsize(), .m_axi_mm2s_arburst(),
        .m_axi_mm2s_arprot(), .m_axi_mm2s_arcache(), .m_axi_mm2s_arvalid(mm_arvalid), .m_axi_mm2s_arready(mm_arready),
        .m_axi_mm2s_rdata(mm_rdata), .m_axi_mm2s_rresp(mm_rresp), .m_axi_mm2s_rlast(mm_rlast), .m_axi_mm2s_rvalid(mm_rvalid),
        .m_axi_mm2s_rready(mm_rready), .mm2s_prmry_reset_out_n(),
        .m_axis_mm2s_tdata(tx_tdata), .m_axis_mm2s_tkeep(tx_tkeep), .m_axis_mm2s_tvalid(tx_tvalid),
        .m_axis_mm2s_tready(tx_tready), .m_axis_mm2s_tlast(tx_tlast),
        .m_axi_s2mm_awaddr(s2_awaddr), .m_axi_s2mm_awlen(s2_awlen), .m_axi_s2mm_awsize(), .m_axi_s2mm_awburst(),
        .m_axi_s2mm_awprot(), .m_axi_s2mm_awcache(), .m_axi_s2mm_awvalid(s2_awvalid), .m_axi_s2mm_awready(s2_awready),
        .m_axi_s2mm_wdata(s2_wdata), .m_axi_s2mm_wstrb(s2_wstrb), .m_axi_s2mm_wlast(s2_wlast), .m_axi_s2mm_wvalid(s2_wvalid),
        .m_axi_s2mm_wready(s2_wready), .m_axi_s2mm_bresp(s2_bresp), .m_axi_s2mm_bvalid(s2_bvalid), .m_axi_s2mm_bready(s2_bready),
        .s2mm_prmry_reset_out_n(),
        .s_axis_s2mm_tdata(rx_tdata), .s_axis_s2mm_tkeep(1'b1), .s_axis_s2mm_tvalid(rx_tvalid),
        .s_axis_s2mm_tready(rx_tready), .s_axis_s2mm_tlast(rx_tlast)
    );

`endif

    logic [2:0] rwant, rgnt, wgnt, wwant;
    mem_port #(1, 1) p_sg (clk, rst_n, sg_araddr, sg_arlen, sg_arvalid, sg_arready, sg_rdata, sg_rresp, sg_rlast, sg_rvalid,
        sg_rready, sg_awaddr, sg_awlen, sg_awvalid, sg_awready, sg_wdata, sg_wstrb, sg_wlast, sg_wvalid, sg_wready,
        sg_bresp, sg_bvalid, sg_bready, rwant[0], rgnt[0], wgnt[0]);
    mem_port #(1, 0) p_mm (clk, rst_n, mm_araddr, mm_arlen, mm_arvalid, mm_arready, mm_rdata, mm_rresp, mm_rlast, mm_rvalid,
        mm_rready, 32'd0, 8'd0, 1'b0, , 32'd0, 4'd0, 1'b0, 1'b0, , , , 1'b1, rwant[1], rgnt[1], wgnt[1]);
    mem_port #(0, 1) p_s2 (clk, rst_n, 32'd0, 8'd0, 1'b0, , , , , , 1'b1, s2_awaddr, s2_awlen, s2_awvalid, s2_awready,
        s2_wdata, s2_wstrb, s2_wlast, s2_wvalid, s2_wready, s2_bresp, s2_bvalid, s2_bready, rwant[2], rgnt[2], wgnt[2]);
    // One shared 32-bit R beat and one shared W beat per clock.
    // Leave a selected R beat parked while its master is stalled.
    logic [2:0] raccept, rheld = 0;
    int rr_r = 0, rr_w = 0;
    assign raccept = {1'b0, mm_rready, sg_rready};
    assign wwant = {s2_wvalid, 1'b0, sg_wvalid};
    function automatic logic [2:0] pick(input logic [2:0] want, input int first);
        for (int i = 0; i < 3; i++)
            if (want[(first + i) % 3]) return 3'b1 << ((first + i) % 3);
        return 3'b0;
    endfunction
    assign rgnt = rheld != 0 ? rheld : pick(rwant, rr_r);
    assign wgnt = pick(wwant, rr_w);
    always @(posedge clk) begin
        if (!rst_n) begin
            rheld <= 0;
            rr_r <= 0;
            rr_w <= 0;
        end else begin
            rheld <= (rgnt & raccept) != 0 ? 3'b0 : rgnt;
            for (int port = 0; port < 3; port++) begin
                if (rgnt[port] && raccept[port]) rr_r <= (port + 1) % 3;
                if (wgnt[port]) rr_w <= (port + 1) % 3;
            end
        end
    end

    task automatic lw(input logic [15:0] addr, input logic [31:0] data);
        @(negedge clk);
        awaddr = addr; wdata = data; awvalid = 1; wvalid = 1; bready = 1;
        fork
            begin do @(posedge clk); while (!awready); @(negedge clk); awvalid = 0; end
            begin do @(posedge clk); while (!wready); @(negedge clk); wvalid = 0; end
        join
        do @(posedge clk); while (!bvalid);
        if (bresp_l !== 0) $fatal(1, "AXI-Lite write %h: response %h", addr, bresp_l);
        @(negedge clk); bready = 0;
    endtask
    task automatic lr(input logic [15:0] addr, output logic [31:0] data);
        @(negedge clk);
        araddr = addr; arvalid = 1; rready = 1;
        do @(posedge clk); while (!arready);
        @(negedge clk); arvalid = 0;
        do @(posedge clk); while (!rvalid_l);
        if (rresp_l !== 0) $fatal(1, "AXI-Lite read %h: response %h", addr, rresp_l);
        data = rdata_l;
        @(negedge clk); rready = 0;
    endtask

    localparam int LOG2 = 5, ENTRIES = 1 << LOG2, MAX_SEGMENTS = 4, POSTED = 28;
    localparam int GUARD = 8;
    localparam byte unsigned CANARY = 8'hbc;
    localparam int WARM = 8000, MEASURE = 48000, POLL = 100;
    int plen;
    int segments = MAX_SEGMENTS;
    int lengths[MAX_SEGMENTS];
    int capacities[MAX_SEGMENTS];
    int offsets[MAX_SEGMENTS];
    bit enabled[2];
    int prod[2], done[2];
    int pos[2], packets[2], stream_bytes[2];
    localparam int TX = 0, RX = 1;
    bit rx_armed;
    wire [1:0] xfer = {rx_tvalid && rx_tready, tx_tvalid && tx_tready};

    function automatic int sq(input int dir);
        return dir == TX ? 'h1000 : 'h3000;
    endfunction
    function automatic int cq(input int dir);
        return dir == TX ? 'h2000 : 'h4000;
    endfunction
    function automatic int bdp(input int dir, input int seq);
        return sq(dir) + (seq % ENTRIES) * 64;
    endfunction
    function automatic int payload(input int dir, input int seq);
        return (dir == TX ? 'h10000 : 'h40000) + (seq % ENTRIES) * 2048 + GUARD;
    endfunction
    function automatic byte unsigned pattern(input int dir, input int seq, input int off);
        return byte'(dir * 31 + seq * 7 + off * 3 + (off >> 8) * 5);
    endfunction
    assign rx_tvalid = rst_n && rx_armed && enabled[RX] && packets[RX] * segments < prod[RX];
    assign rx_tdata = pattern(RX, packets[RX], pos[RX]);
    assign rx_tlast = pos[RX] == plen - 1;
    always @(posedge clk) begin
        for (int dir = TX; dir <= RX; dir++) begin
            if (!rst_n) begin
                stream_bytes[dir] <= 0;
                packets[dir] <= 0;
                pos[dir] <= 0;
            end else if (xfer[dir]) begin
                if (dir == TX &&
                    (tx_tlast !== (pos[dir] == plen - 1) || tx_tkeep !== 1'b1 ||
                     tx_tdata !== pattern(dir, packets[dir], pos[dir])))
                    $fatal(1, "TX stream packet %0d byte %0d: data %h keep %b last %b",
                           packets[dir], pos[dir], tx_tdata, tx_tkeep, tx_tlast);
                stream_bytes[dir] <= stream_bytes[dir] + 1;
                pos[dir] <= pos[dir] == plen - 1 ? 0 : pos[dir] + 1;
                if (pos[dir] == plen - 1) packets[dir] <= packets[dir] + 1;
            end
        end
    end

`ifdef AXDZ_BENCH
    function automatic logic [15:0] qreg(input int dir, input logic [15:0] reg_off);
        return 16'(AXDZ_QUEUE_BASE + dir * AXDZ_QUEUE_STRIDE + reg_off);
    endfunction
`endif

`ifdef MCDMA_BENCH
    function automatic logic [15:0] mcdma_reg(input int dir, input logic [15:0] reg_off);
        return (dir == RX ? 16'h0500 : 16'h0000) + reg_off;
    endfunction
`endif

`ifndef AXDZ_BENCH
    function automatic int bd_status(input int dir);
`ifdef MCDMA_BENCH
        return dir == TX ? 'h1c : 'h18;
`else
        return 'h1c;
`endif
    endfunction
`endif

`ifdef LITE_BENCH
    function automatic logic [15:0] lite_reg(input int dir, input logic [7:0] reg_off);
        return 16'(AXDZ_LITE_CHAN_BASE + dir * AXDZ_LITE_CHAN_STRIDE + reg_off);
    endfunction
`endif

    task automatic setup(input int dir);
        logic [31:0] status;
`ifdef AXDZ_BENCH
        for (int off = 0; off < ENTRIES * 32; off += 4) begin
            memp::wr32(sq(dir) + off, 0);
            memp::wr32(cq(dir) + off, 0);
        end
        for (int off = 0; off < 64; off += 4) memp::wr32('h5000 + dir * 64 + off, 0);
        lw(qreg(dir, AXDZ_QREG_SQ_BASE_LO), sq(dir));
        lw(qreg(dir, AXDZ_QREG_CQ_BASE_LO), cq(dir));
        lw(qreg(dir, AXDZ_QREG_STATUS_ADDR_LO), 'h5000 + dir * 64);
        lw(qreg(dir, AXDZ_QREG_RING_SIZE), LOG2 | (LOG2 << 8));
        lw(qreg(dir, AXDZ_QREG_Q_CFG), int'(dir == RX) << AXDZ_Q_CFG_RX_POLICY_LSB);
        lw(qreg(dir, AXDZ_QREG_Q_CMD), AXDZ_QCMD_CONFIGURE);
        lw(qreg(dir, AXDZ_QREG_Q_CMD), AXDZ_QCMD_ENABLE);
        lr(qreg(dir, AXDZ_QREG_Q_STATUS), status);
        if ((status & 'h107) !== AXDZ_QSTATE_RUNNING) $fatal(1, "queue %0d Q_STATUS %h", dir, status);
`elsif LITE_BENCH
        for (int i = 0; i < ENTRIES; i++) begin
            for (int off = 0; off < 16; off += 4) memp::wr32(bdp(dir, i) + off, 0);
        end
        lw(lite_reg(dir, AXDZ_LITE_CREG_RING_BASE), sq(dir));
        lw(lite_reg(dir, AXDZ_LITE_CREG_CMD), AXDZ_LITE_QCMD_CONFIGURE);
        lw(lite_reg(dir, AXDZ_LITE_CREG_CMD), AXDZ_LITE_QCMD_ENABLE);
        lr(lite_reg(dir, AXDZ_LITE_CREG_STATUS), status);
        if (status[2:0] !== AXDZ_LITE_QSTATE_RUNNING[2:0]) $fatal(1, "Lite queue %0d status %h", dir, status);
`else
        for (int i = 0; i < ENTRIES; i++) begin
            for (int off = 0; off < 64; off += 4) memp::wr32(bdp(dir, i) + off, 0);
            memp::wr32(bdp(dir, i), bdp(dir, i + 1));
            memp::wr32(bdp(dir, i) + 8, payload(dir, i));
        end
`ifdef MCDMA_BENCH
        lw(mcdma_reg(dir, 'h48), sq(dir));           // channel 1 CURDESC
        lw(mcdma_reg(dir, 'h08), 1);                 // channel enable
        lw(mcdma_reg(dir, 'h40), 32'h0001_0001);      // channel RS, threshold 1
        lw(mcdma_reg(dir, 'h00), 1);                 // common RS
`else
        lw(dir == TX ? 'h08 : 'h38, sq(dir));
        lw(dir == TX ? 'h00 : 'h30, 32'h0001_0001);
`endif
`endif
    endtask

    task automatic post_packet(input int dir);
        for (int k = 0; k < segments; k++) begin
            int seq, addr, desc, size;
            seq = prod[dir] + k;
            addr = payload(dir, seq);
            size = dir == TX ? lengths[k] : capacities[k];
            if (dir == TX)
                for (int i = 0; i < size; i++)
                    memp::mem[addr+i] = pattern(dir, seq / segments, offsets[k] + i);
            else
                for (int i = -GUARD; i < size + GUARD; i++) memp::mem[addr+i] = CANARY;
`ifdef AXDZ_BENCH
            desc = sq(dir) + (seq % ENTRIES) * 32;
            memp::wr32(desc + (dir == RX ? AXDZ_PKT_SQ_DST_ADDR_OFF : AXDZ_PKT_SQ_SRC_ADDR_OFF), addr);
            memp::wr32(desc + AXDZ_PKT_SQ_LENGTH_OFF, size);
            memp::wr32(desc + AXDZ_PKT_SQ_COOKIE_OFF, 32'h50990000 + seq);
            memp::wr32(desc + AXDZ_PKT_SQ_CONTROL_OFF, AXDZ_OPCODE_PKT |
                      ((dir == TX && k == 0) << AXDZ_PKT_SQ_CONTROL_SOP_LSB) |
                      ((dir == TX && k == segments-1) << AXDZ_PKT_SQ_CONTROL_EOP_LSB));
`elsif LITE_BENCH
            desc = bdp(dir, seq);
            memp::wr32(desc + AXDZ_LITE_DESC_BUFFER_ADDR_OFF, addr);
            memp::wr32(desc + AXDZ_LITE_DESC_CONTROL_OFF, size);
            memp::wr32(desc + AXDZ_LITE_DESC_SW_COOKIE_OFF, 32'h50990000 + seq);
            memp::wr32(desc + AXDZ_LITE_DESC_RESULT_OFF, 32'hffffffff);
`else
            desc = bdp(dir, seq);
`ifdef MCDMA_BENCH
            memp::wr32(desc + 'h14, size | ((dir == TX && k == 0) << 31) |
                       ((dir == TX && k == segments-1) << 30));
`else
            memp::wr32(desc + 'h18, size | ((dir == TX && k == 0) << 27) |
                       ((dir == TX && k == segments-1) << 26));
`endif
            memp::wr32(desc + bd_status(dir), 0);
`endif
        end
        prod[dir] += segments;
    endtask

    task automatic reclaim(input int dir);
        int old, published, k, addr, desc;
        logic [31:0] status, actual, flags;
        old = done[dir];
`ifdef AXDZ_BENCH
        lr(qreg(dir, AXDZ_QREG_CQ_PRODUCER), status);
        published = status;
        if (published < done[dir] || published > prod[dir])
            $fatal(1, "queue %0d CQ producer %0d, done %0d, posted %0d", dir, published, done[dir], prod[dir]);
`elsif LITE_BENCH
        lr(lite_reg(dir, AXDZ_LITE_CREG_DONE), status);
        published = status[15:0];
        if (published < done[dir] || published > prod[dir])
            $fatal(1, "Lite queue %0d DONE %0d, done %0d, posted %0d", dir, published, done[dir], prod[dir]);
`else
        published = prod[dir];
`endif
        while (done[dir] < published) begin
            k = done[dir] % segments;
            flags = (k == segments-1 ? 2 : 0) | (k == 0 ? 1 : 0);
`ifdef AXDZ_BENCH
            desc = cq(dir) + (done[dir] % ENTRIES) * 32;
            status = memp::rd32(desc + AXDZ_PKT_CQ_STATUS_OFF);
            actual = memp::rd32(desc + AXDZ_PKT_CQ_ACTUAL_BYTES_OFF);
            if ((status & 'hff3f) !== flags ||
                memp::rd32(desc + AXDZ_PKT_CQ_COOKIE_OFF) !== 32'h50990000 + done[dir] ||
                memp::rd32(desc + AXDZ_PKT_CQ_SQ_SEQ_OFF) !== done[dir] ||
                memp::rd32(desc + AXDZ_PKT_CQ_CQ_SEQ_OFF) !== done[dir] ||
                (k == segments-1 && memp::rd32(desc + AXDZ_PKT_CQ_PACKET_BYTES_OFF) !== plen))
                $fatal(1, "queue %0d CQ entry %0d: status %h flags %h", dir, done[dir], status, flags);
`elsif LITE_BENCH
            desc = bdp(dir, done[dir]);
            status = memp::rd32(desc + AXDZ_LITE_DESC_RESULT_OFF);
            actual = {16'd0, status[15:0]};
            if (status[31:16] !== 0 ||
                memp::rd32(desc + AXDZ_LITE_DESC_SW_COOKIE_OFF) !== 32'h50990000 + done[dir])
                $fatal(1, "Lite queue %0d BD %0d: result %h", dir, done[dir], status);
`else
            status = memp::rd32(bdp(dir, done[dir]) + bd_status(dir));
            if (status[31] == 0) break;
            actual = {21'd0, status[10:0]};
            if (status[30:28] !== 0 || (dir == RX && status[27:26] !== {flags[0], flags[1]}))
                $fatal(1, "queue %0d BD %0d: status %h flags %h", dir, done[dir], status, flags);
`endif
            if (actual !== lengths[k])
                $fatal(1, "queue %0d descriptor %0d: length %0d expected %0d", dir, done[dir], actual, lengths[k]);
            if (dir == RX) begin
                addr = payload(dir, done[dir]);
                for (int i = 0; i < lengths[k]; i++)
                    if (memp::mem[addr+i] !== pattern(dir, done[dir] / segments, offsets[k] + i))
                        $fatal(1, "RX descriptor %0d byte %0d: data %h", done[dir], i, memp::mem[addr+i]);
                for (int i = -GUARD; i < capacities[k] + GUARD; i++)
                    if ((i < 0 || i >= lengths[k]) && memp::mem[addr+i] !== CANARY)
                        $fatal(1, "RX descriptor %0d byte %0d: guard changed", done[dir], i);
            end
            done[dir]++;
        end
`ifdef AXDZ_BENCH
        if (done[dir] != old) lw(qreg(dir, AXDZ_QREG_CQ_CONSUMER), done[dir]);
`endif
    endtask

    task automatic pump(input bit repost);
        for (int dir = TX; dir <= RX; dir++) begin
            if (!enabled[dir]) continue;
            reclaim(dir);
            if (repost && prod[dir] + segments - done[dir] <= POSTED) begin
                while (prod[dir] + segments - done[dir] <= POSTED) post_packet(dir);
`ifdef AXDZ_BENCH
                lw(qreg(dir, AXDZ_QREG_SQ_PRODUCER), prod[dir]);
`elsif LITE_BENCH
                lw(lite_reg(dir, AXDZ_LITE_CREG_PROD), prod[dir]);
`elsif MCDMA_BENCH
                lw(mcdma_reg(dir, 'h50), bdp(dir, prod[dir] - 1));
`else
                lw(dir == TX ? 'h10 : 'h40, bdp(dir, prod[dir] - 1));
`endif
                if (dir == RX) rx_armed = 1;
            end
        end
    endtask

    task automatic run_case(input int latency, input int bytes, input int mode);
        int before_bytes[2], rate_bytes[2];
        longint start, next_poll;
        logic [31:0] status;
        @(negedge clk); rst_n = 0;
        rx_armed = 0;
        enabled[TX] = (mode != 1);
        enabled[RX] = (mode != 0);
        prod = '{0, 0}; done = '{0, 0};
        memp::lat = latency;
        plen = bytes;
        lengths = bytes == 1514 ? '{256, 384, 512, 362} : '{8, 12, 16, 24};
        offsets[0] = 0;
        for (int k = 1; k < segments; k++) offsets[k] = offsets[k-1] + lengths[k-1];
        capacities = lengths;
        if (segments == 1) begin
            lengths[0] = bytes;
            capacities[0] = ((bytes + 3) & ~3) + 16;
        end else begin
            capacities[segments-1] = bytes == 1514 ? 512 : 32;
        end
        repeat (32) @(negedge clk);
        rst_n = 1;
        repeat (32) @(negedge clk);
        for (int dir = TX; dir <= RX; dir++)
            if (enabled[dir]) setup(dir);
        start = cycles;
        fork
            begin
                repeat (WARM) @(negedge clk);
                before_bytes[TX] = stream_bytes[TX]; before_bytes[RX] = stream_bytes[RX];
                repeat (MEASURE) @(negedge clk);
                rate_bytes[TX] = stream_bytes[TX] - before_bytes[TX];
                rate_bytes[RX] = stream_bytes[RX] - before_bytes[RX];
            end
            begin
                for (next_poll = start; next_poll < start + WARM + MEASURE; next_poll += POLL) begin
                    while (cycles < next_poll) @(negedge clk);
                    pump(1);
                    if (cycles > next_poll + POLL) $fatal(1, "driver exceeded poll interval");
                end
            end
        join
        // AMD can write back its last TX descriptor before its stream FIFO
        // has emitted the end of that packet.
        while (done[TX] != prod[TX] || done[RX] != prod[RX] ||
               packets[TX] * segments != prod[TX] || packets[RX] * segments != prod[RX]) begin
            pump(0);
            repeat (POLL) @(negedge clk);
            if (cycles > start + WARM + MEASURE + 100_000)
                $fatal(1, "drain timeout: TX %0d/%0d RX %0d/%0d", done[TX], prod[TX], done[RX], prod[RX]);
        end
        for (int dir = TX; dir <= RX; dir++) begin
            if (!enabled[dir]) continue;
            if (done[dir] < (segments == 1 ? ENTRIES + 1 : 2 * ENTRIES) || packets[dir] * segments != done[dir] || pos[dir] != 0)
                $fatal(1, "queue %0d: %0d completed descriptors, %0d stream packets, %0d remainder",
                       dir, done[dir], packets[dir], pos[dir]);
`ifdef AXDZ_BENCH
            lr(qreg(dir, AXDZ_QREG_Q_STATUS), status);
            if ((status & 'h107) !== AXDZ_QSTATE_RUNNING) $fatal(1, "queue %0d Q_STATUS %h", dir, status);
`elsif LITE_BENCH
            lr(lite_reg(dir, AXDZ_LITE_CREG_STATUS), status);
            if (status[2:0] !== AXDZ_LITE_QSTATE_RUNNING[2:0]) $fatal(1, "Lite queue %0d status %h", dir, status);
`elsif MCDMA_BENCH
            lr(mcdma_reg(dir, 'h10), status);
            if ((status & 'h77) !== 0) $fatal(1, "channel %0d MCDMA error %h", dir, status);
            if (dir == RX) begin
                lr(mcdma_reg(dir, 'h58), status);
                if (status !== 0) $fatal(1, "MCDMA dropped %0d RX packets", status);
            end
`else
            lr(dir == TX ? 'h04 : 'h34, status);
            if ((status & 'h770) !== 0) $fatal(1, "queue %0d DMA status %h", dir, status);
`endif
        end
        $display("SG_RESULT latency=%0d bytes=%0d mode=%0d clocks=%0d tx_bytes=%0d rx_bytes=%0d tx=%.5f rx=%.5f completed=%0d/%0d",
                 latency, bytes, mode, MEASURE, rate_bytes[TX], rate_bytes[RX],
                 real'(rate_bytes[TX]) / MEASURE, real'(rate_bytes[RX]) / MEASURE, done[TX], done[RX]);
    endtask

    initial begin
        int latency, bytes, mode;
        latency = -1; bytes = 0; mode = -1;
        void'($value$plusargs("SEGMENTS_%d", segments));
        if (segments != 1 && segments != MAX_SEGMENTS) $fatal(1, "unsupported segment count %0d", segments);
        void'($value$plusargs("LAT_%d", latency));
        void'($value$plusargs("BYTES_%d", bytes));
        void'($value$plusargs("MODE_%d", mode));
        for (int lat = 0; lat <= 64; lat += 32)
            if (latency < 0 || latency == lat)
                for (int size = 60; size <= 1514; size += 1454)
                    if (bytes == 0 || bytes == size)
                        for (int work = 0; work <= 2; work++)
                            if (mode < 0 || mode == work) run_case(lat, size, work);
        $display("SG_PASS");
        $finish;
    end
    initial begin
        #30ms;
        $fatal(1, "benchmark timeout");
    end
endmodule
