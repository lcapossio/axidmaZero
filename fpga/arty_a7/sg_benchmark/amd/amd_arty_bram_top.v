// axidmaZero - matched-burst Arty BRAM benchmark
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0

module amd_arty_bram_top (
    input  wire       CLK100MHZ,
    input  wire       BTN0,
    output wire [3:0] LED
);

    // ---- reset: power-on and BTN0, synchronous release ----
    reg [1:0] btn_sync = 2'b00;
    reg [7:0] por_cnt  = 8'd0;
    reg       rst_n    = 1'b0;

    always @(posedge CLK100MHZ) begin
        btn_sync <= {btn_sync[0], BTN0};
        if (btn_sync[1])
            por_cnt <= 8'd0;
        else if (!por_cnt[7])
            por_cnt <= por_cnt + 8'd1;
        rst_n <= por_cnt[7];
    end

    // ---- fcapz JTAG-to-AXI bridge ----
    wire [31:0] awaddr, araddr, wdata, rdata;
    wire [7:0]  awlen, arlen;
    wire [2:0]  awsize, arsize, awprot, arprot;
    wire        rlast;
    wire [1:0]  awburst, arburst, bresp, rresp;
    wire [3:0]  wstrb;
    wire        awvalid, awready, wvalid, wready, wlast, bvalid, bready;
    wire        arvalid, arready, rvalid, rready;

    fcapz_ejtagaxi_xilinx7 #(
        .ADDR_W(32), .DATA_W(32),
        .FIFO_DEPTH(16), .CMD_FIFO_DEPTH(16), .RESP_FIFO_DEPTH(16),
        .CMD_FIFO_MEMORY_TYPE("distributed"),
        .TIMEOUT(4096), .DEBUG_EN(0)
    ) u_bridge (
        .axi_clk(CLK100MHZ), .axi_rst(!rst_n),
        .m_axi_awaddr(awaddr), .m_axi_awlen(awlen), .m_axi_awsize(awsize),
        .m_axi_awburst(awburst), .m_axi_awvalid(awvalid), .m_axi_awready(awready),
        .m_axi_awprot(awprot),
        .m_axi_wdata(wdata), .m_axi_wstrb(wstrb), .m_axi_wvalid(wvalid),
        .m_axi_wready(wready), .m_axi_wlast(wlast),
        .m_axi_bresp(bresp), .m_axi_bvalid(bvalid), .m_axi_bready(bready),
        .m_axi_araddr(araddr), .m_axi_arlen(arlen), .m_axi_arsize(arsize),
        .m_axi_arburst(arburst), .m_axi_arvalid(arvalid), .m_axi_arready(arready),
        .m_axi_arprot(arprot),
        .m_axi_rdata(rdata), .m_axi_rresp(rresp), .m_axi_rvalid(rvalid),
        .m_axi_rready(rready), .m_axi_rlast(rlast)
    );


    localparam ADDR_BITS = 32, DW = 32, DWB = 4, STB = 1, NUM_VECTORS = 1;
    wire tx_tvalid, tx_tready, tx_tlast, tx_tuser, irq;
    wire [31:0] tx_tdata;
    wire [3:0] tx_tkeep;
    assign LED = {stress_error!=0, stress_done, stress_run, rst_n};

    localparam [1:0] H_IDLE=0, H_CSR=1, H_MEM=2, H_DATA=3;
    reg [1:0] hstate, bank;
    reg [31:0] haddr;
    reg [7:0] hleft;
    wire [1:0] requested_bank = araddr[17:16];
    wire csr_arready, csr_rvalid;
    wire [31:0] csr_rdata;
    wire [1:0] csr_rresp;
    wire qr_ready, pr_ready;
    wire [31:0] qr_data, pr_data;

    assign arready = hstate == H_IDLE && (requested_bank != 0 || (!stress_run && csr_arready));
    assign rvalid = (hstate == H_CSR && !stress_run && csr_rvalid) || hstate == H_DATA;
    assign rlast = hleft == 0;
    assign rdata = hstate == H_CSR ? csr_rdata : bank == 1 ? qr_data : bank == 2 ? pr_data : monitor_hold;
    assign rresp = hstate == H_CSR ? csr_rresp : 2'b00;
    always @(posedge CLK100MHZ) begin
        if (!rst_n) begin
            hstate <= H_IDLE;
            haddr <= 0;
            hleft <= 0;
            bank <= 0;
        end else begin
            case (hstate)
                H_IDLE: if (arready && arvalid) begin
                    bank <= requested_bank;
                    haddr <= araddr;
                    hleft <= arlen;
                    hstate <= requested_bank == 0 ? H_CSR : H_MEM;
                end
                H_CSR: if (csr_rvalid && rready) hstate <= H_IDLE;
                H_MEM: if ((bank == 1 && qr_ready) || (bank == 2 && pr_ready) || bank == 3)
                    hstate <= H_DATA;
                H_DATA: if (rready) begin
                    hleft <= hleft - 1'b1;
                    haddr <= haddr + 4;
                    hstate <= hleft == 0 ? H_IDLE : H_MEM;
                end
            endcase
        end
    end
    wire [ADDR_BITS-1:0] m_axi_araddr;
    wire [7:0] m_axi_arlen;
    wire [2:0] m_axi_arsize;
    wire  m_axi_arvalid;
    wire  m_axi_arready;
    wire [DW-1:0] m_axi_rdata;
    wire [1:0] m_axi_rresp;
    wire  m_axi_rlast;
    wire  m_axi_rvalid;
    wire  m_axi_rready;
    wire [ADDR_BITS-1:0] m_axi_awaddr;
    wire [7:0] m_axi_awlen;
    wire [2:0] m_axi_awsize;
    wire  m_axi_awvalid;
    wire  m_axi_awready;
    wire [DW-1:0] m_axi_wdata;
    wire [DWB-1:0] m_axi_wstrb;
    wire  m_axi_wlast;
    wire  m_axi_wvalid;
    wire  m_axi_wready;
    wire [1:0] m_axi_bresp;
    wire  m_axi_bvalid;
    wire  m_axi_bready;
    wire [ADDR_BITS-1:0] m_axi_q_araddr;
    wire [7:0] m_axi_q_arlen;
    wire [2:0] m_axi_q_arsize;
    wire  m_axi_q_arvalid;
    wire  m_axi_q_arready;
    wire [DW-1:0] m_axi_q_rdata;
    wire [1:0] m_axi_q_rresp;
    wire  m_axi_q_rlast;
    wire  m_axi_q_rvalid;
    wire  m_axi_q_rready;
    wire [ADDR_BITS-1:0] m_axi_q_awaddr;
    wire [7:0] m_axi_q_awlen;
    wire [2:0] m_axi_q_awsize;
    wire  m_axi_q_awvalid;
    wire  m_axi_q_awready;
    wire [DW-1:0] m_axi_q_wdata;
    wire [DWB-1:0] m_axi_q_wstrb;
    wire  m_axi_q_wlast;
    wire  m_axi_q_wvalid;
    wire  m_axi_q_wready;
    wire [1:0] m_axi_q_bresp;
    wire  m_axi_q_bvalid;
    wire  m_axi_q_bready;


    wire stress_run, stress_done;
    wire [7:0] stress_error;
    wire [15:0] auto_awaddr, auto_araddr;
    wire [31:0] auto_wdata, monitor_data;
    reg [31:0] monitor_hold;
    wire auto_awvalid, auto_wvalid, auto_bready, auto_arvalid, auto_rready;
    wire core_awready, core_wready, core_bvalid;
    wire [1:0] core_bresp;
    wire q_store, p_store;
    wire [31:0] q_store_addr, p_store_addr;
    wire service_r, service_w, service_a;
    wire clear_valid, clear_ready;
    wire [31:0] clear_addr;
    assign tx_tuser = 1'b0;
    assign irq = 1'b0;
    reg [1:0] armed_start;

    assign awready = !stress_run && core_awready;
    assign wready = !stress_run && core_wready;
    assign bvalid = !stress_run && core_bvalid;
    assign bresp = core_bresp;
    wire stress_start = bvalid && bready && armed_start != 0;
    always @(posedge CLK100MHZ) begin
        if (!rst_n) armed_start <= 0;
        else begin
            if (awready && awvalid && awaddr[15:0]==16'h0010)
                armed_start <= awaddr[17:16];
            if (stress_start) armed_start <= 0;
        end
        if (hstate==H_MEM && bank==3) monitor_hold <= monitor_data;
    end
    wire bus_error = (m_axi_rvalid && m_axi_rready && m_axi_rresp!=0) ||
                     (m_axi_bvalid && m_axi_bready && m_axi_bresp!=0) ||
                     (m_axi_q_rvalid && m_axi_q_rready && m_axi_q_rresp!=0) ||
                     (m_axi_q_bvalid && m_axi_q_bready && m_axi_q_bresp!=0);
    amd_stress_engine u_stress (
        .clk(CLK100MHZ), .rst_n(rst_n), .start(stress_start), .start_mode(armed_start),
        .running(stress_run), .done(stress_done), .error_code(stress_error),
        .awaddr(auto_awaddr), .araddr(auto_araddr), .wdata(auto_wdata),
        .awvalid(auto_awvalid), .wvalid(auto_wvalid), .bready(auto_bready),
        .arvalid(auto_arvalid), .rready(auto_rready), .awready(core_awready), .wready(core_wready),
        .bvalid(core_bvalid), .arready(csr_arready), .rvalid(csr_rvalid),
        .bresp(core_bresp), .rresp(csr_rresp), .rdata(csr_rdata),
        .tx_valid(tx_tvalid), .tx_ready(tx_tready), .tx_last(tx_tlast),
        .tx_keep(tx_tkeep), .tx_error(tx_tuser),
        .q_write(q_store), .p_write(p_store), .bus_error(bus_error),
        .q_addr(q_store_addr), .p_addr(p_store_addr),
        .q_data(m_axi_q_wdata), .p_data(m_axi_wdata), .q_strb(m_axi_q_wstrb), .p_strb(m_axi_wstrb),
        .service_r(service_r), .service_w(service_w), .service_a(service_a),
        .clear_valid(clear_valid), .clear_addr(clear_addr), .clear_ready(clear_ready),
        .debug_reg(haddr[7:2]), .debug_value(monitor_data)
    );

    axi_dma_0 u_dma (
        .s_axi_lite_aclk(CLK100MHZ),
        .m_axi_sg_aclk(CLK100MHZ),
        .m_axi_mm2s_aclk(CLK100MHZ),
        .m_axi_s2mm_aclk(CLK100MHZ),
        .axi_resetn(rst_n),
        .s_axi_lite_awaddr(stress_run ? auto_awaddr[9:0] : awaddr[9:0]),
        .s_axi_lite_araddr(stress_run ? auto_araddr[9:0] : araddr[9:0]),
        .s_axi_lite_awvalid(stress_run ? auto_awvalid : awvalid),
        .s_axi_lite_wvalid(stress_run ? auto_wvalid : wvalid),
        .s_axi_lite_bready(stress_run ? auto_bready : bready),
        .s_axi_lite_arvalid(stress_run ? auto_arvalid : arvalid && hstate==H_IDLE && requested_bank==0),
        .s_axi_lite_rready(stress_run ? auto_rready : rready && hstate==H_CSR),
        .s_axi_lite_wdata(stress_run ? auto_wdata : wdata),
        .s_axi_lite_awready(core_awready),
        .s_axi_lite_wready(core_wready),
        .s_axi_lite_bvalid(core_bvalid),
        .s_axi_lite_bresp(core_bresp),
        .s_axi_lite_arready(csr_arready),
        .s_axi_lite_rvalid(csr_rvalid),
        .s_axi_lite_rdata(csr_rdata),
        .s_axi_lite_rresp(csr_rresp),
        .m_axis_mm2s_tdata(tx_tdata),
        .s_axis_s2mm_tdata(tx_tdata),
        .m_axis_mm2s_tvalid(tx_tvalid),
        .s_axis_s2mm_tvalid(tx_tvalid),
        .m_axis_mm2s_tready(tx_tready),
        .s_axis_s2mm_tready(tx_tready),
        .m_axis_mm2s_tlast(tx_tlast),
        .s_axis_s2mm_tlast(tx_tlast),
        .m_axis_mm2s_tkeep(tx_tkeep),
        .s_axis_s2mm_tkeep(tx_tkeep),
        .m_axi_sg_araddr(m_axi_q_araddr),
        .m_axi_mm2s_araddr(m_axi_araddr),
        .m_axi_sg_arlen(m_axi_q_arlen),
        .m_axi_mm2s_arlen(m_axi_arlen),
        .m_axi_sg_arsize(m_axi_q_arsize),
        .m_axi_mm2s_arsize(m_axi_arsize),
        .m_axi_sg_arvalid(m_axi_q_arvalid),
        .m_axi_mm2s_arvalid(m_axi_arvalid),
        .m_axi_sg_arready(m_axi_q_arready),
        .m_axi_mm2s_arready(m_axi_arready),
        .m_axi_sg_rdata(m_axi_q_rdata),
        .m_axi_mm2s_rdata(m_axi_rdata),
        .m_axi_sg_rresp(m_axi_q_rresp),
        .m_axi_mm2s_rresp(m_axi_rresp),
        .m_axi_sg_rlast(m_axi_q_rlast),
        .m_axi_mm2s_rlast(m_axi_rlast),
        .m_axi_sg_rvalid(m_axi_q_rvalid),
        .m_axi_mm2s_rvalid(m_axi_rvalid),
        .m_axi_sg_rready(m_axi_q_rready),
        .m_axi_mm2s_rready(m_axi_rready),
        .m_axi_sg_awaddr(m_axi_q_awaddr),
        .m_axi_s2mm_awaddr(m_axi_awaddr),
        .m_axi_sg_awlen(m_axi_q_awlen),
        .m_axi_s2mm_awlen(m_axi_awlen),
        .m_axi_sg_awsize(m_axi_q_awsize),
        .m_axi_s2mm_awsize(m_axi_awsize),
        .m_axi_sg_awvalid(m_axi_q_awvalid),
        .m_axi_s2mm_awvalid(m_axi_awvalid),
        .m_axi_sg_awready(m_axi_q_awready),
        .m_axi_s2mm_awready(m_axi_awready),
        .m_axi_sg_wdata(m_axi_q_wdata),
        .m_axi_s2mm_wdata(m_axi_wdata),
        .m_axi_sg_wstrb(m_axi_q_wstrb),
        .m_axi_s2mm_wstrb(m_axi_wstrb),
        .m_axi_sg_wlast(m_axi_q_wlast),
        .m_axi_s2mm_wlast(m_axi_wlast),
        .m_axi_sg_wvalid(m_axi_q_wvalid),
        .m_axi_s2mm_wvalid(m_axi_wvalid),
        .m_axi_sg_wready(m_axi_q_wready),
        .m_axi_s2mm_wready(m_axi_wready),
        .m_axi_sg_bresp(m_axi_q_bresp),
        .m_axi_s2mm_bresp(m_axi_bresp),
        .m_axi_sg_bvalid(m_axi_q_bvalid),
        .m_axi_s2mm_bvalid(m_axi_bvalid),
        .m_axi_sg_bready(m_axi_q_bready),
        .m_axi_s2mm_bready(m_axi_bready)
    );

    arty_full_test_ram #(.WORDS_LOG2(13), .BASE(32'h00010000),
                        .INIT("build/arty_sg/amd/q.mem")) u_q (
        .clk(CLK100MHZ), .rst_n(rst_n),
        .host_req(hstate == H_MEM && bank == 1), .host_addr(haddr),
        .host_ready(qr_ready), .host_data(qr_data),
        .store_valid(q_store), .store_addr(q_store_addr),
        .clear_valid(clear_valid), .clear_addr(clear_addr), .clear_ready(clear_ready),
        .service_r(service_r), .service_w(service_w), .service_a(service_a),
        .araddr(m_axi_q_araddr),
        .arlen(m_axi_q_arlen),
        .arsize(m_axi_q_arsize),
        .arvalid(m_axi_q_arvalid),
        .arready(m_axi_q_arready),
        .rdata(m_axi_q_rdata),
        .rresp(m_axi_q_rresp),
        .rlast(m_axi_q_rlast),
        .rvalid(m_axi_q_rvalid),
        .rready(m_axi_q_rready),
        .awaddr(m_axi_q_awaddr),
        .awlen(m_axi_q_awlen),
        .awsize(m_axi_q_awsize),
        .awvalid(m_axi_q_awvalid),
        .awready(m_axi_q_awready),
        .wdata(m_axi_q_wdata),
        .wstrb(m_axi_q_wstrb),
        .wlast(m_axi_q_wlast),
        .wvalid(m_axi_q_wvalid),
        .wready(m_axi_q_wready),
        .bresp(m_axi_q_bresp),
        .bvalid(m_axi_q_bvalid),
        .bready(m_axi_q_bready)
    );

    arty_full_test_ram #(.WORDS_LOG2(14), .BASE(32'h00020000),
                        .INIT("build/arty_sg/shared/p.mem")) u_p (
        .clk(CLK100MHZ), .rst_n(rst_n),
        .host_req(hstate == H_MEM && bank == 2), .host_addr(haddr),
        .host_ready(pr_ready), .host_data(pr_data),
        .store_valid(p_store), .store_addr(p_store_addr),
        .clear_valid(1'b0), .clear_addr(32'd0), .clear_ready(),
        .service_r(service_r), .service_w(service_w), .service_a(service_a),
        .araddr(m_axi_araddr),
        .arlen(m_axi_arlen),
        .arsize(m_axi_arsize),
        .arvalid(m_axi_arvalid),
        .arready(m_axi_arready),
        .rdata(m_axi_rdata),
        .rresp(m_axi_rresp),
        .rlast(m_axi_rlast),
        .rvalid(m_axi_rvalid),
        .rready(m_axi_rready),
        .awaddr(m_axi_awaddr),
        .awlen(m_axi_awlen),
        .awsize(m_axi_awsize),
        .awvalid(m_axi_awvalid),
        .awready(m_axi_awready),
        .wdata(m_axi_wdata),
        .wstrb(m_axi_wstrb),
        .wlast(m_axi_wlast),
        .wvalid(m_axi_wvalid),
        .wready(m_axi_wready),
        .bresp(m_axi_bresp),
        .bvalid(m_axi_bvalid),
        .bready(m_axi_bready)
    );
endmodule
