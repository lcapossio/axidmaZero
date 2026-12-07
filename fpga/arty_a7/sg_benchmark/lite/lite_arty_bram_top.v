// axidmaZero - matched-burst Arty BRAM benchmark
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0

module lite_arty_bram_top (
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


    localparam ADDR_BITS = 32, DW = 32, DWB = 4, STB = 4, NUM_VECTORS = 1;
    wire tx_tvalid, tx_tready, tx_tlast, tx_tuser, irq;
    wire [8*STB-1:0] tx_tdata;
    wire [STB-1:0] tx_tkeep;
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
    assign tx_tuser = 1'b0;
    reg [1:0] armed_start;

    assign awready = !stress_run && core_awready;
    assign wready = !stress_run && core_wready;
    assign bvalid = !stress_run && core_bvalid;
    assign bresp = core_bresp;
    wire stress_start = bvalid && bready && armed_start != 0;
    always @(posedge CLK100MHZ) begin
        if (!rst_n) armed_start <= 0;
        else begin
            if (awready && awvalid && awaddr[15:0]==16'h800c)
                armed_start <= awaddr[17:16];
            if (stress_start) armed_start <= 0;
        end
        if (hstate==H_MEM && bank==3) monitor_hold <= monitor_data;
    end
    wire bus_error = (m_axi_rvalid && m_axi_rready && m_axi_rresp!=0) ||
                     (m_axi_bvalid && m_axi_bready && m_axi_bresp!=0) ||
                     (m_axi_q_rvalid && m_axi_q_rready && m_axi_q_rresp!=0) ||
                     (m_axi_q_bvalid && m_axi_q_bready && m_axi_q_bresp!=0);
    lite_stress_engine u_stress (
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
        .debug_reg(haddr[7:2]), .debug_value(monitor_data)
    );

    wire [31:0] dma_axi_araddr;
    wire [7:0] dma_axi_arlen;
    wire [2:0] dma_axi_arsize;
    wire dma_axi_arvalid;
    wire dma_axi_rready;
    wire [31:0] dma_axi_awaddr;
    wire [7:0] dma_axi_awlen;
    wire [2:0] dma_axi_awsize;
    wire dma_axi_awvalid;
    wire [31:0] dma_axi_wdata;
    wire [3:0] dma_axi_wstrb;
    wire dma_axi_wlast;
    wire dma_axi_wvalid;
    wire dma_axi_bready;
    wire dma_axi_arready;
    wire [31:0] dma_axi_rdata;
    wire [1:0] dma_axi_rresp;
    wire dma_axi_rlast;
    wire dma_axi_rvalid;
    wire dma_axi_awready;
    wire dma_axi_wready;
    wire [1:0] dma_axi_bresp;
    wire dma_axi_bvalid;
    axidmaz_lite_core #(
        .DESCRIPTOR_RING(1), .RING_LOG2(6), .DESC_STRIDE_LOG2(4),
        .TX_SLOTS(2), .MAX_LEN(1518), .RX_CAP_MAX(2048),
        .MAX_BURST(32), .RX_FIFO_WORDS(64), .PACKET_PREFETCH(1), .RX_DROP(0),
        .OUTSTANDING(4), .CLK_HZ(100000000), .ST_BYTES_LOG2(2)
    ) u_dma (
        .clk(CLK100MHZ),
        .rst_n(rst_n),
        .irq(irq),
        .s_axil_wstrb(stress_run ? 4'hf : wstrb),
        .s_axil_awaddr(stress_run ? auto_awaddr[15:0] : awaddr[15:0]),
        .s_axil_araddr(stress_run ? auto_araddr[15:0] : araddr[15:0]),
        .s_axil_awvalid(stress_run ? auto_awvalid : awvalid),
        .s_axil_wvalid(stress_run ? auto_wvalid : wvalid),
        .s_axil_bready(stress_run ? auto_bready : bready),
        .s_axil_arvalid(stress_run ? auto_arvalid : arvalid && hstate==H_IDLE && requested_bank==0),
        .s_axil_rready(stress_run ? auto_rready : rready && hstate==H_CSR),
        .s_axil_wdata(stress_run ? auto_wdata : wdata),
        .s_axil_awready(core_awready),
        .s_axil_wready(core_wready),
        .s_axil_bvalid(core_bvalid),
        .s_axil_bresp(core_bresp),
        .s_axil_arready(csr_arready),
        .s_axil_rvalid(csr_rvalid),
        .s_axil_rdata(csr_rdata),
        .s_axil_rresp(csr_rresp),
        .s_axis_tkeep(tx_tkeep), .m_axis_tkeep(tx_tkeep),
        .s_axis_tdata(tx_tdata),
        .m_axis_tdata(tx_tdata),
        .s_axis_tvalid(tx_tvalid),
        .m_axis_tvalid(tx_tvalid),
        .s_axis_tready(tx_tready),
        .m_axis_tready(tx_tready),
        .s_axis_tlast(tx_tlast),
        .m_axis_tlast(tx_tlast),
        .s_axis_tuser(1'b0),
        .m_axi_araddr(dma_axi_araddr),
        .m_axi_arlen(dma_axi_arlen),
        .m_axi_arsize(dma_axi_arsize),
        .m_axi_arvalid(dma_axi_arvalid),
        .m_axi_rready(dma_axi_rready),
        .m_axi_awaddr(dma_axi_awaddr),
        .m_axi_awlen(dma_axi_awlen),
        .m_axi_awsize(dma_axi_awsize),
        .m_axi_awvalid(dma_axi_awvalid),
        .m_axi_wdata(dma_axi_wdata),
        .m_axi_wstrb(dma_axi_wstrb),
        .m_axi_wlast(dma_axi_wlast),
        .m_axi_wvalid(dma_axi_wvalid),
        .m_axi_bready(dma_axi_bready),
        .m_axi_arready(dma_axi_arready),
        .m_axi_rdata(dma_axi_rdata),
        .m_axi_rresp(dma_axi_rresp),
        .m_axi_rlast(dma_axi_rlast),
        .m_axi_rvalid(dma_axi_rvalid),
        .m_axi_awready(dma_axi_awready),
        .m_axi_wready(dma_axi_wready),
        .m_axi_bresp(dma_axi_bresp),
        .m_axi_bvalid(dma_axi_bvalid)
    );
    lite_fixture_axi_split u_split (
        .clk(CLK100MHZ),
        .rst_n(rst_n),
        .s_araddr(dma_axi_araddr),
        .s_arlen(dma_axi_arlen),
        .s_arsize(dma_axi_arsize),
        .s_arvalid(dma_axi_arvalid),
        .s_rready(dma_axi_rready),
        .s_awaddr(dma_axi_awaddr),
        .s_awlen(dma_axi_awlen),
        .s_awsize(dma_axi_awsize),
        .s_awvalid(dma_axi_awvalid),
        .s_wdata(dma_axi_wdata),
        .s_wstrb(dma_axi_wstrb),
        .s_wlast(dma_axi_wlast),
        .s_wvalid(dma_axi_wvalid),
        .s_bready(dma_axi_bready),
        .s_arready(dma_axi_arready),
        .s_rdata(dma_axi_rdata),
        .s_rresp(dma_axi_rresp),
        .s_rlast(dma_axi_rlast),
        .s_rvalid(dma_axi_rvalid),
        .s_awready(dma_axi_awready),
        .s_wready(dma_axi_wready),
        .s_bresp(dma_axi_bresp),
        .s_bvalid(dma_axi_bvalid),
        .p_araddr(m_axi_araddr),
        .p_arlen(m_axi_arlen),
        .p_arsize(m_axi_arsize),
        .p_arvalid(m_axi_arvalid),
        .p_rready(m_axi_rready),
        .p_awaddr(m_axi_awaddr),
        .p_awlen(m_axi_awlen),
        .p_awsize(m_axi_awsize),
        .p_awvalid(m_axi_awvalid),
        .p_wdata(m_axi_wdata),
        .p_wstrb(m_axi_wstrb),
        .p_wlast(m_axi_wlast),
        .p_wvalid(m_axi_wvalid),
        .p_bready(m_axi_bready),
        .p_arready(m_axi_arready),
        .p_rdata(m_axi_rdata),
        .p_rresp(m_axi_rresp),
        .p_rlast(m_axi_rlast),
        .p_rvalid(m_axi_rvalid),
        .p_awready(m_axi_awready),
        .p_wready(m_axi_wready),
        .p_bresp(m_axi_bresp),
        .p_bvalid(m_axi_bvalid),
        .q_araddr(m_axi_q_araddr),
        .q_arlen(m_axi_q_arlen),
        .q_arsize(m_axi_q_arsize),
        .q_arvalid(m_axi_q_arvalid),
        .q_rready(m_axi_q_rready),
        .q_awaddr(m_axi_q_awaddr),
        .q_awlen(m_axi_q_awlen),
        .q_awsize(m_axi_q_awsize),
        .q_awvalid(m_axi_q_awvalid),
        .q_wdata(m_axi_q_wdata),
        .q_wstrb(m_axi_q_wstrb),
        .q_wlast(m_axi_q_wlast),
        .q_wvalid(m_axi_q_wvalid),
        .q_bready(m_axi_q_bready),
        .q_arready(m_axi_q_arready),
        .q_rdata(m_axi_q_rdata),
        .q_rresp(m_axi_q_rresp),
        .q_rlast(m_axi_q_rlast),
        .q_rvalid(m_axi_q_rvalid),
        .q_awready(m_axi_q_awready),
        .q_wready(m_axi_q_wready),
        .q_bresp(m_axi_q_bresp),
        .q_bvalid(m_axi_q_bvalid)
    );

    arty_full_test_ram #(.WORDS_LOG2(13), .BASE(32'h00010000),
                        .INIT("build/arty_sg/lite/q.mem")) u_q (
        .clk(CLK100MHZ), .rst_n(rst_n),
        .host_req(hstate == H_MEM && bank == 1), .host_addr(haddr),
        .host_ready(qr_ready), .host_data(qr_data),
        .store_valid(q_store), .store_addr(q_store_addr),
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
