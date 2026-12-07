// axidmaZero - matched-burst Arty BRAM benchmark
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0

module amd_stress_engine #(
    parameter [47:0] SHORT_CYCLES=48'd500000000,
    parameter [47:0] MIXED_CYCLES=48'd31000000000
) (
    input wire clk, rst_n, start,
    input wire [1:0] start_mode,
    output reg running, done,
    output reg [7:0] error_code,
    output wire [15:0] awaddr, araddr,
    output wire [31:0] wdata,
    output wire awvalid, wvalid, bready, arvalid, rready,
    input wire awready, wready, bvalid, arready, rvalid,
    input wire [1:0] bresp, rresp,
    input wire [31:0] rdata,
    input wire tx_valid, tx_ready, tx_last, tx_error,
    input wire [3:0] tx_keep,
    input wire q_write, p_write, bus_error,
    input wire [31:0] q_addr, p_addr, q_data, p_data,
    input wire [3:0] q_strb, p_strb,
    output wire service_r, service_w, service_a,
    output wire clear_valid,
    output wire [31:0] clear_addr,
    input wire clear_ready,
    input wire [5:0] debug_reg,
    output reg [31:0] debug_value
);
    localparam [2:0] READ_ADDR=0, READ_DATA=1, WRITE_CMD=2, WRITE_ACK=3, CLEAR_BDS=4;
    reg [2:0] state;
    reg [1:0] mode;
    reg write_step;
    reg [6:0] clear_index;
    reg read_rx, aw_pending, w_pending;
    reg [31:0] goal, frames, rounds;
    reg [47:0] duration, cycles, bytes, stall_cycles;
    reg [30:0] lfsr;
    reg [31:0] bad_data, bad_expected, bad_addr;
    wire [1:0] phase = mode - 2'd1;
    wire xfer = tx_valid && tx_ready;
    reg [8:0] frame_beat;
    reg [3:0] frame_slot;
    reg [10:0] lengths [0:63];
    initial $readmemh("build/arty_sg/shared/frame_sizes.mem", lengths);
    wire [10:0] end_byte = lengths[{phase,frame_slot}]-11'd1;
    wire is_last = frame_beat == end_byte[10:2];
    wire [3:0] tail_keep = {&end_byte[1:0],end_byte[1],|end_byte[1:0],1'b1};
    wire [3:0] expected_keep = is_last ? tail_keep : 4'hf;
    wire [2:0] valid_bytes = {2'd0,tx_keep[0]} + {2'd0,tx_keep[1]} +
                             {2'd0,tx_keep[2]} + {2'd0,tx_keep[3]};

    reg [31:0] q_tx_count, q_rx_count;
    wire [31:0] bd_base = {15'd0,1'b1,1'b0,phase,13'd0};
    wire is_bd = q_addr[31:13] == bd_base[31:13] && q_addr[5:0] == 6'h1c;
    wire bd_rx = q_addr[12];
    wire [5:0] q_index = bd_rx ? q_rx_count[5:0] : q_tx_count[5:0];
    wire [31:0] q_want_addr = bd_base | {19'd0,bd_rx,q_index,6'h1c};
    reg [31:0] bd_expected [0:511];
    initial $readmemh("build/arty_sg/amd/bd_expected.mem", bd_expected);
    reg [31:0] q_want, q_got, q_addr_pipe;
    reg q_compare, q_bad_bus;
    wire [31:0] q_mask = q_addr_pipe[12] ? 32'hfc0007ff : 32'hf00007ff;
    reg [51:0] payload_expected [0:16383];
    initial $readmemh("build/arty_sg/shared/p_expected.mem", payload_expected);
    reg [51:0] p_want;
    reg [13:0] p_index, p_lo, p_hi;
    reg [31:0] p_addr_pipe, p_data_pipe;
    reg [3:0] p_strb_pipe;
    reg p_compare;
    reg [2:0] payload_passes;
    wire [31:0] strb_mask = {{8{p_strb_pipe[3]}},{8{p_strb_pipe[2]}},
                              {8{p_strb_pipe[1]}},{8{p_strb_pipe[0]}}};
    wire check_q_bad = q_compare && (q_bad_bus || (q_got & q_mask) != q_want);
    wire check_p_bad = p_compare && (p_addr_pipe != {16'h0002,p_want[51:36]}
                                        || p_strb_pipe != p_want[35:32]
                                        || ((p_data_pipe ^ p_want[31:0]) & strb_mask) != 0);
    wire balanced = payload_passes == 3'd4 && q_tx_count==goal && q_rx_count==goal &&
                    frames==goal && p_index==p_lo &&
                    frame_beat==0 && frame_slot==0;
    localparam [31:0] INC=64;
    localparam [31:0] STATUS_ERRORS=32'h00000770;

    assign araddr = read_rx ? 16'h34 : 16'h04;
    assign arvalid = running && state==READ_ADDR;
    assign rready = running && state==READ_DATA;
    assign awaddr = write_step ? 16'h10 : 16'h40;
    assign wdata = bd_base | (write_step ? 32'h00000fc0 : 32'h00001fc0);
    assign clear_valid = running && state==CLEAR_BDS;
    assign clear_addr = bd_base | {19'd0,clear_index,6'h1c};
    assign awvalid = running && state==WRITE_CMD && aw_pending;
    assign wvalid = running && state==WRITE_CMD && w_pending;
    assign bready = running && state==WRITE_ACK;
    assign service_r = !running || mode!=3 || lfsr[1:0]!=0;
    assign service_w = !running || mode!=3 || lfsr[3:2]!=0;
    assign service_a = !running || mode!=3 || lfsr[6:4]!=0;

    always @(posedge clk) begin
        q_compare <= running && q_write && is_bd;
        if (running && q_write && is_bd) begin
            q_want <= bd_expected[{phase,bd_rx,q_index}];
            q_bad_bus <= q_addr != q_want_addr || q_strb != 4'hf;
            q_addr_pipe <= q_addr;
            q_got <= q_data;
        end
        p_compare <= running && p_write;
        if (running && p_write) begin
            p_want <= payload_expected[p_index];
            p_addr_pipe <= p_addr;
            p_data_pipe <= p_data;
            p_strb_pipe <= p_strb;
        end
    end
    `include "stress_bounds.vh"
    always @(posedge clk) begin
        if (!rst_n || start) begin
            running <= rst_n && start;
            done <= 0; mode <= rst_n ? start_mode : 0; error_code <= 0;
            state <= READ_ADDR; read_rx <= 0; write_step <= 0;
            aw_pending <= 0; w_pending <= 0; clear_index <= 0;
            frames <= 0; rounds <= 0; cycles <= 0; bytes <= 0; stall_cycles <= 0;
            frame_beat <= 0; frame_slot <= 0;
            goal <= INC;
            q_tx_count <= 0; q_rx_count <= 0;
            p_lo <= start_mode==1 ? P_LO_1 : start_mode==2 ? P_LO_2 : P_LO_3;
            p_hi <= start_mode==1 ? P_HI_1 : start_mode==2 ? P_HI_2 : P_HI_3;
            payload_passes <= 0;
            p_index <= start_mode==1 ? P_LO_1 : start_mode==2 ? P_LO_2 : P_LO_3;
            duration <= start_mode==3 ? MIXED_CYCLES : SHORT_CYCLES;
            lfsr <= 31'h7415691;
            bad_data <= 0; bad_expected <= 0; bad_addr <= 0;
        end else if (running) begin
            cycles <= cycles + 1'b1;
            lfsr <= {lfsr[29:0],lfsr[30]^lfsr[27]};
            if (tx_valid && !tx_ready) stall_cycles <= stall_cycles+1'b1;
            if (xfer) begin
                bytes <= bytes + {45'd0,valid_bytes};
                frame_beat <= tx_last ? 9'd0 : frame_beat+1'b1;
                if (tx_last) begin frames <= frames+1'b1; frame_slot <= frame_slot+1'b1; end
            end
            if (q_write && is_bd) begin
                if (bd_rx) q_rx_count <= q_rx_count+1'b1;
                else       q_tx_count <= q_tx_count+1'b1;
            end
            if (p_write) begin
                p_index <= p_index == p_hi ? p_lo : p_index+1'b1;
                if (p_index == p_hi) payload_passes <= payload_passes+1'b1;
            end
            case (state)
                READ_ADDR: if (arready) state <= READ_DATA;
                READ_DATA: if (rvalid) begin
                    if (rresp != 0 || (rdata & STATUS_ERRORS)!=0 || rdata[0]) begin
                        error_code <= 1; running <= 0;
                        bad_data <= rdata; bad_addr <= {16'd0,araddr};
                    end else if (!rdata[1] || (read_rx ? q_rx_count : q_tx_count) < goal)
                        state <= READ_ADDR;
                    else if (!read_rx) begin read_rx <= 1; state <= READ_ADDR; end
                    else if (!balanced) begin
                        error_code <= 2; running <= 0;
                        bad_data <= q_rx_count; bad_expected <= goal;
                        bad_addr <= {18'd0,p_index};
                    end else begin
                        rounds <= rounds+1'b1;
                        payload_passes <= 0;
                        if (cycles>=duration) begin running <= 0; done <= 1; end
                        else begin clear_index <= 0; state <= CLEAR_BDS; end
                    end
                end
                CLEAR_BDS: if (clear_ready) begin
                    if (clear_index==127) begin
                        write_step <= 0;
                        aw_pending <= 1; w_pending <= 1;
                        state <= WRITE_CMD;
                    end else clear_index <= clear_index+1'b1;
                end
                WRITE_CMD: begin
                    if (awready) aw_pending <= 0;
                    if (wready)  w_pending <= 0;
                    if ((!aw_pending || awready) && (!w_pending || wready)) state <= WRITE_ACK;
                end
                WRITE_ACK: if (bvalid) begin
                    if (bresp!=0) begin error_code <= 3; running <= 0; bad_addr <= {16'd0,awaddr}; end
                    else if (write_step) begin
                        goal <= goal+INC; read_rx <= 0; state <= READ_ADDR;
                    end else begin
                        write_step <= 1;
                        aw_pending <= 1; w_pending <= 1;
                        state <= WRITE_CMD;
                    end
                end
            endcase
            if (bus_error) begin error_code <= 4; running <= 0; end
            if (xfer && (tx_error || tx_keep != expected_keep || tx_last != is_last)) begin
                error_code <= 5; running <= 0;
                bad_data <= {17'd0,tx_error,tx_keep,tx_last,frame_beat};
                bad_expected <= {23'd0,expected_keep,is_last,frame_slot};
            end
            if (check_q_bad) begin
                running <= 0; error_code <= 6;
                bad_data <= q_got; bad_expected <= q_want; bad_addr <= q_addr_pipe;
            end
            if (p_write && p_index == p_hi && payload_passes == 3'd4) begin
                running <= 0; error_code <= 8; bad_addr <= p_addr;
            end
            if (check_p_bad) begin
                running <= 0; error_code <= 7;
                bad_data <= p_data_pipe; bad_expected <= p_want[31:0]; bad_addr <= p_addr_pipe;
            end
        end
    end

    always @* begin
        case (debug_reg)
            0: debug_value = 32'h414d4458;
            1: debug_value = {14'd0,mode,6'd0,done,running,error_code};
            2: debug_value = cycles[31:0];
            3: debug_value = {16'd0,cycles[47:32]};
            4: debug_value = bytes[31:0];
            5: debug_value = {16'd0,bytes[47:32]};
            6: debug_value = frames;
            7: debug_value = rounds;
            8: debug_value = q_tx_count;
            9: debug_value = q_rx_count;
           10: debug_value = stall_cycles[31:0];
           11: debug_value = {16'd0,stall_cycles[47:32]};
           12: debug_value = bad_data;
           13: debug_value = bad_expected;
           14: debug_value = bad_addr;
           default: debug_value = 0;
        endcase
    end
endmodule
