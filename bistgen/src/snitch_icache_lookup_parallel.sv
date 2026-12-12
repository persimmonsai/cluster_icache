// bistgen overlay of cluster_icache/src/snitch_icache_lookup_parallel.sv
// modules: snitch_icache_lookup_parallel
// Copyright 2020 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

// Fabian Schuiki <fschuiki@iis.ee.ethz.ch>

/// An actual cache lookup.
module snitch_icache_lookup_parallel
  import snitch_icache_pkg::*;
#(
  parameter config_t CFG                 = '0,
  /// Configuration input types for SRAMs used in implementation.
  parameter type     sram_cfg_data_t     = logic,
  parameter type     sram_cfg_tag_t      = logic,
  parameter type     sram_cfg_out_data_t = logic,
  parameter type     sram_cfg_out_tag_t  = logic
) (
  input logic clk_i,
  input logic rst_ni,

  input  logic              flush_valid_i,
  output logic              flush_ready_o,
  output icache_l1_events_t icache_events_o,

  input  logic [CFG.FETCH_AW-1:0] in_addr_i,
  input  logic [CFG.ID_WIDTH-1:0] in_id_i,
  input  logic                    in_valid_i,
  output logic                    in_ready_o,

  output logic [  CFG.FETCH_AW-1:0] out_addr_o,
  output logic [  CFG.ID_WIDTH-1:0] out_id_o,
  output logic [ CFG.WAY_ALIGN-1:0] out_way_o,
  output logic                      out_hit_o,
  output logic [CFG.LINE_WIDTH-1:0] out_data_o,
  output logic                      out_error_o,
  output logic                      out_valid_o,
  input  logic                      out_ready_i,

  input  logic [CFG.COUNT_ALIGN-1:0] write_addr_i,
  input  logic [  CFG.WAY_ALIGN-1:0] write_way_i,
  input  logic [ CFG.LINE_WIDTH-1:0] write_data_i,
  input  logic [  CFG.TAG_WIDTH-1:0] write_tag_i,
  input  logic                       write_error_i,
  input  logic                       write_valid_i,
  output logic                       write_ready_o,

  input  sram_cfg_data_t     [CFG.WAY_COUNT-1:0] sram_cfg_data_i,
  input  sram_cfg_tag_t      [CFG.WAY_COUNT-1:0] sram_cfg_tag_i,
  output sram_cfg_out_data_t [CFG.WAY_COUNT-1:0] sram_cfg_out_data_o,
  output sram_cfg_out_tag_t  [CFG.WAY_COUNT-1:0] sram_cfg_out_tag_o
,
    // ---- bistgen: BIST bundle ----
    input  logic mbist_rst_ni,
    input  logic bisr_clk_i,
    input  logic bisr_rst_ni,
    input  mbist_pkg::mbist_bus_t mbist_bus_i,
    output mbist_pkg::mbist_rsp_t mbist_rsp_o,
    input  logic [15:0] mbist_id_i,
    output logic [15:0] mbist_id_o,
    input  bisr_pkg::bisr_bus_t bisr_bus_i,
    output logic [15:0] bisr_rd_o,
    input  logic [7:0] bisr_slot_i,
    output logic [7:0] bisr_slot_o
);
  bistgen_pkg::chain_t bg_c_6;

  // ---- bistgen: BIST bundle chains ----
  bistgen_pkg::chain_t bg_c_1;
  assign bg_c_1 = bistgen_pkg::chain_start(mbist_id_i, bisr_slot_i);


`ifndef SYNTHESIS
  initial assert (CFG != '0);
`endif

  // Multiplex read and write access to the RAMs onto one port, prioritizing
  // write accesses.
  logic [CFG.COUNT_ALIGN-1:0] ram_addr;
  logic [  CFG.WAY_COUNT-1:0] ram_enable;
  logic [CFG.LINE_WIDTH-1:0] ram_wdata, ram_rdata[minwidth(CFG.WAY_COUNT, 1)];
  logic [CFG.TAG_WIDTH+1:0] ram_wtag, ram_rtag[minwidth(CFG.WAY_COUNT, 1)];
  logic                     ram_write;
  logic                     ram_write_q;
  logic [CFG.COUNT_ALIGN:0] init_count_q;

  typedef struct packed {
    logic [CFG.WAY_ALIGN-1:0]  cway;
    logic                      hit;
    logic [CFG.LINE_WIDTH-1:0] data;
    logic                      error;
  } out_buffer_t;

  out_buffer_t data_d, data_q;
  logic buffer_ready;
  logic buffer_valid;

  always_comb begin : p_portmux
    write_ready_o = 0;
    in_ready_o    = 0;

    ram_addr      = in_addr_i[CFG.LINE_ALIGN+:minwidth(CFG.COUNT_ALIGN,1)];
    ram_wdata     = write_data_i;
    ram_wtag      = {1'b1, write_error_i, write_tag_i};
    ram_enable    = '0;
    ram_write     = 1'b0;

    if (init_count_q != $unsigned(CFG.LINE_COUNT)) begin
      ram_addr   = init_count_q;
      ram_enable = '1;
      ram_write  = 1'b1;
      ram_wdata  = '0;
      ram_wtag   = '0;
    end else if (write_valid_i) begin
      ram_addr      = write_addr_i;
      ram_enable    = CFG.WAY_COUNT > 1 ? $unsigned(1 << write_way_i) : 1'b1;
      ram_write     = 1'b1;
      write_ready_o = 1'b1;
    end else if (out_ready_i) begin
      ram_enable = in_valid_i ? '1 : '0;
      in_ready_o = 1'b1;
    end
  end

  // We are always ready to flush
  assign flush_ready_o = 1'b1;

  always_ff @(posedge clk_i, negedge rst_ni) begin
    if (!rst_ni) init_count_q <= '0;
    else if (init_count_q != $unsigned(CFG.LINE_COUNT)) init_count_q <= init_count_q + 1;
    else if (flush_valid_i) init_count_q <= '0;
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      ram_write_q <= 0;
    end else begin
      ram_write_q <= ram_write;
    end
  end

  // The address register keeps track of additional metadata alongside the
  // looked up tag and data.
  logic                    valid_q;
  logic [CFG.FETCH_AW-1:0] addr_q;
  logic [CFG.ID_WIDTH-1:0] id_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      valid_q <= 0;
    end else begin
      if (CFG.BUFFER_LOOKUP) begin
        valid_q <= in_valid_i && in_ready_o;
      end else if ((in_valid_i && in_ready_o) || out_ready_i) begin
        valid_q <= in_valid_i && in_ready_o;
      end
    end
  end

  always_ff @(posedge clk_i, negedge rst_ni) begin
    if (!rst_ni) begin
      addr_q <= '0;
      id_q   <= '0;
    end else if (in_valid_i && in_ready_o) begin
      addr_q <= in_addr_i;
      id_q   <= in_id_i;
    end
  end

  // Instantiate the RAM ways.
  for (genvar i = 0; i < CFG.WAY_COUNT; i++) begin : g_sets
  bistgen_pkg::chain_t bg_c_4;

  bistgen_pkg::chain_t bg_c_2;

    bistgen_pkg::chain_t bg_in_g_sets, bg_out_g_sets;
    if (i == (0)) begin : bg_first_g_sets
      assign bg_in_g_sets = bg_c_1;
    end else begin : bg_next_g_sets
      assign bg_in_g_sets = g_sets[i - 1].bg_out_g_sets;
    end

    if (CFG.L1_TAG_SCM) begin : gen_tag_scm

      register_file_1r_1w #(
        .DATA_WIDTH(CFG.TAG_WIDTH + 2),
        .ADDR_WIDTH($clog2(CFG.LINE_COUNT))
      ) i_tag_scm_inst (
        .clk        (clk_i),
        .ReadEnable (ram_enable[i] & ~ram_write),
        .ReadAddr   (ram_addr),
        .ReadData   (ram_rtag[i]),
        .WriteEnable(ram_enable[i] & ram_write),
        .WriteAddr  (ram_addr),
        .WriteData  (ram_wtag)
      );


        assign bg_c_4 = bg_c_2;
  end else begin : gen_tag_sram
  // bistgen: wiring of i_tag
  mbist_pkg::mbist_rsp_t bg_i_tag_rsp;
  logic [15:0] bg_i_tag_id, bg_i_tag_rd;
  logic [7:0]  bg_i_tag_slot;
  bistgen_pkg::chain_t bg_c_5;
  // block: gen_tag_scm

      tc_sram_impl #(
        .NumWords  (CFG.LINE_COUNT),
        .DataWidth (CFG.TAG_WIDTH + 2),
        .ByteWidth (8),
        .NumPorts  (1),
        .Latency   (1),
        .impl_in_t (sram_cfg_tag_t),
        .impl_out_t(sram_cfg_out_tag_t)
      ) i_tag (
        .clk_i  (clk_i),
        .rst_ni (rst_ni),
        .impl_i (sram_cfg_tag_i[i]),
        .impl_o (sram_cfg_out_tag_o[i]),
        .req_i  (ram_enable[i]),
        .we_i   (ram_write),
        .addr_i (ram_addr),
        .wdata_i(ram_wtag),
        .be_i   ('1),
        .rdata_o(ram_rtag[i])
      ,
    .mbist_rst_ni(mbist_rst_ni),
    .bisr_clk_i(bisr_clk_i),
    .bisr_rst_ni(bisr_rst_ni),
    .mbist_bus_i(mbist_bus_i),
    .mbist_rsp_o(bg_i_tag_rsp),
    .mbist_id_i(bg_c_2.id),
    .mbist_id_o(bg_i_tag_id),
    .bisr_bus_i(bisr_bus_i),
    .bisr_rd_o(bg_i_tag_rd),
    .bisr_slot_i(bg_c_2.slot),
    .bisr_slot_o(bg_i_tag_slot)
);
  assign bg_c_5 = bistgen_pkg::chain_step(bg_c_2, bg_i_tag_id, bg_i_tag_slot, bg_i_tag_rsp, bg_i_tag_rd);


        assign bg_c_4 = bg_c_5;
  end

    if (CFG.L1_DATA_SCM) begin : gen_data_scm

      register_file_1r_1w #(
        .DATA_WIDTH(CFG.LINE_WIDTH),
        .ADDR_WIDTH($clog2(CFG.LINE_COUNT))
      ) i_data_scm_inst (
        .clk        (clk_i),
        .ReadEnable (ram_enable[i] & ~ram_write),
        .ReadAddr   (ram_addr),
        .ReadData   (ram_rdata[i]),
        .WriteEnable(ram_enable[i] & ram_write),
        .WriteAddr  (ram_addr),
        .WriteData  (ram_wdata)
      );

        assign bg_c_2 = bg_in_g_sets;
  end else begin : gen_data_sram
  // bistgen: wiring of i_data
  mbist_pkg::mbist_rsp_t bg_i_data_rsp;
  logic [15:0] bg_i_data_id, bg_i_data_rd;
  logic [7:0]  bg_i_data_slot;
  bistgen_pkg::chain_t bg_c_3;


      tc_sram_impl #(
        .NumWords  (CFG.LINE_COUNT),
        .DataWidth (CFG.LINE_WIDTH),
        .ByteWidth (8),
        .NumPorts  (1),
        .Latency   (1),
        .impl_in_t (sram_cfg_data_t),
        .impl_out_t(sram_cfg_out_data_t)
      ) i_data (
        .clk_i  (clk_i),
        .rst_ni (rst_ni),
        .impl_i (sram_cfg_data_i[i]),
        .impl_o (sram_cfg_out_data_o[i]),
        .req_i  (ram_enable[i]),
        .we_i   (ram_write),
        .addr_i (ram_addr),
        .wdata_i(ram_wdata),
        .be_i   ('1),
        .rdata_o(ram_rdata[i])
      ,
    .mbist_rst_ni(mbist_rst_ni),
    .bisr_clk_i(bisr_clk_i),
    .bisr_rst_ni(bisr_rst_ni),
    .mbist_bus_i(mbist_bus_i),
    .mbist_rsp_o(bg_i_data_rsp),
    .mbist_id_i(bg_in_g_sets.id),
    .mbist_id_o(bg_i_data_id),
    .bisr_bus_i(bisr_bus_i),
    .bisr_rd_o(bg_i_data_rd),
    .bisr_slot_i(bg_in_g_sets.slot),
    .bisr_slot_o(bg_i_data_slot)
);
  assign bg_c_3 = bistgen_pkg::chain_step(bg_in_g_sets, bg_i_data_id, bg_i_data_slot, bg_i_data_rsp, bg_i_data_rd);


        assign bg_c_2 = bg_c_3;
  end
      assign bg_out_g_sets = bg_c_4;
  end
  assign bg_c_6 = g_sets[((CFG.WAY_COUNT) - 1)].bg_out_g_sets;


  // Determine which RAM line hit, and multiplex that data to the output.
  logic [CFG.TAG_WIDTH-1:0] required_tag;
  logic [CFG.WAY_COUNT-1:0] line_hit;

  always_comb begin
    automatic logic [CFG.WAY_COUNT-1:0] errors;
    required_tag = addr_q[CFG.FETCH_AW-1:CFG.LINE_ALIGN+CFG.COUNT_ALIGN];
    for (int i = 0; i < CFG.WAY_COUNT; i++) begin
      line_hit[i] = ram_rtag[i][CFG.TAG_WIDTH+1] && ram_rtag[i][CFG.TAG_WIDTH-1:0] == required_tag;
      errors[i]   = ram_rtag[i][CFG.TAG_WIDTH] && line_hit[i];
    end
    data_d.hit   = |line_hit & ~ram_write_q;  // Don't let refills trigger "valid" lookups
    data_d.error = |errors;
  end

  always_comb begin
    for (int i = 0; i < CFG.LINE_WIDTH; i++) begin
      automatic logic [CFG.WAY_COUNT-1:0] masked;
      for (int j = 0; j < CFG.WAY_COUNT; j++) masked[j] = ram_rdata[j][i] & line_hit[j];
      data_d.data[i] = |masked;
    end
  end

  lzc #(
    .WIDTH(CFG.WAY_COUNT)
  ) i_lzc (
    .in_i   (line_hit),
    .cnt_o  (data_d.cway),
    .empty_o()
  );

  // Buffer response in case we are stalled
  if (CFG.BUFFER_LOOKUP) begin : gen_buffer
    fall_through_register #(
      .T(out_buffer_t)
    ) i_rsp_buffer (
      .clk_i     (clk_i),
      .rst_ni    (rst_ni),
      .clr_i     (1'b0),
      .testmode_i(1'b0),
      // Input port
      .valid_i   (valid_q),
      .ready_o   (buffer_ready),
      .data_i    (data_d),
      // Output port
      .valid_o   (buffer_valid),
      .ready_i   (out_ready_i),
      .data_o    (data_q)
    );
  end else begin : gen_connection
    assign data_q       = data_d;
    assign buffer_valid = valid_q;
    assign buffer_ready = 1'b1;
  end

  // Generate the output signals.
  assign out_addr_o  = addr_q;
  assign out_id_o    = id_q;
  assign out_way_o   = data_q.cway;
  assign out_hit_o   = data_q.hit;
  assign out_data_o  = data_q.data;
  assign out_error_o = data_q.error;
  assign out_valid_o = buffer_valid;

  // ------------------
  // Performance Events
  // ------------------
  always_comb begin
    icache_events_o                  = '0;
    icache_events_o.l1_miss          = valid_q & ~data_d.hit;
    icache_events_o.l1_hit           = valid_q & data_d.hit;
    icache_events_o.l1_stall         = in_valid_i & ~in_ready_o;
    icache_events_o.l1_handler_stall = out_valid_o & ~out_ready_i;
  end

  // Assertions
  `include "common_cells/assertions.svh"
  `ASSERT(i_rsp_buffer_ready, (valid_q |-> buffer_ready), clk_i, !rst_ni)


  // ---- bistgen: bundle outputs ----
  assign mbist_id_o   = bg_c_6.id;
  assign bisr_slot_o  = bg_c_6.slot;
  assign mbist_rsp_o  = bg_c_6.rsp;
  assign bisr_rd_o    = bg_c_6.rd;

endmodule
