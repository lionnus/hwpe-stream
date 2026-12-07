/*
 * tb_serialize.sv
 * Lionnus Kesting <lkesting@iis.ee.ethz.ch>
 *
 * Copyright (C) 2026 ETH Zurich, University of Bologna
 * Copyright and related rights are licensed under the Solderpad Hardware
 * License, Version 0.51 (the "License"); you may not use this file except in
 * compliance with the License.  You may obtain a copy of the License at
 * http://solderpad.org/licenses/SHL-0.51. Unless required by applicable law
 * or agreed to in writing, software, hardware and materials distributed under
 * this License is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
 * CONDITIONS OF ANY KIND, either express or implied. See the License for the
 * specific language governing permissions and limitations under the License.
 */

module tb_serialize;

  timeunit 1ps;
  timeprecision 1ps;

  // parameters
  parameter PROB_STALL_GEN  = 0.3;
  parameter PROB_STALL_RECV = 0.3;
  parameter NB_IN_STREAMS   = 4;
  parameter NB_CONTIG_M1    = 3;
  parameter MODE            = 0;
  parameter SYNC_READY      = 0;
  parameter NB_TRANSFERS    = 10000;

  localparam TCP = 1.0ns;
  localparam NB_SOURCES = SYNC_READY ? 1 : NB_IN_STREAMS;

  // global signals
  logic clk_i  = '0;
  logic rst_ni = '0;

  always #(TCP/2) clk_i = ~clk_i;

  hwpe_stream_package::ctrl_serdes_t ctrl;
  assign ctrl.first_stream       = '0;
  assign ctrl.clear_serdes_state = 1'b0;
  assign ctrl.nb_contig_m1       = NB_CONTIG_M1;

  // HWPE-Stream interfaces
  hwpe_stream_intf_stream #(
    .DATA_WIDTH ( 32 )
  ) push [NB_IN_STREAMS-1:0] (
    .clk ( clk_i )
  );
  hwpe_stream_intf_stream #(
    .DATA_WIDTH ( 32 )
  ) pop (
    .clk ( clk_i )
  );

  // sources: stream ii sends {ii, word count}; with SYNC_READY all streams move together
  logic [NB_SOURCES-1:0]       src_valid;
  logic [NB_SOURCES-1:0][23:0] src_cnt;
  logic [NB_SOURCES-1:0]       src_ready;

  for (genvar ii = 0; ii < NB_IN_STREAMS; ii++) begin : gen_source
    localparam int unsigned SRC = SYNC_READY ? 0 : ii;
    assign push[ii].valid = src_valid[SRC];
    assign push[ii].data  = {8'(ii), src_cnt[SRC]};
    assign push[ii].strb  = '1;
    if (ii < NB_SOURCES) begin : gen_ready
      assign src_ready[ii] = push[ii].ready;
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (~rst_ni) begin
      src_valid <= '0;
      src_cnt   <= '0;
    end
    else begin
      for (int i = 0; i < NB_SOURCES; i++) begin
        if (~src_valid[i] | src_ready[i]) begin
          src_cnt[i]   <= src_cnt[i] + src_valid[i];
          src_valid[i] <= $urandom_range(0, 999) >= PROB_STALL_GEN*1000;
        end
      end
    end
  end

  // Design Under Test
  hwpe_stream_serialize #(
    .NB_IN_STREAMS ( NB_IN_STREAMS ),
    .DATA_WIDTH    ( 32            ),
    .MODE          ( MODE          ),
    .SYNC_READY    ( SYNC_READY    )
  ) i_dut (
    .clk_i   ( clk_i  ),
    .rst_ni  ( rst_ni ),
    .clear_i ( 1'b0   ),
    .ctrl_i  ( ctrl   ),
    .push_i  ( push   ),
    .pop_o   ( pop    )
  );

  // sink
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (~rst_ni)
      pop.ready <= 1'b0;
    else
      pop.ready <= $urandom_range(0, 999) >= PROB_STALL_RECV*1000;
  end

  // reference model of the stream order, protocol check
  int unsigned exp_stream, exp_contig, nb_transfers, nb_errors, idle_cycles;
  logic [NB_SOURCES-1:0][23:0] exp_cnt;
  logic        stalled;
  logic [31:0] stalled_data;
  logic        last_contig, src_advance;

  assign last_contig = MODE == 0 ? exp_contig == NB_CONTIG_M1 :
                       NB_CONTIG_M1 != 0 && exp_contig == NB_CONTIG_M1-1;
  assign src_advance = SYNC_READY == 0 ? 1'b1 :
                       MODE == 0   ? exp_stream == NB_IN_STREAMS-1 && last_contig :
                                     exp_stream == NB_IN_STREAMS-1 || last_contig;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (~rst_ni) begin
      exp_stream   <= 0;
      exp_contig   <= 0;
      exp_cnt      <= '0;
      nb_transfers <= 0;
      nb_errors    <= 0;
      idle_cycles  <= 0;
      stalled      <= 1'b0;
      stalled_data <= '0;
    end
    else begin
      stalled      <= pop.valid & ~pop.ready;
      stalled_data <= pop.data;
      idle_cycles  <= pop.valid & pop.ready ? 0 : idle_cycles + 1;
      if (stalled && (~pop.valid || pop.data != stalled_data)) begin
        $error("valid or data changed without a handshake");
        nb_errors <= nb_errors + 1;
      end
      if (pop.valid & pop.ready) begin
        nb_transfers <= nb_transfers + 1;
        if (pop.data != {8'(exp_stream), exp_cnt[SYNC_READY ? 0 : exp_stream]}) begin
          $error("got stream %0d word %0d, expected stream %0d word %0d", pop.data[31:24],
                 pop.data[23:0], exp_stream, exp_cnt[SYNC_READY ? 0 : exp_stream]);
          nb_errors <= nb_errors + 1;
        end
        if (src_advance)
          exp_cnt[SYNC_READY ? 0 : exp_stream] <= exp_cnt[SYNC_READY ? 0 : exp_stream] + 1;
        if (MODE == 0) begin
          exp_contig <= last_contig ? 0 : exp_contig + 1;
          if (last_contig)
            exp_stream <= exp_stream == NB_IN_STREAMS-1 ? 0 : exp_stream + 1;
        end
        else begin
          exp_contig <= last_contig ? 0 : exp_contig + 1;
          exp_stream <= last_contig || exp_stream == NB_IN_STREAMS-1 ? 0 : exp_stream + 1;
        end
      end
    end
  end

  initial begin
    #(10*TCP);
    rst_ni <= 1'b1;
    while (nb_transfers < NB_TRANSFERS && idle_cycles < 1000)
      #(TCP);
    if (idle_cycles >= 1000)
      $error("no handshake for 1000 cycles");
    $display("Testbench: Test finished with %0d errors after %0d transfers.",
             nb_errors + (idle_cycles >= 1000), nb_transfers);
    $finish;
  end

endmodule // tb_serialize
