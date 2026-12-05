// pe_core.v - protocol emulator core
//
//   * 2 independent state machines (SM0, SM1) running concurrently
//   * one shared 32 x 16-bit instruction memory (UART + SPI programs built in,
//     and writable through imem_we so a host loader can be added later - Option 2)
//   * 8 bidirectional pins, each SM owns the pins in its OUT/SET ranges
//   * 2-flop synchronizer on all pin inputs
//   * per-SM TX and RX FIFOs (4 x 32 bit)
`default_nettype none

module pe_core #(
    parameter ADDR_W   = 5
) (
    input  wire        clk,
    input  wire        rst,

    // ---- instruction memory write port (optional host loader) ----
    input  wire              imem_we,
    input  wire [ADDR_W-1:0] imem_waddr,
    input  wire [15:0]       imem_wdata,

    // ---- per-SM control/config, packed [SM1, SM0] ----
    input  wire [1:0]          sm_enable,
    input  wire [2*16-1:0]     cfg_clkdiv,
    input  wire [2*ADDR_W-1:0] cfg_start,
    input  wire [2*ADDR_W-1:0] cfg_wrap_bottom,
    input  wire [2*ADDR_W-1:0] cfg_wrap_top,
    input  wire [2*3-1:0]      cfg_out_base,
    input  wire [2*4-1:0]      cfg_out_count,
    input  wire [2*3-1:0]      cfg_set_base,
    input  wire [2*3-1:0]      cfg_set_count,
    input  wire [2*3-1:0]      cfg_in_base,
    input  wire [2*3-1:0]      cfg_jmp_pin,
    input  wire [1:0]          cfg_out_shift_right,
    input  wire [1:0]          cfg_in_shift_right,
    input  wire [2*6-1:0]      cfg_pull_thresh,

    // ---- host side of the FIFOs, packed [SM1, SM0] ----
    input  wire [1:0]          tx_wen,
    input  wire [2*32-1:0]     tx_wdata,
    output wire [1:0]          tx_full,
    input  wire [1:0]          rx_ren,
    output wire [2*32-1:0]     rx_rdata,
    output wire [1:0]          rx_empty,

    // ---- pins (connect to IOBUFs / inout pads at the top level) ----
    input  wire [7:0]  pins_in,
    output wire [7:0]  pins_out,
    output wire [7:0]  pins_oe,

    output wire [1:0]  sm_stalled
);
    // ------------------------------------------------------------------
    // Instruction memory: 2 async read ports + 1 write port (LUT RAM)
    // ------------------------------------------------------------------
    reg [15:0] imem [0:(1<<ADDR_W)-1];
    // Built-in program (assembled by tools/pe_asm.py from programs/uart_tx.pio
    // and programs/spi_master.pio). Unused words are NOP (C000).
    integer i;
    initial begin
        for (i = 0; i < (1<<ADDR_W); i = i + 1) imem[i] = 16'hC000;
        imem[ 0] = 16'hE001;   // uart_tx: set pins,1
        imem[ 1] = 16'hE081;   // set pindirs,1
        imem[ 2] = 16'h80A0;   // pull block
        imem[ 3] = 16'hE027;   // set x,7
        imem[ 4] = 16'hE700;   // set pins,0 [7]
        imem[ 5] = 16'h6601;   // out pins,1 [6]
        imem[ 6] = 16'h0045;   // jmp x-- 5
        imem[ 7] = 16'hE601;   // set pins,1 [6]
        imem[ 8] = 16'hA0EB;   // spi_master: mov osr,~null
        imem[ 9] = 16'h6081;   // out pindirs,1
        imem[10] = 16'hE081;   // set pindirs,1
        imem[11] = 16'hE000;   // set pins,0
        imem[12] = 16'h80A0;   // pull block
        imem[13] = 16'hE027;   // set x,7
        imem[14] = 16'hE000;   // set pins,0
        imem[15] = 16'h6101;   // out pins,1 [1]
        imem[16] = 16'hE101;   // set pins,1 [1]
        imem[17] = 16'h4001;   // in pins,1
        imem[18] = 16'h004E;   // jmp x-- 14
        imem[19] = 16'hE000;   // set pins,0
        imem[20] = 16'h8020;   // push block
    end
    always @(posedge clk) if (imem_we) imem[imem_waddr] <= imem_wdata;

    // ------------------------------------------------------------------
    // Input synchronizer
    // ------------------------------------------------------------------
    reg [7:0] pin_s1, pin_s2;
    always @(posedge clk) begin
        pin_s1 <= pins_in;
        pin_s2 <= pin_s1;
    end

    // ------------------------------------------------------------------
    // Pin ownership mask: pins inside an SM's OUT or SET range belong to it
    // ------------------------------------------------------------------
    function [7:0] range_mask;
        input [2:0] base;
        input [3:0] count;
        integer k;
        begin
            range_mask = 8'd0;
            for (k = 0; k < 8; k = k + 1)
                if (k < count) range_mask[(base + k) % 8] = 1'b1;
        end
    endfunction

    wire [7:0] sm_pout [0:1];
    wire [7:0] sm_poe  [0:1];
    wire [7:0] own     [0:1];

    genvar g;
    generate for (g = 0; g < 2; g = g + 1) begin : SM
        wire [ADDR_W-1:0] pc;
        wire [31:0] txd, rxd;
        wire tx_empty_i, tx_ren_i, rx_full_i, rx_wen_i;

        assign own[g] = range_mask(cfg_out_base[g*3 +: 3], cfg_out_count[g*4 +: 4]) |
                        range_mask(cfg_set_base[g*3 +: 3], {1'b0, cfg_set_count[g*3 +: 3]});

        pe_fifo #(.WIDTH(32), .DEPTH_LOG2(2)) u_txf (
            .clk(clk), .rst(rst),
            .wen(tx_wen[g]), .wdata(tx_wdata[g*32 +: 32]), .full(tx_full[g]),
            .ren(tx_ren_i), .rdata(txd), .empty(tx_empty_i));

        pe_fifo #(.WIDTH(32), .DEPTH_LOG2(2)) u_rxf (
            .clk(clk), .rst(rst),
            .wen(rx_wen_i), .wdata(rxd), .full(rx_full_i),
            .ren(rx_ren[g]), .rdata(rx_rdata[g*32 +: 32]), .empty(rx_empty[g]));

        pe_sm #(.ADDR_W(ADDR_W)) u_sm (
            .clk(clk), .rst(rst), .enable(sm_enable[g]),
            .cfg_clkdiv         (cfg_clkdiv[g*16 +: 16]),
            .cfg_start          (cfg_start[g*ADDR_W +: ADDR_W]),
            .cfg_wrap_bottom    (cfg_wrap_bottom[g*ADDR_W +: ADDR_W]),
            .cfg_wrap_top       (cfg_wrap_top[g*ADDR_W +: ADDR_W]),
            .cfg_out_base       (cfg_out_base[g*3 +: 3]),
            .cfg_out_count      (cfg_out_count[g*4 +: 4]),
            .cfg_set_base       (cfg_set_base[g*3 +: 3]),
            .cfg_set_count      (cfg_set_count[g*3 +: 3]),
            .cfg_in_base        (cfg_in_base[g*3 +: 3]),
            .cfg_jmp_pin        (cfg_jmp_pin[g*3 +: 3]),
            .cfg_out_shift_right(cfg_out_shift_right[g]),
            .cfg_in_shift_right (cfg_in_shift_right[g]),
            .cfg_pull_thresh    (cfg_pull_thresh[g*6 +: 6]),
            .pc_out(pc), .instr(imem[pc]),
            .pins_in(pin_s2), .pins_out(sm_pout[g]), .pins_oe(sm_poe[g]),
            .tx_data(txd), .tx_empty(tx_empty_i), .tx_ren(tx_ren_i),
            .rx_data(rxd), .rx_full(rx_full_i), .rx_wen(rx_wen_i),
            .stalled(sm_stalled[g]));
    end endgenerate

    // SM1 wins if both claim a pin (configs should not overlap)
    assign pins_out = (sm_pout[1] & own[1]) | (sm_pout[0] & own[0] & ~own[1]);
    assign pins_oe  = (sm_poe[1]  & own[1]) | (sm_poe[0]  & own[0] & ~own[1]);
endmodule

`default_nettype wire
