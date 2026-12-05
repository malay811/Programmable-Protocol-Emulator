// pe_sm.v - one protocol-engine state machine
//
// A tiny deterministic processor built for bit-banging:
//   * every instruction takes exactly 1 tick (no caches, no interrupts, no pipeline)
//   * every instruction carries a 5-bit delay field: hold for 0..31 extra ticks
//   * WAIT stalls until a pin reaches a level (I2C clock stretching, UART RX start bit)
//   * OSR / ISR shift registers move 1..32 bits per instruction to/from pins
//   * per-pin output-enable gives open-drain / bidirectional pins
//   * a 16-bit clock divider sets the tick rate, so one program runs at any baud rate
//
// Instruction format (16 bit):
//   [15:13] opcode   [12:8] delay   [7:0] operands
//
//   000 JMP   [7:5] cond   [4:0] addr
//             cond: 0 always, 1 !X, 2 X--, 3 !Y, 4 Y--, 5 X!=Y, 6 PIN, 7 !OSRE
//   001 WAIT  [7] polarity  [6:5] src (0 = absolute GPIO, 1 = pin relative to IN base)  [2:0] index
//   010 IN    [7:5] src  (0 PINS, 1 X, 2 Y, 3 NULL, 6 ISR, 7 OSR)          [4:0] bit count (0 = 32)
//   011 OUT   [7:5] dest (0 PINS, 1 X, 2 Y, 3 NULL, 4 PINDIRS, 5 PC, 6 ISR) [4:0] bit count (0 = 32)
//   100 PUSH/PULL  [7] 0 = PUSH, 1 = PULL   [5] block
//   101 MOV   [7:5] dest (0 PINS, 1 X, 2 Y, 3 PINDIRS, 5 PC, 6 ISR, 7 OSR)
//             [4:3] op (0 none, 1 invert, 2 bit-reverse)
//             [2:0] src  (0 PINS, 1 X, 2 Y, 3 NULL, 5 STATUS, 6 ISR, 7 OSR)
//   110 NOP   (reserved for future IRQ / sync between engines)
//   111 SET   [7:5] dest (0 PINS, 1 X, 2 Y, 4 PINDIRS)  [4:0] immediate data
//
// Edge-case behaviour (each one is tested in tb_sm):
//   * timing         : an instruction with delay d takes exactly (d+1) ticks;
//                      a tick is every cfg_clkdiv clocks (0 and 1 both = every clock)
//   * stalls         : WAIT / blocking PULL / blocking PUSH repeat until they can
//                      complete; the delay starts only AFTER they complete
//   * jmp x-- / y--  : jumps if the register was non-zero, decrements ALWAYS
//                      (0 becomes 0xFFFFFFFF)
//   * PC             : after .wrap (cfg_wrap_top) goes to .wrap_target (cfg_wrap_bottom),
//                      otherwise +1 and 31 -> 0
//   * SET count 0    : no pins change. Pin ranges wrap past pin 7 to pin 0
//   * OUT n > pins   : only cfg_out_count pins change; the rest of the bits are discarded
//   * bit count 0    : means 32 for IN and OUT
//   * pull_thresh 0  : means 32
//   * PULL noblock on empty TX FIFO : OSR <= X (lets a program repeat the last word)
//   * PUSH noblock on full RX FIFO  : word dropped, ISR still cleared
//   * enable = 0     : everything frozen (PC, delay, divider, registers, pins)
//   * reset          : PC <= cfg_start, all registers 0, all pins input (oe = 0)
`default_nettype none

module pe_sm #(
    parameter ADDR_W = 5                    // 32-word instruction memory
) (
    input  wire              clk,
    input  wire              rst,
    input  wire              enable,

    // ---- configuration (static while running) ----
    input  wire [15:0]       cfg_clkdiv,      // tick every cfg_clkdiv clocks (0 or 1 = every clock)
    input  wire [ADDR_W-1:0] cfg_start,       // PC after reset
    input  wire [ADDR_W-1:0] cfg_wrap_bottom, // .wrap_target
    input  wire [ADDR_W-1:0] cfg_wrap_top,    // .wrap  (free jump back, costs no instruction)
    input  wire [2:0]        cfg_out_base,
    input  wire [3:0]        cfg_out_count,   // 0..8 pins written by OUT / MOV PINS
    input  wire [2:0]        cfg_set_base,
    input  wire [2:0]        cfg_set_count,   // 0..5 pins written by SET
    input  wire [2:0]        cfg_in_base,
    input  wire [2:0]        cfg_jmp_pin,
    input  wire              cfg_out_shift_right, // 1 = LSB first (UART), 0 = MSB first (SPI)
    input  wire              cfg_in_shift_right,
    input  wire [5:0]        cfg_pull_thresh,     // bits per word for the !OSRE condition (1..32)

    // ---- instruction memory read port ----
    output wire [ADDR_W-1:0] pc_out,
    input  wire [15:0]       instr,

    // ---- pins ----
    input  wire [7:0]        pins_in,
    output reg  [7:0]        pins_out,
    output reg  [7:0]        pins_oe,

    // ---- TX FIFO (host -> SM) ----
    input  wire [31:0]       tx_data,
    input  wire              tx_empty,
    output reg               tx_ren,

    // ---- RX FIFO (SM -> host) ----
    output reg  [31:0]       rx_data,
    input  wire              rx_full,
    output reg               rx_wen,

    // ---- debug ----
    output wire              stalled
);
    // ------------------------------------------------------------------
    // Architectural state
    // ------------------------------------------------------------------
    generate if (ADDR_W > 5 || ADDR_W < 1) begin : bad_param
        initial begin
            $display("pe_sm: ADDR_W must be 1..5 (jump targets are 5 bits)");
            $finish;
        end
    end endgenerate

    reg [ADDR_W-1:0] pc;
    reg [31:0]       x, y, osr, isr;
    reg [5:0]        osr_cnt;     // bits shifted out of OSR since last PULL (32 = empty)
    reg [5:0]        isr_cnt;     // bits shifted into ISR since last PUSH
    reg [4:0]        delay_cnt;
    reg [15:0]       div_cnt;

    assign pc_out = pc;

    // ------------------------------------------------------------------
    // Clock divider -> tick
    // ------------------------------------------------------------------
    wire div_one = (cfg_clkdiv <= 16'd1);
    wire tick    = enable && (div_one || (div_cnt == cfg_clkdiv - 16'd1));

    always @(posedge clk) begin
        if (rst || !enable || div_one || tick) div_cnt <= 16'd0;
        else                                  div_cnt <= div_cnt + 16'd1;
    end

    // ------------------------------------------------------------------
    // Decode
    // ------------------------------------------------------------------
    wire [2:0] op      = instr[15:13];
    wire [4:0] delay   = instr[12:8];
    wire [2:0] f_hi    = instr[7:5];      // cond / src / dest
    wire [4:0] f_lo    = instr[4:0];      // addr / count / immediate
    wire [5:0] bitcnt  = (f_lo == 5'd0) ? 6'd32 : {1'b0, f_lo};

    localparam OP_JMP = 3'd0, OP_WAIT = 3'd1, OP_IN = 3'd2, OP_OUT = 3'd3,
               OP_PP  = 3'd4, OP_MOV  = 3'd5, OP_NOP = 3'd6, OP_SET = 3'd7;

    // ------------------------------------------------------------------
    // Helpers
    // ------------------------------------------------------------------
    function [31:0] mask_n;            // low n bits set, n = 1..32
        input [5:0] n;
        mask_n = (n >= 6'd32) ? 32'hFFFF_FFFF : ((32'd1 << n) - 32'd1);
    endfunction

    function [31:0] bitrev;
        input [31:0] v;
        integer k;
        begin
            for (k = 0; k < 32; k = k + 1) bitrev[k] = v[31-k];
        end
    endfunction

    // read 8 pins starting at base, wrapping around (pin base -> bit 0)
    function [31:0] read_pins;
        input [7:0] p;
        input [2:0] base;
        integer k;
        begin
            read_pins = 32'd0;
            for (k = 0; k < 8; k = k + 1) read_pins[k] = p[(base + k) % 8];
        end
    endfunction

    // write `count` bits of `data` to `cur`, starting at pin `base`, wrapping
    function [7:0] write_pins;
        input [7:0]  cur;
        input [31:0] data;
        input [2:0]  base;
        input [3:0]  count;
        integer k;
        begin
            write_pins = cur;
            for (k = 0; k < 8; k = k + 1)
                if (k < count) write_pins[(base + k) % 8] = data[k];
        end
    endfunction

    // count clamp (OUT n writes at most out_count pins)
    function [3:0] min_cnt;
        input [5:0] n;
        input [3:0] limit;
        min_cnt = (n < {2'b0, limit}) ? n[3:0] : limit;
    endfunction

    wire [31:0] pins_val = read_pins(pins_in, cfg_in_base);
    wire [5:0]  thresh   = (cfg_pull_thresh == 6'd0 || cfg_pull_thresh > 6'd32) ? 6'd32 : cfg_pull_thresh;
    wire        osre     = (osr_cnt >= thresh);

    // generic source mux used by IN and MOV
    function [31:0] src_val;
        input [2:0] s;
        input [31:0] pv, xv, yv, iv, ov;
        input        status;
        case (s)
            3'd0: src_val = pv;
            3'd1: src_val = xv;
            3'd2: src_val = yv;
            3'd5: src_val = {32{status}};
            3'd6: src_val = iv;
            3'd7: src_val = ov;
            default: src_val = 32'd0;          // NULL
        endcase
    endfunction

    // ------------------------------------------------------------------
    // Stall detection (instruction cannot complete this tick)
    // ------------------------------------------------------------------
    wire [2:0] wait_idx  = (f_hi[1:0] == 2'd1) ? ((cfg_in_base + f_lo[2:0]) % 8) : f_lo[2:0];
    wire       wait_pin  = pins_in[wait_idx];
    wire       wait_stall = (op == OP_WAIT) && (wait_pin != f_hi[2]);

    wire is_pull = (op == OP_PP) &&  instr[7];
    wire is_push = (op == OP_PP) && !instr[7];
    wire pp_block = instr[5];
    wire pull_stall = is_pull && pp_block && tx_empty;
    wire push_stall = is_push && pp_block && rx_full;

    wire in_delay = (delay_cnt != 5'd0);
    wire stall    = !in_delay && (wait_stall || pull_stall || push_stall);
    assign stalled = stall;

    // ------------------------------------------------------------------
    // Main execute
    // ------------------------------------------------------------------
    reg [ADDR_W-1:0] next_pc;
    reg              jumped;
    reg [31:0]       data_v;
    reg [31:0]       x_n, y_n, osr_n, isr_n;
    reg [5:0]        osr_cnt_n, isr_cnt_n;
    reg [7:0]        pout_n, poe_n;
    reg              cond;

    always @(*) begin
        // defaults: nothing changes
        x_n = x; y_n = y; osr_n = osr; isr_n = isr;
        osr_cnt_n = osr_cnt; isr_cnt_n = isr_cnt;
        pout_n = pins_out; poe_n = pins_oe;
        jumped = 1'b0; next_pc = pc;
        tx_ren = 1'b0; rx_wen = 1'b0; rx_data = isr;
        data_v = 32'd0; cond = 1'b0;

        if (tick && !in_delay && !stall) begin
            case (op)
            // -------------------------------------------------- JMP
            OP_JMP: begin
                case (f_hi)
                    3'd0: cond = 1'b1;
                    3'd1: cond = (x == 32'd0);
                    3'd2: begin cond = (x != 32'd0); x_n = x - 32'd1; end
                    3'd3: cond = (y == 32'd0);
                    3'd4: begin cond = (y != 32'd0); y_n = y - 32'd1; end
                    3'd5: cond = (x != y);
                    3'd6: cond = pins_in[cfg_jmp_pin];
                    3'd7: cond = !osre;
                endcase
                if (cond) begin jumped = 1'b1; next_pc = f_lo[ADDR_W-1:0]; end
            end
            // -------------------------------------------------- WAIT (only reaches here when satisfied)
            OP_WAIT: ;
            // -------------------------------------------------- IN
            OP_IN: begin
                data_v = src_val(f_hi, pins_val, x, y, isr, osr, tx_empty) & mask_n(bitcnt);
                if (cfg_in_shift_right)
                    isr_n = (bitcnt == 6'd32) ? data_v : ((isr >> bitcnt) | (data_v << (6'd32 - bitcnt)));
                else
                    isr_n = (bitcnt == 6'd32) ? data_v : ((isr << bitcnt) | data_v);
                isr_cnt_n = ({1'b0, isr_cnt} + {1'b0, bitcnt} > 7'd32) ? 6'd32 : isr_cnt + bitcnt;
            end
            // -------------------------------------------------- OUT
            OP_OUT: begin
                if (cfg_out_shift_right) begin
                    data_v = osr & mask_n(bitcnt);
                    osr_n  = (bitcnt == 6'd32) ? 32'd0 : (osr >> bitcnt);
                end else begin
                    data_v = (bitcnt == 6'd32) ? osr : (osr >> (6'd32 - bitcnt));
                    osr_n  = (bitcnt == 6'd32) ? 32'd0 : (osr << bitcnt);
                end
                osr_cnt_n = ({1'b0, osr_cnt} + {1'b0, bitcnt} > 7'd32) ? 6'd32 : osr_cnt + bitcnt;
                case (f_hi)
                    3'd0: pout_n = write_pins(pins_out, data_v, cfg_out_base, min_cnt(bitcnt, cfg_out_count));
                    3'd1: x_n = data_v;
                    3'd2: y_n = data_v;
                    3'd4: poe_n = write_pins(pins_oe, data_v, cfg_out_base, min_cnt(bitcnt, cfg_out_count));
                    3'd5: begin jumped = 1'b1; next_pc = data_v[ADDR_W-1:0]; end
                    3'd6: begin isr_n = data_v; isr_cnt_n = bitcnt; end
                    default: ;                          // NULL: discard bits
                endcase
            end
            // -------------------------------------------------- PUSH / PULL
            OP_PP: begin
                if (is_pull) begin
                    if (!tx_empty) begin
                        tx_ren = 1'b1; osr_n = tx_data;
                    end else begin
                        osr_n = x;                       // non-blocking pull on empty: copy X
                    end
                    osr_cnt_n = 6'd0;
                end else begin
                    if (!rx_full) rx_wen = 1'b1;         // non-blocking push on full: dropped
                    isr_n = 32'd0; isr_cnt_n = 6'd0;
                end
            end
            // -------------------------------------------------- MOV
            OP_MOV: begin
                data_v = src_val(instr[2:0], pins_val, x, y, isr, osr, tx_empty);
                case (instr[4:3])
                    2'd1: data_v = ~data_v;
                    2'd2: data_v = bitrev(data_v);
                    default: ;
                endcase
                case (f_hi)
                    3'd0: pout_n = write_pins(pins_out, data_v, cfg_out_base, cfg_out_count);
                    3'd1: x_n = data_v;
                    3'd2: y_n = data_v;
                    3'd3: poe_n = write_pins(pins_oe, data_v, cfg_out_base, cfg_out_count);
                    3'd5: begin jumped = 1'b1; next_pc = data_v[ADDR_W-1:0]; end
                    3'd6: begin isr_n = data_v; isr_cnt_n = 6'd0; end
                    3'd7: begin osr_n = data_v; osr_cnt_n = 6'd0; end
                    default: ;
                endcase
            end
            // -------------------------------------------------- SET
            OP_SET: begin
                data_v = {27'd0, f_lo};
                case (f_hi)
                    3'd0: pout_n = write_pins(pins_out, data_v, cfg_set_base, {1'b0, cfg_set_count});
                    3'd1: x_n = data_v;
                    3'd2: y_n = data_v;
                    3'd4: poe_n  = write_pins(pins_oe, data_v, cfg_set_base, {1'b0, cfg_set_count});
                    default: ;
                endcase
            end
            default: ;                                   // NOP
            endcase

            if (!jumped)
                next_pc = (pc == cfg_wrap_top) ? cfg_wrap_bottom : pc + 1'b1;
        end
    end

    // ------------------------------------------------------------------
    // State update
    // ------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            pc <= cfg_start;
            x <= 32'd0; y <= 32'd0; osr <= 32'd0; isr <= 32'd0;
            osr_cnt <= 6'd32; isr_cnt <= 6'd0;
            delay_cnt <= 5'd0;
            pins_out <= 8'd0; pins_oe <= 8'd0;
        end else if (tick) begin
            if (in_delay) begin
                delay_cnt <= delay_cnt - 5'd1;
            end else if (!stall) begin
                pc <= next_pc;
                x <= x_n; y <= y_n; osr <= osr_n; isr <= isr_n;
                osr_cnt <= osr_cnt_n; isr_cnt <= isr_cnt_n;
                pins_out <= pout_n; pins_oe <= poe_n;
                delay_cnt <= delay;
            end
        end
    end
endmodule

`default_nettype wire
