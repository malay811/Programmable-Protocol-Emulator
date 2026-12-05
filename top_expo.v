// top_expo.v - ONE bitstream for the exhibition (Nexys 4 DDR / Nexys A7-100T)
//
// Same hardware (pe_core / pe_sm / pe_fifo, unchanged). Engine 1's protocol is
// chosen at RUN TIME by switches - no re-synthesis:
//
//   SW15 SW14 engine 1 runs             program          what you see
//    0   0    SPI master                spi_master.pio   PuTTY: "SPI  sent 0x05  read 0x05  match"
//                                       (baked in 8..20)  LEDs: byte read back
//    0   1    I2C master                i2c_master.pio   PuTTY: "ADT7420:  +27.31 C  (raw 0x0DA8)"
//                                       (loaded 21..30)   LEDs: whole degrees (10101010 = I2C error)
//    1   x    UART receiver             uart_rx.pio      type in PuTTY -> echoed back
//                                       (loaded 21..27)   LEDs: ASCII code of the key
//
//   Engine 0 always runs uart_tx.pio (baked in 0..7) and prints everything to PuTTY.
//   Flipping SW14/SW15 resets the core; the boot loader then writes the chosen
//   program into instruction memory through pe_core's imem write port, and
//   a banner line names the program now running.
//
//   SW0 = engine 0 on/off, SW1 = engine 1 on/off (pause one: the other keeps exact timing)
//   SW2 = SPI internal loopback MOSI->MISO (down: MISO from JA4, open = 0xFF)
//   SW5 = swap the SCL / SDA pads (debug: in case the sensor pins are the other way round)
//   I2C: if the sensor does not ACK, the raw sampled bits are printed and the whole
//        bus is scanned once (addresses 0x08..0x77); every device that ACKs is listed.
//   Only LD0..LD7 are used; LD8..LD15 are driven off.
//   BTNC = reset.   PuTTY: 115200 8N1.
//
//   Engine pins: 0 = UART TX (USB + JA1), 1 = SCK (JA2), 2 = MOSI (JA3), 3 = MISO (JA4),
//                4 = SDA, 5 = SCL (on-board ADT7420; copies on JA7 / JA8), 6 = UART RX (USB)
`default_nettype none

module top_expo #(
    parameter        CLK_HZ      = 100_000_000,
    parameter        BAUD        = 115_200,
    parameter        SPI_HZ      = 1_000_000,
    parameter        I2C_TICK_HZ = 2_000_000,        // 0.5 us per tick -> ~69 kHz SCL
    parameter        SPI_PERIOD  = CLK_HZ,            // one SPI byte per second
    parameter        I2C_PERIOD  = CLK_HZ,            // one temperature reading per second
    parameter [6:0]  I2C_ADDR    = 7'h4B,             // ADT7420 on the Nexys 4 DDR
    parameter        DEBOUNCE    = CLK_HZ / 50,       // mode switch must be steady 20 ms
    parameter        IDLE_WAIT   = CLK_HZ / 10        // then wait (max 100 ms) for the UART to be idle
) (
    input  wire       clk,
    input  wire       btn_rst,
    input  wire [15:0] sw,
    output reg  [7:0] led,
    output wire [7:0] led_hi,           // LD8..LD15: always off
    inout  wire [7:0] pio,
    output wire       usb_tx,
    input  wire       usb_rx,
    inout  wire       tmp_scl,
    inout  wire       tmp_sda
);
    localparam [15:0] UART_DIV = CLK_HZ / (BAUD * 8);     // uart_tx / uart_rx: 8 ticks per bit
    localparam [15:0] SPI_DIV  = CLK_HZ / (SPI_HZ * 7);   // spi_master: 7 ticks per bit
    localparam [15:0] I2C_DIV  = CLK_HZ / I2C_TICK_HZ;

    // ------------------------------------------------------------ reset + mode
    reg [3:0] por = 4'hF;
    reg [1:0] rst_sync = 2'b11;
    always @(posedge clk) begin
        if (por != 0) por <= por - 1'b1;
        rst_sync <= {rst_sync[0], btn_rst | (por != 0)};
    end
    wire hard_rst = rst_sync[1];

    assign led_hi = 8'h00;              // LD8..LD15 off

    // Mode switch: debounced (contacts chatter for a few ms), and applied only when
    // the host is idle and engine 0 has finished its character, so a change never
    // cuts a UART byte or an I2C transfer in half.
    wire       host_idle;
    reg [1:0]  m1 = 2'b00, m2 = 2'b00, cand = 2'b00, mode = 2'b00;
    reg [31:0] stable_cnt = 0, idle_cnt = 0;
    reg [3:0]  mode_rst_cnt = 4'hF;
    always @(posedge clk) begin
        m1 <= {sw[15], sw[14]};               // SW15 = UART RX, SW14 = I2C, both down = SPI
        m2 <= m1;
        if (mode_rst_cnt != 0) mode_rst_cnt <= mode_rst_cnt - 1'b1;
        if (hard_rst) begin
            mode <= m2; cand <= m2; stable_cnt <= 0; idle_cnt <= 0;
            mode_rst_cnt <= 4'hF;
        end else begin
            if (m2 != cand) begin
                cand <= m2; stable_cnt <= 0;
            end else if (stable_cnt < DEBOUNCE)
                stable_cnt <= stable_cnt + 1;

            if (cand != mode && stable_cnt >= DEBOUNCE) begin
                if (host_idle || idle_cnt >= IDLE_WAIT) begin
                    mode <= cand; idle_cnt <= 0;
                    mode_rst_cnt <= 4'hF;           // reset core + host into the new mode
                end else
                    idle_cnt <= idle_cnt + 1;
            end else
                idle_cnt <= 0;
        end
    end
    wire rst     = hard_rst | (mode_rst_cnt != 0);
    wire is_echo = mode[1];
    wire is_i2c  = !mode[1] &&  mode[0];
    wire is_spi  = !mode[1] && !mode[0];

    // ------------------------------------------------------------ boot loader
    // python3 sw/pe_asm.py sw/i2c_master.pio
    function [15:0] i2c_prog;
        input [3:0] i;
        case (i)
            4'd0: i2c_prog = 16'h80A0;   // pull block
            4'd1: i2c_prog = 16'h6025;   // out x, 5
            4'd2: i2c_prog = 16'hE181;   // set pindirs, 1 [1]   SCL low
            4'd3: i2c_prog = 16'h6781;   // out pindirs, 1 [7]   SDA = a
            4'd4: i2c_prog = 16'hE080;   // set pindirs, 0       release SCL
            4'd5: i2c_prog = 16'h27A1;   // wait 1 pin 1 [7]     clock stretching
            4'd6: i2c_prog = 16'h4001;   // in pins, 1           sample SDA
            4'd7: i2c_prog = 16'h6781;   // out pindirs, 1 [7]   SDA = b
            4'd8: i2c_prog = 16'h0057;   // jmp x-- 23
            default: i2c_prog = 16'h8020; // push block
        endcase
    endfunction

    // python3 sw/pe_asm.py sw/uart_rx.pio
    function [15:0] uart_rx_prog;
        input [3:0] i;
        case (i)
            4'd0: uart_rx_prog = 16'h2020;   // wait 0 pin 0
            4'd1: uart_rx_prog = 16'hEA27;   // set x, 7 [10]
            4'd2: uart_rx_prog = 16'h4001;   // in pins, 1
            4'd3: uart_rx_prog = 16'h0657;   // jmp x-- 23 [6]
            4'd4: uart_rx_prog = 16'h4078;   // in null, 24
            4'd5: uart_rx_prog = 16'h8020;   // push block
            default: uart_rx_prog = 16'h20A0; // wait 1 pin 0
        endcase
    endfunction

    reg  [3:0] ld_idx;
    reg        loaded;
    wire [3:0] ld_last = is_echo ? 4'd6 : 4'd9;
    always @(posedge clk) begin
        if (rst) begin
            ld_idx <= 0; loaded <= 1'b0;
        end else if (!loaded) begin
            if (ld_idx == ld_last) loaded <= 1'b1;
            else                   ld_idx <= ld_idx + 1'b1;
        end
    end

    // ------------------------------------------------------------ pads
    wire [7:0] pins_out, pins_oe;
    genvar g;
    generate for (g = 0; g < 4; g = g + 1) begin : PAD
        assign pio[g] = pins_oe[g] ? pins_out[g] : 1'bz;   // JA1..JA4: UART, SCK, MOSI, MISO
    end endgenerate
    assign usb_tx   = pins_oe[0] ? pins_out[0] : 1'b1;
    // engine pin 4 = SDA, pin 5 = SCL; SW5 swaps which pad each one uses
    wire   swap_i2c = sw[5];
    wire   pad_c15_oe = swap_i2c ? pins_oe[5] : pins_oe[4];
    wire   pad_c14_oe = swap_i2c ? pins_oe[4] : pins_oe[5];
    assign tmp_sda  = pad_c15_oe ? 1'b0 : 1'bz;           // open drain: only ever pull low
    assign tmp_scl  = pad_c14_oe ? 1'b0 : 1'bz;
    wire   eng_sda  = swap_i2c ? tmp_scl : tmp_sda;
    wire   eng_scl  = swap_i2c ? tmp_sda : tmp_scl;
    // JA7 / JA8 = registered copies of SDA / SCL for a logic analyser.
    // Driven from flip-flops, NOT wired pin-to-pin: assigning one inout port to
    // another makes Vivado merge the two pads into one net ("multi-term driver"),
    // which disconnected the I2C drivers from the sensor pins in an earlier build.
    reg [1:0] i2c_probe = 2'b11;
    always @(posedge clk) i2c_probe <= {eng_scl, eng_sda};
    assign pio[4]   = i2c_probe[0];                        // JA7: SDA copy (probe only)
    assign pio[5]   = i2c_probe[1];                        // JA8: SCL copy (probe only)
    assign pio[7:6] = 2'bzz;

    // MISO: SW2 up = internal loopback from the MOSI pad (same as a JA3->JA4 jumper)
    wire [7:0] pins_in = {1'b1, usb_rx, eng_scl, eng_sda,
                          (sw[2] ? pio[2] : pio[3]), pio[2:0]};

    // ------------------------------------------------------------ engine 1 config (by mode)
    wire [15:0] div1 = is_echo ? UART_DIV : is_i2c ? I2C_DIV : SPI_DIV;
    wire [4:0]  st1  = is_spi ? 5'd8  : 5'd21;
    wire [4:0]  wb1  = is_spi ? 5'd12 : 5'd21;
    wire [4:0]  wt1  = is_spi ? 5'd20 : is_i2c ? 5'd30 : 5'd27;
    wire [2:0]  ob1  = is_i2c ? 3'd4 : is_spi ? 3'd2 : 3'd0;
    wire [3:0]  oc1  = is_echo ? 4'd0 : 4'd1;
    wire [2:0]  sb1  = is_i2c ? 3'd5 : is_spi ? 3'd1 : 3'd0;
    wire [2:0]  sc1  = is_echo ? 3'd0 : 3'd1;
    wire [2:0]  ib1  = is_spi ? 3'd3 : is_i2c ? 3'd4 : 3'd6;
    wire        osr1 = is_echo;                 // UART LSB first, SPI / I2C MSB first
    wire [5:0]  pt1  = is_spi ? 6'd8 : 6'd32;

    // ------------------------------------------------------------ core
    reg  [1:0]  tx_wen, rx_ren;
    reg  [63:0] tx_wdata;
    wire [1:0]  tx_full, rx_empty, stalled;
    wire [63:0] rx_rdata;

    pe_core u_core (
        .clk(clk), .rst(rst),
        .imem_we(!rst && !loaded),
        .imem_waddr(5'd21 + {1'b0, ld_idx}),
        .imem_wdata(is_echo ? uart_rx_prog(ld_idx) : i2c_prog(ld_idx)),
        .sm_enable(loaded ? sw[1:0] : 2'b00),
        .cfg_clkdiv({div1, UART_DIV}),
        //                engine 1    engine 0 = uart_tx
        .cfg_start      ({st1,  5'd0}),
        .cfg_wrap_bottom({wb1,  5'd2}),
        .cfg_wrap_top   ({wt1,  5'd7}),
        .cfg_out_base   ({ob1,  3'd0}),  .cfg_out_count({oc1, 4'd1}),
        .cfg_set_base   ({sb1,  3'd0}),  .cfg_set_count({sc1, 3'd1}),
        .cfg_in_base    ({ib1,  3'd0}),  .cfg_jmp_pin  ({3'd0, 3'd0}),
        .cfg_out_shift_right({osr1, 1'b1}), .cfg_in_shift_right({osr1, 1'b1}),
        .cfg_pull_thresh({pt1, 6'd8}),
        .tx_wen(tx_wen), .tx_wdata(tx_wdata), .tx_full(tx_full),
        .rx_ren(rx_ren), .rx_rdata(rx_rdata), .rx_empty(rx_empty),
        .pins_in(pins_in), .pins_out(pins_out), .pins_oe(pins_oe),
        .sm_stalled(stalled));

    // ------------------------------------------------------------ I2C command words
    // symbol bits (a,b), 1 = pull SDA low:  data 1 = 00, data 0 = 11, START = 01, STOP = 10
    function [15:0] sym_byte;
        input [7:0] b;
        integer k;
        begin
            for (k = 0; k < 8; k = k + 1)
                sym_byte[2*k +: 2] = b[k] ? 2'b00 : 2'b11;
        end
    endfunction

    function [31:0] i2c_cmd;            // [31:27] = symbols - 1, then 2 bits per symbol
        input [2:0] i;
        case (i)
            3'd0: i2c_cmd = {5'd9, 2'b01, sym_byte({I2C_ADDR, 1'b0}), 2'b00, 7'd0}; // START, addr+W, ACK slot
            3'd1: i2c_cmd = {5'd8,        sym_byte(8'h00),            2'b00, 9'd0}; // pointer 0x00, ACK slot
            3'd2: i2c_cmd = {5'd9, 2'b01, sym_byte({I2C_ADDR, 1'b1}), 2'b00, 7'd0}; // rSTART, addr+R, ACK slot
            3'd3: i2c_cmd = {5'd8,        16'h0000,                   2'b11, 9'd0}; // read MSB, master ACK
            default: i2c_cmd = {5'd9,     16'h0000,            2'b00, 2'b10, 7'd0}; // read LSB, NACK, STOP
        endcase
    endfunction

    // ------------------------------------------------------------ text helpers
    function [7:0] hexc;
        input [3:0] v;
        hexc = (v < 10) ? ("0" + v) : ("A" + v - 10);
    endfunction

    function [15:0] frac2;              // 1/16 degree -> two decimal digits (truncated)
        input [3:0] f;
        case (f)
            0: frac2 = "00";  1: frac2 = "06";  2: frac2 = "12";  3: frac2 = "18";
            4: frac2 = "25";  5: frac2 = "31";  6: frac2 = "37";  7: frac2 = "43";
            8: frac2 = "50";  9: frac2 = "56"; 10: frac2 = "62"; 11: frac2 = "68";
           12: frac2 = "75"; 13: frac2 = "81"; 14: frac2 = "87"; default: frac2 = "93";
        endcase
    endfunction

    // ------------------------------------------------------------ host stand-in
    localparam LINE_CH = 48, LINE_W = 8 * LINE_CH;
    localparam [3:0] ST_BANNER = 0, ST_PRINT = 1, ST_WAIT = 2, ST_SPI_TX = 3, ST_SPI_RX = 4,
                     ST_SPI_FMT = 5, ST_I2C = 6, ST_I2C_FMT = 7, ST_ECHO = 8,
                     ST_SCAN_TX = 9, ST_SCAN_RX = 10, ST_SCAN_NEXT = 11,
                     ST_RECOVER_TX = 12, ST_RECOVER_RX = 13;
    localparam [15:0] CRLF = {8'h0D, 8'h0A};

    reg [3:0]        st, st_next;
    reg [31:0]       timer;
    reg [LINE_W-1:0] line;
    reg [5:0]        n_chr, line_len;
    reg [7:0]        spi_cnt, spi_got;
    reg [2:0]        n_tx, n_rx;
    reg [9:0]        r0, r1, r2, r3, r4;
    reg              lf_pending;
    reg              scanned;                  // bus scan done once since reset / mode change
    reg [6:0]        scan_addr;
    reg [7:0]        scan_found;

    // idle = waiting between transfers (or echoing) and engine 0 parked on 'pull' (UART line idle)
    assign host_idle = (st == ST_WAIT || st == ST_ECHO) && stalled[0] && !tx_wen[0] && !lf_pending;

    // I2C decode (from the sampled SDA bits)
    wire        ack_err  = r0[0] | r1[0] | r2[0];
    wire        bus_err  = (r0[8:1] != {I2C_ADDR, 1'b0});
    wire [15:0] raw      = {r3[8:1], r4[9:2]};
    wire [12:0] t13      = raw[15:3];
    wire        neg      = t13[12];
    wire [12:0] mag      = neg ? (~t13 + 13'd1) : t13;
    wire [8:0]  deg      = mag[12:4];
    wire [3:0]  d_h      = deg / 100;
    wire [3:0]  d_t      = (deg / 10) % 10;
    wire [3:0]  d_o      = deg % 10;
    wire [7:0]  sgn      = neg ? "-" : "+";
    wire [31:0] field    = (d_h != 0) ? {sgn, "0" + {4'd0, d_h}, "0" + {4'd0, d_t}, "0" + {4'd0, d_o}} :
                           (d_t != 0) ? {" ", sgn, "0" + {4'd0, d_t}, "0" + {4'd0, d_o}} :
                                        {"  ", sgn, "0" + {4'd0, d_o}};

    always @(posedge clk) begin
        tx_wen <= 2'b00;
        rx_ren <= 2'b00;
        if (rst) begin
            st <= ST_BANNER; st_next <= ST_WAIT; timer <= 0;
            line <= 0; n_chr <= 0; line_len <= 0;
            spi_cnt <= 0; spi_got <= 0; n_tx <= 0; n_rx <= 0;
            r0 <= 0; r1 <= 0; r2 <= 0; r3 <= 0; r4 <= 0;
            lf_pending <= 1'b0; led <= 8'h00; tx_wdata <= 64'd0;
            scanned <= 1'b0; scan_addr <= 7'h08; scan_found <= 8'd0;
        end else case (st)
            // ---------------------------------------------- name the program now running
            ST_BANNER: begin
                n_chr <= 0;
                if (is_spi) begin
                    line <= {CRLF, "-- SPI master: spi_master.pio --", CRLF} << (8 * (LINE_CH - 36));
                    line_len <= 36; st_next <= ST_WAIT;
                end else if (is_i2c) begin
                    line <= {CRLF, "-- I2C master: i2c_master.pio --", CRLF} << (8 * (LINE_CH - 36));
                    line_len <= 36; st_next <= ST_RECOVER_TX;
                end else begin
                    line <= {CRLF, "-- UART RX: uart_rx.pio - type something --", CRLF} << (8 * (LINE_CH - 47));
                    line_len <= 47; st_next <= ST_ECHO;
                end
                st <= ST_PRINT;
            end

            // ---------------------------------------------- stream a line to engine 0 (UART TX)
            ST_PRINT: begin
                if (!tx_full[0] && !tx_wen[0]) begin
                    tx_wen[0]      <= 1'b1;
                    tx_wdata[31:0] <= {24'd0, line[LINE_W-1 -: 8]};
                    line           <= line << 8;
                    n_chr          <= n_chr + 1'b1;
                    if (n_chr == line_len - 1) st <= st_next;
                end
            end

            ST_WAIT: begin
                if (timer >= (is_spi ? SPI_PERIOD : I2C_PERIOD) - 1) begin
                    timer <= 0; n_tx <= 0; n_rx <= 0;
                    st <= is_spi ? ST_SPI_TX : ST_I2C;
                end else
                    timer <= timer + 1;
            end

            // ---------------------------------------------- SPI: one byte out, one byte back
            ST_SPI_TX: begin
                if (loaded && !tx_full[1] && !tx_wen[1]) begin
                    tx_wen[1]       <= 1'b1;
                    tx_wdata[63:32] <= {spi_cnt, 24'd0};       // left-justified, MSB first
                    st <= ST_SPI_RX;
                end
            end
            ST_SPI_RX: begin
                if (!rx_empty[1] && !rx_ren[1]) begin
                    rx_ren[1] <= 1'b1;
                    spi_got   <= rx_rdata[39:32];
                    led       <= rx_rdata[39:32];
                    st <= ST_SPI_FMT;
                end
            end
            ST_SPI_FMT: begin
                n_chr    <= 0;
                line     <= {"SPI  sent 0x", hexc(spi_cnt[7:4]), hexc(spi_cnt[3:0]),
                             "  read 0x", hexc(spi_got[7:4]), hexc(spi_got[3:0]), "  ",
                             (spi_got == spi_cnt) ? "match" : "DIFF!", CRLF} << (8 * (LINE_CH - 34));
                line_len <= 34;
                spi_cnt  <= spi_cnt + 1'b1;
                st_next  <= ST_WAIT;
                st       <= ST_PRINT;
            end

            // ---------------------------------------------- I2C: read the ADT7420 (5 words out, 5 back)
            ST_I2C: begin
                if (n_tx != 3'd5 && loaded && !tx_full[1] && !tx_wen[1]) begin
                    tx_wen[1]       <= 1'b1;
                    tx_wdata[63:32] <= i2c_cmd(n_tx);
                    n_tx            <= n_tx + 1'b1;
                end
                if (!rx_empty[1] && !rx_ren[1]) begin
                    rx_ren[1] <= 1'b1;
                    case (n_rx)
                        3'd0: r0 <= rx_rdata[41:32];
                        3'd1: r1 <= rx_rdata[41:32];
                        3'd2: r2 <= rx_rdata[41:32];
                        3'd3: r3 <= rx_rdata[41:32];
                        default: r4 <= rx_rdata[41:32];
                    endcase
                    n_rx <= n_rx + 1'b1;
                    if (n_rx == 3'd4) st <= ST_I2C_FMT;
                end
            end
            ST_I2C_FMT: begin
                n_chr <= 0;
                if (bus_err) begin
                    line     <= {"ADT7420: I2C bus error", CRLF} << (8 * (LINE_CH - 24));
                    line_len <= 24;
                    led      <= 8'b1010_1010;
                end else if (ack_err) begin
                    line     <= {"ADT7420: no ACK at 0x", hexc({1'b0, I2C_ADDR[6:4]}), hexc(I2C_ADDR[3:0]),
                                 "  r0=", hexc({2'b00, r0[9:8]}), hexc(r0[7:4]), hexc(r0[3:0]),
                                 " r1=",  hexc({2'b00, r1[9:8]}), hexc(r1[7:4]), hexc(r1[3:0]),
                                 " r2=",  hexc({2'b00, r2[9:8]}), hexc(r2[7:4]), hexc(r2[3:0]),
                                 CRLF} << (8 * (LINE_CH - 47));
                    line_len <= 47;
                    led      <= 8'b1010_1010;
                end else begin
                    line     <= {"ADT7420: ", field, ".", frac2(mag[3:0]), " C  (raw 0x",
                                 hexc(raw[15:12]), hexc(raw[11:8]), hexc(raw[7:4]), hexc(raw[3:0]),
                                 ")", CRLF} << (8 * (LINE_CH - 34));
                    line_len <= 34;
                    led      <= deg[7:0];
                end
                st_next <= (ack_err && !bus_err && !scanned) ? ST_SCAN_TX : ST_WAIT;
                scan_addr  <= 7'h08;
                scan_found <= 8'd0;
                st      <= ST_PRINT;
            end

            // ---------------------------------------------- I2C bus recovery (once per start)
            // 9 clocks with SDA released + STOP: frees a sensor left mid-byte by a reset
            ST_RECOVER_TX: begin
                if (loaded && !tx_full[1] && !tx_wen[1]) begin
                    tx_wen[1]       <= 1'b1;
                    tx_wdata[63:32] <= {5'd9, 18'd0, 2'b10, 7'd0};
                    st <= ST_RECOVER_RX;
                end
            end
            ST_RECOVER_RX: begin
                if (!rx_empty[1] && !rx_ren[1]) begin
                    rx_ren[1] <= 1'b1;
                    timer     <= 0;
                    st        <= ST_WAIT;
                end
            end

            // ---------------------------------------------- I2C bus scan (once, after a NACK)
            // probe = START, address + W, ACK slot, STOP  (11 symbols)
            ST_SCAN_TX: begin
                if (loaded && !tx_full[1] && !tx_wen[1]) begin
                    tx_wen[1]       <= 1'b1;
                    tx_wdata[63:32] <= {5'd10, 2'b01, sym_byte({scan_addr, 1'b0}), 2'b00, 2'b10, 5'd0};
                    st <= ST_SCAN_RX;
                end
            end
            ST_SCAN_RX: begin                               // rx bit 1 = ACK slot (0 = ACK)
                if (!rx_empty[1] && !rx_ren[1]) begin
                    rx_ren[1] <= 1'b1;
                    if (!rx_rdata[33]) begin
                        scan_found <= scan_found + 1'b1;
                        n_chr      <= 0;
                        line       <= {"I2C scan: device at 0x", hexc({1'b0, scan_addr[6:4]}), hexc(scan_addr[3:0]),
                                       CRLF} << (8 * (LINE_CH - 26));
                        line_len   <= 26;
                        st_next    <= ST_SCAN_NEXT;
                        st         <= ST_PRINT;
                    end else
                        st <= ST_SCAN_NEXT;
                end
            end
            ST_SCAN_NEXT: begin
                if (scan_addr == 7'h77) begin
                    scanned  <= 1'b1;
                    n_chr    <= 0;
                    if (swap_i2c) begin
                        line     <= {"I2C scan done: 0x", hexc(scan_found[7:4]), hexc(scan_found[3:0]),
                                     " found (SCL/SDA swapped)", CRLF} << (8 * (LINE_CH - 45));
                        line_len <= 45;
                    end else begin
                        line     <= {"I2C scan done: 0x", hexc(scan_found[7:4]), hexc(scan_found[3:0]),
                                     " found", CRLF} << (8 * (LINE_CH - 27));
                        line_len <= 27;
                    end
                    st_next  <= ST_WAIT;
                    st       <= ST_PRINT;
                end else begin
                    scan_addr <= scan_addr + 1'b1;
                    st <= ST_SCAN_TX;
                end
            end

            // ---------------------------------------------- UART RX: echo every key (Enter -> CR LF)
            ST_ECHO: begin
                if (!tx_full[0] && !tx_wen[0]) begin
                    if (lf_pending) begin
                        tx_wen[0]      <= 1'b1;
                        tx_wdata[31:0] <= 32'h0A;
                        lf_pending     <= 1'b0;
                    end else if (!rx_empty[1] && !rx_ren[1]) begin
                        rx_ren[1]      <= 1'b1;
                        tx_wen[0]      <= 1'b1;
                        tx_wdata[31:0] <= {24'd0, rx_rdata[39:32]};
                        led            <= rx_rdata[39:32];
                        if (rx_rdata[39:32] == 8'h0D) lf_pending <= 1'b1;
                    end
                end
            end

            default: st <= ST_BANNER;
        endcase
    end
endmodule

`default_nettype wire
