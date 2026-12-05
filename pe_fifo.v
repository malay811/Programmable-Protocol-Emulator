// Synchronous FIFO(Same clock for reader & writer)
// FWFT(First word fall through): The oldest entry in FIFO is always available on 'rdata' by asserting 'ren' that old data got read & removed.

// This module is used for the TX FIFO (Host -> State machine, eg., UART RX) and RX FIFO (State machine -> Host, eg., I2C).

// Behaviour in every corner case:
//   * Write while FIFO is full! : Write ignored, overflow = 1 for that cycle.
//   * Read while FIFO is empty! : Read ignored, underflow = 1 for that cycle.
//   * Read + write while full!  : Read happens, write ignored (overflow = 1).
//                                 Delibrately done, so 'full' dependent only on what is stored now, never on what the reader is doing this cycle.
//   * Read + write while empty! : Write happens, read ignored (underflow = 1);
//                                 The new word appears on 'rdata' next cycle.
//   * Read + write otherwise    : Both happens.
//   * 'rdata' while empty       : Returns '0' instead of old leftover data or the simulator's unknown value(X).
//   * 'reset'                   : Synchronous, empties the FIFO!

`default_nettype none

// Verilog normally creates a 1-bit wire automatically for any name it has not seen declared. 
// So a typo such as "wdat" instead of "wdata" compiles without error and connects to a new, unused wire.
// This is a bug. With "none", every signal must be declared, so a misspelled name stops compilation with an error instead.

module pe_fifo #(
    parameter WIDTH      = 32, // Each word is 32-bits.
    parameter DEPTH_LOG2 = 2  // It must be >= 1. Here, there are total 4 entries allowed, as entries = 2^(DEPTH_LOG2).
) (
    input  wire                clk,
    input  wire                rst,
    // Write side
    input  wire                wen,
    input  wire [WIDTH-1:0]    wdata,
    output wire                full,
    // Read side (if 'empty' is 0, 'rdata' already holds real data.)
    input  wire                ren,
    output wire [WIDTH-1:0]    rdata,
    output wire                empty,
    // Status
    output wire [DEPTH_LOG2:0] level,     //'level' counts how many words are stored, not which slot a word is in, and the count includes zero. With 4 slots the FIFO can hold 0, 1, 2, 3 or 4 words. Zero means empty and four means full, so that is five possible answers.
    output wire                overflow,  // Write attempted while full.
    output wire                underflow  // Read attempted while empty.
);
    localparam DEPTH = 1 << DEPTH_LOG2;
    // Shift '1' to the left 2-times, so 'DEPTH' = 100, which is 4. So DEPTH is the number of slots.

    // Parameter check
    generate if (DEPTH_LOG2 < 1) begin : bad_param
        initial begin
            $display("pe_fifo: DEPTH_LOG2 must be >= 1 (got %0d)", DEPTH_LOG2);
            $finish;
        end
    end endgenerate

    reg [WIDTH-1:0]    mem [0:DEPTH-1]; // This is the storage: 4 slots, each 32 bits.
    reg [DEPTH_LOG2:0] wptr, rptr; 
    // 'wptr' tells where the next word goes. 'rptr' tells where the oldest word sits.
    // The problem is that both "empty" and "full" leave the two pointers on the same slot. When empty, the reader has caught up with the writer. When full, the writer has gone all the way round and caught the reader from behind.
    // It is fixed by making each pointer one bit wider than needed: 3 bits for 4 slots. The lower 2 bits pick the slot, and the extra top bit flips each time a pointer completes a lap. If the pointers are on the same slot & top bit is also same, so the FIFO is empty. If they are on the same slot but the top bits differ, so it is full.
    
    wire [DEPTH_LOG2-1:0] waddr = wptr[DEPTH_LOG2-1:0];
    wire [DEPTH_LOG2-1:0] raddr = rptr[DEPTH_LOG2-1:0];
    // 'waddr' and 'raddr', is the actual slot number, 0 to 3, used to index the memory.
    
    // 'assign' doesn't wait for clock edge.
    assign empty     = (wptr == rptr);
    assign full      = (waddr == raddr) && (wptr[DEPTH_LOG2] != rptr[DEPTH_LOG2]); //'MSB' differs.
    assign level     = wptr - rptr; 
    // The number of stored words is how far ahead the writer is.
    // The 3-bit subtraction also handles wrap-around. eg., if wptr = 001 and rptr = 101, then 1 - 5 in 3 bits gives 100, which is 4: full.
    assign rdata     = empty ? {WIDTH{1'b0}} : mem[raddr]; // FWFT
    assign overflow  = wen && full;
    assign underflow = ren && empty;

    wire do_write = wen && !full;
    wire do_read  = ren && !empty;

    always @(posedge clk) begin
        if (rst) begin // Synchronus 'rst'
            wptr <= 0;
            rptr <= 0;
        end else begin
            if (do_write) wptr <= wptr + 1'b1;
            if (do_read)  rptr <= rptr + 1'b1;
            // When a 3-bit pointer is at 111 and add 1, it rolls over to 000.
        end
    end

    // Storage has no reset (lets FPGA tools use LUT RAM)
    always @(posedge clk)
        if (!rst && do_write) mem[waddr] <= wdata;
    // The memory is never cleared on reset. That's deliberate: in a Xilinx FPGA, a small memory without a reset can be built from LUTs used as tiny RAMs (Distributed RAM). Which is cheaper than FF.
    // It is safe because after reset the pointers say "empty". rdata is forced to 0 while empty. 

endmodule

`default_nettype wire

// The 'none' setting above stays active for every file compiled after this one.
// This line puts back the normal Verilog default (implicit wires allowed), so other files, such as vendor or third-party code that may rely on
// implicit wires, can compile expected.
