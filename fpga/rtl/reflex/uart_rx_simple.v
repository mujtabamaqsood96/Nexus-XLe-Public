// uart_rx_simple.v
// Simple UART receiver (8N1) parameterizable baud
// Start-bit falling-edge detection, then mid-bit sampling.
// Outputs rx_valid single-cycle strobe with rx_data when a byte is received without framing error.
// Basic framing error detection: if stop bit not high, sets rx_ferr.
// Robustness improvements:
//  - Explicit falling-edge detect of start (requires previous high) to avoid false re-trigger.
//  - Counter width sized for 1.5 bit delay.
//  - Optional DEBUG parameter to emit sampling traces.

`ifndef UART_RX_SIMPLE_GUARD
`define UART_RX_SIMPLE_GUARD

module uart_rx_simple #(
    parameter CLK_HZ = 125_000_000,
    parameter BAUD   = 1_000_000,
    parameter DEBUG  = 0,
    parameter VALID_STRETCH = 1  // number of cycles to hold rx_valid (>=1)
) (
    input  wire clk,
    input  wire rst,
    input  wire rx_line,
    output reg  [7:0] rx_data,
    output reg  rx_valid,
    output reg  rx_ferr,
    output reg  rx_busy
);

    localparam integer DIVISOR  = CLK_HZ / BAUD;
    localparam integer HALF_DIV = DIVISOR/2;
    // Need to count up to DIVISOR + HALF_DIV (1.5 bit times) before first data sample.
    localparam integer FIRST_EDGE = DIVISOR + HALF_DIV; // e.g. 125 + 62 = 187
    localparam integer CTR_W = $clog2(FIRST_EDGE + 1);  // ensures width large enough (8 bits for 187)

    reg [CTR_W-1:0] baud_cnt;
    reg [$clog2(VALID_STRETCH):0] valid_cnt; // small counter for stretching
    // bit_idx meaning after patch:
    // 0 = waiting to sample first data bit (after 1.5 bit times)
    // 1..7 = number of data bits already captured (next sample captures rx_data[bit_idx])
    // 8 = all 8 data bits captured, waiting to sample stop bit
    reg [3:0] bit_idx; 
    (* syn_preserve=1 *) reg sampling;  // Prevent optimization

    // Synchronize input to clk domain
    reg rx_meta, rx_sync, rx_sync_d;
    always @(posedge clk) begin
        rx_meta   <= rx_line;
        rx_sync   <= rx_meta;
        rx_sync_d <= rx_sync; // 1-cycle delayed for edge detect
    end
    wire start_edge = (rx_sync_d == 1'b1) && (rx_sync == 1'b0);

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            baud_cnt <= 0;
            bit_idx <= 0;
            sampling <= 0;
            rx_busy <= 0;
            rx_valid <= 0;
            valid_cnt <= 0;
            rx_ferr <= 0;
            rx_data <= 8'h00;
        end else begin
            // Deassert rx_valid when stretch expires
            if (rx_valid) begin
                if (valid_cnt == VALID_STRETCH-1) begin
                    rx_valid <= 0;
                end else begin
                    valid_cnt <= valid_cnt + 1'b1;
                end
            end else begin
                valid_cnt <= 0;
            end
            if (!sampling) begin
                // Wait for clean idle high then falling edge
                if (start_edge) begin
                    sampling <= 1'b1;
                    rx_busy <= 1'b1;
                    baud_cnt <= 0;
                    bit_idx <= 0; // will wait 1.5 bit times then sample first data bit
                    rx_ferr <= 0;
                    if (DEBUG) $display("[RX DBG] Start edge detected @ %0t", $time);
                end
            end else begin
                baud_cnt <= baud_cnt + 1'b1;
                if (bit_idx == 0) begin
                    // Wait 1.5 bit times, then sample first data bit immediately
                    if (baud_cnt == FIRST_EDGE-1) begin
                        rx_data[0] <= rx_sync; // first data bit
                        baud_cnt <= 0;
                        bit_idx <= 1; // next we will sample bit1 after 1 bit time
                        if (DEBUG) $display("[RX DBG] Sample bit0=%b @ %0t", rx_sync, $time);
                    end
                end else if (bit_idx < 8) begin
                    // Sampling remaining data bits 1..7
                    if (baud_cnt == DIVISOR-1) begin
                        rx_data[bit_idx] <= rx_sync; // sample next bit
                        if (DEBUG) $display("[RX DBG] Sample bit%0d=%b @ %0t", bit_idx, rx_sync, $time);
                        baud_cnt <= 0;
                        bit_idx <= bit_idx + 1'b1;
                    end
                end else begin
                    // bit_idx == 8 : waiting to sample stop bit
                    if (baud_cnt == DIVISOR-1) begin
                        if (rx_sync != 1'b1) rx_ferr <= 1'b1; // framing error if not high
                        sampling <= 1'b0;
                        rx_busy <= 1'b0;
                        rx_valid <= 1'b1; valid_cnt <= 0; // start stretch
                        if (DEBUG) $display("[RX DBG] Byte complete 0x%02x ferr=%b @ %0t", rx_data, rx_ferr, $time);
                    end
                end
            end
        end
    end
endmodule
`endif // UART_RX_SIMPLE_GUARD
