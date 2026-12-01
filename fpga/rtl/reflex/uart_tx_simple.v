// uart_tx_simple.v
// Simple UART transmitter (8N1) parameterizable baud
// Generates serial data stream: start(0), 8 data bits LSB first, stop(1)
// Handshake: assert tx_start with a byte when tx_busy=0. tx_done pulses 1 clk when finished.

module uart_tx_simple #(
    parameter CLK_HZ = 125_000_000,
    parameter BAUD   = 1_000_000
) (
    input  wire clk,
    input  wire rst,
    input  wire tx_start,
    input  wire [7:0] tx_data,
    output reg  tx_line,      // Idle high
    output reg  tx_busy,
    output reg  tx_done
);

    localparam integer DIVISOR = CLK_HZ / BAUD; // Assume clean integer; adjust if needed
    localparam integer CTR_W = $clog2(DIVISOR);

    reg [CTR_W-1:0] baud_cnt;
    reg baud_tick;

    reg [3:0] bit_idx; // 0..9 (start + 8 data + stop)
    reg [7:0] shreg;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            baud_cnt <= 0;
            baud_tick <= 0;
        end else begin
            if (tx_busy) begin
                if (baud_cnt == DIVISOR-1) begin
                    baud_cnt <= 0;
                    baud_tick <= 1'b1;
                end else begin
                    baud_cnt <= baud_cnt + 1'b1;
                    baud_tick <= 1'b0;
                end
            end else begin
                baud_cnt <= 0;
                baud_tick <= 1'b0;
            end
        end
    end

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            tx_line <= 1'b1;
            tx_busy <= 1'b0;
            tx_done <= 1'b0;
            bit_idx <= 0;
            shreg <= 8'h00;
        end else begin
            tx_done <= 1'b0;
            if (!tx_busy) begin
                if (tx_start) begin
                    // Load and begin frame
                    shreg <= tx_data;
                    tx_busy <= 1'b1;
                    bit_idx <= 0;
                    tx_line <= 1'b0; // start bit
                end else begin
                    tx_line <= 1'b1; // idle
                end
            end else begin
                if (baud_tick) begin
                    bit_idx <= bit_idx + 1'b1;
                    case (bit_idx)
                        0: begin // just sent start, now send bit0
                            tx_line <= shreg[0];
                        end
                        1: tx_line <= shreg[1];
                        2: tx_line <= shreg[2];
                        3: tx_line <= shreg[3];
                        4: tx_line <= shreg[4];
                        5: tx_line <= shreg[5];
                        6: tx_line <= shreg[6];
                        7: tx_line <= shreg[7];
                        8: tx_line <= 1'b1; // stop bit
                        9: begin
                            // Frame complete
                            tx_busy <= 1'b0;
                            tx_done <= 1'b1;
                            tx_line <= 1'b1; // idle
                        end
                        default: begin
                            tx_line <= 1'b1;
                        end
                    endcase
                end
            end
        end
    end
endmodule
