// scs_packet_writer.v
`include "scs_defs.v"
// Constructs SCServo packet: 0xFF 0xFF ID LENGTH INST/ERR PARAMS... CHECKSUM
// Provide: start + id + instruction + param_count + param stream.
// LENGTH = param_count + 2 (inst + checksum) per protocol.
// Checksum = bitwise NOT of (ID + LENGTH + INST + sum(params)).
// Simple handshake: assert start when busy==0 with id, instruction, param_count set.
// Then present params sequentially with param_valid. Module will raise param_ready for each param accepted.
// After last param, it transmits remaining bytes. tx_busy asserted while shifting out bytes.
// Byte output handshake: connects to uart_tx_simple via tx_start/tx_data.

module scs_packet_writer #(
    parameter CLK_HZ = 50_000_000,
    parameter BAUD   = 1_000_000,
    parameter MAX_PARAMS = 16,
    parameter DEBUG = 0
) (
    input  wire clk,
    input  wire rst,
    // Control
    input  wire start,
    input  wire [7:0] id,
    input  wire [7:0] instruction,
    input  wire [4:0] param_count, // up to 31 but limited by MAX_PARAMS
    output reg  busy,
    // Param streaming in
    input  wire [7:0] param_data,
    input  wire       param_valid,
    output reg        param_ready,
    output reg        param_req,
    // UART interface out
    output reg  [7:0] tx_data,
    output reg        tx_start,
    input  wire       tx_busy,
    output reg        done
);

    localparam S_IDLE   = 3'd0;
    localparam S_HDR1   = 3'd1;
    localparam S_HDR2   = 3'd2;
    localparam S_ID     = 3'd3;
    localparam S_LEN    = 3'd4;
    localparam S_INST   = 3'd5;
    localparam S_PARAMS = 3'd6;
    localparam S_CHK    = 3'd7;

    reg [2:0] state;
    reg [7:0] length_byte;
    reg [7:0] checksum_acc;
    reg [4:0] param_idx;
    reg [7:0] param_latched; // holds param byte being transmitted for checksum
    // Handshake helper: keep tx_start asserted until transmitter latches (tx_busy goes high)
    reg launch_pending;

    wire [7:0] checksum = ~checksum_acc;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state <= S_IDLE;
            busy <= 0;
            tx_start <= 0;
            tx_data <= 8'h00;
            done <= 0;
            param_ready <= 0;
            param_req   <= 0;
            checksum_acc <= 0;
            length_byte <= 0;
            param_idx <= 0;
            param_latched <= 8'h00;
            launch_pending <= 0;
        end else begin
            // Default deassert tx_start unless we are holding it for launch handshake
            if (!launch_pending) tx_start <= 0;
            done <= 0;
            param_ready <= 0;
            param_req   <= 0;
            case (state)
                S_IDLE: begin
                    busy <= 0;
                    if (start) begin
                        busy <= 1;
                        // Prepare length: params + 2 (INST + CHK)
                        length_byte <= param_count + 8'd2;
                        checksum_acc <= id + (param_count + 8'd2) + instruction; // Add components
                        param_idx <= 0;
                        state <= S_HDR1;
                        launch_pending <= 0;
                        if (DEBUG) $display("[PW DBG] Start latched id=%02x inst=%02x params=%0d @ %0t", id, instruction, param_count, $time);
                    end
                end
                // Generic pattern for byte launch states: issue when !tx_busy && !launch_pending
                // hold tx_start asserted until tx_busy observed high next cycle, then advance state.
                S_HDR1, S_HDR2, S_ID, S_LEN, S_INST, S_CHK: begin
                    if (!launch_pending) begin
                        if (!tx_busy) begin
                            case (state)
                                S_HDR1: begin tx_data <= 8'hFF; if (DEBUG) $display("[PW DBG] Send HDR1 FF @ %0t", $time); end
                                S_HDR2: begin tx_data <= 8'hFF; if (DEBUG) $display("[PW DBG] Send HDR2 FF @ %0t", $time); end
                                S_ID:   begin tx_data <= id;    if (DEBUG) $display("[PW DBG] Send ID %02x @ %0t", id, $time); end
                                S_LEN:  begin tx_data <= length_byte; if (DEBUG) $display("[PW DBG] Send LEN  %0d @ %0t", length_byte, $time); end
                                S_INST: begin tx_data <= instruction; if (DEBUG) $display("[PW DBG] Send INST %02x @ %0t", instruction, $time); end
                                S_CHK:  begin tx_data <= checksum; if (DEBUG) $display("[PW DBG] Send CHK %02x (acc=%02x) @ %0t", checksum, checksum_acc, $time); end
                            endcase
                            tx_start <= 1'b1;
                            launch_pending <= 1'b1;
                        end
                    end else begin
                        // Waiting for transmitter to latch (tx_busy asserted)
                        if (tx_busy) begin
                            // Byte accepted; decide next state
                            launch_pending <= 0;
                            tx_start <= 1'b0; // drop pulse after acceptance
                            case (state)
                                S_HDR1: state <= S_HDR2;
                                S_HDR2: state <= S_ID;
                                S_ID:   state <= S_LEN;
                                S_LEN:  state <= S_INST;
                                S_INST: state <= (param_count==0) ? S_CHK : S_PARAMS;
                                S_CHK: begin state <= S_IDLE; done <= 1'b1; busy <= 0; end
                            endcase
                        end
                    end
                end
                S_PARAMS: begin
                    param_req <= 0;
                    if (param_idx < param_count) begin
                        if (!launch_pending) begin
                            if (!tx_busy) begin
                                if (param_valid) begin
                                    tx_data <= param_data;
                                    param_latched <= param_data; // capture for checksum when accepted
                                    tx_start <= 1'b1;
                                    launch_pending <= 1'b1;
                                    if (DEBUG) $display("[PW DBG] Send PARAM[%0d]=%02x @ %0t", param_idx, param_data, $time);
                                end else begin
                                    param_req <= 1'b1; // ask for next param
                                end
                            end
                        end else begin
                            if (tx_busy) begin
                                // Byte accepted
                                launch_pending <= 0;
                                tx_start <= 0;
                                checksum_acc <= checksum_acc + param_latched; // use latched value
                                param_idx <= param_idx + 1'b1;
                                param_ready <= 1'b1;
                                if (param_idx == param_count - 1) begin
                                    state <= S_CHK;
                                end
                            end
                        end
                    end
                end
                default: begin
                    state <= S_IDLE; launch_pending <= 0; tx_start <= 0; busy <= 0; // safety recovery
                end
            endcase
        end
    end
endmodule
