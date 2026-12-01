// scs_packet_rx.v
`include "scs_defs.v"
// Parses SCServo packet stream from UART byte input.
// Looks for 0xFF 0xFF header, then ID, LENGTH, INST/ERR, params, checksum.
// Provides packet_valid pulse with extracted fields when checksum passes.
// If checksum fails, sets pkt_error (1-cycle) with error_code (bit0 = checksum error, bit1 = framing length error).
// Supports up to MAX_PARAMS parameters captured.

module scs_packet_rx #(
    parameter MAX_PARAMS = 16
) (
    input  wire clk,
    input  wire rst,
    // Byte stream input
    input  wire       in_valid,
    input  wire [7:0] in_byte,
    // Outputs
    output reg        packet_valid,
    output reg  [7:0] pkt_id,
    output reg  [7:0] pkt_code, // instruction (cmd) or status byte (reply)
    output reg  [7:0] pkt_param_count,
    // Flattened parameter bytes: byte 0 at bits [7:0], byte 1 at [15:8], etc.
    output reg  [8*MAX_PARAMS-1:0] pkt_params_flat,
    output reg        pkt_error,
    output reg  [7:0] error_code // bit0: checksum, bit1: length error, bit2: overflow
);

    localparam S_IDLE  = 3'd0;
    localparam S_HDR2  = 3'd1;
    localparam S_ID    = 3'd2;
    localparam S_LEN   = 3'd3;
    localparam S_INST  = 3'd4;
    localparam S_PARAMS= 3'd5;
    localparam S_CHK   = 3'd6;

    reg [2:0] state;
    // Error code values
    localparam ERR_NONE     = 8'h00;
    localparam ERR_CHECKSUM = 8'h01;
    localparam ERR_LENGTH   = 8'h02;
    localparam ERR_OVERFLOW = 8'h04;
    reg [7:0] length_byte; // total (inst + params + checksum) - but per protocol LENGTH = params + 2
    reg [7:0] checksum_acc;
    reg [7:0] params_expected; // number of params expected
    reg [7:0] param_idx;

    wire [7:0] checksum_calc = ~checksum_acc;

    integer i;

    reg in_valid_d;
    wire in_valid_rise = in_valid && !in_valid_d;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state <= S_IDLE;
            packet_valid <= 0;
            pkt_error <= 0;
            error_code <= ERR_NONE;
            pkt_id <= 0;
            pkt_code <= 0;
            pkt_param_count <= 0;
            length_byte <= 0;
            checksum_acc <= 0;
            params_expected <= 0;
            param_idx <= 0;
            for (i=0;i<MAX_PARAMS;i=i+1) pkt_params_flat[i*8 +: 8] <= 8'd0;
            in_valid_d <= 0;
        end else begin
            packet_valid <= 0;
            pkt_error <= 0;
            in_valid_d <= in_valid;
            if (in_valid_rise) begin
                case (state)
                    S_IDLE: begin
                        // $display("[RX DBG] STATE: S_IDLE, in_byte=0x%02x", in_byte);
                        param_idx <= 0;
                        if (in_byte == 8'hFF) begin
                            state <= S_HDR2;
                        end
                    end
                    S_HDR2: begin
                        // $display("[RX DBG] STATE: S_HDR2, in_byte=0x%02x", in_byte);
                        param_idx <= 0;
                        if (in_byte == 8'hFF) begin
                            state <= S_ID;
                        end else begin
                            state <= S_IDLE; // restart
                        end
                    end
                    S_ID: begin
                        // $display("[RX DBG] STATE: S_ID, in_byte=0x%02x", in_byte);
                        pkt_id <= in_byte;
                        checksum_acc <= in_byte; // start sum with ID
                        state <= S_LEN;
                    end
                    S_LEN: begin
                        // $display("[RX DBG] STATE: S_LEN, in_byte=0x%02x", in_byte);
                        length_byte <= in_byte; // = param_count + 2
                        checksum_acc <= checksum_acc + in_byte;
                        if (in_byte < 8'd2) begin
                            // invalid length
                            pkt_error <= 1'b1;
                            error_code <= ERR_LENGTH; // length error
                            state <= S_IDLE;
                        end else begin
                            params_expected <= in_byte - 8'd2; // subtract INST + CHK
                            param_idx <= 0;
                            state <= S_INST;
                        end
                    end
                    S_INST: begin
                        // $display("[RX DBG] STATE: S_INST, in_byte=0x%02x", in_byte);
                        pkt_code <= in_byte;
                        checksum_acc <= checksum_acc + in_byte;
                        if (params_expected == 0) begin
                            state <= S_CHK;
                        end else begin
                            state <= S_PARAMS;
                        end
                    end
                    S_PARAMS: begin
                        // $display("[RX DBG] STATE: S_PARAMS, in_byte=0x%02x, param_idx=%0d", in_byte, param_idx);
                        if (param_idx < MAX_PARAMS) begin
                            pkt_params_flat[param_idx*8 +: 8] <= in_byte;
                        end
                        checksum_acc <= checksum_acc + in_byte;
                        if (param_idx == params_expected - 1) begin
                            // Last parameter received, go to checksum
                            param_idx <= 0;
                            state <= S_CHK;
                        end else if (param_idx < MAX_PARAMS - 1) begin
                            param_idx <= param_idx + 1'b1;
                        end else begin
                            // overflow
                            pkt_error <= 1'b1;
                            error_code <= ERR_OVERFLOW; // overflow
                            param_idx <= 0;
                            state <= S_IDLE;
                        end
                    end
                    S_CHK: begin
                        `ifdef SCS_DEBUG_RX
                        $display("[RX DBG] STATE: S_CHK, in_byte=0x%02x, checksum_calc=0x%02x, acc=0x%02x", in_byte, checksum_calc, checksum_acc);
                        `endif
                        pkt_param_count <= params_expected;
                        if (in_byte == checksum_calc) begin
                            packet_valid <= 1'b1;
                            `ifdef SCS_DEBUG_RX
                            $display("[RX DBG] Packet valid!\n");
                            `endif
                        end else begin
                            pkt_error <= 1'b1;
                            error_code <= ERR_CHECKSUM; // checksum mismatch
                            `ifdef SCS_DEBUG_RX
                            $display("[RX DBG] Checksum mismatch!\n");
                            `endif
                        end
                        state <= S_IDLE;
                    end
                    default: begin
                        state <= S_IDLE; // safety recovery
                    end
                endcase
            end
        end
    end
endmodule
