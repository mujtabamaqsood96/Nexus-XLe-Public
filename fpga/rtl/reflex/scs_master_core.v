// scs_master_core.v
// High-level SCS protocol master for SCServo protocol.
// Supported instructions: PING(0x01), READ(0x02), WRITE(0x03), REG_WRITE(0x04), ACTION(0x05),
// RECOVERY(0x06), RESET(0x0A), SYNC_READ(0x82), SYNC_WRITE(0x83).
// Generic command interface: caller supplies instruction, ID, parameter bytes (already formatted
// per protocol manual), parameter count, and expected reply count (for multi-reply ops like
// SYNC_READ or broadcast PING). Retries apply per reply sequence (if first reply not received).
// Multi-reply: For expected_replies > 1 core emits a resp_valid pulse for each individual status
// packet. When final reply is emitted and accepted, core returns to IDLE. If expected_replies=0 but
// instruction normally replies (non-broadcast PING/READ/WRITE etc) it is treated as 1. Broadcast
// WRITE / REG_WRITE / ACTION / SYNC_WRITE generate no reply (unless user sets expected_replies>0).

`include "scs_defs.v"

module scs_master_core #(
    parameter CLK_HZ = 125_000_000,
    parameter SCS_BAUD = 1_000_000,
    parameter TIMEOUT_US = 1500,          // microseconds per reply timeout
    parameter MAX_PARAMS = 32,
    parameter RETRY_MAX  = 2
) (
    input  wire clk,
    input  wire rst,
    // Command interface (one command in flight)
    input  wire        cmd_valid,
    output reg         cmd_ready,
    input  wire [7:0]  cmd_inst,          // instruction opcode
    input  wire [7:0]  cmd_id,            // target ID (0xFE broadcast allowed)
    input  wire [5:0]  cmd_param_count,   // number of parameter bytes (0..MAX_PARAMS)
    input  wire [8*MAX_PARAMS-1:0] cmd_params_flat, // flattened parameters (byte0 at [7:0])
    input  wire [7:0]  cmd_expected_replies,  // 0 => auto (single or none depending on inst/ID)
    // Response stream (one per reply packet)
    output reg         resp_valid,
    input  wire        resp_ready,
    output reg  [7:0]  resp_inst,         // original instruction echoed
    output reg  [7:0]  resp_error,        // servo status error byte (0=OK) or internal code (0xFF timeout)
    output reg  [7:0]  resp_id,
    output reg  [7:0]  resp_param_count,
    output reg  [8*MAX_PARAMS-1:0] resp_params_flat,
    output reg         resp_last,         // 1 on final reply for command
    // Servo bus UART
    output wire [7:0]  scs_tx_data,
    output wire        scs_tx_start,
    input  wire        scs_tx_busy,
    input  wire        scs_rx_valid,
    input  wire [7:0]  scs_rx_data,
    // Statistics
    output reg  [31:0] stat_cmds,
    output reg  [31:0] stat_replies,
    output reg  [31:0] stat_timeouts,
    output reg  [31:0] stat_retries,
    output reg  [31:0] stat_checksum_err
);

    // Derive timeout in clock cycles
    localparam integer TIMEOUT_CYC = (CLK_HZ/1_000_000)*TIMEOUT_US; // coarse

    // Packet writer interface
    reg        pw_start;
    reg [7:0]  pw_id;
    reg [7:0]  pw_inst_i;
    reg [5:0]  pw_param_count;
    reg [7:0]  pw_param_data;
    reg        pw_param_valid;
    wire       pw_param_ready;
    wire       pw_param_req;
    wire       pw_busy;
    wire       pw_done;

    scs_packet_writer #(.CLK_HZ(CLK_HZ), .BAUD(SCS_BAUD), .MAX_PARAMS(MAX_PARAMS)) u_writer (
        .clk(clk), .rst(rst),
        .start(pw_start), .id(pw_id), .instruction(pw_inst_i), .param_count(pw_param_count[4:0]),
        .busy(pw_busy), .param_data(pw_param_data), .param_valid(pw_param_valid), .param_ready(pw_param_ready), .param_req(pw_param_req),
        .tx_data(scs_tx_data), .tx_start(scs_tx_start), .tx_busy(scs_tx_busy), .done(pw_done)
    );

    // Instantiate packet RX for replies
    wire        rx_pkt_valid;
    wire [7:0]  rx_id;
    wire [7:0]  rx_code; // status/error byte
    wire [7:0]  rx_param_count;
    wire [8*MAX_PARAMS-1:0] rx_params_flat;
    wire        rx_pkt_error;
    wire [7:0]  rx_err_code;

    scs_packet_rx #(.MAX_PARAMS(MAX_PARAMS)) u_rx (
        .clk(clk), .rst(rst),
        .in_valid(scs_rx_valid), .in_byte(scs_rx_data),
        .packet_valid(rx_pkt_valid), .pkt_id(rx_id), .pkt_code(rx_code), .pkt_param_count(rx_param_count),
        .pkt_params_flat(rx_params_flat), .pkt_error(rx_pkt_error), .error_code(rx_err_code)
    );

    // FSM
    localparam S_IDLE  = 3'd0;
    localparam S_BUILD = 3'd1;
    localparam S_TX    = 3'd2;
    localparam S_WAIT  = 3'd3;
    localparam S_EMIT  = 3'd4;
    reg [2:0] state;

    // Latched command
    reg [7:0]  cur_inst;
    reg [7:0]  cur_id;
    reg [5:0]  cur_param_count;
    reg [8*MAX_PARAMS-1:0] cur_params_flat;
    reg [7:0]  cur_expected_replies; // runtime adjusted (auto if 0)

    // Param streaming index
    reg [5:0] param_idx;
    // Timeout / retry
    reg [31:0] timeout_cnt;
    reg [3:0]  retry_cnt;
    reg [7:0]  replies_remaining; // used for multi reply ops
    // Set once any reply for the CURRENT command has been accepted. Retrying
    // after a partial multi-reply sequence is unsafe: the resend makes every
    // servo answer again, but replies_remaining has already been decremented,
    // so the core would accept too few and leave stale bytes on the bus.
    reg        got_any_reply;

    // Derived flags
    wire is_broadcast = (cur_id == `SCS_BROADCAST_ID);
    wire inst_no_reply_default = (cur_inst == 8'h05) || (cur_inst == 8'h83) || // ACTION, SYNC_WRITE
                                 ((cur_inst == 8'h03 || cur_inst == 8'h04) && is_broadcast); // broadcast WRITE/REG_WRITE
    wire inst_may_multi = (cur_inst == 8'h82) || (cur_inst == 8'h01 && is_broadcast); // SYNC_READ, broadcast PING
    wire expects_reply_auto = (!inst_no_reply_default) && (cur_inst != 8'h83) && (cur_inst != 8'h05);
    wire expects_reply = (cur_expected_replies != 0) ? 1'b1 : expects_reply_auto;
    wire multi_mode = inst_may_multi && (replies_remaining > 1);

    // Extract requested read size (for READ / SYNC_READ) from latched parameters: params[1] = size
    // Format: byte0=addr, byte1=size for READ and SYNC_READ
    wire [7:0] cur_read_size = (cur_param_count >= 2) ? cur_params_flat[15:8] : 8'd0;

    // Decide if an incoming reply packet structurally matches the current instruction expectations.
    // This filters out stale zero-parameter broadcast PING replies that can arrive immediately after
    // a previous auto-truncated broadcast operation (e.g., broadcast PING with expected=0) and would
    // otherwise be mis-associated with a subsequent SYNC_READ / READ (causing param_count mismatch).
    wire reply_param_match =
        (cur_inst == 8'h82) ? (rx_param_count == cur_read_size) : // SYNC_READ: each status must carry requested size
        (cur_inst == 8'h02) ? ( (cur_read_size == 0) || (rx_param_count == cur_read_size) ) : // READ: expect size, but allow 0 if size unspecified
        1'b1; // other instructions: no specific param count expectation

    // Consolidated accept condition (ID / broadcast rules unchanged, plus param filtering)
    wire accept_reply = rx_pkt_valid && reply_param_match && (
        (cur_id==`SCS_BROADCAST_ID) || (rx_id == cur_id) || (cur_inst==8'h82)
    );

    // Parameter streaming logic (generic from flattened array)
    always @(*) begin
        pw_param_data  = 8'h00;
        pw_param_valid = 1'b0;
        if (pw_param_req && param_idx < cur_param_count) begin
            pw_param_valid = 1'b1;
            pw_param_data  = cur_params_flat[param_idx*8 +: 8];
        end
    end

    // Auto expected replies adjustment
    function [7:0] auto_expected;
        input [7:0] inst; input broadcast; input [7:0] supplied; input multi_hint; input [7:0] pcount;
        begin
            if (supplied != 0) auto_expected = supplied;
            else if (multi_hint && inst == 8'h82) begin
                // SYNC_READ params: addr, len, ID1..IDn => n = param_count -2
                if (pcount >= 3) auto_expected = pcount - 2; else auto_expected = 8'd1;
            end else if (multi_hint && inst == 8'h01 && broadcast) begin
                // broadcast PING unknown count -> limit to 1 for safety unless specified
                auto_expected = 8'd1; 
            end else if (inst_no_reply_default) auto_expected = 8'd0; else auto_expected = 8'd1;
        end
    endfunction

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state <= S_IDLE; cmd_ready <= 1'b1; pw_start <= 0; pw_id <= 0; pw_inst_i <= 0; pw_param_count <= 0;
            resp_valid <= 0; resp_inst <= 0; resp_error <= 0; resp_id <= 0; resp_param_count <= 0; resp_params_flat <= 0; resp_last <= 0;
            param_idx <= 0; timeout_cnt <= 0; retry_cnt <= 0; replies_remaining <= 0; got_any_reply <= 0;
            cur_inst <= 0; cur_id <= 0; cur_param_count <= 0; cur_params_flat <= 0; cur_expected_replies <= 0;
            stat_cmds <= 0; stat_replies <= 0; stat_timeouts <= 0; stat_retries <= 0; stat_checksum_err <= 0;
        end else begin
            pw_start <= 0; resp_valid <= 0; resp_last <= 0; // resp_last only asserted same cycle as resp_valid now
            case (state)
                S_IDLE: begin
                    cmd_ready <= 1'b1;
                    if (cmd_valid) begin
                        cur_inst <= cmd_inst; cur_id <= cmd_id; cur_param_count <= cmd_param_count; cur_params_flat <= cmd_params_flat;
                        cur_expected_replies <= cmd_expected_replies;
                        param_idx <= 0; retry_cnt <= 0; timeout_cnt <= 0; got_any_reply <= 0;
                        // Determine replies_remaining now (may auto-calc). Use the incoming cmd fields directly
                        // to avoid any dependency on prior latched values for the multi-reply hint.
                        replies_remaining <= auto_expected(cmd_inst, (cmd_id==`SCS_BROADCAST_ID), cmd_expected_replies,
                                                          ((cmd_inst==8'h82) || (cmd_inst==8'h01 && (cmd_id==`SCS_BROADCAST_ID))),
                                                          cmd_param_count);
                        state <= S_BUILD; cmd_ready <= 1'b0; stat_cmds <= stat_cmds + 1'b1;
                    end
                end
                S_BUILD: begin
                    pw_id <= cur_id; pw_inst_i <= cur_inst; pw_param_count <= cur_param_count; param_idx <= 0; pw_start <= 1'b1; state <= S_TX;
                end
                S_TX: begin
                    if (pw_param_ready) param_idx <= param_idx + 1'b1;
                    if (pw_done) begin
                        if (expects_reply && replies_remaining != 0) begin
                            timeout_cnt <= 0; state <= S_WAIT;
                        end else begin
                            // No reply expected -> emit immediate completion (single zero-length response for symmetry)
                            resp_inst <= cur_inst; resp_error <= 8'h00; resp_id <= cur_id; resp_param_count <= 0; resp_params_flat <= 0; resp_last <= 1'b1; resp_valid <= 1'b1;
                            state <= S_IDLE; cmd_ready <= 1'b1;
                        end
                    end
                end
                S_WAIT: begin
                    // Extend timeout window on any RX byte edge to avoid retrying while a reply is in flight
                    if (scs_rx_valid) begin
                        timeout_cnt <= 0;
                    end else begin
                        timeout_cnt <= timeout_cnt + 1'b1;
                    end
                    if (accept_reply) begin
                        // Accept any servo reply (filter ID for unicast unless multi / sync_read)
                        $display("[MASTER] Received response: ID=%02x CODE=%02x PARAMS=%0d", rx_id, rx_code, rx_param_count);
                        resp_inst <= cur_inst; resp_error <= rx_code; resp_id <= rx_id; resp_param_count <= rx_param_count; resp_params_flat <= rx_params_flat;
                        resp_valid <= 1'b1; got_any_reply <= 1'b1; timeout_cnt <= 0;
                        // Determine if this is the last reply BEFORE decrement
                        if (replies_remaining > 0) begin
                            if (replies_remaining == 1) begin
                                // Final reply: assert last and route through S_EMIT to guarantee consumer handshake
                                resp_last <= 1'b1;
                                replies_remaining <= 0; // no more replies after this
                                stat_replies <= stat_replies + 1'b1;
                                state <= S_EMIT; // wait for resp_ready before completing transaction
                            end else begin
                                // Intermediate reply: decrement remaining and route through S_EMIT for handshake
                                replies_remaining <= replies_remaining - 1'b1;
                                stat_replies <= stat_replies + 1'b1;
                                state <= S_EMIT; // need handshake then wait for more
                            end
                        end else begin
                            // Defensive: unexpected 0 -> treat as final but still ensure handshake
                            resp_last <= 1'b1; stat_replies <= stat_replies + 1'b1; state <= S_EMIT;
                        end
                    end else if (timeout_cnt >= TIMEOUT_CYC) begin
                        // Original was `!waiting_any_reply && retry_cnt < RETRY_MAX`, but
                        // waiting_any_reply was set to 1 on every entry into S_WAIT, so the
                        // branch was unreachable and RETRY_MAX/stat_retries were dead.
                        // Retry only while no reply for this command has arrived yet.
                        if (!got_any_reply && retry_cnt < RETRY_MAX) begin
                            retry_cnt <= retry_cnt + 1'b1; stat_retries <= stat_retries + 1'b1; state <= S_BUILD; // resend entire command
                        end else begin
                            // Timeout -> emit error response (only once)
                            resp_inst <= cur_inst; resp_error <= 8'hFF; resp_id <= cur_id; resp_param_count <= 0; resp_params_flat <= 0; resp_valid <= 1'b1; resp_last <= 1'b1;
                            stat_timeouts <= stat_timeouts + 1'b1;
                            state <= S_IDLE; cmd_ready <= 1'b1;
                        end
                    end
                    // Track checksum errors (only when packet error flagged and error_code bit0 set)
                    if (rx_pkt_error && rx_err_code[0]) begin
                        stat_checksum_err <= stat_checksum_err + 1'b1;
                    end
                end
                S_EMIT: begin
                    // A reply has been presented; hold VALID/LAST until consumer acknowledges (resp_ready==1)
                    if (!resp_ready) begin
                        // Keep the response asserted while waiting for consumer
                        resp_valid <= 1'b1;
                        resp_last  <= (replies_remaining == 0);
                    end else begin
                        // Handshake complete (or consumer already ready): drop valid and advance
                        resp_valid <= 1'b0;
                        if (replies_remaining == 0) begin
                            // No more replies -> complete transaction
                            state <= S_IDLE; cmd_ready <= 1'b1;
                        end else begin
                            // More replies expected -> return to WAIT state
                            timeout_cnt <= 0; state <= S_WAIT;
                        end
                    end
                end
            endcase
        end
    end
endmodule
