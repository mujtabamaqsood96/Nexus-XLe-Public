// scs_dual_bus.v - two independent servo buses behind one command interface.
//
// Step 1b of the 2026-09-11 plan needs the FPGA to reach BOTH arms. They cannot
// share one line: each arm carries servo IDs 1-6, and arm B's bus also carries
// the dock head at 7/8, so a shared bus would need arm A re-IDed in EEPROM.
// Two physical buses avoid touching a single servo register.
//
// This module presents exactly the interface `scs_master_top_split` presents, so
// `st3215_reflex_top` swaps one for the other and nothing else in the chain
// changes. Internally it holds two masters and routes by the command's ID.
//
// ---------------------------------------------------------------------------
// ADDRESSING: BIT 6 SELECTS THE BUS
// ---------------------------------------------------------------------------
// Host IDs 0x01..0x3F  -> bus 0 (arm B, wired on J7)
// Host IDs 0x41..0x7F  -> bus 1 (arm A, wired on J4), physical ID = id & 0x3F
//
// So arm B stays at 1-6 exactly as today, and arm A is addressed as 0x41-0x46
// (65-70) while its servos remain physically 1-6. Nothing is written to a servo
// to make this work, and unplugging the second adapter returns the board to
// single-bus behaviour for every ID a host already uses.
//
// Bit 6 rather than bit 7, because 0xFE (broadcast) has bit 7 set and would
// alias onto bus 1. Broadcast is excluded from the test explicitly anyway, and
// goes to bus 0 only -- see the note below.
//
// ---------------------------------------------------------------------------
// ONE COMMAND IS IN FLIGHT AT A TIME, AND THAT IS WHAT MAKES THIS SIMPLE
// ---------------------------------------------------------------------------
// `host_iface` and `reflex_ctrl` both issue commands strictly one at a time and
// wait for the reply. So the two masters never run concurrently: the selected
// bus is latched when a command is accepted, and responses are muxed from that
// same bus until the transaction ends. No arbitration, no reordering, and no
// possibility of a reply from one arm being attributed to the other.
//
// The cost is that the two buses do not overlap in time, so a command to each
// arm costs two transactions rather than one. At 1 Mbaud on the servo side that
// is tens of microseconds and the 115200 host link dominates regardless.
//
// ---------------------------------------------------------------------------
// WHAT THIS DOES NOT DO, AND IT MATTERS FOR SAFETY
// ---------------------------------------------------------------------------
// `reflex_ctrl` holds the joints named in REFLEX_IDS. Those are plain IDs, so a
// reflex or host-watchdog trip seizes **bus 0 only** and holds arm B. ARM A IS
// NOT COVERED. Until REFLEX_IDS carries bus-tagged ids and reflex_ctrl walks
// both buses, do not run arm A powered through this build: it would have no
// backstop, which is the exact condition the whole watchdog exists to prevent.
//
// Read-only use of bus 1 is unaffected and is what this build is for first.
//
// Broadcast (0xFE) reaches bus 0 only. A broadcast that silently hit one of two
// arms would be worse than one that is documented not to fan out, and nothing
// in this project broadcasts today.

`timescale 1ns/1ps
`include "scs_defs.v"

module scs_dual_bus #(
    parameter CLK_HZ      = 24_000_000,
    parameter SCS_BAUD    = 1_000_000,
    parameter TIMEOUT_US  = 2_000,
    parameter MAX_PARAMS  = 32,
    // Set 0 to build a single-bus board from the same source. Bus 1's pins are
    // then driven idle and every id routes to bus 0.
    parameter ENABLE_BUS1 = 1
) (
    input  wire clk,
    input  wire rst,
    input  wire        cmd_valid,
    output wire        cmd_ready,
    input  wire [7:0]  cmd_inst,
    input  wire [7:0]  cmd_id,
    input  wire [5:0]  cmd_param_count,
    input  wire [8*MAX_PARAMS-1:0] cmd_params_flat,
    input  wire [7:0]  cmd_expected_replies,
    output wire        resp_valid,
    input  wire        resp_ready,
    output wire [7:0]  resp_inst,
    output wire [7:0]  resp_error,
    output wire [7:0]  resp_id,
    output wire [7:0]  resp_param_count,
    output wire [8*MAX_PARAMS-1:0] resp_params_flat,
    output wire        resp_last,
    // Bus 0 - arm B, J7 pins 9/10
    input  wire        scs_ttl_rx,
    output wire        scs_ttl_tx,
    output wire        scs_drive,
    // Bus 1 - arm A, J4 pins 9/10
    input  wire        scs2_ttl_rx,
    output wire        scs2_ttl_tx,
    output wire        scs2_drive,
    output wire        tap_valid,
    output wire [7:0]  tap_byte,
    // Stats are the SUM across both buses, so an existing host's counters keep
    // meaning "what this board did" rather than "what bus 0 did".
    output wire [31:0] stat_cmds,
    output wire [31:0] stat_replies,
    output wire [31:0] stat_timeouts,
    output wire [31:0] stat_retries,
    output wire [31:0] stat_checksum_err
);

    localparam [7:0] BUS_SELECT_BIT = 8'h40;

    // Route by id. Broadcast never routes to bus 1: see the header note.
    wire        want_bus1 = ENABLE_BUS1
                            && (cmd_id != `SCS_BROADCAST_ID)
                            && cmd_id[6];
    wire [7:0]  routed_id = want_bus1 ? (cmd_id & ~BUS_SELECT_BIT) : cmd_id;

    // Latch the bus for the transaction in flight. Commands are issued one at a
    // time and awaited, so this is a single bit rather than a queue.
    reg  in_flight1;
    always @(posedge clk or posedge rst) begin
        if (rst) in_flight1 <= 1'b0;
        else if (cmd_valid && cmd_ready) in_flight1 <= want_bus1;
    end
    // While a command is being accepted the latch has not updated yet, so the
    // response mux must follow the LIVE selection during that cycle.
    wire sel1 = (cmd_valid && cmd_ready) ? want_bus1 : in_flight1;

    wire        cmd_ready0, cmd_ready1;
    wire        resp_valid0, resp_valid1, resp_last0, resp_last1;
    wire [7:0]  resp_inst0, resp_inst1, resp_error0, resp_error1;
    wire [7:0]  resp_id0, resp_id1, resp_pc0, resp_pc1;
    wire [8*MAX_PARAMS-1:0] resp_params0, resp_params1;
    wire [31:0] c0, r0, t0, y0, k0;
    wire [31:0] c1, r1, t1, y1, k1;
    wire        tap_valid0, tap_valid1;
    wire [7:0]  tap_byte0, tap_byte1;

    scs_master_top_split #(
        .CLK_HZ(CLK_HZ), .SCS_BAUD(SCS_BAUD),
        .TIMEOUT_US(TIMEOUT_US), .MAX_PARAMS(MAX_PARAMS)
    ) u_bus0 (
        .clk(clk), .rst(rst),
        .cmd_valid(cmd_valid && cmd_ready && !want_bus1), .cmd_ready(cmd_ready0),
        .cmd_inst(cmd_inst), .cmd_id(routed_id),
        .cmd_param_count(cmd_param_count), .cmd_params_flat(cmd_params_flat),
        .cmd_expected_replies(cmd_expected_replies),
        .resp_valid(resp_valid0), .resp_ready(resp_ready && !sel1),
        .resp_inst(resp_inst0), .resp_error(resp_error0), .resp_id(resp_id0),
        .resp_param_count(resp_pc0), .resp_params_flat(resp_params0),
        .resp_last(resp_last0),
        .scs_ttl_rx(scs_ttl_rx), .scs_ttl_tx(scs_ttl_tx), .scs_drive(scs_drive),
        .tap_valid(tap_valid0), .tap_byte(tap_byte0),
        .stat_cmds(c0), .stat_replies(r0), .stat_timeouts(t0),
        .stat_retries(y0), .stat_checksum_err(k0)
    );

    generate
        if (ENABLE_BUS1) begin : g_bus1
            scs_master_top_split #(
                .CLK_HZ(CLK_HZ), .SCS_BAUD(SCS_BAUD),
                .TIMEOUT_US(TIMEOUT_US), .MAX_PARAMS(MAX_PARAMS)
            ) u_bus1 (
                .clk(clk), .rst(rst),
                .cmd_valid(cmd_valid && cmd_ready && want_bus1), .cmd_ready(cmd_ready1),
                .cmd_inst(cmd_inst), .cmd_id(routed_id),
                .cmd_param_count(cmd_param_count),
                .cmd_params_flat(cmd_params_flat),
                .cmd_expected_replies(cmd_expected_replies),
                .resp_valid(resp_valid1), .resp_ready(resp_ready && sel1),
                .resp_inst(resp_inst1), .resp_error(resp_error1),
                .resp_id(resp_id1), .resp_param_count(resp_pc1),
                .resp_params_flat(resp_params1), .resp_last(resp_last1),
                .scs_ttl_rx(scs2_ttl_rx), .scs_ttl_tx(scs2_ttl_tx),
                .scs_drive(scs2_drive),
                .tap_valid(tap_valid1), .tap_byte(tap_byte1),
                .stat_cmds(c1), .stat_replies(r1), .stat_timeouts(t1),
                .stat_retries(y1), .stat_checksum_err(k1)
            );
        end else begin : g_no_bus1
            assign cmd_ready1   = 1'b0;
            assign resp_valid1  = 1'b0;
            assign resp_last1   = 1'b0;
            assign resp_inst1   = 8'd0;
            assign resp_error1  = 8'd0;
            assign resp_id1     = 8'd0;
            assign resp_pc1     = 8'd0;
            assign resp_params1 = {8*MAX_PARAMS{1'b0}};
            // Idle HIGH: a UART line at rest is high, and a low idle would look
            // like a permanent start bit to anything listening.
            assign scs2_ttl_tx  = 1'b1;
            assign scs2_drive   = 1'b0;
            assign tap_valid1   = 1'b0;
            assign tap_byte1    = 8'd0;
            assign c1 = 32'd0; assign r1 = 32'd0; assign t1 = 32'd0;
            assign y1 = 32'd0; assign k1 = 32'd0;
        end
    endgenerate

    // The selected bus answers for readiness, so a host cannot be told the board
    // is ready when the bus its command is bound for is busy.
    assign cmd_ready = cmd_ready0 && (!ENABLE_BUS1 || cmd_ready1) && !resp_valid0 && !resp_valid1;

    // Responses carry the id the SERVO answered with, which is the physical id.
    // Re-tagging it back to the host's bus-qualified id keeps a reply matched to
    // the request that caused it -- sts3215_read_only_bus checks exactly that,
    // and would raise "response ID 1 != requested ID 65" otherwise.
    assign resp_valid       = sel1 ? resp_valid1 : resp_valid0;
    assign resp_inst        = sel1 ? resp_inst1  : resp_inst0;
    assign resp_error       = sel1 ? resp_error1 : resp_error0;
    assign resp_id          = sel1 ? (resp_id1 | BUS_SELECT_BIT) : resp_id0;
    assign resp_param_count = sel1 ? resp_pc1    : resp_pc0;
    assign resp_params_flat = sel1 ? resp_params1 : resp_params0;
    assign resp_last        = sel1 ? resp_last1  : resp_last0;

    assign tap_valid = tap_valid0 | tap_valid1;
    assign tap_byte  = tap_valid1 ? tap_byte1 : tap_byte0;

    assign stat_cmds         = c0 + c1;
    assign stat_replies      = r0 + r1;
    assign stat_timeouts     = t0 + t1;
    assign stat_retries      = y0 + y1;
    assign stat_checksum_err = k0 + k1;

endmodule
