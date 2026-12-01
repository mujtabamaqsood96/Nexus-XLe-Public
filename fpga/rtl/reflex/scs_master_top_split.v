// scs_master_top_split.v
// Top-level wrapper exposing separate TTL TX/RX pins for the SCS bus at 1 Mbps.
// Use this when an external device (e.g., TTLinker Mini) performs the half-duplex
// combine/split and voltage translation to the servo single-wire.
//
// This wrapper instantiates uart_tx_simple / uart_rx_simple and the master core,
// and gates RX validity during our own transmit frame to avoid self-echo.

`timescale 1ns/1ps
`include "scs_defs.v"

module scs_master_top_split #(
    parameter CLK_HZ      = 50_000_000,
    parameter SCS_BAUD    = 1_000_000,
    parameter TIMEOUT_US  = 1500,
    parameter MAX_PARAMS  = 32
) (
    input  wire clk,
    input  wire rst,
    // Command interface pass-through
    input  wire        cmd_valid,
    output wire        cmd_ready,
    input  wire [7:0]  cmd_inst,
    input  wire [7:0]  cmd_id,
    input  wire [5:0]  cmd_param_count,
    input  wire [8*MAX_PARAMS-1:0] cmd_params_flat,
    input  wire [7:0]  cmd_expected_replies,
    // Response stream
    output wire        resp_valid,
    input  wire        resp_ready,
    output wire [7:0]  resp_inst,
    output wire [7:0]  resp_error,
    output wire [7:0]  resp_id,
    output wire [7:0]  resp_param_count,
    output wire [8*MAX_PARAMS-1:0] resp_params_flat,
    output wire        resp_last,
    // Separate TTL-level UART pins to external half-duplex combiner/translator
    input  wire        scs_ttl_rx,   // from external device (e.g., TTLinker TX)
    output wire        scs_ttl_tx,   // to external device (e.g., TTLinker RX)
    output wire        scs_drive,    // high while our TX frame is active
    // Diagnostic tap: raw RX bytes after gating
    output wire        tap_valid,
    output wire [7:0]  tap_byte,
    // Stats
    output wire [31:0] stat_cmds,
    output wire [31:0] stat_replies,
    output wire [31:0] stat_timeouts,
    output wire [31:0] stat_retries,
    output wire [31:0] stat_checksum_err
);

    // Internal UART signals
    wire [7:0] scs_tx_data; wire scs_tx_start; wire scs_tx_busy; wire scs_tx_line;
    wire [7:0] scs_rx_data; wire scs_rx_valid_raw; wire scs_rx_valid_edge; wire scs_rx_ferr; wire scs_rx_busy;

    // Frame active while TX busy or during launch cycle
    wire frame_active = scs_tx_busy | scs_tx_start;
    assign scs_drive = frame_active;

    // Map TX line to output, RX line comes from external combiner
    assign scs_ttl_tx = scs_tx_line;
    wire scs_rx_line = scs_ttl_rx;

    // Instantiate UARTs at SCS baud
    uart_tx_simple #(.CLK_HZ(CLK_HZ), .BAUD(SCS_BAUD)) u_tx (
        .clk(clk), .rst(rst), .tx_start(scs_tx_start), .tx_data(scs_tx_data), .tx_line(scs_tx_line), .tx_busy(scs_tx_busy), .tx_done()
    );
    uart_rx_simple #(.CLK_HZ(CLK_HZ), .BAUD(SCS_BAUD), .VALID_STRETCH(2), .DEBUG(0)) u_rx (
        .clk(clk), .rst(rst), .rx_line(scs_rx_line), .rx_data(scs_rx_data), .rx_valid(scs_rx_valid_raw), .rx_ferr(scs_rx_ferr), .rx_busy(scs_rx_busy)
    );

    // Gate rx_valid for the entire duration of our own transmit frame to avoid self-echo bytes
    wire scs_rx_valid_gated = (!frame_active) ? scs_rx_valid_raw : 1'b0;
    // Edge-detect to single-cycle pulse
    reg rxv_d; always @(posedge clk or posedge rst) if (rst) rxv_d <= 1'b0; else rxv_d <= scs_rx_valid_gated;
    assign scs_rx_valid_edge = scs_rx_valid_gated & ~rxv_d;
    assign tap_valid = scs_rx_valid_edge;
    assign tap_byte  = scs_rx_data;

    // Instantiate master core
    scs_master_core #(.CLK_HZ(CLK_HZ), .SCS_BAUD(SCS_BAUD), .TIMEOUT_US(TIMEOUT_US), .MAX_PARAMS(MAX_PARAMS)) u_core (
        .clk(clk), .rst(rst),
        .cmd_valid(cmd_valid), .cmd_ready(cmd_ready), .cmd_inst(cmd_inst), .cmd_id(cmd_id), .cmd_param_count(cmd_param_count), .cmd_params_flat(cmd_params_flat), .cmd_expected_replies(cmd_expected_replies),
        .resp_valid(resp_valid), .resp_ready(resp_ready), .resp_inst(resp_inst), .resp_error(resp_error), .resp_id(resp_id), .resp_param_count(resp_param_count), .resp_params_flat(resp_params_flat), .resp_last(resp_last),
        .scs_tx_data(scs_tx_data), .scs_tx_start(scs_tx_start), .scs_tx_busy(scs_tx_busy), .scs_rx_valid(scs_rx_valid_edge), .scs_rx_data(scs_rx_data),
        .stat_cmds(stat_cmds), .stat_replies(stat_replies), .stat_timeouts(stat_timeouts), .stat_retries(stat_retries), .stat_checksum_err(stat_checksum_err)
    );

endmodule
