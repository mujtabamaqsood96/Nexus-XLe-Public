module fast_pause_bench_core #(
    parameter CLK_HZ=24000000, HOST_BAUD=115200, SCS_BAUD=1000000,
    parameter SCS_TIMEOUT_US=2000, REFLEX_ID=8'd5, ENABLE_RESUME=1,
    parameter NUM_JOINTS=10, MAX_JOINTS=10,
    parameter [8*MAX_JOINTS-1:0] REFLEX_IDS=80'h41424445430102040503,
    parameter AVOID_CALIBRATION_VALID=1, AVOID_QUALIFIED_BANKS=7'b0011100
) (
    input wire clk, timing_resetn, host_rx, o_objdet, detect_level, vision_detection_fresh,
    input wire [1023:0] timing_payload,
    input wire [1:0] vision_identity,
    input wire [33:0] vision_symbol_box,
    input wire [8:0] vision_marker_x,
    input wire [7:0] vision_marker_y,
    output wire host_tx, led_reflex, probe_trigger, probe_scs_tx, probe_seize, probe_objdet, probe_detect,
    output wire [7:0] avoid_overlay_status
);
    wire launch, replay_host, bus_a, bus_b, bus_a_reply, bus_b_reply;
    reg [7:0] por = 0;
    always @(posedge clk) if (!por[7]) por <= por + 1'b1;
    wire rst = !por[7];

    timing_uart #(.CLK_HZ(CLK_HZ), .BAUD(HOST_BAUD)) timing_endpoint (
        .clk(clk), .resetn(timing_resetn), .rx(host_rx),
        .payload(timing_payload), .tx(host_tx), .replay_launch(launch)
    );
    replay_stream replay (
        .clk(clk), .rst(rst), .launch(launch), .started(),
        .active(probe_trigger), .host_serial(replay_host)
    );
    replay_servo #(.PRESENT_COUNTS(96'h096807ff0a9a088f0832074c)) servo_a (
        .clk(clk), .rst(rst), .request_serial(bus_a), .reply_serial(bus_a_reply)
    );
    replay_servo #(.PRESENT_COUNTS(96'h0d8707c20aac081d08310898)) servo_b (
        .clk(clk), .rst(rst), .request_serial(bus_b), .reply_serial(bus_b_reply)
    );

    // Lead edge is registered on the same sample edge as stop_active.
    // Hold the marker high for 24 cycles so an 8 MS/s analyser sees it.
    reg [4:0] pause_probe_count;
    always @(posedge clk) begin
        if (rst) pause_probe_count <= 0;
        else if (vision_detection_fresh && o_objdet && vision_identity == 2'd1)
            pause_probe_count <= 5'd24;
        else if (pause_probe_count != 0)
            pause_probe_count <= pause_probe_count - 1'b1;
    end
    assign probe_objdet = pause_probe_count != 0;
    wire led_hb, led_host, led_scs;

    step3_bridge_top #(
        .ENABLE_COORDINATED_AVOID(1),.AVOID_CALIBRATION_VALID(AVOID_CALIBRATION_VALID),.AVOID_QUALIFIED_BANKS(AVOID_QUALIFIED_BANKS),
        .CLK_HZ(CLK_HZ), .HOST_BAUD(HOST_BAUD), .SCS_BAUD(SCS_BAUD),
        .SCS_TIMEOUT_US(SCS_TIMEOUT_US), .ENABLE_TAP(0),
        .REFLEX_ID(REFLEX_ID), .ENABLE_RESUME(ENABLE_RESUME),
        .NUM_JOINTS(NUM_JOINTS), .MAX_JOINTS(MAX_JOINTS),
        .REFLEX_IDS(REFLEX_IDS), .ENABLE_HOST_WATCHDOG(1),
        .HOST_WATCHDOG_MS(500), .ENABLE_BUS1(1), .ENABLE_FANOUT(0),
        // Reflex perturbation is configured explicitly over F8; reset is off.
        .STEP3_DEFAULT_ENABLE(0), .STEP3_DEFAULT_MODE(2'd2),
        // Step4 must leave arbitration to the selected F8 D1/D2/D3 rule.
        // Keeping the old raw-detection hold enabled would make every marker
        // stop the arms even while D1 track or D2 shift was selected. The
        // clean marker build has no inherited CNN timing failure, so the old
        // 2026-09-17 workaround is neither needed nor correct here.
        .LEGACY_DETECT_HOLD(0)
    ) u_bridge (
        .clk(clk),
        .host_rx(replay_host), .host_tx(),
        .scs_ttl_rx(bus_b_reply), .scs_ttl_tx(bus_b),
        .scs2_ttl_rx(bus_a_reply), .scs2_ttl_tx(bus_a),
        .sw2(1'b1),
        .detect(detect_level),
        .step3_detection_fresh(vision_detection_fresh),
        .step3_detection_present(o_objdet),
        .symbol_box(vision_symbol_box),.symbol_identity(vision_identity),.symbol_x(vision_marker_x),
        .step3_marker_y(vision_marker_y),
        .led0(led_hb), .led1(led_host), .led2(led_scs), .led3(led_reflex),
        .probe_scs_tx(probe_scs_tx),
        // probe_scs_rx intentionally left unconnected here - see the port note.
        .probe_scs_rx(),
        .probe_trigger(),
        .probe_seize(probe_seize),
        .step3_stop_active_o(probe_detect), .step3_detection_stale_o(),
        .avoid_overlay_status_o(avoid_overlay_status),.step3_offset_counts_o()
    );

endmodule
