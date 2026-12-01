`timescale 1ps/1ps

module bench_wire_observer #(
    parameter A_BUS=0, INTERVENTION=0
) (
    input wire clk, rst, serial_line, stop_request,
    input integer cycle, replay_end
);
    wire [7:0] byte_data, id, op, count;
    wire byte_valid, byte_error, byte_busy, packet_valid, packet_error;
    wire [23:0] data;
    uart_rx_simple #(.CLK_HZ(24000000), .BAUD(1000000)) rx (
        .clk(clk), .rst(rst), .rx_line(serial_line), .rx_data(byte_data),
        .rx_valid(byte_valid), .rx_ferr(byte_error), .rx_busy(byte_busy)
    );
    scs_packet_rx #(.MAX_PARAMS(3)) parser (
        .clk(clk), .rst(rst), .in_valid(byte_valid), .in_byte(byte_data),
        .packet_valid(packet_valid), .pkt_id(id), .pkt_code(op), .pkt_param_count(count),
        .pkt_params_flat(data), .pkt_error(packet_error), .error_code()
    );
    reg [7:0] expected [0:4623];
    initial $readmemh("fpga/sim/replay/replay.mem", expected);
    integer goals=0, reads=0, holds=0, start_cycle=0, first_hold=0, stop_cycle=0, index;
    reg [15:0] last_goal [1:6], hold_position [1:6];
    reg [7:0] hold_ids [0:4];
    integer resume_writes=0, first_resume=0, step_number, slot, expected_position;
    always @(posedge stop_request) stop_cycle=cycle;
    always @(negedge serial_line)
        if (!rst && !byte_busy && parser.state == 0) start_cycle=cycle;
    always @(posedge clk) if (!rst) begin
        if (byte_error || packet_error) $fatal(1,"Invalid serial command");
        if (packet_valid) begin
            if (op == 2 && count == 2 && data[15:0] == 16'h0238) begin
                if (!INTERVENTION || !stop_request) $fatal(1,"Unexpected READ");
                reads = reads+1;
            end else if (op == 3 && count == 3 && data[7:0] == 42) begin
                if (replay_end != 0 && start_cycle >= replay_end) begin
                    if (!INTERVENTION || stop_request || holds != 5 || resume_writes >= 80)
                        $fatal(1,"Unexpected post-marker write on bus %0d", A_BUS);
                    step_number = resume_writes/5 + 1;
                    slot = resume_writes%5;
                    if (id != hold_ids[slot])
                        $fatal(1,"Resume servo order differs on bus %0d", A_BUS);
                    expected_position = $signed({1'b0,last_goal[id]}) - $signed({1'b0,hold_position[id]});
                    // Compute the signed shift before mixing with the unsigned held count.
                    expected_position = expected_position >>> 4;
                    expected_position = hold_position[id] + step_number*expected_position;
                    if (step_number == 16) expected_position = last_goal[id];
                    if (data[23:8] != expected_position)
                        $fatal(1,"Resume mismatch bus %0d step %0d servo %0d got %0d expected %0d",
                               A_BUS, step_number, id, data[23:8], expected_position);
                    if (resume_writes == 0) first_resume=start_cycle;
                    resume_writes=resume_writes+1;
                end else if (INTERVENTION && stop_request && start_cycle >= stop_cycle) begin
                    if (holds == 0) begin
                        first_hold=start_cycle;
                        if (!A_BUS && (id != 3 || data[23:8] != 2077))
                            $fatal(1,"Bus B hold is not the returned position");
                    end
                    if (holds >= 5) $fatal(1,"Extra hold on bus %0d", A_BUS);
                    hold_ids[holds]=id;
                    hold_position[id]=data[23:8];
                    holds=holds+1;
                end else begin
                    index=(2 + 13*((goals/6)%22) + (A_BUS ? 0 : 6) + goals%6)*16;
                    if (id != (expected[index+2] & 8'h3f) ||
                        data[23:8] != {expected[index+7],expected[index+6]})
                        $fatal(1,"Goal order/value differs at A_BUS=%0d goal=%0d id=%0d data=%0d",
                               A_BUS,goals,id,data[23:8]);
                    last_goal[id]=data[23:8];
                    goals=goals+1;
                end
            end else $fatal(1,"Unexpected request opcode");
        end
    end
endmodule

module fast_pause_analyser_tb;
    reg clk=0;
    always #20833 clk=~clk;
    integer cycle=0;
    always @(posedge clk) cycle=cycle+1;
    reg resetn=0, host_rx=1, fresh=0, sign=0;
    wire status_tx, active, probe_pause, probe_stop, bus_b;
    wire control_active, control_bus_b;
    integer control_end=0;
    integer status_bytes=0, pause_cycle=0, stop_cycle=0, replay_start=0, replay_end=0;
    integer replay_runs=0, frame_starts=0, last_frame_start=0;
    reg [7:0] reply [0:134];
    localparam integer FRAME_CYCLES = 218112;
    localparam integer GAP_OFFSET = 12000000;
    localparam integer GAP_FRAMES = 9;
    localparam integer CLEAR_OFFSET = 30000000;
    localparam integer MIN_CLEAR_CYCLES = 70400000;
    localparam integer MAX_CLEAR_CYCLES = 72000000;
    integer dropout_frames=0, clear_start=0, stop_release=0;

    fast_pause_bench_core dut (
        .clk(clk), .timing_resetn(resetn), .host_rx(host_rx), .o_objdet(sign),
        .detect_level(sign), .vision_detection_fresh(fresh), .timing_payload(1024'd7),
        .vision_identity(sign ? 2'd1 : 2'd0), .vision_symbol_box(34'd0),
        .vision_marker_x(9'd160), .vision_marker_y(8'd120),
        .host_tx(status_tx), .probe_trigger(active), .probe_objdet(probe_pause),
        .probe_detect(probe_stop), .probe_scs_tx(bus_b), .led_reflex(), .probe_seize(),
        .avoid_overlay_status()
    );
    fast_pause_bench_core control (
        .clk(clk), .timing_resetn(resetn), .host_rx(host_rx), .o_objdet(1'b0),
        .detect_level(1'b0), .vision_detection_fresh(fresh), .timing_payload(1024'd7),
        .vision_identity(2'd0), .vision_symbol_box(34'd0),
        .vision_marker_x(9'd160), .vision_marker_y(8'd120),
        .host_tx(), .probe_trigger(control_active), .probe_objdet(), .probe_detect(),
        .probe_scs_tx(control_bus_b), .led_reflex(), .probe_seize(), .avoid_overlay_status()
    );
    bench_wire_observer #(.A_BUS(1),.INTERVENTION(1)) ia(clk,dut.rst,dut.bus_a,probe_stop,cycle,replay_end);
    bench_wire_observer #(.A_BUS(0),.INTERVENTION(1)) ib(clk,dut.rst,bus_b,probe_stop,cycle,replay_end);
    bench_wire_observer #(.A_BUS(1),.INTERVENTION(0)) ca(clk,control.rst,control.bus_a,1'b0,cycle,control_end);
    bench_wire_observer #(.A_BUS(0),.INTERVENTION(0)) cb(clk,control.rst,control_bus_b,1'b0,cycle,control_end);

    wire [7:0] fd_byte;
    wire fd_valid, fd_error;
    uart_rx_simple #(.CLK_HZ(24000000), .BAUD(115200)) fd_monitor (
        .clk(clk), .rst(!resetn), .rx_line(status_tx), .rx_data(fd_byte),
        .rx_valid(fd_valid), .rx_ferr(fd_error), .rx_busy()
    );
    always @(posedge clk) begin
        if (fd_error) $fatal(1,"FD UART framing");
        if (fd_valid) begin
            if (status_bytes > 134) $fatal(1,"Unexpected status reply");
            reply[status_bytes]=fd_byte;
            status_bytes=status_bytes+1;
        end
    end
    always @(posedge active) begin replay_runs=replay_runs+1; replay_start=cycle; end
    always @(negedge clk) if (active && dut.replay.state == 1 && dut.replay.slot_elapsed == 0 &&
                             dut.replay.byte_index == 0 && dut.replay.frame_slot == 0) begin
        if (frame_starts != 0 && cycle-last_frame_start != 1200000)
            $fatal(1,"Frame cadence changed at frame %0d",frame_starts);
        frame_starts=frame_starts+1;
        last_frame_start=cycle;
    end
    always @(negedge active) if (replay_runs != 0) replay_end=cycle;
    always @(negedge control_active) if (cycle>1000) control_end=cycle;
    always @(posedge probe_pause) if (pause_cycle==0) pause_cycle=cycle;
    always @(posedge probe_stop) stop_cycle=cycle;
    always @(negedge probe_stop) if (stop_cycle != 0) begin
        if (clear_start == 0 || cycle-clear_start < MIN_CLEAR_CYCLES ||
            cycle-clear_start > MAX_CLEAR_CYCLES)
            $fatal(1,"PAUSE hold released outside the continuous-clear window");
        stop_release=cycle;
    end

    task automatic host_byte(input [7:0] b);
        integer k;
        begin
            host_rx=0; repeat (208) @(negedge clk);
            for (k=0;k<8;k=k+1) begin
                host_rx=b[k]; repeat (208) @(negedge clk);
            end
            host_rx=1; repeat (208) @(negedge clk);
        end
    endtask
    task automatic request(input [7:0] op, input [7:0] checksum);
        begin
            host_byte(8'ha5); host_byte(op); host_byte(0);
            host_byte(0); host_byte(0); host_byte(checksum);
        end
    endtask

    initial begin
        repeat (180) @(negedge clk);
        forever begin
            sign=replay_start!=0 && cycle-replay_start >= 28266252;
            if (replay_end != 0 && cycle-replay_end >= CLEAR_OFFSET) begin
                sign=0;
                if (clear_start == 0) clear_start=cycle;
            end else if (replay_end != 0 && cycle-replay_end >= GAP_OFFSET &&
                         cycle-replay_end < GAP_OFFSET + GAP_FRAMES*FRAME_CYCLES) begin
                sign=0;
                dropout_frames=dropout_frames+1;
            end
            fresh=1;
            @(negedge clk);
            fresh=0;
            repeat (FRAME_CYCLES-1) @(negedge clk);
        end
    end

    integer k;
    reg [7:0] sum;
    initial begin
        repeat (160) @(negedge clk);
        resetn=1;
        request(8'hfd,8'h00);
        request(8'he9,8'h15);
        request(8'hf8,8'h07);
        repeat (100000) @(negedge clk);
        if (status_bytes != 0 || replay_runs != 0 || dut.u_bridge.step3_enable)
            $fatal(1,"Corrupt or foreign request accepted");
        request(8'hfd,8'h02);
        wait (status_bytes == 135);
        @(negedge clk);
        sum=0;
        for (k=1;k<134;k=k+1) sum=sum+reply[k];
        if (reply[0]!=8'h5a || reply[1]!=8'hfd || reply[4]!=128 ||
            reply[6]!=7 || reply[134]!=~sum) $fatal(1,"FD compatibility");
        request(8'he9,8'h16);
        @(posedge active);
        @(negedge active);
        repeat (250000) @(negedge clk);
        request(8'he9,8'h16);
        repeat (250000) @(negedge clk);
        if (replay_runs!=1 || replay_end-replay_start!=79200000 || frame_starts!=66)
            $fatal(1,"Replay lifetime or 50 ms pacing changed");
        if (ca.goals!=396 || cb.goals!=396 || ca.holds!=0 || cb.holds!=0)
            $fatal(1,"Clear trace lost goals");
        if (ia.goals<132 || ia.goals>=396 || ib.goals<132 || ib.goals>=396 ||
            ia.reads!=5 || ib.reads!=5 || ia.holds!=5 || ib.holds!=5 ||
            stop_cycle!=pause_cycle || ib.first_hold<=stop_cycle ||
            ib.first_hold-stop_cycle>=24000)
            $fatal(1,"Intervention transcript invalid: %0d %0d %0d %0d",ia.goals,ib.goals,stop_cycle,ib.first_hold);
        if (dut.u_bridge.stat_timeouts!=0 || control.u_bridge.stat_timeouts!=0 ||
            dut.u_bridge.wd_armed || control.u_bridge.wd_armed ||
            !dut.u_bridge.step3_enable || !control.u_bridge.step3_enable ||
            dut.u_bridge.step3_mode != 2 || control.u_bridge.step3_mode != 2 ||
            !dut.u_bridge.reflex_active || control.u_bridge.reflex_active)
            $fatal(1,"Watchdog cleanup, retained D3 or bus ownership failed");
        $display("BENCH fd_bytes=%0d replay_cycles=%0d replay_runs=%0d frame_starts=%0d control_goals=%0d interrupted_goals=%0d holds=%0d pause=%0d stop=%0d first_write=%0d",
                 status_bytes,replay_end-replay_start,replay_runs,frame_starts,ca.goals+cb.goals,ia.goals+ib.goals,
                 ia.holds+ib.holds,pause_cycle,stop_cycle,ib.first_hold);
        wait (clear_start != 0);
        if (dropout_frames != GAP_FRAMES || !probe_stop || !dut.u_bridge.reflex_active ||
            ia.resume_writes != 0 || ib.resume_writes != 0)
            $fatal(1,"Shutdown or missed detections released PAUSE");
        $display("SHUTDOWN held_cycles=%0d missed_pause_frames=%0d premature_resume_writes=%0d",
                 clear_start-replay_end,dropout_frames,ia.resume_writes+ib.resume_writes);
        wait (stop_release != 0);
        wait (ia.resume_writes == 80 && ib.resume_writes == 80);
        repeat (2400000) @(negedge clk);
        if (dut.u_bridge.reflex_active || dut.u_bridge.reflex_error ||
            dut.u_bridge.stat_timeouts != 0 || !dut.u_bridge.step3_enable ||
            ia.first_resume-stop_release < 12000000 || ia.first_resume-stop_release > 12300000 ||
            ib.first_resume-stop_release < 12000000 || ib.first_resume-stop_release > 12300000)
            $fatal(1,"Continuous clear did not produce the existing guarded resume");
        $display("RELEASE clear_cycles=%0d bus_a_resume_writes=%0d bus_b_resume_writes=%0d bus_a_guard_cycles=%0d bus_b_guard_cycles=%0d",
                 stop_release-clear_start,ia.resume_writes,ib.resume_writes,
                 ia.first_resume-stop_release,ib.first_resume-stop_release);
        $display("PASS shutdown_hold");
        $finish;
    end
    initial begin repeat (211000000) @(posedge clk); $fatal(1,"Bench sim timeout"); end
endmodule
