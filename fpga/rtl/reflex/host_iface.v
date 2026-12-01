// host_iface.v - Simple host-side command protocol for SCS master core
// Frame Format (Host -> FPGA):
//  [0] 0xA5 (start)
//  [1] INST
//  [2] ID
//  [3] PARAM_COUNT (N)  (0..32)
//  [4] EXPECTED_REPLIES (0 = auto)
//  [5..(5+N-1)] PARAM BYTES
//  [5+N] CHECKSUM = ~ (INST + ID + PARAM_COUNT + EXPECTED_REPLIES + sum(params))
// Frame Format (FPGA -> Host) per response fragment:
//  [0] 0x5A (start)
//  [1] INST
//  [2] ID
//  [3] ERROR
//  [4] PARAM_COUNT (M)
//  [5] LAST (1 if this was final reply for command)
//  [6..(6+M-1)] PARAM BYTES
//  [6+M] CHECKSUM = ~ (INST + ID + ERROR + PARAM_COUNT + LAST + sum(params))
// Special INST = 0xF0 with ID=0x00 returns stats regardless of PARAM_COUNT.
// Its frame carries 29 param bytes: 20 of counters, 4 of BUILD CAPABILITY
// (NUM_JOINTS, host-watchdog enable, watchdog timeout in ms, little endian),
// then 5 bytes of live fan-out state and pan offsets.
// The capability bytes exist so a HOST can VERIFY what is flashed instead of
// trusting it: substituting the FPGA watchdog for the host-side one is only
// sound if the runtime can prove the flashed bitstream actually has a watchdog,
// and nothing else on this link reports the build's parameters. Appending is
// backwards compatible -- st3215_host.py's cmd_stats requires >= 20 and reads
// only the first 20.
// Special INST = 0xF9 with ID=0x00 returns the seven-byte, versioned Step 3
// status payload even while reflex_ctrl owns the servo buses. Version 1 is:
// version; enable/mode/critical; stop/pending/stale/reflex-active; signed
// offset_counts little endian; phase_rate_q8 little endian.
// INST = 0xF2 frames are raw servo-bus byte taps, emitted only when ENABLE_TAP=1.
// INST = 0xF6 is FAN-OUT CONTROL: one param byte, bit0 = enable, bit1 = mirror
// (0 = copy). It is how a host asks the FPGA to multiply one arm's command out
// to the others. Consumed here; see arm_fanout.v.
// INST = 0xF5 is the HOST DISARM: an orderly shutdown telling host_watchdog the
// run ended on purpose, so it does not re-energise the arm half a second after
// the operator was told it was safe to let go. Consumed here like 0xF4.
// INST = 0xF4 is the HOST KEEPALIVE. Like 0xF0 it is consumed here and never
// reaches scs_master, so it costs the servo bus nothing; unlike 0xF0 it sends no
// reply, so a heartbeat does not compete with real responses for the host link.
// It pulses `keepalive` for host_watchdog.v. See that file for why the watchdog
// arms on the first one rather than running from reset.
//
// Carried over from Feetech_Servo_Protocol_on_CLNX40 with the bring-up hacks
// removed: the periodic 0xF1 diagnostic frame is gone (it was disabled in the
// original with the note "frame is corrupted") and the tap throttle, which had
// been commented out, is restored.

`timescale 1ns/1ps
module host_iface #(
    parameter MAX_PARAMS = 32,
    // Build capability, reported in the stats frame. Defaults describe a build
    // that declares nothing, so an un-updated instantiation reports "no
    // watchdog" rather than falsely claiming one.
    parameter integer CAP_NUM_JOINTS = 0,
    parameter CAP_HOST_WATCHDOG = 0,
    parameter integer CAP_WATCHDOG_MS = 0,
    // Runtime shoulder-pan offsets for fan-out (INST=0xF7), reported as
    // capability bit 1. Only a build that routes them into arm_fanout may set
    // this. The defaults are arm_fanout's built-in table values, restored on
    // every enable so a run never inherits the previous run's switch.
    parameter CAP_FANOUT_PAN_OFFSETS = 0,
    parameter signed [15:0] PAN_COPY_DEFAULT   = 16'sd26,
    parameter signed [15:0] PAN_MIRROR_DEFAULT = 16'sd4068,
    // Raw-byte diagnostic tap: mirrors each servo-bus byte to the host as an
    // 0xF2 frame. One 8-byte host frame per servo byte is very expensive when
    // the servo link (1 Mbps) is far faster than the host link, so it is
    // throttled to one frame in flight and defaults to OFF.
    parameter ENABLE_TAP = 0
) (
    input  wire clk,
    input  wire rst,
    // Host UART RX byte stream
    input  wire rx_valid,
    input  wire [7:0] rx_data,
    // Host UART TX interface
    output reg  tx_start,
    output reg  [7:0] tx_data,
    input  wire tx_busy,
    // Master core command interface
    // One-cycle pulse per valid INST=0xF4 frame. Nothing else observes it, so a
    // build that leaves it unconnected is unaffected.
    output reg        keepalive,
    // One-cycle pulse per valid INST=0xF5 frame. See host_watchdog.v.
    output reg        disarm,
    // Latched fan-out control, from INST=0xF6. See arm_fanout.v.
    output reg        fanout_enable,
    output reg        fanout_mirror,
    // Latched shoulder-pan (copy, mirror) offsets, from INST=0xF7. A live
    // copy<->mirror switch replaces the destination mode's offset so the
    // follower's pan target does not move (pipeline/fanout_live_switch.py).
    output reg signed [15:0] fanout_pan_copy,
    output reg signed [15:0] fanout_pan_mirror,
    output reg        cmd_valid,
    input  wire       cmd_ready,
    output reg [7:0]  cmd_inst,
    output reg [7:0]  cmd_id,
    output reg [5:0]  cmd_param_count,
    output reg [8*MAX_PARAMS-1:0] cmd_params_flat,
    output reg [7:0]  cmd_expected_replies,
    // Master core response interface
    input  wire       resp_valid,
    output wire       resp_ready,
    input  wire [7:0] resp_inst,
    input  wire [7:0] resp_error,
    input  wire [7:0] resp_id,
    input  wire [7:0] resp_param_count,
    input  wire [8*MAX_PARAMS-1:0] resp_params_flat,
    input  wire       resp_last,
    // Optional diagnostic tap for raw SCS RX bytes
    input  wire       tap_valid,
    input  wire [7:0] tap_byte,
    // Step 3 versioned status (INST=0xF9), answered locally like F0.
    input  wire        step3_enable,
    input  wire [1:0]  step3_mode,
    input  wire        step3_critical,
    input  wire        step3_stop_active,
    input  wire        step3_stop_pending,
    input  wire        step3_detection_stale,
    input  wire        step3_reflex_active,
    input  wire signed [10:0] step3_offset_counts,
    input  wire [8:0]  step3_phase_rate_q8,
    input wire [127:0] avoid_status,
    input wire [167:0] avoid_goals,
    // Stats (optional) for INST=0xF0 query
    input  wire [31:0] stat_cmds,
    input  wire [31:0] stat_replies,
    input  wire [31:0] stat_timeouts,
    input  wire [31:0] stat_retries,
    input  wire [31:0] stat_checksum_err
);

    // RX parser
    localparam RX_WAIT  = 0;
    localparam RX_BODY  = 1;
    reg [1:0] rx_state;
    reg [7:0] r_inst, r_id, r_pcount, r_exp;
    reg [7:0] r_params [0:MAX_PARAMS-1];
    reg [5:0] r_idx;
    reg [7:0] r_checksum_sum;
    // Sized copies of the capability parameters. Part-selecting an untyped
    // integer parameter is ambiguous and draws a truncation warning; the same
    // reasoning as LOCKOUT_LOAD in reflex_ctrl.
    localparam [7:0]  CAP_JOINTS_B = CAP_NUM_JOINTS;
    localparam [15:0] CAP_WD_MS_B  = CAP_WATCHDOG_MS;
    localparam        CAP_WD_EN_B  = CAP_HOST_WATCHDOG ? 1'b1 : 1'b0;
    localparam        CAP_PAN_B    = CAP_FANOUT_PAN_OFFSETS ? 1'b1 : 1'b0;

    reg stats_pending; // special stats reply pending (owned by TX FSM only)
    reg stats_req;      // one-cycle request pulse generated by RX parser when INST=0xF0 received
    reg step3_status_pending;
    reg step3_status_req;
    reg avoid_req,avoid_pending,goals_req,goals_pending;
    reg [7:0] sum; // checksum accumulator (shared for TX cases)

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            rx_state <= RX_WAIT; r_idx<=0; cmd_valid<=0; r_checksum_sum<=0; cmd_param_count<=0; cmd_expected_replies<=0; cmd_params_flat<=0; stats_req <= 1'b0; step3_status_req <= 1'b0; avoid_req<=0;goals_req<=0; keepalive <= 1'b0; disarm <= 1'b0; fanout_enable <= 1'b0; fanout_mirror <= 1'b0;
            fanout_pan_copy <= PAN_COPY_DEFAULT; fanout_pan_mirror <= PAN_MIRROR_DEFAULT;
        end else begin
            cmd_valid <= 0; stats_req <= 1'b0; step3_status_req <= 1'b0; avoid_req<=0;goals_req<=0; keepalive <= 1'b0; disarm <= 1'b0; // default deassert pulse
            if (rx_state==RX_WAIT) begin
                if (rx_valid && rx_data==8'hA5) begin
                    rx_state <= RX_BODY; r_idx <= 0; r_checksum_sum<=0; r_pcount<=0; r_exp<=0; r_inst<=0; r_id<=0; cmd_params_flat<=0; end
            end else if (rx_state==RX_BODY) begin
                if (rx_valid) begin
                    case (r_idx)
                        0: begin r_inst <= rx_data; r_checksum_sum <= r_checksum_sum + rx_data; end
                        1: begin r_id   <= rx_data; r_checksum_sum <= r_checksum_sum + rx_data; end
                        2: begin r_pcount <= rx_data; r_checksum_sum <= r_checksum_sum + rx_data; end
                        3: begin r_exp <= rx_data; r_checksum_sum <= r_checksum_sum + rx_data; end
                        default: begin
                            if (r_idx-4 < r_pcount) begin
                                r_params[r_idx-4] <= rx_data; r_checksum_sum <= r_checksum_sum + rx_data; end
                            else begin
                                // checksum byte
                                if (~r_checksum_sum == rx_data) begin
                                    // Valid frame
                                    if (r_inst==8'hF0) begin
                                        // Request stats; generate one-cycle pulse
                                        stats_req <= 1'b1;
                                    end else if(r_inst==8'hFC) begin
                                        if(r_id==0 && r_pcount==0) goals_req<=1;
                                    end else if (r_inst==8'hFB) begin
                                        if(r_id==0 && r_pcount==0) avoid_req<=1;
                                    end else if (r_inst==8'hF9) begin
                                        step3_status_req <= 1'b1;
                                    end else if (r_inst==8'hF6) begin
                                        // Fan-out control. LATCHED, not pulsed:
                                        // it is a mode, not an event.
                                        if (r_pcount > 0) begin
                                            fanout_enable <= r_params[0][0];
                                            fanout_mirror <= r_params[0][1];
                                            // Enable from disabled restores the
                                            // built-in pan offsets: every run
                                            // starts from the verified table.
                                            if (r_params[0][0] && !fanout_enable) begin
                                                fanout_pan_copy   <= PAN_COPY_DEFAULT;
                                                fanout_pan_mirror <= PAN_MIRROR_DEFAULT;
                                            end
                                        end
                                    end else if (r_inst==8'hF7) begin
                                        // Pan offsets: two signed 16-bit LE
                                        // words (copy, mirror). Consumed here,
                                        // never forwarded, no reply. A build
                                        // without the capability consumes and
                                        // ignores it rather than letting an
                                        // unknown instruction reach the servos.
                                        if (r_pcount == 8'd4 && CAP_PAN_B) begin
                                            fanout_pan_copy   <= {r_params[1], r_params[0]};
                                            fanout_pan_mirror <= {r_params[3], r_params[2]};
                                        end
                                    end else if (r_inst==8'hF5) begin
                                        // Orderly shutdown. Consumed here, no
                                        // servo command, no reply.
                                        disarm <= 1'b1;
                                    end else if (r_inst==8'hF4) begin
                                        // Host keepalive. Consumed here: no servo
                                        // command, no reply. Checksum has already
                                        // been verified, so a corrupted frame can
                                        // never pet the watchdog.
                                        keepalive <= 1'b1;
                                    end else if (r_pcount <= MAX_PARAMS && (cmd_ready || r_inst==8'hFA || r_inst==8'hF8)) begin
                                        cmd_param_count <= r_pcount[5:0]; cmd_inst <= r_inst; cmd_id <= r_id; cmd_expected_replies <= r_exp; cmd_params_flat <= 0; 
                                        if (r_pcount > 0)  cmd_params_flat[7:0]    <= r_params[0];
                                        if (r_pcount > 1)  cmd_params_flat[15:8]   <= r_params[1];
                                        if (r_pcount > 2)  cmd_params_flat[23:16]  <= r_params[2];
                                        if (r_pcount > 3)  cmd_params_flat[31:24]  <= r_params[3];
                                        if (r_pcount > 4)  cmd_params_flat[39:32]  <= r_params[4];
                                        if (r_pcount > 5)  cmd_params_flat[47:40]  <= r_params[5];
                                        if (r_pcount > 6)  cmd_params_flat[55:48]  <= r_params[6];
                                        if (r_pcount > 7)  cmd_params_flat[63:56]  <= r_params[7];
                                        if (r_pcount > 8)  cmd_params_flat[71:64]  <= r_params[8];
                                        if (r_pcount > 9)  cmd_params_flat[79:72]  <= r_params[9];
                                        if (r_pcount > 10) cmd_params_flat[87:80]  <= r_params[10];
                                        if (r_pcount > 11) cmd_params_flat[95:88]  <= r_params[11];
                                        if (r_pcount > 12) cmd_params_flat[103:96] <= r_params[12];
                                        if (r_pcount > 13) cmd_params_flat[111:104]<= r_params[13];
                                        if (r_pcount > 14) cmd_params_flat[119:112]<= r_params[14];
                                        if (r_pcount > 15) cmd_params_flat[127:120]<= r_params[15];
                                        if (r_pcount > 16) cmd_params_flat[135:128]<= r_params[16];
                                        if (r_pcount > 17) cmd_params_flat[143:136]<= r_params[17];
                                        if (r_pcount > 18) cmd_params_flat[151:144]<= r_params[18];
                                        if (r_pcount > 19) cmd_params_flat[159:152]<= r_params[19];
                                        if (r_pcount > 20) cmd_params_flat[167:160]<= r_params[20];
                                        if (r_pcount > 21) cmd_params_flat[175:168]<= r_params[21];
                                        if (r_pcount > 22) cmd_params_flat[183:176]<= r_params[22];
                                        if (r_pcount > 23) cmd_params_flat[191:184]<= r_params[23];
                                        if (r_pcount > 24) cmd_params_flat[199:192]<= r_params[24];
                                        if (r_pcount > 25) cmd_params_flat[207:200]<= r_params[25];
                                        if (r_pcount > 26) cmd_params_flat[215:208]<= r_params[26];
                                        if (r_pcount > 27) cmd_params_flat[223:216]<= r_params[27];
                                        if (r_pcount > 28) cmd_params_flat[231:224]<= r_params[28];
                                        if (r_pcount > 29) cmd_params_flat[239:232]<= r_params[29];
                                        if (r_pcount > 30) cmd_params_flat[247:240]<= r_params[30];
                                        if (r_pcount > 31) cmd_params_flat[255:248]<= r_params[31];
                                        cmd_valid <= 1'b1;
                                    end
                                end
                                rx_state <= RX_WAIT;
                            end
                        end
                    endcase
                    r_idx <= r_idx + 1'b1;
                end
            end
        end
    end

    // Simple TX FSM: serialize each resp_valid or stats pending into framed bytes
    localparam TX_IDLE=0, TX_SEND=1;
    reg [1:0] tx_state;
    reg [7:0] tx_buf[0:63];
    reg [6:0] tx_len; // up to 64
    reg [6:0] tx_ptr;
    reg resp_consumed;
    // Lightweight throttle for tap frames to avoid overwhelming host when continuous
    // Managed exclusively in the TX FSM below (single always block drives tap_armed)
    reg tap_armed;

    assign resp_ready = (tx_state==TX_IDLE) && !stats_pending && !step3_status_pending && !avoid_pending && !goals_pending;

    integer i; // local fixed-size status serialization
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            tx_state<=TX_IDLE; tx_start<=0; tx_data<=8'h00; tx_len<=0; tx_ptr<=0; resp_consumed<=0; stats_pending<=0; step3_status_pending<=0; avoid_pending<=0;goals_pending<=0; tap_armed<=1'b1;
        end else begin
            tx_start<=0;
            if (stats_req) stats_pending <= 1'b1;
            if (step3_status_req) step3_status_pending <= 1'b1;
            if(avoid_req) avoid_pending<=1;
            if(goals_req) goals_pending<=1;
            case (tx_state)
                TX_IDLE: begin
                    // Re-arm the tap once the previous tap frame has drained. Tap
                    // bytes arriving while a frame is in flight are dropped by
                    // design - the tap is a diagnostic, not a lossless channel.
                    tap_armed <= 1'b1;
                    if (stats_pending) begin
                        // Build stats frame (20 param bytes explicit)
                        sum=0; tx_buf[0]=8'h5A; tx_buf[1]=8'hF0; tx_buf[2]=8'h00; tx_buf[3]=8'h00; // error
                        tx_buf[4]=8'd29; tx_buf[5]=8'd1; // LAST=1
                        // stats fields little endian
                        tx_buf[6] = stat_cmds[7:0]; tx_buf[7]=stat_cmds[15:8]; tx_buf[8]=stat_cmds[23:16]; tx_buf[9]=stat_cmds[31:24];
                        tx_buf[10]=stat_replies[7:0]; tx_buf[11]=stat_replies[15:8]; tx_buf[12]=stat_replies[23:16]; tx_buf[13]=stat_replies[31:24];
                        tx_buf[14]=stat_timeouts[7:0]; tx_buf[15]=stat_timeouts[15:8]; tx_buf[16]=stat_timeouts[23:16]; tx_buf[17]=stat_timeouts[31:24];
                        tx_buf[18]=stat_retries[7:0]; tx_buf[19]=stat_retries[15:8]; tx_buf[20]=stat_retries[23:16]; tx_buf[21]=stat_retries[31:24];
                        tx_buf[22]=stat_checksum_err[7:0]; tx_buf[23]=stat_checksum_err[15:8]; tx_buf[24]=stat_checksum_err[23:16]; tx_buf[25]=stat_checksum_err[31:24];
                        // Build capability: joints held, watchdog enable, timeout ms.
                        tx_buf[26]=CAP_JOINTS_B;
                        tx_buf[27]={6'd0, CAP_PAN_B, CAP_WD_EN_B};
                        tx_buf[28]=CAP_WD_MS_B[7:0]; tx_buf[29]=CAP_WD_MS_B[15:8];
                        // Live fan-out state, so a host can read back what it set.
                        tx_buf[30]={6'd0, fanout_mirror, fanout_enable};
                        // The pan offsets fabric is USING (copy, mirror), LE.
                        tx_buf[31]=fanout_pan_copy[7:0];   tx_buf[32]=fanout_pan_copy[15:8];
                        tx_buf[33]=fanout_pan_mirror[7:0]; tx_buf[34]=fanout_pan_mirror[15:8];
                        sum = tx_buf[1]+tx_buf[2]+tx_buf[3]+tx_buf[4]+tx_buf[5]
                              +tx_buf[6]+tx_buf[7]+tx_buf[8]+tx_buf[9]+tx_buf[10]+tx_buf[11]+tx_buf[12]+tx_buf[13]
                              +tx_buf[14]+tx_buf[15]+tx_buf[16]+tx_buf[17]+tx_buf[18]+tx_buf[19]+tx_buf[20]+tx_buf[21]
                              +tx_buf[22]+tx_buf[23]+tx_buf[24]+tx_buf[25]
                              +tx_buf[26]+tx_buf[27]+tx_buf[28]+tx_buf[29]
                              +tx_buf[30]+tx_buf[31]+tx_buf[32]+tx_buf[33]+tx_buf[34];
                        tx_buf[35] = ~sum;
                        tx_len <= 36; tx_ptr <= 0; stats_pending<=0; tx_state<=TX_SEND;
                    end else if (step3_status_pending) begin
                        // Version 1, seven-byte fixed payload:
                        // [0] version; [1] enable/mode/critical; [2] state flags;
                        // [3:4] signed offset LE; [5:6] phase_rate_q8 LE.
                        sum=0; tx_buf[0]=8'h5A; tx_buf[1]=8'hF9; tx_buf[2]=8'h00;
                        tx_buf[3]=8'h00; tx_buf[4]=8'd7; tx_buf[5]=8'd1;
                        tx_buf[6]=8'd1;
                        tx_buf[7]={4'd0,step3_critical,step3_mode,step3_enable};
                        tx_buf[8]={4'd0,step3_reflex_active,step3_detection_stale,
                                   step3_stop_pending,step3_stop_active};
                        tx_buf[9]=step3_offset_counts[7:0];
                        tx_buf[10]={{5{step3_offset_counts[10]}},step3_offset_counts[10:8]};
                        tx_buf[11]=step3_phase_rate_q8[7:0];
                        tx_buf[12]={7'd0,step3_phase_rate_q8[8]};
                        sum=tx_buf[1]+tx_buf[2]+tx_buf[3]+tx_buf[4]+tx_buf[5]
                            +tx_buf[6]+tx_buf[7]+tx_buf[8]+tx_buf[9]+tx_buf[10]
                            +tx_buf[11]+tx_buf[12];
                        tx_buf[13]=~sum;
                        tx_len<=14; tx_ptr<=0; step3_status_pending<=0; tx_state<=TX_SEND;
                    end else if(goals_pending) begin
                        sum=0;tx_buf[0]=8'h5A;tx_buf[1]=8'hFC;tx_buf[2]=0;tx_buf[3]=0;
                        tx_buf[4]=21;tx_buf[5]=1;
                        for(i=0;i<21;i=i+1) tx_buf[6+i]=avoid_goals[i*8+:8];
                        for(i=1;i<27;i=i+1) sum=sum+tx_buf[i];
                        tx_buf[27]=~sum;tx_len<=28;tx_ptr<=0;goals_pending<=0;tx_state<=TX_SEND;
                    end else if(avoid_pending) begin
                        sum=0;tx_buf[0]=8'h5A;tx_buf[1]=8'hFB;tx_buf[2]=0;tx_buf[3]=0;
                        tx_buf[4]=16;tx_buf[5]=1;
                        for(i=0;i<16;i=i+1) tx_buf[6+i]=avoid_status[i*8+:8];
                        for(i=1;i<22;i=i+1) sum=sum+tx_buf[i];
                        tx_buf[22]=~sum;tx_len<=23;tx_ptr<=0;avoid_pending<=0;tx_state<=TX_SEND;
                    end else if (resp_valid) begin
                        sum=0; tx_buf[0]=8'h5A; tx_buf[1]=resp_inst; tx_buf[2]=resp_id; tx_buf[3]=resp_error; tx_buf[4]=resp_param_count; tx_buf[5]={7'd0,resp_last};
                        // Unrolled extraction up to 32 bytes
                        if (resp_param_count>0)  tx_buf[6] = resp_params_flat[7:0];
                        if (resp_param_count>1)  tx_buf[7] = resp_params_flat[15:8];
                        if (resp_param_count>2)  tx_buf[8] = resp_params_flat[23:16];
                        if (resp_param_count>3)  tx_buf[9] = resp_params_flat[31:24];
                        if (resp_param_count>4)  tx_buf[10]= resp_params_flat[39:32];
                        if (resp_param_count>5)  tx_buf[11]= resp_params_flat[47:40];
                        if (resp_param_count>6)  tx_buf[12]= resp_params_flat[55:48];
                        if (resp_param_count>7)  tx_buf[13]= resp_params_flat[63:56];
                        if (resp_param_count>8)  tx_buf[14]= resp_params_flat[71:64];
                        if (resp_param_count>9)  tx_buf[15]= resp_params_flat[79:72];
                        if (resp_param_count>10) tx_buf[16]= resp_params_flat[87:80];
                        if (resp_param_count>11) tx_buf[17]= resp_params_flat[95:88];
                        if (resp_param_count>12) tx_buf[18]= resp_params_flat[103:96];
                        if (resp_param_count>13) tx_buf[19]= resp_params_flat[111:104];
                        if (resp_param_count>14) tx_buf[20]= resp_params_flat[119:112];
                        if (resp_param_count>15) tx_buf[21]= resp_params_flat[127:120];
                        if (resp_param_count>16) tx_buf[22]= resp_params_flat[135:128];
                        if (resp_param_count>17) tx_buf[23]= resp_params_flat[143:136];
                        if (resp_param_count>18) tx_buf[24]= resp_params_flat[151:144];
                        if (resp_param_count>19) tx_buf[25]= resp_params_flat[159:152];
                        if (resp_param_count>20) tx_buf[26]= resp_params_flat[167:160];
                        if (resp_param_count>21) tx_buf[27]= resp_params_flat[175:168];
                        if (resp_param_count>22) tx_buf[28]= resp_params_flat[183:176];
                        if (resp_param_count>23) tx_buf[29]= resp_params_flat[191:184];
                        if (resp_param_count>24) tx_buf[30]= resp_params_flat[199:192];
                        if (resp_param_count>25) tx_buf[31]= resp_params_flat[207:200];
                        if (resp_param_count>26) tx_buf[32]= resp_params_flat[215:208];
                        if (resp_param_count>27) tx_buf[33]= resp_params_flat[223:216];
                        if (resp_param_count>28) tx_buf[34]= resp_params_flat[231:224];
                        if (resp_param_count>29) tx_buf[35]= resp_params_flat[239:232];
                        if (resp_param_count>30) tx_buf[36]= resp_params_flat[247:240];
                        if (resp_param_count>31) tx_buf[37]= resp_params_flat[255:248];
                        sum = tx_buf[1]+tx_buf[2]+tx_buf[3]+tx_buf[4]+tx_buf[5];
                        if (resp_param_count>0)  sum=sum+tx_buf[6];
                        if (resp_param_count>1)  sum=sum+tx_buf[7];
                        if (resp_param_count>2)  sum=sum+tx_buf[8];
                        if (resp_param_count>3)  sum=sum+tx_buf[9];
                        if (resp_param_count>4)  sum=sum+tx_buf[10];
                        if (resp_param_count>5)  sum=sum+tx_buf[11];
                        if (resp_param_count>6)  sum=sum+tx_buf[12];
                        if (resp_param_count>7)  sum=sum+tx_buf[13];
                        if (resp_param_count>8)  sum=sum+tx_buf[14];
                        if (resp_param_count>9)  sum=sum+tx_buf[15];
                        if (resp_param_count>10) sum=sum+tx_buf[16];
                        if (resp_param_count>11) sum=sum+tx_buf[17];
                        if (resp_param_count>12) sum=sum+tx_buf[18];
                        if (resp_param_count>13) sum=sum+tx_buf[19];
                        if (resp_param_count>14) sum=sum+tx_buf[20];
                        if (resp_param_count>15) sum=sum+tx_buf[21];
                        if (resp_param_count>16) sum=sum+tx_buf[22];
                        if (resp_param_count>17) sum=sum+tx_buf[23];
                        if (resp_param_count>18) sum=sum+tx_buf[24];
                        if (resp_param_count>19) sum=sum+tx_buf[25];
                        if (resp_param_count>20) sum=sum+tx_buf[26];
                        if (resp_param_count>21) sum=sum+tx_buf[27];
                        if (resp_param_count>22) sum=sum+tx_buf[28];
                        if (resp_param_count>23) sum=sum+tx_buf[29];
                        if (resp_param_count>24) sum=sum+tx_buf[30];
                        if (resp_param_count>25) sum=sum+tx_buf[31];
                        if (resp_param_count>26) sum=sum+tx_buf[32];
                        if (resp_param_count>27) sum=sum+tx_buf[33];
                        if (resp_param_count>28) sum=sum+tx_buf[34];
                        if (resp_param_count>29) sum=sum+tx_buf[35];
                        if (resp_param_count>30) sum=sum+tx_buf[36];
                        if (resp_param_count>31) sum=sum+tx_buf[37];
                        tx_buf[6+resp_param_count] = ~sum;
                        tx_len <= 7 + resp_param_count; tx_ptr <= 0; tx_state<=TX_SEND;
                    end else if (ENABLE_TAP && tap_valid && tap_armed) begin
                        // Emit a one-byte tap frame: INST=0xF2, ID=0x00, ERR=0x00, PCOUNT=1, LAST=0, PARAM[0]=tap_byte
                        sum=0; tx_buf[0]=8'h5A; tx_buf[1]=8'hF2; tx_buf[2]=8'h00; tx_buf[3]=8'h00; // error=0
                        tx_buf[4]=8'd1; tx_buf[5]=8'd0; // LAST=0 for tap
                        tx_buf[6]=tap_byte;
                        sum = tx_buf[1]+tx_buf[2]+tx_buf[3]+tx_buf[4]+tx_buf[5]+tx_buf[6];
                        tx_buf[7] = ~sum;
                        tx_len <= 8; tx_ptr<=0; tx_state<=TX_SEND; tap_armed <= 1'b0;
                    end
                end
                TX_SEND: begin
                    if (!tx_busy && !tx_start) begin  // Wait for previous tx_start to be processed
                        tx_data <= tx_buf[tx_ptr]; tx_start<=1'b1; tx_ptr<=tx_ptr+1;
                        if (tx_ptr+1 == tx_len) begin
                            tx_state<=TX_IDLE;
                        end
                    end
                end
            endcase
        end
    end

endmodule
