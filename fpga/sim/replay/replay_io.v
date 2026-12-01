module replay_stream (
    input wire clk, rst, launch,
    output reg started, active,
    output wire host_serial
);
    localparam [8:0] LAST_HEARTBEAT_GROUP = 9'd286;
    localparam [1:0] LAST_PASS = 2'd2;
    localparam [8:0] LAST_PACKET = 9'd288;
    localparam [19:0] SHORT_SLOT = 20'd48000;  // 2 ms at 24 MHz
    localparam [19:0] FRAME_GAP = 20'd624000; // 26 ms after twelve 2 ms slots
    reg [7:0] rom [0:4623];
    initial $readmemh("fpga/sim/replay/replay.mem", rom);
    reg [8:0] packet_index;
    reg [1:0] replay_pass;
    reg [3:0] byte_index, frame_slot;
    reg [7:0] rom_data, tx_data;
    reg [19:0] slot_elapsed;
    reg [2:0] state;
    reg tx_start;
    wire tx_busy;
    wire [19:0] slot_length = frame_slot == 4'd12 && active ? FRAME_GAP : SHORT_SLOT;
    uart_tx_simple #(.CLK_HZ(24000000), .BAUD(115200)) host_tx (
        .clk(clk), .rst(rst), .tx_start(tx_start), .tx_data(tx_data),
        .tx_line(host_serial), .tx_busy(tx_busy), .tx_done()
    );

    always @(posedge clk) rom_data <= rom[{packet_index, byte_index}];

    always @(posedge clk) begin
        if (rst) begin
            started <= 0; active <= 0; packet_index <= 0; replay_pass <= 0; byte_index <= 0;
            frame_slot <= 0; slot_elapsed <= 0; state <= 0; tx_start <= 0; tx_data <= 0;
        end else begin
            tx_start <= 0;
            if (state != 0) slot_elapsed <= slot_elapsed + 1'b1;
            case (state)
                0: if (launch && !started) begin
                    started <= 1;
                    slot_elapsed <= 0;
                    state <= 1;
                end
                1: state <= 2; // allow the synchronous ROM to update
                2: begin
                    tx_data <= rom_data;
                    tx_start <= 1;
                    state <= 3;
                end
                3: if (tx_busy) state <= 4;
                4: if (!tx_busy) begin
                    if (byte_index == ((packet_index == 0) ? 4'd6 :
                                       (frame_slot == 0 || packet_index == LAST_PACKET) ? 4'd5 : 4'd8))
                        state <= 5;
                    else begin
                        byte_index <= byte_index + 1'b1;
                        state <= 1;
                    end
                end
                5: if (slot_elapsed == slot_length - 1'b1) begin
                    if (packet_index == LAST_PACKET) state <= 0;
                    else begin
                        if (packet_index == 0) active <= 1;
                        if (active && frame_slot != 12) frame_slot <= frame_slot + 1'b1;
                        else frame_slot <= 0;
                        // Wrap at the final slot of the saved chunk. Keep the
                        // frame interval, watchdog and D3 state across the wrap.
                        if (packet_index == LAST_HEARTBEAT_GROUP && replay_pass != LAST_PASS) begin
                            packet_index <= 9'd1;
                            replay_pass <= replay_pass + 1'b1;
                        end else if (packet_index == LAST_HEARTBEAT_GROUP) begin
                            // End the replay and send the F5 watchdog cleanup.
                            // Skip the stored F8 disable so D3 still qualifies clear.
                            active <= 0;
                            packet_index <= LAST_PACKET;
                        end else begin
                            packet_index <= packet_index + 1'b1;
                        end
                        byte_index <= 0;
                        slot_elapsed <= 0;
                        state <= 1;
                    end
                end
                default: state <= 0;
            endcase
        end
    end
endmodule

module replay_servo #(
    parameter [95:0] PRESENT_COUNTS = 0
) (
    input wire clk, rst, request_serial,
    output wire reply_serial
);
    wire [7:0] rx_data, id, instruction, count;
    wire [23:0] params;
    wire rx_valid, packet_valid;
    wire [7:0] tx_data;
    wire tx_start, tx_busy, writer_busy, param_ready;
    reg writer_start, high_byte, pending, is_read;
    reg [7:0] reply_id;
    reg [15:0] position_word;
    reg [9:0] wait_cycles;
    wire read_position = instruction == 8'h02 && count == 2 && params[15:0] == 16'h0238;
    wire write_goal = instruction == 8'h03 && count == 3 && params[7:0] == 8'h2a;

    uart_rx_simple #(.CLK_HZ(24000000), .BAUD(1000000)) receiver (
        .clk(clk), .rst(rst), .rx_line(request_serial), .rx_data(rx_data),
        .rx_valid(rx_valid), .rx_ferr(), .rx_busy()
    );
    scs_packet_rx #(.MAX_PARAMS(3)) parser (
        .clk(clk), .rst(rst), .in_valid(rx_valid), .in_byte(rx_data),
        .packet_valid(packet_valid), .pkt_id(id), .pkt_code(instruction),
        .pkt_param_count(count), .pkt_params_flat(params), .pkt_error(), .error_code()
    );
    scs_packet_writer #(.CLK_HZ(24000000), .MAX_PARAMS(3)) writer (
        .clk(clk), .rst(rst), .start(writer_start), .id(reply_id),
        .instruction(8'd0), .param_count(is_read ? 5'd2 : 5'd0),
        .busy(writer_busy), .param_data(high_byte ? position_word[15:8] : position_word[7:0]),
        .param_valid(1'b1), .param_ready(param_ready), .param_req(),
        .tx_data(tx_data), .tx_start(tx_start), .tx_busy(tx_busy), .done()
    );
    uart_tx_simple #(.CLK_HZ(24000000), .BAUD(1000000)) transmitter (
        .clk(clk), .rst(rst), .tx_start(tx_start), .tx_data(tx_data),
        .tx_line(reply_serial), .tx_busy(tx_busy), .tx_done()
    );

    always @(posedge clk) begin
        if (rst) begin
            writer_start <= 0; high_byte <= 0; pending <= 0;
            is_read <= 0; reply_id <= 0; position_word <= 0; wait_cycles <= 0;
        end else begin
            writer_start <= 0;
            if (packet_valid && !pending && !writer_busy && id >= 1 && id <= 6 &&
                (read_position || write_goal)) begin
                pending <= 1;
                is_read <= read_position;
                reply_id <= id;
                position_word <= PRESENT_COUNTS[(id - 1)*16 +: 16];
                wait_cycles <= 10'd792; // nominal 33 us from receive/parse
                high_byte <= 0;
            end else if (pending) begin
                if (wait_cycles != 0) wait_cycles <= wait_cycles - 1'b1;
                else begin
                    writer_start <= 1;
                    pending <= 0;
                end
            end
            if (param_ready) high_byte <= 1;
        end
    end
endmodule
