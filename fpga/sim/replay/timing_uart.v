// Camera FD status and the fixed E9 diagnostic launch token.
module timing_uart #(
    parameter CLK_HZ = 24_000_000,
    parameter BAUD = 115_200
)(
    input wire clk, resetn, rx,
    input wire [1023:0] payload,
    output reg replay_launch,
    output wire tx
);
    wire [7:0] rx_data;
    wire rx_valid, tx_busy;
    reg tx_start;
    reg [7:0] tx_data;
    reg [2:0] rx_index;
    reg request, launch_opcode;
    reg [1023:0] frozen_payload;
    reg [7:0] tx_index;
    reg [1:0] state;
    reg [7:0] checksum;

    uart_rx_simple #(.CLK_HZ(CLK_HZ), .BAUD(BAUD)) receiver(
        .clk(clk), .rst(!resetn), .rx_line(rx), .rx_data(rx_data),
        .rx_valid(rx_valid), .rx_ferr(), .rx_busy());
    uart_tx_simple #(.CLK_HZ(CLK_HZ), .BAUD(BAUD)) transmitter(
        .clk(clk), .rst(!resetn), .tx_start(tx_start), .tx_data(tx_data),
        .tx_line(tx), .tx_busy(tx_busy), .tx_done());

    // FD is read-only. E9 starts the fixed replay once per FPGA load.
    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            rx_index <= 0;
            request <= 0;
            replay_launch <= 0;
            launch_opcode <= 0;
        end else begin
            request <= 0;
            replay_launch <= 0;
            if (rx_valid) begin
                case (rx_index)
                    0: rx_index <= rx_data == 8'hA5 ? 1 : 0;
                    1: begin
                        rx_index <= (rx_data == 8'hFD || rx_data == 8'hE9) ? 2 : 0;
                        launch_opcode <= rx_data == 8'hE9;
                    end
                    2: rx_index <= rx_data == 0 ? 3 : 0;
                    3: rx_index <= rx_data == 0 ? 4 : 0;
                    4: rx_index <= rx_data == 0 ? 5 : 0;
                    5: begin
                        if (!launch_opcode && rx_data == 8'h02) request <= 1;
                        if (launch_opcode && rx_data == 8'h16) replay_launch <= 1;
                        rx_index <= 0;
                    end
                    default: rx_index <= 0;
                endcase
            end
        end
    end

    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            state <= 0;
            tx_index <= 0;
            tx_start <= 0;
            tx_data <= 0;
            checksum <= 0;
            frozen_payload <= 0;
        end else begin
            tx_start <= 0;
            case (state)
                0: if (request) begin
                    frozen_payload <= payload;
                    checksum <= 8'hFD + 8'd128 + 8'd1;
                    tx_index <= 0;
                    state <= 1;
                end
                1: if (!tx_busy) begin
                    tx_start <= 1;
                    case (tx_index)
                        0: tx_data <= 8'h5A;
                        1: tx_data <= 8'hFD;
                        2, 3: tx_data <= 0;
                        4: tx_data <= 128;
                        5: tx_data <= 1;
                        134: tx_data <= ~checksum;
                        default: begin
                            tx_data <= frozen_payload[7:0];
                            frozen_payload <= {8'd0,frozen_payload[1023:8]};
                            checksum <= checksum + frozen_payload[7:0];
                        end
                    endcase
                    state <= 2;
                end
                2: if (tx_busy) state <= 3;
                3: if (!tx_busy) begin
                    if (tx_index == 134) state <= 0;
                    else begin
                        tx_index <= tx_index + 1'b1;
                        state <= 1;
                    end
                end
            endcase
        end
    end
endmodule
