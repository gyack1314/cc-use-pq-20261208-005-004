module burst_output (
    input wire clk,
    input wire reset,
    output wire launch_ready,
    input wire launch,
    input wire launch_lane,
    input wire launch_late,
    input wire [111:0] launch_meta,
    input wire [127:0] launch_payload,
    output wire idle,

    output wire [7:0] out_byte,
    output wire out_valid,
    output wire out_first,
    output wire out_last,
    input wire out_ready,

    output wire complete,
    output wire complete_lane,
    output wire complete_late
);
    localparam [3:0] MAGIC = 0;
    localparam [3:0] SOURCE = 1;
    localparam [3:0] STATUS = 2;
    localparam [3:0] EPOCH = 3;
    localparam [3:0] SEQ_LO = 4;
    localparam [3:0] SEQ_HI = 5;
    localparam [3:0] TIME_LO = 6;
    localparam [3:0] TIME_HI = 7;
    localparam [3:0] ERA_0 = 8;
    localparam [3:0] ERA_1 = 9;
    localparam [3:0] ERA_2 = 10;
    localparam [3:0] ERA_3 = 11;
    localparam [3:0] LENGTH = 12;
    localparam [3:0] MISSED = 13;
    localparam [3:0] BODY = 14;
    localparam [3:0] TRAILER = 15;

    reg busy;
    reg lane;
    reg late;
    reg [111:0] meta;
    reg [127:0] payload;
    reg [3:0] state;
    reg [3:0] index;
    reg [7:0] remainder;
    reg [7:0] selected_byte;

    wire transfer = out_valid && out_ready;
    assign idle = !busy;
    assign out_valid = busy && !reset;
    assign out_first = out_valid && state == MAGIC;
    assign out_last = out_valid && state == TRAILER;
    assign out_byte = out_valid ? selected_byte : 8'd0;
    assign complete = transfer && out_last;
    assign complete_lane = lane;
    assign complete_late = late;
    // The next complete record may replace this one on the trailer edge.
    assign launch_ready = !reset && (!busy || complete);

    function [7:0] crc_byte;
        input [7:0] previous;
        input [7:0] value;
        reg [7:0] crc;
        integer bit_index;
        begin
            crc = previous ^ value;
            for (bit_index = 0; bit_index < 8; bit_index = bit_index + 1)
                if (crc[7])
                    crc = (crc << 1) ^ 8'h07;
                else
                    crc = crc << 1;
            crc_byte = crc;
        end
    endfunction

    always @* begin
        case (state)
            MAGIC: selected_byte = 8'hd3;
            SOURCE: selected_byte = {1'b0, meta[42:39], meta[38:37], lane};
            STATUS: selected_byte = {6'd0, (meta[58:51] != 0), late};
            EPOCH: selected_byte = meta[50:43];
            SEQ_LO: selected_byte = meta[7:0];
            SEQ_HI: selected_byte = meta[15:8];
            TIME_LO: selected_byte = meta[23:16];
            TIME_HI: selected_byte = meta[31:24];
            ERA_0: selected_byte = meta[87:80];
            ERA_1: selected_byte = meta[95:88];
            ERA_2: selected_byte = meta[103:96];
            ERA_3: selected_byte = meta[111:104];
            LENGTH: selected_byte = {3'd0, meta[36:32]};
            MISSED: selected_byte = meta[58:51];
            BODY: selected_byte = payload[index*8 +: 8];
            TRAILER: selected_byte = remainder;
            default: selected_byte = 0;
        endcase
    end

    always @(posedge clk) begin
        if (reset) begin
            busy <= 0;
            lane <= 0;
            late <= 0;
            meta <= 0;
            payload <= 0;
            state <= MAGIC;
            index <= 0;
            remainder <= 0;
        end else if (launch && launch_ready) begin
            busy <= 1;
            lane <= launch_lane;
            late <= launch_late;
            meta <= launch_meta;
            payload <= launch_payload;
            state <= MAGIC;
            index <= 0;
            remainder <= 0;
        end else if (transfer) begin
            if (state != TRAILER)
                remainder <= crc_byte(remainder, selected_byte);
            case (state)
                BODY: begin
                    index <= index + 1'b1;
                    if ({1'b0, index} + 5'd1 == meta[36:32])
                        state <= TRAILER;
                end
                TRAILER: begin
                    busy <= 0;
                    state <= MAGIC;
                end
                default: state <= state + 1'b1;
            endcase
        end
    end
endmodule
