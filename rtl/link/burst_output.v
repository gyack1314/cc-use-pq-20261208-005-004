module burst_output (
    input wire clk,
    input wire reset,
    output wire launch_ready,
    input wire launch,
    input wire launch_lane,
    input wire launch_late,
    input wire [111:0] launch_meta,
    input wire [15:0] launch_raw,
    input wire [15:0] launch_comp,
    input wire launch_context_gen,
    // D3 keeps the historical layout for hosts with compensation disabled.
    // D4 appends admission compensation and the raw device time residue.
    input wire comp_mode,
    input wire [127:0] launch_payload,
    output wire idle,

    output wire [7:0] out_byte,
    output wire out_valid,
    output wire out_first,
    output wire out_last,
    input wire out_ready,

    output wire complete,
    output wire complete_lane,
    output wire complete_late,
    output wire complete_context,
    output wire complete_context_gen
);
    localparam [4:0] MAGIC = 0;
    localparam [4:0] SOURCE = 1;
    localparam [4:0] STATUS = 2;
    localparam [4:0] EPOCH = 3;
    localparam [4:0] SEQ_LO = 4;
    localparam [4:0] SEQ_HI = 5;
    localparam [4:0] TIME_LO = 6;
    localparam [4:0] TIME_HI = 7;
    localparam [4:0] ERA_0 = 8;
    localparam [4:0] ERA_1 = 9;
    localparam [4:0] ERA_2 = 10;
    localparam [4:0] ERA_3 = 11;
    localparam [4:0] LENGTH = 12;
    localparam [4:0] MISSED = 13;
    localparam [4:0] BODY = 14;
    localparam [4:0] TRAILER = 15;
    localparam [4:0] COMP_LO = 16;
    localparam [4:0] COMP_HI = 17;
    localparam [4:0] RAW_LO = 18;
    localparam [4:0] RAW_HI = 19;
    localparam [4:0] TRAILER_EXT = 20;

    reg busy;
    reg lane;
    reg late;
    reg ext_mode;
    reg context_gen;
    reg [15:0] raw_residue;
    reg [15:0] comp_resolved;
    reg [111:0] meta;
    reg [127:0] payload;
    reg [4:0] state;
    reg [3:0] index;
    reg [7:0] remainder;
    reg [7:0] selected_byte;

    wire transfer = out_valid && out_ready;
    // D4 keeps the historical D3 CRC as an internal checkpoint; only the
    // extension trailer marks the end of the extended frame.
    wire trailer_state = ext_mode ? (state == TRAILER_EXT) : (state == TRAILER);
    assign idle = !busy;
    assign out_valid = busy && !reset;
    assign out_first = out_valid && state == MAGIC;
    assign out_last = out_valid && trailer_state;
    assign out_byte = out_valid ? selected_byte : 8'd0;
    assign complete = transfer && out_last;
    assign complete_lane = lane;
    assign complete_late = late;
    assign complete_context = complete;
    assign complete_context_gen = context_gen;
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
            MAGIC: selected_byte = ext_mode ? 8'hd4 : 8'hd3;
            SOURCE: selected_byte = {1'b0, meta[42:39], meta[38:37], lane};
            STATUS: selected_byte = {6'd0, (meta[58:51] != 0), late};
            EPOCH: selected_byte = meta[50:43];
            SEQ_LO: selected_byte = meta[7:0];
            SEQ_HI: selected_byte = meta[15:8];
            // Output bytes 6..11 carry the 48-bit common time; the raw device
            // residue is appended only in the D4 extension via raw_residue.
            TIME_LO: selected_byte = meta[23:16];
            TIME_HI: selected_byte = meta[31:24];
            ERA_0: selected_byte = meta[87:80];
            ERA_1: selected_byte = meta[95:88];
            ERA_2: selected_byte = meta[103:96];
            ERA_3: selected_byte = meta[111:104];
            LENGTH: selected_byte = {3'd0, meta[36:32]};
            MISSED: selected_byte = meta[58:51];
            BODY: selected_byte = payload[index*8 +: 8];
            TRAILER, TRAILER_EXT: selected_byte = remainder;
            COMP_LO: selected_byte = comp_resolved[7:0];
            COMP_HI: selected_byte = comp_resolved[15:8];
            RAW_LO: selected_byte = raw_residue[7:0];
            RAW_HI: selected_byte = raw_residue[15:8];
            default: selected_byte = 0;
        endcase
    end

    always @(posedge clk) begin
        if (reset) begin
            busy <= 0;
            lane <= 0;
            late <= 0;
            ext_mode <= 0;
            context_gen <= 0;
            raw_residue <= 0;
            comp_resolved <= 0;
            meta <= 0;
            payload <= 0;
            state <= MAGIC;
            index <= 0;
            remainder <= 0;
        end else if (launch && launch_ready) begin
            busy <= 1;
            lane <= launch_lane;
            late <= launch_late;
            ext_mode <= comp_mode;
            context_gen <= launch_context_gen;
            raw_residue <= launch_raw;
            comp_resolved <= launch_comp;
            meta <= launch_meta;
            payload <= launch_payload;
            state <= MAGIC;
            index <= 0;
            remainder <= 0;
        end else if (transfer) begin
            if (!trailer_state)
                remainder <= crc_byte(remainder, selected_byte);
            case (state)
                BODY: begin
                    index <= index + 1'b1;
                    if ({1'b0, index} + 5'd1 == meta[36:32])
                        state <= TRAILER;
                end
                TRAILER: begin
                    // The D3 trailer ends the frame; D4 continues with the
                    // compensation and raw-residue words before its own CRC,
                    // which covers only the extension words.
                    if (ext_mode) begin
                        state <= COMP_LO;
                        remainder <= 0;
                    end else begin
                        busy <= 0;
                        state <= MAGIC;
                    end
                end
                TRAILER_EXT: begin
                    busy <= 0;
                    state <= MAGIC;
                end
                default: state <= state + 1'b1;
            endcase
        end
    end
endmodule
