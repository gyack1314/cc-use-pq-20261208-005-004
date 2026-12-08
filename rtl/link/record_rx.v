module record_rx #(
    parameter integer IDLE_LIMIT = 32
) (
    input wire clk,
    input wire reset,
    input wire open_enable,
    input wire [7:0] in_byte,
    input wire in_valid,
    input wire in_first,
    input wire in_last,
    output wire in_ready,
    output wire idle,

    output reg frame_valid,
    input wire frame_ready,
    output reg [15:0] frame_seq,
    output reg [15:0] frame_time,
    output reg [4:0] frame_length,
    output reg [1:0] frame_kind,
    output reg [3:0] frame_quality,
    output reg [127:0] frame_payload,

    output reg fault_valid,
    output reg [3:0] fault_code,
    output reg [15:0] fault_seq,
    output reg [7:0] fault_detail
);
    localparam [3:0] WAIT_START = 0;
    localparam [3:0] SEQ_LO = 1;
    localparam [3:0] SEQ_HI = 2;
    localparam [3:0] TIME_LO = 3;
    localparam [3:0] TIME_HI = 4;
    localparam [3:0] SHAPE = 5;
    localparam [3:0] QUALITY = 6;
    localparam [3:0] BODY = 7;
    localparam [3:0] TRAILER = 8;

    localparam [3:0] FRAMING = 1;
    localparam [3:0] HEADER = 2;
    localparam [3:0] CHECKSUM = 3;
    localparam [3:0] TIMEOUT = 4;

    reg [3:0] state;
    reg [7:0] checksum;
    reg [3:0] body_index;
    reg [15:0] idle_cycles;
    reg skipping;
    reg have_seq;

    wire active = (state != WAIT_START);
    wire transfer = in_valid && in_ready;
    assign idle = !active && !frame_valid;
    // A started frame can finish under a drain. A new SOP cannot get past it.
    assign in_ready = !reset && !frame_valid && (open_enable || (active && !in_first));
    wire restart_during_drain = active && !open_enable && in_valid && in_first;

    function [7:0] crc_byte;
        input [7:0] previous;
        input [7:0] value;
        reg [7:0] remainder;
        integer bit_index;
        begin
            remainder = previous ^ value;
            for (bit_index = 0; bit_index < 8; bit_index = bit_index + 1)
                if (remainder[7])
                    remainder = (remainder << 1) ^ 8'h07;
                else
                    remainder = remainder << 1;
            crc_byte = remainder;
        end
    endfunction

    task report_fault;
        input [3:0] code;
        input [15:0] sequence_value;
        input [7:0] detail;
        begin
            fault_valid <= 1'b1;
            fault_code <= code;
            fault_seq <= sequence_value;
            fault_detail <= detail;
        end
    endtask

    task abandon_frame;
        input resume_at_gap;
        begin
            state <= WAIT_START;
            skipping <= resume_at_gap;
            have_seq <= 1'b0;
        end
    endtask

    always @(posedge clk) begin
        if (reset) begin
            state <= WAIT_START;
            checksum <= 0;
            body_index <= 0;
            idle_cycles <= 0;
            skipping <= 0;
            have_seq <= 0;
            frame_valid <= 0;
            frame_seq <= 0;
            frame_time <= 0;
            frame_length <= 0;
            frame_kind <= 0;
            frame_quality <= 0;
            frame_payload <= 0;
            fault_valid <= 0;
            fault_code <= 0;
            fault_seq <= 0;
            fault_detail <= 0;
        end else begin
            fault_valid <= 0;
            if (frame_valid && frame_ready)
                frame_valid <= 0;

            if (transfer || !active)
                idle_cycles <= 0;
            else if (!restart_during_drain)
                idle_cycles <= idle_cycles + 1'b1;

            if (restart_during_drain) begin
                report_fault(FRAMING, have_seq ? frame_seq : 16'hffff, 8'h01);
                abandon_frame(1'b0);
            end else if (!transfer) begin
                if (active && idle_cycles == IDLE_LIMIT - 1) begin
                    report_fault(TIMEOUT, have_seq ? frame_seq : 16'hffff, {4'd0, state});
                    abandon_frame(1'b1);
                end
            end else if (in_first) begin
                // Preserve one reason per consumed beat if a fresh SOP also cuts a frame.
                if (active)
                    report_fault(FRAMING, have_seq ? frame_seq : 16'hffff, 8'h01);
                else if (in_last || in_byte != 8'ha6)
                    report_fault(HEADER, 16'hffff, in_byte);
                if (!in_last && in_byte == 8'ha6) begin
                    state <= SEQ_LO;
                    checksum <= crc_byte(8'd0, in_byte);
                    frame_payload <= 0;
                    body_index <= 0;
                    have_seq <= 0;
                    skipping <= 0;
                end else
                    abandon_frame(!in_last);
            end else if (!active) begin
                if (!skipping)
                    report_fault(FRAMING, 16'hffff, 8'h02);
                skipping <= !in_last;
            end else if (state != TRAILER && in_last) begin
                report_fault(FRAMING, have_seq ? frame_seq : 16'hffff, {4'd0, state});
                abandon_frame(1'b0);
            end else begin
                if (state != TRAILER)
                    checksum <= crc_byte(checksum, in_byte);
                case (state)
                    SEQ_LO: begin
                        frame_seq[7:0] <= in_byte;
                        state <= SEQ_HI;
                    end
                    SEQ_HI: begin
                        frame_seq[15:8] <= in_byte;
                        have_seq <= 1'b1;
                        state <= TIME_LO;
                    end
                    TIME_LO: begin
                        frame_time[7:0] <= in_byte;
                        state <= TIME_HI;
                    end
                    TIME_HI: begin
                        frame_time[15:8] <= in_byte;
                        state <= SHAPE;
                    end
                    SHAPE: begin
                        if (in_byte[5] || in_byte[4:0] == 0 || in_byte[4:0] > 16) begin
                            report_fault(HEADER, frame_seq, in_byte);
                            abandon_frame(1'b1);
                        end else begin
                            frame_kind <= in_byte[7:6];
                            frame_length <= in_byte[4:0];
                            state <= QUALITY;
                        end
                    end
                    QUALITY: begin
                        if (in_byte[7:4] != 0) begin
                            report_fault(HEADER, frame_seq, in_byte);
                            abandon_frame(1'b1);
                        end else begin
                            frame_quality <= in_byte[3:0];
                            state <= BODY;
                        end
                    end
                    BODY: begin
                        frame_payload[body_index*8 +: 8] <= in_byte;
                        body_index <= body_index + 1'b1;
                        if ({1'b0, body_index} + 5'd1 == frame_length)
                            state <= TRAILER;
                    end
                    TRAILER: begin
                        if (!in_last)
                            report_fault(FRAMING, frame_seq, 8'h03);
                        else if (in_byte != checksum)
                            report_fault(CHECKSUM, frame_seq, checksum ^ in_byte);
                        else
                            frame_valid <= 1'b1;
                        abandon_frame(!in_last);
                    end
                    default: abandon_frame(1'b1);
                endcase
            end
        end
    end
endmodule
