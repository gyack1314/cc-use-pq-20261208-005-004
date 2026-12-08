module source_health (
    input wire clk,
    input wire reset,
    input wire new_session,
    input wire has_credit,
    input wire [15:0] silence_limit,
    input wire sample_enqueued,
    input wire [15:0] sample_seq,
    output reg [15:0] listening_edges,
    output reg [1:0] status,
    output reg seen,
    output reg [15:0] last_sequence,
    output reg event_valid,
    output reg [3:0] event_code,
    output reg [15:0] event_seq,
    output reg [7:0] event_detail
);
    localparam [1:0] SEARCHING = 0;
    localparam [1:0] ACTIVE = 1;
    localparam [1:0] SILENT = 2;
    wire [15:0] last_edge = silence_limit - 1;
    localparam [3:0] LOST_CONTACT = 13;
    localparam [3:0] FOUND_CONTACT = 14;


    // Credit measures how much chance the source had to report. Time that
    // the hardware is unable to accept a record does not prove silence.
    wire expires = has_credit && listening_edges == last_edge;
    wire [7:0] capped_age = (listening_edges > 255) ? 8'hff : listening_edges[7:0];

    always @(posedge clk) begin
        if (reset || new_session) begin
            listening_edges <= 0;
            status <= SEARCHING;
            seen <= 0;
            last_sequence <= 0;
            event_valid <= 0;
            event_code <= 0;
            event_seq <= 0;
            event_detail <= 0;
        end else begin
            event_valid <= 0;
            if (sample_enqueued) begin
                if (status == SILENT) begin
                    event_valid <= 1;
                    event_code <= FOUND_CONTACT;
                    event_seq <= sample_seq;
                    event_detail <= capped_age;
                end
                seen <= 1;
                last_sequence <= sample_seq;
                listening_edges <= 0;
                status <= ACTIVE;
            end else if (has_credit) begin
                if (listening_edges != 16'hffff)
                    listening_edges <= listening_edges + 1'b1;
                if (status != SILENT && expires) begin
                    status <= SILENT;
                    event_valid <= 1;
                    event_code <= LOST_CONTACT;
                    event_seq <= seen ? last_sequence : 16'hffff;
                    event_detail <= {7'd0, seen};
                end
            end
        end
    end
endmodule
