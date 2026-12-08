module sample_time (
    input wire [47:0] now_time,
    input wire [15:0] wire_stamp,
    input wire [15:0] max_age,
    input wire [15:0] max_future,
    output reg [47:0] stamp,
    output reg valid,
    output reg [7:0] reject_detail
);
    localparam [7:0] TOO_OLD = 0;
    localparam [7:0] TOO_NEW = 1;
    localparam [7:0] AMBIGUOUS = 2;
    localparam [7:0] UNREPRESENTABLE = 3;

    // Only the 16-bit residue is carried on the sensor link. Identify the
    // nearest instance first, then retain its extended time through the DMA.
    wire [15:0] forward_distance = wire_stamp - now_time[15:0];
    wire [15:0] backward_distance = now_time[15:0] - wire_stamp;

    reg [31:0] era;
    wire entering_previous_era = wire_stamp > now_time[15:0];
    wire entering_next_era = wire_stamp < now_time[15:0];

    always @* begin
        era = now_time[47:16];
        valid = 1;
        reject_detail = 0;

        if (forward_distance == 16'h8000) begin
            valid = 0;
            reject_detail = AMBIGUOUS;
        end else if (forward_distance[15]) begin
            if (backward_distance > max_age) begin
                valid = 0;
                reject_detail = TOO_OLD;
            end else if (entering_previous_era) begin
                if (era == 0) begin
                    valid = 0;
                    reject_detail = UNREPRESENTABLE;
                end else
                    era = era - 32'd1;
            end
        end else if (forward_distance > max_future) begin
            valid = 0;
            reject_detail = TOO_NEW;
        end else if (entering_next_era) begin
            if (era == 32'hffffffff) begin
                valid = 0;
                reject_detail = UNREPRESENTABLE;
            end else
                era = era + 32'd1;
        end
        stamp = valid ? {era, wire_stamp} : 48'd0;
    end
endmodule
