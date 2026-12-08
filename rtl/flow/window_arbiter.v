module window_arbiter (
    input wire clk,
    input wire reset,
    input wire new_session,
    input wire drain,
    input wire [7:0] wait_limit,

    input wire [1:0] head_valid,
    input wire [223:0] head_meta,
    input wire [255:0] head_payload,
    output wire [1:0] head_take,

    input wire launch_ready,
    output wire launch,
    output wire launch_lane,
    output wire launch_late,
    output wire [111:0] launch_meta,
    output wire [127:0] launch_payload,

    output reg event_valid,
    output reg event_lane,
    output reg [15:0] event_seq,
    output reg [7:0] event_detail
);
    reg owe_lane;
    reg alone_armed;
    reg alone_lane;
    reg [7:0] alone_waited;
    reg have_watermark;
    reg [47:0] watermark;

    wire [47:0] time_0 = head_meta[111:64];
    wire [47:0] time_1 = head_meta[223:176];
    wire both = &head_valid;
    wire one = ^head_valid;
    wire only_lane = head_valid[1];
    wire equal_time = (time_0 == time_1);
    wire waited = alone_armed && alone_lane == only_lane && alone_waited >= wait_limit;

    // A grant is a pulse made only when it can be taken. While stalled there
    // is no exposed selection for a newly arriving head to invalidate.
    assign launch = !reset && !new_session && launch_ready &&
                    (both || (one && (drain || wait_limit == 0 || waited)));
    assign launch_lane = both ? (equal_time ? owe_lane : (time_1 < time_0)) : only_lane;
    assign head_take[0] = launch && !launch_lane;
    assign head_take[1] = launch && launch_lane;
    assign launch_meta = launch_lane ? head_meta[223:112] : head_meta[111:0];
    assign launch_payload = launch_lane ? head_payload[255:128] : head_payload[127:0];

    wire [47:0] selected_time = launch_meta[111:64];
    assign launch_late = have_watermark && selected_time < watermark;

    always @(posedge clk) begin
        if (reset) begin
            owe_lane <= 0;
            alone_armed <= 0;
            alone_lane <= 0;
            alone_waited <= 0;
            have_watermark <= 0;
            watermark <= 0;
            event_valid <= 0;
            event_lane <= 0;
            event_seq <= 0;
            event_detail <= 0;
        end else begin
            event_valid <= 0;

            if (new_session || !one || launch) begin
                alone_armed <= 0;
                alone_waited <= 0;
            end else if (launch_ready) begin
                if (!alone_armed || alone_lane != only_lane) begin
                    alone_armed <= 1;
                    alone_lane <= only_lane;
                    alone_waited <= 1;
                end else if (alone_waited != 8'hff)
                    alone_waited <= alone_waited + 1'b1;
            end

            if (new_session) begin
                have_watermark <= 0;
                owe_lane <= 0;
            end else if (launch) begin
                if (both && equal_time)
                    owe_lane <= !launch_lane;
                if (launch_late) begin
                    event_valid <= 1;
                    event_lane <= launch_lane;
                    event_seq <= launch_meta[15:0];
                    event_detail <= 8'd0;
                end else begin
                    watermark <= selected_time;
                    have_watermark <= 1;
                end
            end
        end
    end
endmodule
