module source_policy (
    input wire clk,
    input wire reset,
    input wire new_session,
    input wire [47:0] now_time,
    input wire [7:0] epoch,
    input wire [15:0] max_age,
    input wire [15:0] max_future,
    input wire [15:0] max_step,
    input wire [3:0] allowed_kinds,

    input wire frame_valid,
    output wire frame_ready,
    input wire [15:0] frame_seq,
    input wire [15:0] frame_time,
    input wire [4:0] frame_length,
    input wire [1:0] frame_kind,
    input wire [3:0] frame_quality,
    input wire [127:0] frame_payload,

    output wire record_valid,
    input wire record_ready,
    output wire [111:0] record_meta,
    output wire [127:0] record_payload,
    output wire idle,

    output reg event_valid,
    output reg [3:0] event_code,
    output reg [15:0] event_seq,
    output reg [7:0] event_detail
);
    localparam [3:0] WRONG_KIND = 5;
    localparam [3:0] OUTSIDE_TIME = 6;
    localparam [3:0] DUPLICATE = 7;
    localparam [3:0] BACKWARD = 8;
    localparam [3:0] STEP_LIMIT = 9;
    localparam [3:0] GAP = 10;

    reg have_seq;
    reg [15:0] previous_seq;
    reg pending;
    reg [111:0] saved_meta;
    reg [127:0] saved_payload;
    reg [3:0] decision;
    reg [7:0] detail;

    wire [15:0] step = frame_seq - previous_seq;
    wire [15:0] missing = step - 16'd1;
    wire [7:0] missing_cap = (missing > 255) ? 8'hff : missing[7:0];

    wire [47:0] extended_stamp;
    wire time_ok;
    wire [7:0] time_detail;
    sample_time timing (
        .now_time(now_time),
        .wire_stamp(frame_time),
        .max_age(max_age),
        .max_future(max_future),
        .stamp(extended_stamp),
        .valid(time_ok),
        .reject_detail(time_detail)
    );

    wire retire = pending && record_ready;
    // Turn over a staging slot on the same edge its old record is enqueued.
    assign frame_ready = !reset && !new_session && (!pending || retire);
    assign record_valid = pending;
    assign record_meta = saved_meta;
    assign record_payload = saved_payload;
    assign idle = !pending;

    always @* begin
        decision = 0;
        detail = 0;
        if (!allowed_kinds[frame_kind]) begin
            decision = WRONG_KIND;
            detail = {6'd0, frame_kind};
        end else if (!time_ok) begin
            decision = OUTSIDE_TIME;
            detail = time_detail;
        end else if (have_seq && step == 0) begin
            decision = DUPLICATE;
        end else if (have_seq && step[15]) begin
            decision = BACKWARD;
            detail = (step == 16'h8000) ? 8'h01 : 8'h00;
        end else if (have_seq && step > max_step) begin
            decision = STEP_LIMIT;
            detail = missing_cap;
        end
    end

    task flag_event;
        input [3:0] code;
        input [15:0] sequence_value;
        input [7:0] event_value;
        begin
            event_valid <= 1'b1;
            event_seq <= sequence_value;
            event_code <= code;
            event_detail <= event_value;
        end
    endtask

    always @(posedge clk) begin
        if (reset) begin
            have_seq <= 0;
            previous_seq <= 0;
            pending <= 0;
            saved_meta <= 0;
            saved_payload <= 0;
            event_valid <= 0;
            event_code <= 0;
            event_seq <= 0;
            event_detail <= 0;
        end else begin
            event_valid <= 0;
            if (new_session) begin
                // The controller only grants this transition with all stages empty.
                have_seq <= 0;
                previous_seq <= 0;
            end
            if (retire)
                pending <= 0;
            if (frame_valid && frame_ready) begin
                if (decision != 0)
                    flag_event(decision, frame_seq, detail);
                else begin
                    pending <= 1'b1;
                    saved_payload <= frame_payload;
                    saved_meta <= {extended_stamp, 5'd0, (have_seq ? missing_cap : 8'd0), epoch,
                                   frame_quality, frame_kind, frame_length, frame_time, frame_seq};
                    if (have_seq && step > 1)
                        flag_event(GAP, frame_seq, missing_cap);
                    have_seq <= 1'b1;
                    previous_seq <= frame_seq;
                end
            end
        end
    end
endmodule
