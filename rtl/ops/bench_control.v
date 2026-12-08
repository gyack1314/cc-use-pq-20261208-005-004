module bench_control #(
    parameter [15:0] DEFAULT_AGE = 128,
    parameter [15:0] DEFAULT_FUTURE = 32,
    parameter [15:0] DEFAULT_STEP = 1024,
    parameter [7:0] DEFAULT_WAIT = 6,
    parameter [7:0] DEFAULT_KINDS = 8'h21,
    parameter [15:0] DEFAULT_SILENCE = 512
) (
    input wire clk,
    input wire reset,
    input wire req_valid,
    output wire req_ready,
    input wire req_write,
    input wire [7:0] req_addr,
    input wire [31:0] req_data,
    output reg rsp_valid,
    input wire rsp_ready,
    output reg rsp_error,
    output reg [31:0] rsp_data,

    input wire quiescent,
    input wire [7:0] blockers,
    input wire [15:0] queues,
    output wire drain,
    output wire new_session,
    output reg [7:0] epoch,
    output reg [15:0] max_age,
    output reg [15:0] max_future,
    output reg [15:0] max_step,
    output reg [7:0] wait_limit,
    output reg [7:0] allowed_kinds,
    output reg [15:0] silence_limit,
    input wire [7:0] health_flags,
    input wire [31:0] health_age,
    input wire [31:0] health_sequence,
    output reg apply_event,
    output reg [15:0] apply_cycles,

    // Per-lane signed 16-bit time compensation. Each lane has one bounded
    // context table; a blocked lane means another update cannot preserve the
    // admission basis of every still-buffered record and must be retried.
    input wire [1:0] comp_can_update,
    output reg [1:0] comp_update,
    output reg [31:0] comp_value,
    output reg comp_enabled,
    input wire [31:0] comp_active,

    input wire audit_detail_valid,
    input wire [31:0] audit_detail,
    input wire [3:0] audit_level,
    input wire [31:0] audit_omitted,
    input wire [31:0] audit_count,
    output wire [2:0] audit_index,
    output wire audit_pop,
    output wire audit_clear,

    output wire metrics_latch,
    output wire metrics_clear,
    output wire [3:0] metrics_index,
    input wire [31:0] metrics_data,
    input wire [47:0] metrics_time,
    input wire [31:0] metrics_samples,
    input wire [47:0] metrics_long_stall
);
    localparam [7:0] IDENTIFICATION = 8'h00;
    localparam [7:0] STATUS_ACTION  = 8'h04;
    localparam [7:0] STAGED_WINDOW  = 8'h08;
    localparam [7:0] STAGED_SOURCE  = 8'h0c;
    localparam [7:0] ACTIVE_WINDOW  = 8'h10;
    localparam [7:0] ACTIVE_SOURCE  = 8'h14;
    localparam [7:0] QUEUE_LEVELS   = 8'h18;
    localparam [7:0] DRAIN_TICKS    = 8'h1c;
    localparam [7:0] AUDIT_STATUS   = 8'h20;
    localparam [7:0] AUDIT_DETAIL   = 8'h24;
    localparam [7:0] AUDIT_OMITTED  = 8'h28;
    localparam [7:0] AUDIT_FIRST    = 8'h30;
    localparam [7:0] AUDIT_LAST     = 8'h4c;
    localparam [7:0] SNAP_TIME_LOW  = 8'h50;
    localparam [7:0] SNAP_TIME_HIGH = 8'h54;
    localparam [7:0] SNAP_SERIAL    = 8'h58;
    localparam [7:0] HEALTH_FLAGS   = 8'h5c;
    localparam [7:0] HEALTH_AGE     = 8'h60;
    localparam [7:0] HEALTH_SEQ     = 8'h64;
    localparam [7:0] STAGED_HEALTH   = 8'h68;
    localparam [7:0] ACTIVE_HEALTH   = 8'h6c;
    localparam [7:0] SNAP_RX_STALL  = 8'h70;
    localparam [7:0] SNAP_TX_STALL  = 8'h74;
    localparam [7:0] COMP_MODE      = 8'h78;
    localparam [7:0] COMP_A         = 8'h7c;
    localparam [7:0] COMP_B         = 8'hf0;
    localparam [7:0] METRICS_FIRST  = 8'h80;
    localparam [7:0] METRICS_LAST   = 8'hbc;

    reg pending;
    reg [15:0] staged_age;
    reg [15:0] staged_future;
    reg [15:0] staged_step;
    reg [7:0] staged_wait;
    reg [7:0] staged_kinds;
    reg [15:0] staged_silence;
    reg [15:0] elapsed;
    reg [31:0] answer;
    reg bad_address;
    reg bad_write;
    reg [1:0] comp_blocked;

    wire take = req_valid && req_ready;
    wire is_write = take && req_write;
    wire is_action = is_write && req_addr == STATUS_ACTION;
    wire request_apply = is_action && req_data == 32'd1 && !bad_write;
    wire request_cancel = is_action && req_data == 32'd2 && !bad_write;
    wire [16:0] comparison_span = {1'b0, staged_age} + {1'b0, staged_future};
    wire config_valid = comparison_span < 17'h08000 &&
                        staged_step != 0 && !staged_step[15] && staged_silence != 0 &&
                        staged_kinds[3:0] != 0 && staged_kinds[7:4] != 0;

    wire is_comp_a = req_addr == COMP_A;
    wire is_comp_b = req_addr == COMP_B;
    wire is_comp = is_comp_a || is_comp_b;
    wire comp_lane = is_comp_b;
    // Sign-extended 32-bit write carrying a signed 16-bit value. -32768 is
    // rejected because its 16-bit pattern cannot be a signed half-circle.
    wire signed_value_ok = req_data == {{16{req_data[15]}}, req_data[15:0]} &&
                           req_data[15:0] != 16'h8000;
    // The retryable rejection is decided only by the live context capacity;
    // comp_blocked is a status latch reporting the most recent rejection and
    // must not itself block a later request once capacity returned.
    wire comp_update_retry = is_write && is_comp && !comp_can_update[comp_lane];

    wire in_audit_range = req_addr >= AUDIT_FIRST && req_addr <= AUDIT_LAST;
    wire in_metrics_range = req_addr >= METRICS_FIRST && req_addr <= METRICS_LAST;
    wire aligned = req_addr[1:0] == 0;
    localparam [6:0] AUDIT_OFFSET = {1'b0, AUDIT_FIRST[7:2]};
    wire [6:0] audit_slot = {1'b0, req_addr[7:2]} - AUDIT_OFFSET;

    assign req_ready = !reset && (!rsp_valid || rsp_ready);
    // Inhibit on the command edge so a simultaneous SOP cannot cross the
    // barrier. A successfully cancelled drain resumes on the following edge.
    assign drain = pending || request_apply;
    assign new_session = !reset && pending && quiescent && !request_cancel;
    assign audit_index = audit_slot[2:0];
    assign metrics_index = req_addr[5:2];
    assign audit_pop = take && !req_write && req_addr == AUDIT_DETAIL && audit_detail_valid;
    assign audit_clear = is_action && req_data == 32'd4;
    assign metrics_latch = is_action && req_data == 32'd8;
    assign metrics_clear = is_action && req_data == 32'd16;

    always @* begin
        answer = 0;
        bad_address = 0;
        case (req_addr)
            IDENTIFICATION: answer = 32'h43415001;
            // blockers[7] is always zero; its space carries the two retry
            // latches and the compensation-enable flag.
            STATUS_ACTION: answer = {7'd0, comp_enabled, comp_blocked, blockers[6:0],
                                     epoch, 4'd0, config_valid, quiescent, pending};
            STAGED_WINDOW: answer = {staged_future, staged_age};
            STAGED_SOURCE: answer = {staged_kinds, staged_wait, staged_step};
            ACTIVE_WINDOW: answer = {max_future, max_age};
            ACTIVE_SOURCE: answer = {allowed_kinds, wait_limit, max_step};
            QUEUE_LEVELS: answer = {16'd0, queues};
            DRAIN_TICKS: answer = {apply_cycles, elapsed};
            AUDIT_STATUS: answer = {27'd0, audit_detail_valid, audit_level};
            AUDIT_DETAIL: begin
                answer = audit_detail;
                bad_address = !audit_detail_valid;
            end
            AUDIT_OMITTED: answer = audit_omitted;
            SNAP_TIME_LOW: answer = metrics_time[31:0];
            SNAP_TIME_HIGH: answer = {16'd0, metrics_time[47:32]};
            SNAP_SERIAL: answer = metrics_samples;
            HEALTH_FLAGS: answer = {24'd0, health_flags};
            HEALTH_AGE: answer = health_age;
            HEALTH_SEQ: answer = health_sequence;
            STAGED_HEALTH: answer = {16'd0, staged_silence};
            ACTIVE_HEALTH: answer = {16'd0, silence_limit};
            SNAP_RX_STALL: answer = metrics_long_stall[31:0];
            SNAP_TX_STALL: answer = {16'd0, metrics_long_stall[47:32]};
            COMP_MODE: answer = {31'd0, comp_enabled};
            // While disabled the feature reads back zero even though the
            // context tables still resolve records already in the pipeline.
            COMP_A: answer = comp_enabled ? {{16{comp_active[15]}}, comp_active[15:0]} : 32'd0;
            COMP_B: answer = comp_enabled ? {{16{comp_active[31]}}, comp_active[31:16]} : 32'd0;
            default: begin
                if (aligned && in_audit_range)
                    answer = audit_count;
                else if (aligned && in_metrics_range)
                    answer = metrics_data;
                else
                    bad_address = 1;
            end
        endcase
    end

    always @* begin
        case (req_addr)
            STAGED_SOURCE, STAGED_WINDOW: bad_write = pending;
            STAGED_HEALTH: bad_write = pending || req_data[31:16] != 0;
            COMP_MODE: begin
                // Enable (32) and disable (64) are always accepted; disabling
                // only switches the output layout and never needs a context.
                if (req_data == 32'd32 || req_data == 32'd64)
                    bad_write = 0;
                else
                    bad_write = 1;
            end
            COMP_A, COMP_B: begin
                if (!comp_enabled || !signed_value_ok)
                    bad_write = 1;
                else
                    bad_write = comp_update_retry;
            end
            STATUS_ACTION: begin
                case (req_data)
                    32'd1: bad_write = pending || !config_valid;
                    32'd2: bad_write = !pending;
                    32'd4, 32'd8, 32'd16: bad_write = 0;
                    default: bad_write = 1;
                endcase
            end
            default: bad_write = 1;
        endcase
    end

    always @(posedge clk) begin
        if (reset) begin
            rsp_valid <= 0;
            rsp_error <= 0;
            rsp_data <= 0;
            pending <= 0;
            staged_age <= DEFAULT_AGE;
            staged_future <= DEFAULT_FUTURE;
            staged_step <= DEFAULT_STEP;
            staged_wait <= DEFAULT_WAIT;
            staged_kinds <= DEFAULT_KINDS;
            staged_silence <= DEFAULT_SILENCE;
            max_age <= DEFAULT_AGE;
            max_future <= DEFAULT_FUTURE;
            max_step <= DEFAULT_STEP;
            wait_limit <= DEFAULT_WAIT;
            allowed_kinds <= DEFAULT_KINDS;
            silence_limit <= DEFAULT_SILENCE;
            epoch <= 0;
            elapsed <= 0;
            apply_cycles <= 0;
            apply_event <= 0;
            comp_enabled <= 0;
            comp_update <= 0;
            comp_value <= 0;
            comp_blocked <= 0;
        end else begin
            if (take) begin
                rsp_valid <= 1;
                rsp_error <= req_write ? bad_write : bad_address;
                rsp_data <= req_write ? 32'd0 : answer;
            end else if (rsp_ready)
                rsp_valid <= 0;

            apply_event <= 0;
            comp_update <= 0;
            // Sticky per-lane evidence of the last retryable compensation
            // rejection; a later accepted update on that lane clears it.
            if (is_write && is_comp && comp_update_retry)
                comp_blocked[comp_lane] <= 1;
            else if (is_write && is_comp && !bad_write)
                comp_blocked[comp_lane] <= 0;

            if (is_write && !bad_write) begin
                case (req_addr)
                    STAGED_SOURCE: {staged_kinds, staged_wait, staged_step} <= req_data;
                    STAGED_WINDOW: {staged_future, staged_age} <= req_data;
                    STAGED_HEALTH: staged_silence <= req_data[15:0];
                    COMP_MODE: comp_enabled <= (req_data == 32'd32);
                    COMP_A, COMP_B: begin
                        // Only a changed value spends a context-table entry.
                        if (req_data[15:0] != comp_active[comp_lane*16 +: 16]) begin
                            comp_update[comp_lane] <= 1;
                            comp_value[comp_lane*16 +: 16] <= req_data[15:0];
                        end
                    end
                    default: begin end
                endcase
            end

            if (request_apply) begin
                elapsed <= 0;
                pending <= 1;
            end else if (request_cancel)
                pending <= 0;
            else if (new_session) begin
                max_age <= staged_age;
                max_future <= staged_future;
                max_step <= staged_step;
                wait_limit <= staged_wait;
                allowed_kinds <= staged_kinds;
                silence_limit <= staged_silence;
                epoch <= epoch + 1'b1;
                pending <= 0;
                apply_event <= 1;
                apply_cycles <= elapsed;
            end else if (pending && elapsed != 16'hffff)
                elapsed <= elapsed + 1'b1;
        end
    end
endmodule
