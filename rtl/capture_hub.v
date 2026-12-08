module capture_hub #(
    parameter integer INPUT_TIMEOUT = 32,
    parameter [15:0] HEALTH_TIMEOUT = 512
) (
    input wire clk,
    input wire reset,
    input wire [47:0] now_time,

    input wire [15:0] rx_byte,
    input wire [1:0] rx_valid,
    input wire [1:0] rx_first,
    input wire [1:0] rx_last,
    output wire [1:0] rx_ready,

    output wire [7:0] tx_byte,
    output wire tx_valid,
    output wire tx_first,
    output wire tx_last,
    input wire tx_ready,

    input wire csr_valid,
    output wire csr_ready,
    input wire csr_write,
    input wire [7:0] csr_addr,
    input wire [31:0] csr_data,
    output wire result_valid,
    input wire result_ready,
    output wire result_error,
    output wire [31:0] result_data
);
    localparam integer SLOT_DEPTH = 4;
    localparam integer SLOT_ADDR = 2;

    wire drain;
    wire new_session;
    wire [7:0] epoch;
    wire [15:0] max_age;
    wire [15:0] max_future;
    wire [15:0] max_step;
    wire [7:0] wait_limit;
    wire [7:0] allowed_kinds;
    wire apply_event;
    wire [15:0] apply_cycles;

    wire [1:0] rx_idle;
    wire [1:0] policy_idle;
    wire [1:0] put_valid;
    wire [1:0] put_ready;
    wire [1:0] head_valid;
    wire [1:0] head_take;
    wire [225:0] head_meta;
    wire [255:0] head_payload;
    wire [5:0] occupancy;
    wire [5:0] peak;
    wire [1:0] queue_full;
    wire [15:0] silence_limit;
    wire [7:0] health_flags;
    wire [31:0] health_age;
    wire [31:0] health_sequence;
    wire [7:0] item_valid;
    wire [255:0] items;

    wire output_idle;
    wire launch_ready;
    wire launch;
    wire launch_lane;
    wire launch_late;
    wire launch_context_gen;
    wire [15:0] launch_raw;
    wire [15:0] launch_comp;
    wire [111:0] launch_meta;
    wire [127:0] launch_payload;
    wire complete;
    wire complete_lane;
    wire complete_late;
    wire complete_context;
    wire complete_context_gen;
    wire comp_enabled;
    wire [1:0] comp_update;
    wire [31:0] comp_value;
    wire [1:0] comp_can_update;
    wire [31:0] comp_active;
    wire [31:0] head_comp;
    wire [31:0] head_raw;
    wire [1:0] admit_pulse;
    wire [1:0] active_gen;
    wire late_event;
    wire late_lane;
    wire [15:0] late_seq;
    wire [7:0] late_detail;

    wire audit_detail_valid;
    wire [31:0] audit_detail;
    wire [3:0] audit_level;
    wire [31:0] audit_omitted;
    wire [31:0] audit_count;
    wire [2:0] audit_index;
    wire audit_pop;
    wire audit_clear;

    wire metrics_latch;
    wire metrics_clear;
    wire [3:0] metrics_index;
    wire [31:0] metrics_data;
    wire [47:0] metrics_time;
    wire [31:0] metrics_samples;
    wire [47:0] metrics_long_stall;

    wire [7:0] blockers = {1'b0, !output_idle, head_valid, ~policy_idle, ~rx_idle};
    wire [15:0] queues = {1'b0, peak[5:3], 1'b0, peak[2:0],
                          1'b0, occupancy[5:3], 1'b0, occupancy[2:0]};
    wire quiescent = blockers == 0;

    genvar lane;
    generate
        for (lane = 0; lane < 2; lane = lane + 1) begin : inputs
            localparam [0:0] LANE_ID = lane;
            localparam [2:0] RX_ORIGIN = lane * 2;
            localparam [2:0] POLICY_ORIGIN = lane * 2 + 1;

            wire frame_valid;
            wire frame_ready;
            wire [15:0] frame_seq;
            wire [15:0] frame_time;
            wire [4:0] frame_length;
            wire [1:0] frame_kind;
            wire [3:0] frame_quality;
            wire [127:0] frame_payload;
            wire rx_fault;
            wire [3:0] fault_code;
            wire [15:0] fault_seq;
            wire [7:0] fault_detail;
            wire policy_event;
            wire [3:0] policy_code;
            wire [15:0] policy_seq;
            wire [7:0] policy_detail;
            wire [112:0] put_meta;
            wire [15:0] put_raw;
            wire [127:0] put_payload;
            wire [15:0] lane_active_comp;
            wire lane_active_gen;
            // While the feature is disabled new admissions use zero
            // compensation, matching the D3 layout that carries no offset.
            wire [15:0] lane_effective_comp = comp_enabled ? lane_active_comp : 16'd0;

            record_rx #(.IDLE_LIMIT(INPUT_TIMEOUT)) receiver (
                .clk(clk),
                .reset(reset),
                .open_enable(!drain),
                .in_byte(rx_byte[lane*8 +: 8]),
                .in_valid(rx_valid[lane]),
                .in_first(rx_first[lane]),
                .in_last(rx_last[lane]),
                .in_ready(rx_ready[lane]),
                .idle(rx_idle[lane]),
                .frame_valid(frame_valid),
                .frame_ready(frame_ready),
                .frame_seq(frame_seq),
                .frame_time(frame_time),
                .frame_length(frame_length),
                .frame_kind(frame_kind),
                .frame_quality(frame_quality),
                .frame_payload(frame_payload),
                .fault_valid(rx_fault),
                .fault_code(fault_code),
                .fault_seq(fault_seq),
                .fault_detail(fault_detail)
            );

            source_policy admission (
                .clk(clk),
                .reset(reset),
                .new_session(new_session),
                .now_time(now_time),
                .epoch(epoch),
                .max_age(max_age),
                .max_future(max_future),
                .max_step(max_step),
                .allowed_kinds(allowed_kinds[lane*4 +: 4]),
                .lane_comp(lane_effective_comp),
                .lane_comp_gen(lane_active_gen),
                .frame_valid(frame_valid),
                .frame_ready(frame_ready),
                .frame_seq(frame_seq),
                .frame_time(frame_time),
                .frame_length(frame_length),
                .frame_kind(frame_kind),
                .frame_quality(frame_quality),
                .frame_payload(frame_payload),
                .record_valid(put_valid[lane]),
                .record_ready(put_ready[lane]),
                .record_meta(put_meta),
                .record_raw(put_raw),
                .record_payload(put_payload),
                .idle(policy_idle[lane]),
                .admit_pulse(admit_pulse[lane]),
                .event_valid(policy_event),
                .event_code(policy_code),
                .event_seq(policy_seq),
                .event_detail(policy_detail)
            );

            comp_bank compensation (
                .clk(clk),
                .reset(reset),
                .update_valid(comp_update[lane]),
                .update_comp(comp_value[lane*16 +: 16]),
                .admit(admit_pulse[lane]),
                .release_pulse(complete_context && complete_lane == lane),
                .release_gen(complete_context_gen),
                .active_comp(lane_active_comp),
                .active_gen(lane_active_gen),
                .can_update(comp_can_update[lane]),
                .lookup_gen(head_meta[lane*113 + 112]),
                .lookup_comp(head_comp[lane*16 +: 16])
            );

            sample_ring #(.DEPTH(SLOT_DEPTH), .ADDR_WIDTH(SLOT_ADDR)) storage (
                .clk(clk),
                .reset(reset),
                .put_valid(put_valid[lane]),
                .put_ready(put_ready[lane]),
                .put_meta(put_meta),
                .put_raw(put_raw),
                .put_payload(put_payload),
                .head_valid(head_valid[lane]),
                .head_take(head_take[lane]),
                .head_meta(head_meta[lane*113 +: 113]),
                .head_raw(head_raw[lane*16 +: 16]),
                .head_payload(head_payload[lane*128 +: 128]),
                .occupancy(occupancy[lane*3 +: 3]),
                .peak(peak[lane*3 +: 3])
            );

            localparam [2:0] HEALTH_ORIGIN = 6 + lane;
            wire health_event;
            wire [3:0] health_code;
            wire [15:0] health_seq;
            wire [7:0] health_detail;

            source_health contact (
                .clk(clk),
                .reset(reset),
                .new_session(new_session),
                .has_credit(!drain && put_ready[lane]),
                .silence_limit(silence_limit),
                .sample_enqueued(put_valid[lane] && put_ready[lane]),
                .sample_seq(put_meta[15:0]),
                .listening_edges(health_age[lane*16 +: 16]),
                .status(health_flags[lane*4 +: 2]),
                .seen(health_flags[lane*4 + 2]),
                .last_sequence(health_sequence[lane*16 +: 16]),
                .event_valid(health_event),
                .event_code(health_code),
                .event_seq(health_seq),
                .event_detail(health_detail)
            );
            assign health_flags[lane*4 + 3] = !drain && put_ready[lane];
            assign item_valid[HEALTH_ORIGIN] = health_event;
            assign items[HEALTH_ORIGIN*32 +: 32] =
                {health_seq, health_detail, health_code, LANE_ID, HEALTH_ORIGIN};

            assign queue_full[lane] = occupancy[lane*3 +: 3] == SLOT_DEPTH;
            assign comp_active[lane*16 +: 16] = lane_active_comp;
            assign active_gen[lane] = lane_active_gen;
            assign item_valid[RX_ORIGIN] = rx_fault;
            assign item_valid[POLICY_ORIGIN] = policy_event;
            assign items[RX_ORIGIN*32 +: 32] =
                {fault_seq, fault_detail, fault_code, LANE_ID, RX_ORIGIN};
            assign items[POLICY_ORIGIN*32 +: 32] =
                {policy_seq, policy_detail, policy_code, LANE_ID, POLICY_ORIGIN};
        end
    endgenerate

    window_arbiter merge (
        .clk(clk),
        .reset(reset),
        .new_session(new_session),
        .drain(drain),
        .wait_limit(wait_limit),
        .head_valid(head_valid),
        .head_meta(head_meta),
        .head_raw(head_raw),
        .head_payload(head_payload),
        .head_comp(head_comp),
        .head_take(head_take),
        .launch_ready(launch_ready),
        .launch(launch),
        .launch_lane(launch_lane),
        .launch_late(launch_late),
        .launch_context_gen(launch_context_gen),
        .launch_raw(launch_raw),
        .launch_comp(launch_comp),
        .launch_meta(launch_meta),
        .launch_payload(launch_payload),
        .event_valid(late_event),
        .event_lane(late_lane),
        .event_seq(late_seq),
        .event_detail(late_detail)
    );

    burst_output dma (
        .clk(clk),
        .reset(reset),
        .launch_ready(launch_ready),
        .launch(launch),
        .launch_lane(launch_lane),
        .launch_late(launch_late),
        .launch_meta(launch_meta),
        .launch_raw(launch_raw),
        .launch_comp(launch_comp),
        .launch_context_gen(launch_context_gen),
        .comp_mode(comp_enabled),
        .launch_payload(launch_payload),
        .idle(output_idle),
        .out_byte(tx_byte),
        .out_valid(tx_valid),
        .out_first(tx_first),
        .out_last(tx_last),
        .out_ready(tx_ready),
        .complete(complete),
        .complete_lane(complete_lane),
        .complete_late(complete_late),
        .complete_context(complete_context),
        .complete_context_gen(complete_context_gen)
    );

    assign item_valid[4] = late_event;
    assign items[4*32 +: 32] = {late_seq, late_detail, 4'd11, late_lane, 3'd4};
    assign item_valid[5] = apply_event;
    assign items[5*32 +: 32] = {apply_cycles, epoch, 4'd12, 1'b0, 3'd5};

    event_log audit (
        .clk(clk),
        .reset(reset),
        .clear(audit_clear),
        .item_valid(item_valid),
        .items(items),
        .pop(audit_pop),
        .detail_valid(audit_detail_valid),
        .detail(audit_detail),
        .level(audit_level),
        .omitted(audit_omitted),
        .count_index(audit_index),
        .count(audit_count)
    );

    run_metrics metrics (
        .clk(clk),
        .reset(reset),
        .take_snapshot(metrics_latch),
        .clear_live(metrics_clear),
        .now_time(now_time),
        .input_transfer(rx_valid & rx_ready),
        .input_blocked(rx_valid & ~rx_ready),
        .queue_enqueued(put_valid & put_ready),
        .queue_full(queue_full),
        .launch(launch),
        .launch_lane(launch_lane),
        .out_transfer(tx_valid && tx_ready),
        .out_blocked(tx_valid && !tx_ready),
        .complete(complete),
        .complete_lane(complete_lane),
        .complete_late(complete_late),
        .drain(drain),
        .read_index(metrics_index),
        .read_value(metrics_data),
        .snapshot_time(metrics_time),
        .snapshot_serial(metrics_samples),
        .snapshot_long_stall(metrics_long_stall)
    );

    bench_control #(.DEFAULT_SILENCE(HEALTH_TIMEOUT)) control (
        .clk(clk),
        .reset(reset),
        .req_valid(csr_valid),
        .req_ready(csr_ready),
        .req_write(csr_write),
        .req_addr(csr_addr),
        .req_data(csr_data),
        .rsp_valid(result_valid),
        .rsp_ready(result_ready),
        .rsp_error(result_error),
        .rsp_data(result_data),
        .quiescent(quiescent),
        .blockers(blockers),
        .queues(queues),
        .drain(drain),
        .new_session(new_session),
        .epoch(epoch),
        .max_age(max_age),
        .max_future(max_future),
        .max_step(max_step),
        .wait_limit(wait_limit),
        .allowed_kinds(allowed_kinds),
        .silence_limit(silence_limit),
        .health_flags(health_flags),
        .health_age(health_age),
        .health_sequence(health_sequence),
        .apply_event(apply_event),
        .apply_cycles(apply_cycles),
        .comp_can_update(comp_can_update),
        .comp_update(comp_update),
        .comp_value(comp_value),
        .comp_enabled(comp_enabled),
        .comp_active(comp_active),
        .audit_detail_valid(audit_detail_valid),
        .audit_detail(audit_detail),
        .audit_level(audit_level),
        .audit_omitted(audit_omitted),
        .audit_count(audit_count),
        .audit_index(audit_index),
        .audit_pop(audit_pop),
        .audit_clear(audit_clear),
        .metrics_latch(metrics_latch),
        .metrics_clear(metrics_clear),
        .metrics_index(metrics_index),
        .metrics_data(metrics_data),
        .metrics_time(metrics_time),
        .metrics_samples(metrics_samples),
        .metrics_long_stall(metrics_long_stall)
    );
endmodule
