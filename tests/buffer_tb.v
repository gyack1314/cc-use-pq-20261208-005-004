`timescale 1ns/1ps
module buffer_tb;
    reg clk = 0;
    always #5 clk = ~clk;
    reg reset = 1;
    reg put = 0;
    wire put_ready;
    reg [111:0] put_meta = 0;
    reg [127:0] put_sample = 0;
    wire head_valid;
    reg take = 0;
    wire [111:0] head_meta;
    wire [127:0] head_sample;
    wire [2:0] count, peak;
    sample_ring #(.DEPTH(3), .ADDR_WIDTH(2)) q (
        .clk(clk), .reset(reset), .put_valid(put), .put_ready(put_ready),
        .put_meta(put_meta), .put_payload(put_sample), .head_valid(head_valid),
        .head_take(take), .head_meta(head_meta), .head_payload(head_sample),
        .occupancy(count), .peak(peak)
    );

    reg session = 0;
    reg drain = 0;
    reg [7:0] limit = 3;
    reg [1:0] available = 0;
    reg [225:0] two_meta = 0;
    reg receiver_ready = 0;
    wire launch, lane, late;
    wire [1:0] taken;
    wire late_notice;
    wire [15:0] late_seq;
    window_arbiter merger (
        .clk(clk), .reset(reset), .new_session(session), .drain(drain),
        .wait_limit(limit), .head_valid(available), .head_meta(two_meta),
        .head_raw(32'd0), .head_payload(256'd0), .head_comp(32'd0),
        .head_take(taken), .launch_ready(receiver_ready),
        .launch(launch), .launch_lane(lane), .launch_late(late),
        .launch_context_gen(), .launch_raw(), .launch_comp(),
        .launch_meta(), .launch_payload(), .event_valid(late_notice),
        .event_lane(), .event_seq(late_seq), .event_detail()
    );

    reg [47:0] now_value = 0;
    reg [15:0] residue = 0;
    wire [47:0] extended;
    wire time_ok;
    wire [7:0] reason;
    sample_time timestamp (
        .now_time(now_value), .wire_stamp(residue), .max_age(16'd96), .max_future(16'd32),
        .stamp(extended), .valid(time_ok), .reject_detail(reason)
    );

    task queue_edge;
        input push;
        input pop;
        input [7:0] value;
        input ready_before;
        begin
            put = push;
            take = pop;
            put_meta = {104'd0, value};
            put_sample = {16{value}};
            #1;
            if (put_ready !== ready_before)
                $fatal(1, "ready mismatch at occupancy=%d put/pop=%b%b", count, push, pop);
            @(negedge clk);
            put = 0;
            take = 0;
        end
    endtask

    task check_head;
        input [2:0] how_many;
        input [7:0] value;
        begin
            if (count != how_many || head_valid !== (how_many != 0) ||
                head_meta !== {104'd0, value} || head_sample !== {16{value}})
                $fatal(1, "ring head metadata/payload drift at occupancy=%d expected=%d", count, how_many);
        end
    endtask

    task check_time;
        input [47:0] reference_time;
        input [15:0] wire_time;
        input ok;
        input [47:0] resolved;
        input [7:0] failure;
        begin
            now_value = reference_time;
            residue = wire_time;
            #1;
            if (time_ok !== ok || extended !== resolved || reason !== failure)
                $fatal(1, "projection for %h at %h got %h valid=%b detail=%d",
                       wire_time, reference_time, extended, time_ok, reason);
        end
    endtask

    task check_grant;
        input eligible;
        input [1:0] target;
        input is_late;
        begin
            if (launch !== eligible || taken !== target || (eligible && late !== is_late))
                $fatal(1, "grant launch=%b lane=%b late=%b, wanted %b/%b/%b",
                       launch, lane, late, eligible, target, is_late);
        end
    endtask

    initial begin
        repeat (2) @(negedge clk);
        reset = 0;
        check_head(0, 0);
        queue_edge(1, 0, 8'h11, 1);
        queue_edge(1, 0, 8'h22, 1);
        queue_edge(1, 0, 8'h33, 1);
        check_head(3, 8'h11);
        queue_edge(1, 0, 8'hee, 0);
        check_head(3, 8'h11);
        queue_edge(1, 1, 8'h44, 1);
        check_head(3, 8'h22);
        queue_edge(0, 1, 0, 1);
        check_head(2, 8'h33);
        queue_edge(0, 1, 0, 1);
        check_head(1, 8'h44);
        queue_edge(0, 1, 0, 1);
        queue_edge(0, 1, 0, 1);
        check_head(0, 0);
        if (peak != 3)
            $fatal(1, "ring peak must reflect full capacity");

        check_time(48'h000000010010, 16'hffb0, 1, 48'h00000000ffb0, 0);
        check_time(48'h000000010010, 16'hffaf, 0, 0, 0);
        check_time(48'h00000001fff0, 16'h0010, 1, 48'h000000020010, 0);
        check_time(48'h00000001fff0, 16'h0011, 0, 0, 1);
        check_time(48'h00000001fff0, 16'h7ff0, 0, 0, 2);
        check_time(48'h000000000010, 16'hffff, 0, 0, 3);
        check_time(48'hfffffffffff0, 16'h0000, 0, 0, 3);

        @(negedge clk);
        available = 1;
        two_meta[111:64] = 48'h000000100010;
        two_meta[224:177] = 48'h000000100010;
        repeat (5) @(negedge clk);
        check_grant(0, 0, 0);
        receiver_ready = 1;
        #1;
        check_grant(0, 0, 0);
        repeat (2) @(negedge clk);
        check_grant(0, 0, 0);
        @(negedge clk);
        check_grant(1, 1, 0);
        @(negedge clk);
        available = 3;
        #1;
        check_grant(1, 1, 0);
        @(negedge clk);
        check_grant(1, 2, 0);
        @(negedge clk);
        available = 2;
        two_meta[224:177] = 48'h000000010010;
        two_meta[128:113] = 16'h67fa;
        drain = 1;
        #1;
        check_grant(1, 2, 1);
        @(negedge clk);
        if (!late_notice || late_seq != 16'h67fa)
            $fatal(1, "late record must retain its actual identity");
        session = 1;
        @(negedge clk);
        session = 0;
        #1;
        check_grant(1, 2, 0);
        $display("buffer: full-slot turnover, modular projection, tie fairness, wait and late watermark verified");
        $finish;
    end

    initial begin
        #10000;
        $fatal(1, "buffer test timeout");
    end
endmodule
