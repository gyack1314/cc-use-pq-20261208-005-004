`timescale 1ns/1ps
module operations_tb;
    reg clk = 0;
    always #5 clk = ~clk;
    reg reset = 1;
    reg clear = 0;
    reg pop = 0;
    reg [7:0] item_valid = 0;
    reg [255:0] items = 0;
    reg [2:0] index = 0;
    wire [31:0] count, omitted, detail;
    wire detail_valid;
    wire [1:0] level;
    event_log #(.DETAIL_DEPTH(2), .DETAIL_ADDR(1)) log (
        .clk(clk), .reset(reset), .clear(clear), .item_valid(item_valid),
        .items(items), .pop(pop), .detail_valid(detail_valid), .detail(detail),
        .level(level), .omitted(omitted), .count_index(index), .count(count)
    );

    reg restart = 0, credit = 0, enqueue = 0;
    reg [15:0] seq = 0;
    wire [1:0] status;
    wire known, alarm;
    wire [15:0] listened, last_sequence, alarm_sequence;
    wire [3:0] code;
    wire [7:0] info_value;
    source_health contact (
        .clk(clk), .reset(reset), .new_session(restart), .has_credit(credit),
        .silence_limit(16'd4), .sample_enqueued(enqueue), .sample_seq(seq),
        .listening_edges(listened), .status(status), .seen(known),
        .last_sequence(last_sequence), .event_valid(alarm), .event_code(code),
        .event_seq(alarm_sequence), .event_detail(info_value)
    );

    task drive_events;
        input [7:0] offers;
        input consume;
        input erase;
        begin
            item_valid = offers;
            pop = consume;
            clear = erase;
            @(negedge clk);
            item_valid = 0;
            pop = 0;
            clear = 0;
        end
    endtask

    task check_audit;
        input [1:0] expected_level;
        input [31:0] expected_lost;
        input [31:0] expected_detail;
        begin
            if (level !== expected_level || omitted !== expected_lost || detail !== expected_detail ||
                detail_valid !== (expected_level != 0))
                $fatal(1, "audit level=%d omitted=%d detail=%h", level, omitted, detail);
        end
    endtask

    task check_count;
        input [2:0] origin;
        input [31:0] expected_count;
        begin
            index = origin;
            #1;
            if (count !== expected_count)
                $fatal(1, "origin %d: wanted %d got %d", origin, expected_count, count);
        end
    endtask

    integer item;
    initial begin
        for (item = 0; item < 8; item = item + 1)
            items[item*32 +: 32] = 32'h12340130 + item;
        repeat (2) @(negedge clk);
        reset = 0;
        check_audit(0, 0, 0);
        drive_events(8'h03, 0, 0);
        check_audit(1, 1, 32'h12340130);
        drive_events(8'h03, 0, 0);
        check_audit(2, 2, 32'h12340130);
        drive_events(8'hff, 0, 0);
        check_audit(2, 10, 32'h12340130);
        check_count(0, 3);
        check_count(1, 3);
        check_count(5, 1);
        drive_events(8'h06, 1, 0);
        check_audit(2, 11, 32'h12340131);
        drive_events(0, 1, 0);
        check_audit(1, 11, 32'h12340132);
        drive_events(8'hc0, 1, 1);
        check_audit(1, 1, 32'h12340136);
        check_count(0, 0);
        check_count(6, 1);
        check_count(7, 1);

        @(negedge clk);
        credit = 1;
        repeat (3) @(negedge clk);
        if (listened != 3 || status != 0 || alarm)
            $fatal(1, "searching ended before the silence budget");
        credit = 0;
        repeat (12) @(negedge clk);
        if (listened != 3 || status != 0)
            $fatal(1, "blocked input consumed silence credit");
        credit = 1;
        @(negedge clk);
        if (status != 2 || !alarm || code != 13 || alarm_sequence != 16'hffff || info_value != 0)
            $fatal(1, "silent never-seen source needs distinct diagnostic evidence");
        enqueue = 1;
        seq = 16'h00ce;
        @(negedge clk);
        enqueue = 0;
        if (status != 1 || !known || !alarm || code != 14 || alarm_sequence != seq || listened != 0)
            $fatal(1, "valid traffic failed to restore contact");
        repeat (4) @(negedge clk);
        if (status != 2 || !alarm || code != 13 || last_sequence != seq ||
            alarm_sequence != seq || info_value != 1)
            $fatal(1, "stale source must retain its last accepted sample ID");
        repeat (2) @(negedge clk);
        if (alarm)
            $fatal(1, "steady silence must not flood the detail ring");
        restart = 1;
        @(negedge clk);
        if (status != 0 || known || alarm || listened != 0)
            $fatal(1, "new session must reset contact and its identity");
        $display("operations: all-event counts, rotating detail, replacement, health and recovery verified");
        $finish;
    end

    initial begin
        #10000;
        $fatal(1, "operations test timeout");
    end
endmodule
