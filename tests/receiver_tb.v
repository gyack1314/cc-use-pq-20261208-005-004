`timescale 1ns/1ps
module receiver_tb;
    reg clk = 0;
    always #5 clk = ~clk;
    reg reset = 1;
    reg enable = 1;
    reg [7:0] octet = 0;
    reg valid = 0, first = 0, last = 0;
    wire ready, idle, received;
    reg collect = 0;
    wire [15:0] frame_seq, timestamp;
    wire [4:0] length;
    wire [1:0] kind;
    wire [3:0] quality;
    wire [127:0] payload;
    wire fault;
    wire [3:0] code;
    wire [15:0] fault_seq;
    wire [7:0] detail;
    record_rx #(.IDLE_LIMIT(5)) dut (
        .clk(clk), .reset(reset), .open_enable(enable), .in_byte(octet),
        .in_valid(valid), .in_first(first), .in_last(last), .in_ready(ready), .idle(idle),
        .frame_valid(received), .frame_ready(collect), .frame_seq(frame_seq),
        .frame_time(timestamp), .frame_length(length), .frame_kind(kind),
        .frame_quality(quality), .frame_payload(payload), .fault_valid(fault),
        .fault_code(code), .fault_seq(fault_seq), .fault_detail(detail)
    );

    reg [7:0] crc = 0;
    integer failures = 0;
    always @(posedge clk)
        if (fault)
            failures <= failures + 1;

    function [7:0] crc_next;
        input [7:0] start;
        input [7:0] value;
        reg [7:0] state;
        integer index;
        begin
            state = start;
            for (index = 7; index >= 0; index = index - 1)
                state = {state[6:0], 1'b0} ^ ((state[7] ^ value[index]) ? 8'h07 : 8'h00);
            crc_next = state;
        end
    endfunction

    task beat;
        input [7:0] data;
        input sop;
        input eop;
        begin
            valid = 1;
            first = sop;
            last = eop;
            octet = data;
            #1;
            if (!ready)
                $fatal(1, "test drove a beat without receiver credit");
            @(negedge clk);
            valid = 0;
            first = 0;
            last = 0;
            crc = crc_next(sop ? 8'd0 : crc, data);
        end
    endtask

    task prefix;
        input [15:0] number;
        input [7:0] header_byte;
        begin
            beat(8'ha6, 1, 0);
            beat(number[7:0], 0, 0);
            beat(number[15:8], 0, 0);
            beat(8'hcc, 0, 0);
            beat(8'h24, 0, 0);
            beat(header_byte, 0, 0);
        end
    endtask

    task expect_fault;
        input [3:0] expected_code;
        input [15:0] expected_seq;
        input [7:0] expected_detail;
        begin
            if (received || !fault || code !== expected_code ||
                fault_seq !== expected_seq || detail !== expected_detail)
                $fatal(1, "receiver error wanted %d:%h:%h got %b/%d:%h:%h",
                       expected_code, expected_seq, expected_detail, fault, code, fault_seq, detail);
        end
    endtask

    initial begin
        repeat (2) @(negedge clk);
        reset = 0;
        beat(8'hff, 1, 1);
        expect_fault(2, 16'hffff, 8'hff);
        prefix(16'h67a1, 8'h60);
        expect_fault(2, 16'h67a1, 8'h60);
        beat(8'hcc, 0, 0);
        if (fault)
            $fatal(1, "ignored tail emitted duplicate framing error");
        beat(8'hcc, 0, 1);
        beat(8'ha6, 1, 0);
        beat(8'h88, 0, 1);
        expect_fault(1, 16'hffff, 8'h01);

        prefix(16'h6301, 8'h81);
        beat(8'hf1, 0, 0);
        expect_fault(2, 16'h6301, 8'hf1);
        prefix(16'h1111, 8'h81);
        beat(8'h04, 0, 0);
        repeat (4) @(negedge clk);
        if (idle || fault)
            $fatal(1, "timeout raised before fifth idle cycle");
        @(negedge clk);
        expect_fault(4, 16'h1111, 8'h07);
        if (!idle)
            $fatal(1, "timeout did not release partial sample");

        prefix(16'h5555, 8'h81);
        enable = 0;
        beat(8'h03, 0, 0);
        beat(8'h23, 0, 0);
        beat(crc, 0, 1);
        if (!received || length != 1 || kind != 2 || quality != 3 ||
            frame_seq != 16'h5555 || timestamp != 16'h24cc || payload != 128'h23)
            $fatal(1, "previously open frame must finish under a drain");
        repeat (4) @(negedge clk);
        if (ready || !received || payload != 128'h23)
            $fatal(1, "completed record changed before ownership transfer");
        collect = 1;
        @(negedge clk);
        collect = 0;
        if (!idle || received || ready)
            $fatal(1, "under drain receiver must remain idle after delivering its record");
        enable = 1;

        prefix(16'h1972, 8'h41);
        beat(8'h04, 0, 0);
        beat(8'hf6, 0, 0);
        beat(crc, 0, 0);
        expect_fault(1, 16'h1972, 8'h03);
        repeat (2) @(negedge clk);
        if (failures != 6)
            $fatal(1, "unexpected count of malformed frames %d", failures);
        $display("receiver: shape, boundaries, timeout, resynchronization and drain completion verified");
        $finish;
    end

    initial begin
        #10000;
        $fatal(1, "receiver test timeout");
    end
endmodule
