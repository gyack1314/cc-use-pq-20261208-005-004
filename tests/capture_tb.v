`timescale 1ns/1ps
module capture_tb;
    reg clk = 0;
    always #5 clk = !clk;
    reg reset = 1;
    reg [47:0] now_time = 0;
    reg [15:0] rx_byte = 0;
    reg [1:0] rx_valid = 0;
    reg [1:0] rx_first = 0;
    reg [1:0] rx_last = 0;
    wire [1:0] rx_ready;
    wire [7:0] tx_byte;
    wire tx_valid, tx_first, tx_last;
    reg tx_ready = 0;
    reg csr_valid = 0;
    wire csr_ready;
    reg csr_write = 0;
    reg [7:0] csr_addr = 0;
    reg [31:0] csr_data = 0;
    wire result_valid, result_error;
    reg result_ready = 1;
    wire [31:0] result_data;

    capture_hub #(.INPUT_TIMEOUT(24), .HEALTH_TIMEOUT(2048)) dut (
        .clk(clk), .reset(reset), .now_time(now_time),
        .rx_byte(rx_byte), .rx_valid(rx_valid), .rx_first(rx_first),
        .rx_last(rx_last), .rx_ready(rx_ready),
        .tx_byte(tx_byte), .tx_valid(tx_valid), .tx_first(tx_first),
        .tx_last(tx_last), .tx_ready(tx_ready),
        .csr_valid(csr_valid), .csr_ready(csr_ready), .csr_write(csr_write),
        .csr_addr(csr_addr), .csr_data(csr_data), .result_valid(result_valid),
        .result_ready(result_ready), .result_error(result_error), .result_data(result_data)
    );

    reg [7:0] expected [0:511];
    reg [1:0] flags [0:511];
    integer tail = 0;
    integer next_byte = 0;
    integer frames = 0;
    reg stalled = 0;
    reg [9:0] paused_byte;
    reg [31:0] answer;
    reg [1023:0] wave_path;
    integer entry;
    reg [15:0] seen_events;

    function [7:0] add_crc;
        input [7:0] crc;
        input [7:0] value;
        integer i;
        reg [7:0] serial;
        reg feedback;
        begin
            serial = crc;
            for (i = 7; i >= 0; i = i - 1) begin
                feedback = serial[7] ^ value[i];
                serial = {serial[6:0], 1'b0} ^ (feedback ? 8'h07 : 8'h00);
            end
            add_crc = serial;
        end
    endfunction

    task automatic beat;
        input integer lane;
        input [7:0] value;
        input first;
        input last;
        begin
            @(negedge clk);
            rx_byte[lane*8 +: 8] = value;
            rx_first[lane] = first;
            rx_last[lane] = last;
            rx_valid[lane] = 1;
            @(posedge clk);
            while (!rx_ready[lane])
                @(posedge clk);
            @(negedge clk);
            rx_valid[lane] = 0;
            rx_first[lane] = 0;
            rx_last[lane] = 0;
        end
    endtask

    task automatic record;
        input integer lane;
        input [15:0] seq;
        input [15:0] stamp;
        input [1:0] kind;
        input [3:0] quality;
        input [4:0] length;
        input [7:0] seed;
        input corrupt;
        reg [7:0] crc;
        reg [7:0] data;
        integer i;
        begin
            crc = 0;
            for (i = 0; i < 7 + length; i = i + 1) begin
                case (i)
                    0: data = 8'ha6;
                    1: data = seq[7:0];
                    2: data = seq[15:8];
                    3: data = stamp[7:0];
                    4: data = stamp[15:8];
                    5: data = {kind, 1'b0, length};
                    6: data = {4'd0, quality};
                    default: data = seed + (i - 7) * 7;
                endcase
                beat(lane, data, i == 0, 0);
                crc = add_crc(crc, data);
            end
            beat(lane, crc ^ {7'd0, corrupt}, 0, 1);
        end
    endtask

    task append;
        input [7:0] value;
        input first;
        input last;
        begin
            expected[tail] = value;
            flags[tail] = {first, last};
            tail = tail + 1;
        end
    endtask

    task expect_frame;
        input lane;
        input [15:0] seq;
        input [47:0] stamp;
        input [1:0] kind;
        input [3:0] quality;
        input [4:0] length;
        input [7:0] seed;
        input [7:0] epoch;
        input [7:0] missed;
        input late;
        reg [7:0] crc;
        reg [7:0] data;
        integer i;
        begin
            crc = 0;
            for (i = 0; i < 14 + length; i = i + 1) begin
                case (i)
                    0: data = 8'hd3;
                    1: data = {1'b0, quality, kind, lane};
                    2: data = {6'd0, missed != 0, late};
                    3: data = epoch;
                    4: data = seq[7:0];
                    5: data = seq[15:8];
                    6: data = stamp[7:0];
                    7: data = stamp[15:8];
                    8: data = stamp[23:16];
                    9: data = stamp[31:24];
                    10: data = stamp[39:32];
                    11: data = stamp[47:40];
                    12: data = {3'd0, length};
                    13: data = missed;
                    default: data = seed + (i - 14) * 7;
                endcase
                append(data, i == 0, 0);
                crc = add_crc(crc, data);
            end
            append(crc, 0, 1);
        end
    endtask

    task csr;
        input wr;
        input [7:0] addr;
        input [31:0] value;
        input error_expected;
        output [31:0] reply;
        begin
            @(negedge clk);
            csr_addr = addr;
            csr_write = wr;
            csr_data = value;
            csr_valid = 1;
            @(posedge clk);
            while (!csr_ready)
                @(posedge clk);
            @(negedge clk);
            csr_valid = 0;
            if (result_valid !== 1 || result_error !== error_expected)
                $fatal(1, "CSR %h write=%d valid=%d error=%d", addr, wr, result_valid, result_error);
            reply = result_data;
        end
    endtask

    task read_is;
        input [7:0] addr;
        input [31:0] expected_value;
        reg [31:0] reply;
        begin
            csr(0, addr, 0, 0, reply);
            if (reply !== expected_value)
                $fatal(1, "CSR %h want %h got %h", addr, expected_value, reply);
        end
    endtask

    task reset_bus;
        begin
            @(negedge clk);
            reset = 1;
            tx_ready = 0;
            repeat (3) @(negedge clk);
            reset = 0;
        end
    endtask

    task wait_frames;
        input integer count;
        begin
            while (frames < count)
                @(negedge clk);
            if (next_byte != tail)
                $fatal(1, "unexpected remainder after %0d frames", count);
        end
    endtask

    always @(posedge clk) begin
        if (reset)
            stalled <= 0;
        else begin
            if (stalled && (!tx_valid || {tx_first, tx_last, tx_byte} !== paused_byte))
                $fatal(1, "TX byte or framing changed under backpressure");
            stalled <= tx_valid && !tx_ready;
            paused_byte <= {tx_first, tx_last, tx_byte};
            if (tx_valid && tx_ready) begin
                if (next_byte >= tail)
                    $fatal(1, "unexpected data %h after byte %0d", tx_byte, next_byte);
                if (expected[next_byte] !== tx_byte || flags[next_byte] !== {tx_first, tx_last})
                    $fatal(1, "byte %0d expected %h/%b got %h/%b", next_byte, expected[next_byte],
                           flags[next_byte], tx_byte, {tx_first, tx_last});
                next_byte <= next_byte + 1;
                if (tx_last)
                    frames <= frames + 1;
            end
        end
    end

    initial begin
        if ($value$plusargs("waves=%s", wave_path)) begin
            $dumpfile(wave_path);
            $dumpvars(0, capture_tb);
        end
        reset_bus();
        now_time = 48'h000000020005;
        expect_frame(0, 16'hffff, 48'h00000001fffc, 0, 3, 4, 8'h11, 0, 0, 0);
        expect_frame(1, 9, 48'h000000020004, 1, 10, 4, 8'h5b, 0, 0, 0);
        fork
            record(0, 16'hffff, 16'hfffc, 0, 3, 4, 8'h11, 0);
            record(1, 9, 16'h0004, 1, 10, 4, 8'h5b, 0);
        join
        repeat (14) @(negedge clk);
        if (!tx_valid || !tx_first)
            $fatal(1, "both ready sources must yield an immediate selection");
        csr(1, 8'h04, 8, 0, answer);
        read_is(8'hb0, 0);
        read_is(8'h90, 1);
        read_is(8'h94, 1);
        csr(0, 8'h74, 0, 0, answer);
        if (answer < 10)
            $fatal(1, "held first byte must register a sustained stall");
        @(negedge clk);
        tx_ready = 1;
        while (!tx_last)
            @(negedge clk);
        tx_ready = 0;
        repeat (4) @(negedge clk);
        if (!tx_last || frames != 0)
            $fatal(1, "held trailer was retired without its handshake");
        tx_ready = 1;
        wait_frames(2);

        record(0, 0, 16'h0003, 0, 0, 1, 8'hfe, 1);
        record(0, 16'hffff, 16'h0005, 0, 0, 1, 8'h70, 0);
        record(1, 10, 16'h0005, 0, 0, 1, 8'h33, 0);
        expect_frame(0, 3, 48'h000000020003, 0, 1, 16, 8'h99, 0, 3, 1);
        record(0, 3, 16'h0003, 0, 1, 16, 8'h99, 0);
        wait_frames(3);
        read_is(8'h30, 1);
        read_is(8'h34, 2);
        read_is(8'h3c, 1);
        read_is(8'h40, 1);
        seen_events = 0;
        for (entry = 0; entry < 5; entry = entry + 1) begin
            csr(0, 8'h24, 0, 0, answer);
            seen_events[answer[7:4]] = 1;
        end
        if (seen_events !== 16'h0ca8)
            $fatal(1, "audit reasons %h missing CRC, kind, duplicate, gap or late", seen_events);
        csr(0, 8'h24, 0, 1, answer);
        csr(1, 8'h04, 8, 0, answer);
        read_is(8'h50, 32'h00020005);
        read_is(8'hb0, 69);
        read_is(8'hb8, 1);

        csr(1, 8'h08, 32'h00507fff, 0, answer);
        csr(1, 8'h04, 1, 1, answer);
        read_is(8'h10, 32'h00200080);
        csr(1, 8'h08, 32'h00200080, 0, answer);

        // Hold a CRC-valid old-epoch frame and an abandoned ingress open.
        @(negedge clk);
        tx_ready = 0;
        expect_frame(0, 4, 48'h000000020005, 0, 0, 2, 8'h2a, 0, 0, 0);
        record(0, 4, 16'h0005, 0, 0, 2, 8'h2a, 0);
        beat(1, 8'ha6, 1, 0);
        csr(1, 8'h0c, 32'h24020400, 0, answer);
        csr(1, 8'h04, 1, 0, answer);
        csr(1, 8'h0c, 32'h21060400, 1, answer);
        csr(0, 8'h04, 0, 0, answer);
        if (!answer[0] || answer[15:8] != 0)
            $fatal(1, "shadow configuration applied before old traffic drained");
        repeat (29) @(negedge clk);
        if (rx_ready != 0)
            $fatal(1, "abandoned frame must time out without reopening the gates");
        read_is(8'h38, 1);
        read_is(8'h14, 32'h21060400);
        @(negedge clk);
        tx_ready = 1;
        wait_frames(4);
        repeat (3) @(negedge clk);
        read_is(8'h14, 32'h24020400);
        read_is(8'h44, 1);
        expect_frame(0, 4, 48'h000000020005, 2, 7, 3, 8'h55, 1, 0, 0);
        record(0, 4, 16'h0005, 2, 7, 3, 8'h55, 0);
        wait_frames(5);

        // A cold reset discards both staged and in-flight state.
        @(negedge clk);
        tx_ready = 0;
        record(1, 240, 16'h0005, 1, 1, 2, 8'hc0, 0);
        repeat (8) @(negedge clk);
        if (!tx_valid)
            $fatal(1, "expected old traffic in the DMA stage before reset");
        reset_bus();
        read_is(8'h14, 32'h21060400);
        read_is(8'h44, 0);
        repeat (4) @(negedge clk);
        if (tx_valid)
            $fatal(1, "cold reset replayed a partial record");
        expect_frame(1, 240, 48'h000000020005, 1, 8, 2, 8'hc1, 0, 0, 0);
        @(negedge clk);
        tx_ready = 1;
        record(1, 240, 16'h0005, 1, 8, 2, 8'hc1, 0);
        wait_frames(6);
        repeat (15) @(negedge clk);
        $display("capture: verified %0d frames, %0d payload-and-header bytes, audit, drain, reset", frames, next_byte);
        $finish;
    end

    initial begin
        #50000;
        $fatal(1, "integration deadline: frames=%0d bytes=%0d tail=%0d", frames, next_byte, tail);
    end
endmodule
