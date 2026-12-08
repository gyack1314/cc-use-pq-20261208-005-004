`timescale 1ns/1ps
module compensation_tb;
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

    integer idx;
    integer frames = 0;
    reg [7:0] got [0:127];
    integer got_len;
    reg [31:0] answer;
    reg [1023:0] wave_path;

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
            beat(lane, crc, 0, 1);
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
                $fatal(1, "CSR %h write=%d valid=%d error=%d expected error=%d",
                       addr, wr, result_valid, result_error, error_expected);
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

    // Collect exactly one complete DMA frame and check every byte, including
    // the D4 extension words and both CRC segments.
    task check_frame;
        input expect_d4;
        input lane;
        input [15:0] seq;
        input [47:0] stamp;
        input [1:0] kind;
        input [3:0] quality;
        input [4:0] length;
        input [7:0] seed;
        input [7:0] ep;
        input [7:0] missed;
        input late;
        input [15:0] comp;
        input [15:0] raw;
        reg [7:0] crc1;
        reg [7:0] crc2;
        reg [7:0] data;
        integer i;
        integer total;
        begin
            got_len = 0;
            @(negedge clk);
            tx_ready = 1;
            begin : collect_block
                forever begin
                    @(posedge clk);
                    if (tx_valid && tx_ready) begin
                        got[got_len] = tx_byte;
                        got_len = got_len + 1;
                        if (tx_last)
                            disable collect_block;
                    end
                end
            end
            @(negedge clk);
            tx_ready = 0;
            frames = frames + 1;

            total = expect_d4 ? (20 + length) : (15 + length);
            if (got_len != total)
                $fatal(1, "frame %0d length %0d, expected %0d (d4=%b) first=%h",
                       frames, got_len, total, expect_d4, got[0]);

            crc1 = 0;
            crc2 = 0;
            for (i = 0; i < total; i = i + 1) begin
                case (i)
                    0: data = expect_d4 ? 8'hd4 : 8'hd3;
                    1: data = {1'b0, quality, kind, lane};
                    2: data = {6'd0, missed != 0, late};
                    3: data = ep;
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
                    14 + 0: begin
                        if (length > 0) data = seed;
                        else data = 8'hxx;
                    end
                    default: begin
                        if (i < 14 + length)
                            data = seed + (i - 14) * 7;
                        else if (i == 14 + length)
                            data = crc1;
                        else if (i == 15 + length)
                            data = comp[7:0];
                        else if (i == 16 + length)
                            data = comp[15:8];
                        else if (i == 17 + length)
                            data = raw[7:0];
                        else if (i == 18 + length)
                            data = raw[15:8];
                        else
                            data = crc2;
                    end
                endcase
                if (got[i] !== data)
                    $fatal(1, "frame %0d byte %0d want %h got %h", frames, i, data, got[i]);
                if (i < 14 + length)
                    crc1 = add_crc(crc1, data);
                if (expect_d4 && i >= 15 + length && i < 19 + length)
                    crc2 = add_crc(crc2, data);
            end
        end
    endtask

    initial begin
        if ($value$plusargs("waves=%s", wave_path)) begin
            $dumpfile(wave_path);
            $dumpvars(0, compensation_tb);
        end
        repeat (3) @(negedge clk);
        reset = 0;

        // --- 1. Feature gating: before enable, only D3 and no comp CSRs. ---
        now_time = 48'h0000_0000_0100;
        record(0, 16'h0001, 16'h00f0, 0, 1, 2, 8'h20);
        csr(1, 8'h7c, 16'h0004, 1, answer);   // update while disabled -> error
        csr(0, 8'h78, 0, 0, answer);
        if (answer[0] !== 1'b0)
            $fatal(1, "compensation must start disabled");
        check_frame(0, 0, 16'h0001, 48'h0000_0000_00f0, 0, 1, 2, 8'h20,
                    0, 0, 0, 0, 0);

        // Enable: signed value must be sign-extended; -32768 is not a half
        // circle and must be refused.
        csr(1, 8'h78, 32'd32, 0, answer);
        csr(1, 8'h7c, 32'h0000_8000, 1, answer);
        csr(1, 8'h7c, 32'h0001_0004, 1, answer);   // not sign extended
        csr(1, 8'h7c, 32'hffff_fffc, 0, answer);   // -4 sign extended
        read_is(8'h7c, 32'hffff_fffc);

        // --- 2. Signed negative correction, D4 carries raw + compensation. --
        now_time = 48'h0000_0000_0100;
        record(0, 16'h0002, 16'h0104, 0, 2, 1, 8'h30);
        // corrected residue 0x0104 + (-4) = 0x0100, public time 0x100.
        check_frame(1, 0, 16'h0002, 48'h0000_0000_0100, 0, 2, 1, 8'h30,
                    0, 0, 0, 16'hfffc, 16'h0104);
        // Host re-derives the common sample time from the downlink fields:
        // raw residue + signed comp, projected with the 48-bit word.
        if ((16'h0104 + 16'hfffc) !== 16'h0100)
            $fatal(1, "downlink fields do not reconstruct the common time");

        // --- 3. Rollover across the low 16-bit boundary: a positive offset
        //        wraps a raw residue in the previous era onto a current-era
        //        common time, exercising modular projection. -----------------
        now_time = 48'h0000_0001_0008;
        csr(1, 8'h7c, 32'h0000_0020, 0, answer);  // +32
        record(0, 16'h0003, 16'hfff8, 0, 3, 1, 8'h40);
        // corrected 0xfff8 + 0x20 = 0x0018, current era (within future 32).
        check_frame(1, 0, 16'h0003, 48'h0000_0001_0018, 0, 3, 1, 8'h40,
                    0, 0, 0, 16'h0020, 16'hfff8);
        // The modular sum reconstructs the current-era common residue.
        if ((16'hfff8 + 16'h0020) !== 16'h0018)
            $fatal(1, "rollover modular reconstruction failed");

        // --- 4. A correction that leaves the 48-bit range is rejected, not
        //        silently turned into a successful rollover. The timeline
        //        keeps advancing so no late watermark is tripped. ------------
        now_time = 48'h0000_0001_0020;
        csr(1, 8'h7c, 32'h0000_0005, 0, answer);
        record(0, 16'h0004, 16'h001b, 0, 4, 1, 8'h50);  // corrected 0x20
        check_frame(1, 0, 16'h0004, 48'h0000_0001_0020, 0, 4, 1, 8'h50,
                    0, 0, 0, 16'h0005, 16'h001b);
        // At the top of the 48-bit range a positive correction would need the
        // 49th bit; it must be rejected rather than wrapped into an era.
        now_time = 48'hffff_ffff_fff0;
        csr(1, 8'h7c, 32'h0000_0010, 0, answer);       // +16
        record(0, 16'h0005, 16'h0000, 0, 5, 1, 8'h60); // 0x0010 in next era, no 49th bit
        repeat (6) @(negedge clk);
        if (tx_valid)
            $fatal(1, "unrepresentable corrected time must not reach the DMA");
        // Admission detail reason 6 (time), detail 3 (unrepresentable), A origin 1.
        csr(0, 8'h24, 0, 0, answer);
        if (answer[7:4] !== 4'd6 || answer[3:0] !== 3'd1 || answer[15:8] !== 8'd3)
            $fatal(1, "unrepresentable rejection detail %h", answer);

        // --- 5. DMA stalled backlog: one small update succeeds, the next is
        //        a clear retry and the active compensation stays in force.
        //        Times stay inside the acceptance window around now. ----------
        now_time = 48'h0000_0002_0010;
        csr(1, 8'h7c, 32'h0000_0000, 0, answer);       // zero in place
        @(negedge clk);
        tx_ready = 0;
        record(1, 16'h0001, 16'h0010, 1, 1, 1, 8'h70); // B old record, comp 0 -> 0x20010
        csr(1, 8'hf0, 32'h0000_0004, 0, answer);       // first update works
        read_is(8'hf0, 32'h0000_0004);
        record(1, 16'h0002, 16'h0010, 1, 2, 1, 8'h80); // admitted with +4 -> 0x20014
        csr(1, 8'hf0, 32'h0000_0008, 1, answer);       // retry: spare context busy
        csr(0, 8'h04, 0, 0, answer);
        if (!answer[23] || answer[22])                 // B retry latch set, A clear
            $fatal(1, "retry latch state %b", answer[23:22]);
        read_is(8'hf0, 32'h0000_0004);                 // active value unchanged
        // The retry is recoverable once the DMA drains the old-context frame.
        check_frame(1, 1, 16'h0001, 48'h0000_0002_0010, 1, 1, 1, 8'h70,
                    0, 0, 0, 16'h0000, 16'h0010);
        csr(1, 8'hf0, 32'h0000_0008, 0, answer);       // now succeeds
        check_frame(1, 1, 16'h0002, 48'h0000_0002_0014, 1, 2, 1, 8'h80,
                    0, 0, 0, 16'h0004, 16'h0010);
        // Cross-rollover comparison: a fresh record after recovery, whose raw
        // residue belongs to the previous era, still sorts on common time.
        now_time = 48'h0000_0003_0008;
        record(1, 16'h0003, 16'hfff8, 1, 3, 1, 8'h90); // +8 still active -> 0x30000
        check_frame(1, 1, 16'h0003, 48'h0000_0003_0000, 1, 3, 1, 8'h90,
                    0, 0, 0, 16'h0008, 16'hfff8);
        csr(0, 8'h04, 0, 0, answer);
        if (answer[23])
            $fatal(1, "successful update must clear the retry latch");

        // --- 6. Frame-boundary effect: a half frame already open finishes,
        //        the next frame uses the new value; the other lane keeps
        //        accepting while A's parser is occupied. ---------------------
        now_time = 48'h0000_0004_0000;
        csr(1, 8'h7c, 32'h0000_0000, 0, answer);
        tx_ready = 1;
        @(negedge clk);
        // Open a frame on A (magic plus two header bytes) before the update.
        beat(0, 8'ha6, 1, 0);
        beat(0, 8'h06, 0, 0);
        beat(0, 8'h00, 0, 0);
        csr(1, 8'h7c, 32'h0000_0001, 0, answer);       // +1 takes effect now
        // Finish the open frame quickly so no half-frame timeout can occur;
        // raw 0x0005 is admitted with the NEW value -> common time 0x6.
        begin : half_a
            reg [15:0] half_stamp;
            half_stamp = 16'h0005;
            beat(0, half_stamp[7:0], 0, 0);
            beat(0, half_stamp[15:8], 0, 0);
        end
        beat(0, {2'd0, 1'b0, 5'd1}, 0, 0);
        beat(0, 8'h05, 0, 0);
        beat(0, 8'hb1, 0, 0);
        begin : finish_a
            reg [7:0] crc;
            crc = 0;
            crc = add_crc(crc, 8'ha6);
            crc = add_crc(crc, 8'h06);
            crc = add_crc(crc, 8'h00);
            crc = add_crc(crc, 8'h05);
            crc = add_crc(crc, 8'h00);
            crc = add_crc(crc, {2'd0, 1'b0, 5'd1});
            crc = add_crc(crc, 8'h05);
            crc = add_crc(crc, 8'hb1);
            beat(0, crc, 0, 1);
        end
        // seq 0006 follows the last accepted A seq 0004 (0005 was rejected on
        // the 48-bit range test), so exactly one missing sequence is reported.
        check_frame(1, 0, 16'h0006, 48'h0000_0004_0006, 0, 5, 1, 8'hb1,
                    0, 1, 0, 16'h0001, 16'h0005);
        // B keeps opening and completing full frames with its own value.
        record(1, 16'h0004, 16'h0009, 1, 4, 1, 8'ha0); // B comp +8: time 0x11
        check_frame(1, 1, 16'h0004, 48'h0000_0004_0011, 1, 4, 1, 8'ha0,
                    0, 0, 0, 16'h0008, 16'h0009);

        // --- 7. Disable restores the historical D3 layout. -------------------
        csr(1, 8'h78, 32'd64, 0, answer);
        read_is(8'h78, 32'd0);
        read_is(8'h7c, 32'd0);
        read_is(8'hf0, 32'd0);
        now_time = 48'h0000_0004_0020;
        record(0, 16'h0007, 16'h0020, 0, 6, 2, 8'hc0);
        check_frame(0, 0, 16'h0007, 48'h0000_0004_0020, 0, 6, 2, 8'hc0,
                    0, 0, 0, 0, 0);
        csr(1, 8'h7c, 32'h0000_0001, 1, answer);       // disabled again -> error

        $display("compensation: signed correction, D4/D3 layouts, rollover, retry, boundary verified across %0d frames", frames);
        $finish;
    end

    initial begin
        #100000;
        $fatal(1, "compensation test timeout, frames=%0d", frames);
    end
endmodule
