module event_log #(
    parameter integer DETAIL_DEPTH = 8,
    parameter integer DETAIL_ADDR = 3
) (
    input wire clk,
    input wire reset,
    input wire clear,
    input wire [7:0] item_valid,
    input wire [255:0] items,
    input wire pop,
    output wire detail_valid,
    output wire [31:0] detail,
    output reg [DETAIL_ADDR:0] level,
    output reg [31:0] omitted,
    input wire [2:0] count_index,
    output reg [31:0] count
);
    localparam [DETAIL_ADDR-1:0] LAST_SLOT = DETAIL_DEPTH - 1;
    localparam [DETAIL_ADDR:0] FULL = DETAIL_DEPTH;

    reg [31:0] bank [0:DETAIL_DEPTH-1];
    reg [31:0] totals [0:7];
    reg [DETAIL_ADDR-1:0] read_slot;
    reg [DETAIL_ADDR-1:0] write_slot;
    reg [2:0] first_choice;

    reg [2:0] selected;
    reg found;
    reg [3:0] arrivals;
    integer offset;
    integer source;
    integer counter;

    wire take = pop && detail_valid && !clear;
    wire keep = found && (clear || level != FULL || take);
    wire [3:0] lost = arrivals - {3'd0, keep};
    wire [32:0] next_omitted = {1'b0, omitted} + {29'd0, lost};

    assign detail_valid = level != 0;
    assign detail = detail_valid ? bank[read_slot] : 32'd0;
    always @* begin
        case (count_index)
            0: count = totals[0];
            1: count = totals[1];
            2: count = totals[2];
            3: count = totals[3];
            4: count = totals[4];
            5: count = totals[5];
            6: count = totals[6];
            7: count = totals[7];
            default: count = 32'd0;
        endcase
    end

    // Preserve one detail per edge and rotate the starting origin after a
    // successful write. Origin counters represent all arrivals independently.
    always @* begin
        selected = 0;
        found = 0;
        arrivals = 0;
        source = 0;
        for (offset = 0; offset < 8; offset = offset + 1) begin
            source = (clear ? 0 : {29'd0, first_choice}) + offset;
            if (source >= 8)
                source = source - 8;
            if (item_valid[source]) begin
                arrivals = arrivals + 1'b1;
                if (!found) begin
                    selected = source[2:0];
                    found = 1;
                end
            end
        end
    end

    function [DETAIL_ADDR-1:0] advance;
        input [DETAIL_ADDR-1:0] slot;
        begin
            advance = (slot == LAST_SLOT) ? {DETAIL_ADDR{1'b0}} : slot + 1'b1;
        end
    endfunction

    always @(posedge clk) begin
        if (!reset && keep)
            bank[clear ? {DETAIL_ADDR{1'b0}} : write_slot] <=
                items[selected*32 +: 32];
        if (reset) begin
            read_slot <= 0;
            write_slot <= 0;
            level <= 0;
            omitted <= 0;
            first_choice <= 0;
            for (counter = 0; counter < 8; counter = counter + 1)
                totals[counter] <= 0;
        end else begin
            for (counter = 0; counter < 8; counter = counter + 1)
                if (clear)
                    totals[counter] <= {31'd0, item_valid[counter]};
                else if (item_valid[counter] && totals[counter] != 32'hffffffff)
                    totals[counter] <= totals[counter] + 1'b1;

            if (clear) begin
                read_slot <= 0;
                write_slot <= keep ? advance(0) : 0;
                level <= {{DETAIL_ADDR{1'b0}}, keep};
                omitted <= {28'd0, lost};
                first_choice <= 0;
            end else begin
                if (take)
                    read_slot <= advance(read_slot);
                if (keep)
                    write_slot <= advance(write_slot);
                case ({keep, take})
                    2'b10: level <= level + 1'b1;
                    2'b01: level <= level - 1'b1;
                    default: begin end
                endcase
                if (lost != 0)
                    omitted <= next_omitted[32] ? 32'hffffffff : next_omitted[31:0];
            end
            if (keep)
                first_choice <= selected + 1'b1;
        end
    end
endmodule
