module sample_ring #(
    parameter integer DEPTH = 4,
    parameter integer ADDR_WIDTH = 2
) (
    input wire clk,
    input wire reset,
    input wire put_valid,
    output wire put_ready,
    input wire [112:0] put_meta,
    input wire [15:0] put_raw,
    input wire [127:0] put_payload,

    output wire head_valid,
    input wire head_take,
    output wire [112:0] head_meta,
    output wire [15:0] head_raw,
    output wire [127:0] head_payload,
    // The spare bit represents a completely full ring even at a power of two.
    output reg [ADDR_WIDTH:0] occupancy,
    output reg [ADDR_WIDTH:0] peak
);
    localparam [ADDR_WIDTH-1:0] LAST_SLOT = DEPTH - 1;
    localparam [ADDR_WIDTH:0] FULL = DEPTH;

    reg [ADDR_WIDTH-1:0] read_slot;
    reg [ADDR_WIDTH-1:0] write_slot;
    reg [112:0] meta_bank [0:DEPTH-1];
    reg [15:0] raw_bank [0:DEPTH-1];
    reg [127:0] payload_bank [0:DEPTH-1];
    wire take = head_take && head_valid;
    wire put = put_valid && put_ready;

    assign head_valid = (occupancy != 0);
    assign put_ready = !reset && ((occupancy != FULL) || take);
    // Ready is independent of put_valid. When full, the retiring head is
    // sampled before the write to its same slot becomes observable.
    assign head_meta = head_valid ? meta_bank[read_slot] : 113'd0;
    assign head_raw = head_valid ? raw_bank[read_slot] : 16'd0;
    assign head_payload = head_valid ? payload_bank[read_slot] : 128'd0;

    function [ADDR_WIDTH-1:0] advance;
        input [ADDR_WIDTH-1:0] slot;
        begin
            if (slot == LAST_SLOT)
                advance = {ADDR_WIDTH{1'b0}};
            else
                advance = slot + 1'b1;
        end
    endfunction

    always @(posedge clk) begin
        if (put) begin
            meta_bank[write_slot] <= put_meta;
            raw_bank[write_slot] <= put_raw;
            payload_bank[write_slot] <= put_payload;
        end
        if (reset) begin
            read_slot <= 0;
            write_slot <= 0;
            occupancy <= 0;
            peak <= 0;
        end else begin
            if (put)
                write_slot <= advance(write_slot);
            if (take)
                read_slot <= advance(read_slot);
            case ({put, take})
                2'b10: begin
                    occupancy <= occupancy + 1'b1;
                    if (occupancy == peak)
                        peak <= peak + 1'b1;
                end
                2'b01: occupancy <= occupancy - 1'b1;
                default: begin end
            endcase
        end
    end
endmodule
