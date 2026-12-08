module run_metrics (
    input wire clk,
    input wire reset,
    input wire take_snapshot,
    input wire clear_live,
    input wire [47:0] now_time,
    input wire [1:0] input_transfer,
    input wire [1:0] input_blocked,
    input wire [1:0] queue_enqueued,
    input wire [1:0] queue_full,
    input wire launch,
    input wire launch_lane,
    input wire out_transfer,
    input wire out_blocked,
    input wire complete,
    input wire complete_lane,
    input wire complete_late,
    input wire drain,
    input wire [3:0] read_index,
    output reg [31:0] read_value,
    output reg [47:0] snapshot_time,
    output reg [31:0] snapshot_serial,
    output reg [47:0] snapshot_long_stall
);
    localparam integer RX_BYTES_0 = 0;
    localparam integer RX_BYTES_1 = 1;
    localparam integer RX_BLOCKED_0 = 2;
    localparam integer RX_BLOCKED_1 = 3;
    localparam integer ENQUEUED_0 = 4;
    localparam integer ENQUEUED_1 = 5;
    localparam integer FULL_0 = 6;
    localparam integer FULL_1 = 7;
    localparam integer STARTED_0 = 8;
    localparam integer STARTED_1 = 9;
    localparam integer SENT_0 = 10;
    localparam integer SENT_1 = 11;
    localparam integer TX_BYTES = 12;
    localparam integer TX_BLOCKED = 13;
    localparam integer SENT_LATE = 14;
    localparam integer DRAIN_EDGES = 15;

    wire [15:0] observed;
    assign observed[RX_BYTES_0] = input_transfer[0];
    assign observed[RX_BYTES_1] = input_transfer[1];
    assign observed[RX_BLOCKED_0] = input_blocked[0];
    assign observed[RX_BLOCKED_1] = input_blocked[1];
    assign observed[ENQUEUED_0] = queue_enqueued[0];
    assign observed[ENQUEUED_1] = queue_enqueued[1];
    assign observed[FULL_0] = queue_full[0];
    assign observed[FULL_1] = queue_full[1];
    assign observed[STARTED_0] = launch && !launch_lane;
    assign observed[STARTED_1] = launch && launch_lane;
    assign observed[SENT_0] = complete && !complete_lane;
    assign observed[SENT_1] = complete && complete_lane;
    assign observed[TX_BYTES] = out_transfer;
    assign observed[TX_BLOCKED] = out_blocked;
    assign observed[SENT_LATE] = complete && complete_late;
    assign observed[DRAIN_EDGES] = drain;

    reg [31:0] live [0:15];
    reg [31:0] snapshot [0:15];
    integer index;
    integer port_index;
    reg [15:0] current_stall [0:2];
    reg [15:0] longest_stall [0:2];
    wire [2:0] stalled = {out_blocked, input_blocked};

    always @*
        read_value = snapshot[read_index];

    always @(posedge clk) begin
        if (reset) begin
            snapshot_time <= 0;
            snapshot_serial <= 0;
            snapshot_long_stall <= 0;
            for (port_index = 0; port_index < 3; port_index = port_index + 1) begin
                current_stall[port_index] <= 0;
                longest_stall[port_index] <= 0;
            end
            for (index = 0; index < 16; index = index + 1) begin
                live[index] <= 0;
                snapshot[index] <= 0;
            end
        end else begin
            if (take_snapshot) begin
                snapshot_time <= now_time;
                snapshot_serial <= snapshot_serial + 1'b1;
                snapshot_long_stall <= {longest_stall[2], longest_stall[1], longest_stall[0]};
            end
            for (port_index = 0; port_index < 3; port_index = port_index + 1) begin
                if (clear_live) begin
                    current_stall[port_index] <= {15'd0, stalled[port_index]};
                    longest_stall[port_index] <= {15'd0, stalled[port_index]};
                end else if (!stalled[port_index])
                    current_stall[port_index] <= 0;
                else if (current_stall[port_index] != 16'hffff) begin
                    current_stall[port_index] <= current_stall[port_index] + 1'b1;
                    if (current_stall[port_index] == longest_stall[port_index])
                        longest_stall[port_index] <= longest_stall[port_index] + 1'b1;
                end
            end
            // The latched view covers edges strictly before the snapshot
            // request. A clear starts the new interval on its own edge.
            for (index = 0; index < 16; index = index + 1) begin
                if (take_snapshot)
                    snapshot[index] <= live[index];
                if (clear_live)
                    live[index] <= {31'd0, observed[index]};
                else if (observed[index] && live[index] != 32'hffffffff)
                    live[index] <= live[index] + 1'b1;
            end
        end
    end
endmodule
