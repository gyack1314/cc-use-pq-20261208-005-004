module comp_bank (
    input wire clk,
    input wire reset,
    // Acknowledged host update, committed on this same edge. An admission
    // colliding with it is still tagged with the generation and compensation
    // that were active when the frame handshake was sampled.
    input wire update_valid,
    input wire [15:0] update_comp,
    // Pulsed when source_policy accepts a frame on this lane.
    input wire admit,
    // Pulsed when the DMA engine finishes the record carrying release_gen.
    input wire release_pulse,
    input wire release_gen,

    output wire [15:0] active_comp,
    output wire active_gen,
    // High while a distinct new value could be committed right now.
    output wire can_update,
    // Resolve the compensation pinned to a record at its admission edge.
    input wire lookup_gen,
    output wire [15:0] lookup_comp
);
    parameter integer ENTRIES = 2;

    reg [15:0] comp_values [0:ENTRIES-1];
    reg [2:0] refs [0:ENTRIES-1];
    reg active_tag;
    integer entry;

    wire use_spare = (refs[active_tag] != 0) || admit;
    assign active_comp = comp_values[active_tag];
    assign active_gen = active_tag;
    // The spare slot is the only flip target; when it still holds live
    // records another update must wait and the host gets a retryable result.
    assign can_update = refs[!active_tag] == 0;
    assign lookup_comp = comp_values[lookup_gen];

    always @(posedge clk) begin
        if (reset) begin
            active_tag <= 0;
            comp_values[0] <= 16'd0;
            comp_values[1] <= 16'd0;
            refs[0] <= 0;
            refs[1] <= 0;
        end else begin
            // Reference bookkeeping uses the generation visible before any
            // switch committed on this same edge. The counters saturate at
            // both ends so an over- or under-run can never corrupt a context.
            for (entry = 0; entry < ENTRIES; entry = entry + 1) begin
                case ({admit && (active_tag == entry[0]), release_pulse && (release_gen == entry[0])})
                    2'b10:
                        if (refs[entry] != 3'd7)
                            refs[entry] <= refs[entry] + 1'b1;
                    2'b01:
                        if (refs[entry] != 3'd0)
                            refs[entry] <= refs[entry] - 1'b1;
                    default: begin end
                endcase
            end

            if (update_valid && can_update) begin
                if (use_spare) begin
                    // Live records (or a colliding admission) keep the old
                    // slot; the new generation starts with no references.
                    active_tag <= !active_tag;
                    comp_values[!active_tag] <= update_comp;
                    refs[!active_tag] <= 0;
                end else begin
                    // Nothing live pins the active slot: rewrite it in place.
                    comp_values[active_tag] <= update_comp;
                end
            end
        end
    end
endmodule
