`timescale 1ns / 1ps

module cache (
    input  wire         clk,
    input  wire         resetn,
    input  wire         valid,
    input  wire         op,
    input  wire [  7:0] index,
    input  wire [ 19:0] tag,
    input  wire [  3:0] offset,
    input  wire [  3:0] wstrb,
    input  wire [ 31:0] wdata,
    output wire         idle,
    output wire         addr_ok,
    output wire         data_ok,
    output wire [ 31:0] rdata,

    output wire         rd_req,
    output wire [  2:0] rd_type,
    output wire [ 31:0] rd_addr,
    input  wire         rd_rdy,
    input  wire         ret_valid,
    input  wire         ret_last,
    input  wire [ 31:0] ret_data,

    output wire         wr_req,
    output wire [  2:0] wr_type,
    output wire [ 31:0] wr_addr,
    output wire [  3:0] wr_wstrb,
    output wire [127:0] wr_data,
    input  wire         wr_rdy
);
    localparam [2:0] IDLE      = 3'd0,
                     LOOKUP    = 3'd1,
                     WRITEBACK = 3'd2,
                     READ_LINE = 3'd3,
                     REFILL    = 3'd4;
    localparam [2:0] LINE_TYPE = 3'b100;

    reg [2:0] state;
    reg [7:0] req_index;
    reg [19:0] req_tag;
    reg [1:0] req_word;
    reg req_write;
    reg [3:0] req_wstrb;
    reg [31:0] req_wdata;
    reg victim_way;
    reg [1:0] refill_word;

    // Indexed metadata resets immediately. Invalid entries mask the uninitialized RAM.
    reg [255:0] valid_way0, valid_way1;
    reg [255:0] dirty_way0, dirty_way1;
    reg [255:0] lru_way;
    wire [19:0] lookup_tag [0:1];
    wire [127:0] lookup_line [0:1];
    wire hit0 = valid_way0[req_index] && (lookup_tag[0] == req_tag);
    wire hit1 = valid_way1[req_index] && (lookup_tag[1] == req_tag);
    wire hit = hit0 || hit1;
    wire hit_write = (state == LOOKUP) && hit && req_write && (|req_wstrb);
    wire replace_way = valid_way0[req_index]
                     && (!valid_way1[req_index] || lru_way[req_index]);
    wire replace_dirty = replace_way
                       ? valid_way1[req_index] && dirty_way1[req_index]
                       : valid_way0[req_index] && dirty_way0[req_index];

    // The write buffer commits one cycle after lookup. Stall same-set requests
    // until it drains, since a miss may need the entire victim line.
    reg write_pending;
    reg write_way;
    reg [7:0] write_index;
    reg [1:0] write_word;
    reg [3:0] write_mask;
    reg [31:0] write_value;
    wire write_conflict = (write_pending && (index == write_index))
                       || (hit_write && (index == req_index));
    assign idle = resetn && (state == IDLE) && !write_pending;
    // 只用来控制非缓存访问
    
    assign addr_ok = resetn && !write_conflict
                  && ((state == IDLE) || ((state == LOOKUP) && hit));
    wire accept = valid && addr_ok;

    assign wr_req = resetn && (state == WRITEBACK) && wr_rdy;
    assign wr_type = LINE_TYPE;
    assign wr_addr = {lookup_tag[victim_way], req_index, 4'b0};
    assign wr_wstrb = 4'b1111;
    assign wr_data = lookup_line[victim_way];

    assign rd_req = resetn && (state == READ_LINE);
    assign rd_type = LINE_TYPE;
    assign rd_addr = {req_tag, req_index, 4'b0};

    // Also accept a first beat coincident with the read request handshake.
    wire refill_beat = resetn && ret_valid
                    && ((state == REFILL) || (rd_req && rd_rdy));
    wire refill_done = refill_beat && ret_last;
    wire requested_beat = (refill_word == req_word);
    wire [31:0] refill_data;
    genvar byte_lane;
    generate
        for (byte_lane = 0; byte_lane < 4; byte_lane = byte_lane + 1) begin : merge_byte
            assign refill_data[8*byte_lane +: 8] =
                (req_write && requested_beat && req_wstrb[byte_lane])
                ? req_wdata[8*byte_lane +: 8] : ret_data[8*byte_lane +: 8];
        end
    endgenerate

    wire [127:0] hit_line = lookup_line[hit1];
    assign data_ok = resetn && (((state == LOOKUP) && (hit || req_write))
                             || (refill_beat && requested_beat && !req_write));
    assign rdata = (state == LOOKUP) ? hit_line[32*req_word +: 32] : ret_data;

    always @(posedge clk) begin
        if (!resetn) begin
            state <= IDLE;
            refill_word <= 2'd0;
            write_pending <= 1'b0;
            valid_way0 <= 256'b0;
            valid_way1 <= 256'b0;
            dirty_way0 <= 256'b0;
            dirty_way1 <= 256'b0;
            lru_way <= 256'b0;
        end else begin
            if (accept) begin
                req_index <= index;
                req_tag <= tag;
                req_word <= offset[3:2];
                req_write <= op;
                req_wstrb <= wstrb;
                req_wdata <= wdata;
            end

            write_pending <= hit_write;
            if (hit_write) begin
                write_way <= hit1;
                write_index <= req_index;
                write_word <= req_word;
                write_mask <= req_wstrb;
                write_value <= req_wdata;
            end
            if (write_pending) begin
                if (write_way)
                    dirty_way1[write_index] <= 1'b1;
                else
                    dirty_way0[write_index] <= 1'b1;
            end

            case (state)
                IDLE: if (accept) state <= LOOKUP;
                LOOKUP: begin
                    if (hit) begin
                        lru_way[req_index] <= !hit1;
                        if (!accept) state <= IDLE;
                    end else begin
                        victim_way <= replace_way;
                        refill_word <= 2'd0;
                        state <= replace_dirty ? WRITEBACK : READ_LINE;
                    end
                end
                WRITEBACK: if (wr_req) state <= READ_LINE;
                READ_LINE: if (rd_rdy) state <= REFILL;
                REFILL: begin
                    // Beat handling is shared with READ_LINE.
                end
                default: state <= IDLE;
            endcase

            if (refill_beat)
                refill_word <= refill_word + 2'd1;
            if (refill_done) begin
                if (victim_way) begin
                    valid_way1[req_index] <= 1'b1;
                    dirty_way1[req_index] <= req_write && (|req_wstrb);
                end else begin
                    valid_way0[req_index] <= 1'b1;
                    dirty_way0[req_index] <= req_write && (|req_wstrb);
                end
                lru_way[req_index] <= !victim_way;
                state <= IDLE;
            end
        end
    end

    // Read both ways and all words in parallel. The lookup registers hold the
    // victim line stable while a writeback waits for the lower-level interface.
    genvar way, bank;
    generate
        for (way = 0; way < 2; way = way + 1) begin : ways
            localparam WAY = (way == 1);
            (* ram_style = "block" *) reg [19:0] tags [0:255];
            reg [19:0] read_tag;
            always @(posedge clk) begin
                if (accept) read_tag <= tags[index];
                if (refill_done && (victim_way == WAY)) tags[req_index] <= req_tag;
            end
            assign lookup_tag[way] = read_tag;

            for (bank = 0; bank < 4; bank = bank + 1) begin : banks
                localparam [1:0] WORD = bank;
                (* ram_style = "block" *) reg [31:0] words [0:255];
                reg [31:0] read_word;
                wire refill_bank = refill_beat && (victim_way == WAY)
                                 && (refill_word == WORD);
                wire hit_write_bank = resetn && write_pending
                                   && (write_way == WAY) && (write_word == WORD);
                wire [3:0] bank_mask = refill_bank ? 4'b1111
                                     : hit_write_bank ? write_mask : 4'b0000;
                wire [7:0] bank_index = refill_bank ? req_index : write_index;
                wire [31:0] bank_data = refill_bank ? refill_data : write_value;
                integer lane;
                always @(posedge clk) begin
                    if (accept) read_word <= words[index];
                    for (lane = 0; lane < 4; lane = lane + 1)
                        if (bank_mask[lane])
                            words[bank_index][8*lane +: 8] <= bank_data[8*lane +: 8];
                end
                assign lookup_line[way][32*bank +: 32] = read_word;
            end
        end
    endgenerate
endmodule
