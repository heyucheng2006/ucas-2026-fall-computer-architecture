module sram_axi_bridge(
    input  wire        aclk,
    input  wire        aresetn,

    // Instruction reads are either one word or a four-word cache line.
    input  wire        inst_rd_req,
    input  wire [2:0]  inst_rd_type,
    input  wire [31:0] inst_rd_addr,
    output wire        inst_rd_rdy,
    output wire        inst_ret_valid,
    output wire        inst_ret_last,
    output wire [31:0] inst_ret_data,

    // Data requests carry a byte, halfword, word or cache line.
    input  wire        data_req,
    input  wire        data_wr,
    input  wire [2:0]  data_type,
    input  wire [3:0]  data_wstrb,
    input  wire [31:0] data_addr,
    input  wire [127:0] data_wdata,
    output wire        data_rdy,
    output wire        data_ret_valid,
    output wire        data_ret_last,
    output wire        data_write_done,
    output wire [31:0] data_rdata,

    //AXI读地址通道
    output wire [3:0]  arid,
    output wire [31:0] araddr,
    output wire [7:0]  arlen,
    output wire [2:0]  arsize,
    output wire [1:0]  arburst,
    output wire [1:0]  arlock,
    output wire [3:0]  arcache,
    output wire [2:0]  arprot,
    output wire        arvalid,
    input  wire        arready,

    //AXI读响应通道
    input  wire [3:0]  rid,
    input  wire [31:0] rdata,
    input  wire [1:0]  rresp,
    input  wire        rlast,
    input  wire        rvalid,
    output wire        rready,

    //AXI写地址通道
    output wire [3:0]  awid,
    output wire [31:0] awaddr,
    output wire [7:0]  awlen,
    output wire [2:0]  awsize,
    output wire [1:0]  awburst,
    output wire [1:0]  awlock,
    output wire [3:0]  awcache,
    output wire [2:0]  awprot,
    output wire        awvalid,
    input  wire        awready,

    //AXI写数据通道
    output wire [3:0]  wid,
    output wire [31:0] wdata,
    output wire [3:0]  wstrb,
    output wire        wlast,
    output wire        wvalid,
    input  wire        wready,

    //AXI写响应通道
    input  wire [3:0]  bid,
    input  wire [1:0]  bresp,
    input  wire        bvalid,
    output wire        bready
);

// exp22：取指和数据支持整行突发读，数据支持整行写回。
//读写共用一个事务槽，数据访存优先于取指；响应完成后再接收下一请求
localparam [2:0] ST_IDLE   = 3'd0;
localparam [2:0] ST_R_ADDR = 3'd1;
localparam [2:0] ST_R_DATA = 3'd2;
localparam [2:0] ST_R_RESP = 3'd3;
localparam [2:0] ST_W_SEND = 3'd4;
localparam [2:0] ST_W_WAIT = 3'd5;
localparam [2:0] ST_W_RESP = 3'd6;

reg [2:0] state;
//请求接收时锁存来源及负载，AXI阻塞期间保持地址和写数据稳定
reg       request_is_data;
reg       request_is_line;
reg [31:0] request_addr;
reg [1:0]  request_size;
reg [3:0]  request_wstrb;
reg [127:0] request_wdata;
reg [1:0] write_beat;       //当前写到第几篇传输拍
reg [31:0] response_rdata;
reg        aw_done;  //AW通道已握手，等待W通道时不重复发送
reg        w_done;   //W通道已握手，等待AW通道时不重复发送

// 数据访存优先，接收请求后直到最后一个响应拍才释放事务槽。
//AXI Bridge 请求仲裁与数据响应
assign data_rdy = aresetn && state == ST_IDLE;
wire data_accept = data_req && data_rdy;
assign inst_rd_rdy = data_rdy && !data_req;

wire read_beat = rvalid && rready;
assign inst_ret_valid = read_beat && !request_is_data;
assign inst_ret_last = inst_ret_valid && rlast;
assign inst_ret_data = rdata;
wire line_data_beat = read_beat && request_is_data && request_is_line;
assign data_ret_valid = line_data_beat || state == ST_R_RESP;
assign data_ret_last = (line_data_beat && rlast) || state == ST_R_RESP;
assign data_write_done = state == ST_W_RESP;
assign data_rdata = request_is_line ? rdata : response_rdata;

// AXI ID 区分取指与数据访存。Cache 行使用 4 个 32 位递增传输拍。
assign arid    = request_is_data ? 4'd1 : 4'd0;
assign araddr  = request_addr;
assign arlen   = request_is_line ? 8'd3 : 8'd0;
assign arsize  = {1'b0, request_size};
assign arburst = 2'b01;
assign arlock  = 2'b00;
assign arcache = 4'b0000;
assign arprot  = 3'b000;
assign arvalid = aresetn && state == ST_R_ADDR;
assign rready  = aresetn && state == ST_R_DATA;

assign awid    = 4'd1;
assign awaddr  = request_addr;
assign awlen   = request_is_line ? 8'd3 : 8'd0;
assign awsize  = {1'b0, request_size};
assign awburst = 2'b01;
assign awlock  = 2'b00;
assign awcache = 4'b0000;
assign awprot  = 3'b000;
assign awvalid = aresetn && state == ST_W_SEND && !aw_done;

assign wid     = 4'd1;
assign wdata   = request_wdata[32*write_beat +: 32];
assign wstrb   = request_wstrb;
assign wlast   = !request_is_line || write_beat == 2'd3;
assign wvalid  = aresetn && state == ST_W_SEND && !w_done;
assign bready  = aresetn && state == ST_W_WAIT;

wire aw_handshake = awvalid && awready;
wire w_handshake  = wvalid && wready;

always @(posedge aclk) begin
    if (!aresetn) begin
        state           <= ST_IDLE;
        request_is_data <= 1'b0;
        request_is_line <= 1'b0;
        request_addr    <= 32'b0;
        request_size    <= 2'b0;
        request_wstrb   <= 4'b0;
        request_wdata   <= 128'b0;
        write_beat      <= 2'd0;
        response_rdata  <= 32'b0;
        aw_done         <= 1'b0;
        w_done          <= 1'b0;
    end
    else begin
        case (state)
            ST_IDLE: begin
                aw_done <= 1'b0;
                w_done  <= 1'b0;
                write_beat <= 2'd0;
                if (data_accept || (inst_rd_req && inst_rd_rdy)) begin
                    request_is_data <= data_accept;
                    request_is_line <= (data_accept ? data_type : inst_rd_type) == 3'b100;
                    request_addr    <= data_accept ? data_addr : inst_rd_addr;
                    request_size    <= data_accept && data_type != 3'b100 ? data_type[1:0] : 2'b10;
                    if (data_accept && data_wr) begin
                        request_wstrb <= data_wstrb;
                        request_wdata <= data_wdata;
                    end
                    state <= (data_accept && data_wr) ? ST_W_SEND : ST_R_ADDR;
                end
            end

            ST_R_ADDR: begin
                if (arvalid && arready)
                    state <= ST_R_DATA;
            end

            ST_R_DATA: begin
                if (read_beat && rlast) begin
                    if (request_is_data && !request_is_line) begin
                        response_rdata <= rdata;
                        state <= ST_R_RESP;
                    end else begin
                        state <= ST_IDLE;
                    end
                end
            end

            ST_R_RESP: begin
                state <= ST_IDLE;
            end

            ST_W_SEND: begin
                //AW/W独立握手，两者均完成后才能进入B响应等待状态
                if (aw_handshake)
                    aw_done <= 1'b1;
                if (w_handshake) begin
                    if (wlast)
                        w_done <= 1'b1;
                    else
                        write_beat <= write_beat + 2'd1;
                end
                if ((aw_done || aw_handshake) && (w_done || (w_handshake && wlast)))
                    state <= ST_W_WAIT;
            end

            ST_W_WAIT: begin
                //写响应仅消费一次，下一拍产生data_data_ok
                if (bvalid && bready)
                    state <= ST_W_RESP;
            end

            ST_W_RESP: begin
                state <= ST_IDLE;
            end

            default: state <= ST_IDLE;
        endcase
    end
end

endmodule
