module sram_axi_bridge(
    input  wire        aclk,
    input  wire        aresetn,

    // inst SRAM-like interface
    input  wire        inst_req,
    input  wire        inst_wr,
    input  wire [1:0]  inst_size,
    input  wire [3:0]  inst_wstrb,
    input  wire [31:0] inst_addr,
    input  wire [31:0] inst_wdata,
    output wire        inst_addr_ok,
    output wire        inst_data_ok,
    output wire [31:0] inst_rdata,

    // data SRAM-like interface
    input  wire        data_req,
    input  wire        data_wr,
    input  wire [1:0]  data_size,
    input  wire [3:0]  data_wstrb,
    input  wire [31:0] data_addr,
    input  wire [31:0] data_wdata,
    output wire        data_addr_ok,
    output wire        data_data_ok,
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

//========== exp15：类SRAM与AXI单拍传输桥 ==========
//读写共用一个事务槽，数据访存优先于取指；响应完成后再接收下一请求
localparam [2:0] ST_IDLE   = 3'd0;
localparam [2:0] ST_R_ADDR = 3'd1;
localparam [2:0] ST_R_DATA = 3'd2;
localparam [2:0] ST_R_RESP = 3'd3;
localparam [2:0] ST_W_SEND = 3'd4;
localparam [2:0] ST_W_DATA = 3'd5;
localparam [2:0] ST_W_RESP = 3'd6;

reg [2:0] state;
//请求接收时锁存来源及负载，AXI阻塞期间保持地址和写数据稳定
reg       request_is_data;
reg [31:0] request_addr;
reg [1:0]  request_size;
reg [3:0]  request_wstrb;
reg [31:0] request_wdata;
reg [31:0] response_rdata;
reg        aw_done;  //AW通道已握手，等待W通道时不重复发送
reg        w_done;   //W通道已握手，等待AW通道时不重复发送

wire inst_read_request = inst_req && !inst_wr;

//数据请求优先；addr_ok表示桥已接收请求，与后续AXI握手分开
assign data_addr_ok = aresetn && state == ST_IDLE && data_req;
assign inst_addr_ok = aresetn && state == ST_IDLE && !data_req
                    && inst_read_request;

//读数据先锁存，再以单拍data_ok通知CPU；store在B响应完成后通知
assign inst_data_ok = state == ST_R_RESP && !request_is_data;
assign data_data_ok = (state == ST_R_RESP && request_is_data)
                    || state == ST_W_RESP;
assign inst_rdata   = response_rdata;
assign data_rdata   = response_rdata;

//AXI均采用单拍传输，ID区分取指与数据访存
assign arid    = request_is_data ? 4'd1 : 4'd0;
assign araddr  = request_addr;
assign arlen   = 8'd0;
assign arsize  = {1'b0, request_size};
assign arburst = 2'b01;
assign arlock  = 2'b00;
assign arcache = 4'b0000;
assign arprot  = 3'b000;
assign arvalid = aresetn && state == ST_R_ADDR;
assign rready  = aresetn && state == ST_R_DATA;

assign awid    = 4'd1;
assign awaddr  = request_addr;
assign awlen   = 8'd0;
assign awsize  = {1'b0, request_size};
assign awburst = 2'b01;
assign awlock  = 2'b00;
assign awcache = 4'b0000;
assign awprot  = 3'b000;
assign awvalid = aresetn && state == ST_W_SEND && !aw_done;

assign wid     = 4'd1;
assign wdata   = request_wdata;
assign wstrb   = request_wstrb;
assign wlast   = 1'b1;
assign wvalid  = aresetn && state == ST_W_SEND && !w_done;
assign bready  = aresetn && state == ST_W_DATA;

wire aw_handshake = awvalid && awready;
wire w_handshake  = wvalid && wready;

always @(posedge aclk) begin
    if (!aresetn) begin
        state           <= ST_IDLE;
        request_is_data <= 1'b0;
        request_addr    <= 32'b0;
        request_size    <= 2'b0;
        request_wstrb   <= 4'b0;
        request_wdata   <= 32'b0;
        response_rdata  <= 32'b0;
        aw_done         <= 1'b0;
        w_done          <= 1'b0;
    end
    else begin
        case (state)
            ST_IDLE: begin
                aw_done <= 1'b0;
                w_done  <= 1'b0;
                //共用请求锁存逻辑，读写仅在后续状态上分流
                //是否来自数据段，选数据端的地址和大小还是选取指端的。
                if (data_addr_ok || inst_addr_ok) begin
                    request_is_data <= data_addr_ok;
                    request_addr    <= data_addr_ok ? data_addr : inst_addr;
                    request_size    <= data_addr_ok ? data_size : inst_size;
                    if (data_addr_ok && data_wr) begin
                        request_wstrb <= data_wstrb;
                        request_wdata <= data_wdata;
                    end
                    state <= (data_addr_ok && data_wr) ? ST_W_SEND : ST_R_ADDR;
                end
            end

            ST_R_ADDR: begin
                if (arvalid && arready)
                    state <= ST_R_DATA;
            end

            ST_R_DATA: begin
                if (rvalid && rready) begin
                    response_rdata <= rdata;
                    state          <= ST_R_RESP;
                end
            end

            ST_R_RESP: begin
                state <= ST_IDLE;
            end

            ST_W_SEND: begin
                //AW/W独立握手，两者均完成后才能进入B响应等待状态
                if (aw_handshake)
                    aw_done <= 1'b1;
                if (w_handshake)
                    w_done <= 1'b1;
                if ((aw_done || aw_handshake) && (w_done || w_handshake))
                    state <= ST_W_DATA;
            end

            ST_W_DATA: begin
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
