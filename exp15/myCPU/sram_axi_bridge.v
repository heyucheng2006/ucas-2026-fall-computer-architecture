module sram_axi_bridge(
    input  wire        aclk,
    input  wire        aresetn,

    // instruction SRAM-like slave port
    input  wire        inst_req,
    input  wire        inst_wr,
    input  wire [1:0]  inst_size,
    input  wire [3:0]  inst_wstrb,
    input  wire [31:0] inst_addr,
    input  wire [31:0] inst_wdata,
    output wire        inst_addr_ok,
    output wire        inst_data_ok,
    output wire [31:0] inst_rdata,

    // data SRAM-like slave port
    input  wire        data_req,
    input  wire        data_wr,
    input  wire [1:0]  data_size,
    input  wire [3:0]  data_wstrb,
    input  wire [31:0] data_addr,
    input  wire [31:0] data_wdata,
    output wire        data_addr_ok,
    output wire        data_data_ok,
    output wire [31:0] data_rdata,

    // AXI master read address channel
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

    // AXI master read response channel
    input  wire [3:0]  rid,
    input  wire [31:0] rdata,
    input  wire [1:0]  rresp,
    input  wire        rlast,
    input  wire        rvalid,
    output wire        rready,

    // AXI master write address channel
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

    // AXI master write data channel
    output wire [3:0]  wid,
    output wire [31:0] wdata,
    output wire [3:0]  wstrb,
    output wire        wlast,
    output wire        wvalid,
    input  wire        wready,

    // AXI master write response channel
    input  wire [3:0]  bid,
    input  wire [1:0]  bresp,
    input  wire        bvalid,
    output wire        bready
);
//定义了转接桥的端口，输入输出方向都以转接桥为参照

//转接桥状态机的状态
localparam [2:0] ST_IDLE   = 3'd0;
localparam [2:0] ST_R_ADDR = 3'd1;
localparam [2:0] ST_R_DATA = 3'd2;
localparam [2:0] ST_R_RESP = 3'd3;
localparam [2:0] ST_W_SEND = 3'd4;
localparam [2:0] ST_W_DATA = 3'd5;
localparam [2:0] ST_W_RESP = 3'd6;
//RESP 向CPU发出完成信号

//转接桥需要保存的状态（AXI可能不在当前拍完成握手）
reg [2:0] state;
reg       request_is_data;
reg [31:0] request_addr;
reg [1:0]  request_size;
reg [3:0]  request_wstrb;
reg [31:0] request_wdata;
reg [31:0] response_rdata;   //桥先前从 AXI 读数据通道收到并保存的数据。
reg        aw_done;
reg        w_done;

//根据CPU发来的信号，判断当前是哪一种请求
wire data_write_request = data_req && data_wr;
wire data_read_request  = data_req && !data_wr;
wire inst_read_request  = inst_req && !inst_wr;

// A data access has priority over an instruction fetch.  Address acceptance
// is deliberately independent of AXI valid/ready so that the SRAM-like side
// observes exactly one transaction for every accepted request.
//请求仲裁：桥只在空闲时候接受请求包，当取指和数据访存同时提出请求时，桥优先接收数据访存。
assign data_addr_ok = aresetn && state == ST_IDLE
                    && (data_write_request || data_read_request);
assign inst_addr_ok = aresetn && state == ST_IDLE
                    && !data_write_request && !data_read_request
                    && inst_read_request;
//aresetn==1   复位已解除

//把完成结果返回给 CPU
assign inst_data_ok = state == ST_R_RESP && !request_is_data;
assign data_data_ok = (state == ST_R_RESP && request_is_data)
                    || state == ST_W_RESP;
assign inst_rdata   = response_rdata;
assign data_rdata   = response_rdata;

//AXI 读地址通道 AR 的输出，以及读数据通道 R 的接收信号
assign arid    = request_is_data ? 4'd1 : 4'd0;
assign araddr  = request_addr;
assign arlen   = 8'd0;   //设为 0，表示一次只传输 1 拍数据。
assign arsize  = {1'b0, request_size};
assign arburst = 2'b01;   //递增机制
assign arlock  = 2'b00;
assign arcache = 4'b0000;
assign arprot  = 3'b000;
assign arvalid = aresetn && state == ST_R_ADDR;
assign rready  = aresetn && state == ST_R_DATA;

//AXI 写地址通道 AW 
assign awid    = 4'd1;
assign awaddr  = request_addr;
assign awlen   = 8'd0;
assign awsize  = {1'b0, request_size};
assign awburst = 2'b01;
assign awlock  = 2'b00;
assign awcache = 4'b0000;
assign awprot  = 3'b000;
assign awvalid = aresetn && state == ST_W_SEND && !aw_done;

//写数据 W 通道和写响应 B 通道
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
                if (data_write_request) begin
                    request_is_data <= 1'b1;
                    request_addr    <= data_addr;
                    request_size    <= data_size;
                    request_wstrb   <= data_wstrb;
                    request_wdata   <= data_wdata;
                    state           <= ST_W_SEND;
                end
                else if (data_read_request) begin
                    request_is_data <= 1'b1;
                    request_addr    <= data_addr;
                    request_size    <= data_size;
                    state           <= ST_R_ADDR;
                end
                else if (inst_read_request) begin
                    request_is_data <= 1'b0;
                    request_addr    <= inst_addr;
                    request_size    <= inst_size;
                    state           <= ST_R_ADDR;
                end
            end

            ST_R_ADDR: begin              //发送读地址
                if (arvalid && arready)
                    state <= ST_R_DATA;
            end

            ST_R_DATA: begin              //接受读数据
                if (rvalid && rready) begin
                    response_rdata <= rdata;
                    state          <= ST_R_RESP;
                end
            end

            ST_R_RESP: begin              //通知CPU读完成
                state <= ST_IDLE;
            end

            ST_W_SEND: begin          //发送写地址和写数据
                if (aw_handshake)
                    aw_done <= 1'b1;
                if (w_handshake)
                    w_done <= 1'b1;
                if ((aw_done || aw_handshake) && (w_done || w_handshake))
                    state <= ST_W_DATA;
            end

            ST_W_DATA: begin           //等待写响应
                if (bvalid && bready)
                    state <= ST_W_RESP;
            end

            ST_W_RESP: begin         //通知 CPU 写完成
                state <= ST_IDLE;
            end

            default: state <= ST_IDLE;
        endcase
    end
end

endmodule
