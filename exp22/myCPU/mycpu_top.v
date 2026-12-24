// exp22：指令和数据分别经过 Cache 或非缓存旁路。
module mycpu_top(
    input  wire        aclk,
    input  wire        aresetn,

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

    input  wire [3:0]  rid,
    input  wire [31:0] rdata,
    input  wire [1:0]  rresp,
    input  wire        rlast,
    input  wire        rvalid,
    output wire        rready,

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

    output wire [3:0]  wid,
    output wire [31:0] wdata,
    output wire [3:0]  wstrb,
    output wire        wlast,
    output wire        wvalid,
    input  wire        wready,

    input  wire [3:0]  bid,
    input  wire [1:0]  bresp,
    input  wire        bvalid,
    output wire        bready,

    output wire [31:0] debug_wb_pc,
    output wire [3:0]  debug_wb_rf_we,
    output wire [4:0]  debug_wb_rf_wnum,
    output wire [31:0] debug_wb_rf_wdata
);

wire        inst_req;
wire [31:0] inst_addr;
wire [11:0] inst_vaddr_low;
wire [1:0]  inst_mat;
wire        inst_addr_ok;
wire        inst_data_ok;
wire [31:0] inst_rdata;

wire        data_req;
wire        data_wr;
wire [1:0]  data_size;
wire [3:0]  data_wstrb;
wire [31:0] data_addr;
wire [11:0] data_vaddr_low;
wire [1:0]  data_mat;
wire [31:0] data_wdata;
wire        data_addr_ok;
wire        data_data_ok;
wire [31:0] data_rdata;

//CPU流水线与异常控制
cpu_core u_cpu_core(
    .clk                (aclk),
    .resetn             (aresetn),
    .hw_int             (8'b0),
    .inst_sram_req      (inst_req),
    .inst_sram_wr       (),
    .inst_sram_size     (),
    .inst_sram_wstrb    (),
    .inst_sram_addr     (inst_addr),
    .inst_sram_vaddr_low(inst_vaddr_low),
    .inst_sram_mat      (inst_mat),
    .inst_sram_wdata    (),
    .inst_sram_addr_ok  (inst_addr_ok),
    .inst_sram_data_ok  (inst_data_ok),
    .inst_sram_rdata    (inst_rdata),
    .data_sram_req      (data_req),
    .data_sram_wr       (data_wr),
    .data_sram_size     (data_size),
    .data_sram_wstrb    (data_wstrb),
    .data_sram_addr     (data_addr),
    .data_sram_vaddr_low(data_vaddr_low),
    .data_sram_mat      (data_mat),
    .data_sram_wdata    (data_wdata),
    .data_sram_addr_ok  (data_addr_ok),
    .data_sram_data_ok  (data_data_ok),
    .data_sram_rdata    (data_rdata),
    .debug_wb_pc        (debug_wb_pc),
    .debug_wb_rf_we     (debug_wb_rf_we),
    .debug_wb_rf_wnum   (debug_wb_rf_wnum),
    .debug_wb_rf_wdata  (debug_wb_rf_wdata)
);

// MAT=01 is coherent cached. Other types go through a single-word bypass.
wire inst_cached = (inst_mat == 2'b01);
wire cache_addr_ok, cache_data_ok;
wire [31:0] cache_rdata;
wire cache_rd_req;
wire [2:0] cache_rd_type;
wire [31:0] cache_rd_addr;
wire inst_bus_rdy, inst_ret_valid, inst_ret_last;
wire [31:0] inst_ret_data;
wire inst_bus_req = cache_rd_req || (inst_req && !inst_cached);
reg inst_bus_cached;

always @(posedge aclk) begin
    if (!aresetn)
        inst_bus_cached <= 1'b0;
    else if (inst_bus_req && inst_bus_rdy)
        inst_bus_cached <= cache_rd_req;
end

wire bypass_data_ok = inst_ret_valid && inst_ret_last && !inst_bus_cached;
assign inst_addr_ok = inst_cached ? cache_addr_ok : (inst_bus_rdy && !cache_rd_req);
assign inst_data_ok = cache_data_ok || bypass_data_ok;
assign inst_rdata = cache_data_ok ? cache_rdata : inst_ret_data;

cache u_icache (
    .clk(aclk), .resetn(aresetn), .valid(inst_req && inst_cached), .op(1'b0),
    .index(inst_vaddr_low[11:4]), .tag(inst_addr[31:12]), .offset(inst_vaddr_low[3:0]),
    .wstrb(4'b0), .wdata(32'b0),
    .idle(), .addr_ok(cache_addr_ok), .data_ok(cache_data_ok), .rdata(cache_rdata),
    .rd_req(cache_rd_req), .rd_type(cache_rd_type), .rd_addr(cache_rd_addr), .rd_rdy(inst_bus_rdy),
    .ret_valid(inst_ret_valid && inst_bus_cached), .ret_last(inst_ret_last), .ret_data(inst_ret_data),
    .wr_req(), .wr_type(), .wr_addr(), .wr_wstrb(), .wr_data(), .wr_rdy(1'b1)
);

//dcache接口信号定义
wire data_cached = (data_mat == 2'b01);
wire dcache_idle, dcache_addr_ok, dcache_data_ok;
wire [31:0] dcache_rdata;
wire dcache_rd_req, dcache_wr_req;
wire [2:0] dcache_rd_type, dcache_wr_type;
wire [31:0] dcache_rd_addr, dcache_wr_addr;
wire [3:0] dcache_wr_wstrb;
wire [127:0] dcache_wr_data;

//数据访存请求选择与 AXI 响应信号
wire data_bus_rdy, data_ret_valid, data_ret_last, data_write_done;
wire [31:0] data_ret_data;
// A cached store can retire before its refill or buffered write completes.
wire data_bypass_req = data_req && !data_cached && dcache_idle;
wire data_bus_from_cache = dcache_wr_req || dcache_rd_req;
wire data_bus_req = data_bus_from_cache || data_bypass_req;
reg data_bus_cached;

always @(posedge aclk) begin
    if (!aresetn)
        data_bus_cached <= 1'b0;
    else if (data_bus_req && data_bus_rdy)
        data_bus_cached <= data_bus_from_cache;
end

assign data_addr_ok = data_cached ? dcache_addr_ok
                                 : (dcache_idle && data_bus_rdy && !data_bus_from_cache);
assign data_data_ok = dcache_data_ok
                   || (!data_bus_cached && (data_ret_last || data_write_done));
assign data_rdata = dcache_data_ok ? dcache_rdata : data_ret_data;

cache u_dcache (
    .clk(aclk), .resetn(aresetn), .valid(data_req && data_cached), .op(data_wr),
    .index(data_vaddr_low[11:4]), .tag(data_addr[31:12]), .offset(data_vaddr_low[3:0]),
    .wstrb(data_wstrb), .wdata(data_wdata),
    .idle(dcache_idle), .addr_ok(dcache_addr_ok), .data_ok(dcache_data_ok), .rdata(dcache_rdata),
    .rd_req(dcache_rd_req), .rd_type(dcache_rd_type), .rd_addr(dcache_rd_addr),
    .rd_rdy(data_bus_rdy && !dcache_wr_req),
    .ret_valid(data_ret_valid && data_bus_cached), .ret_last(data_ret_last), .ret_data(data_ret_data),
    .wr_req(dcache_wr_req), .wr_type(dcache_wr_type), .wr_addr(dcache_wr_addr),
    .wr_wstrb(dcache_wr_wstrb), .wr_data(dcache_wr_data), .wr_rdy(data_bus_rdy)
);

// 数据总线事务优先于取指，写回优先于新行读取。
sram_axi_bridge u_sram_axi_bridge(
    .aclk          (aclk),
    .aresetn       (aresetn),
    .inst_rd_req   (inst_bus_req),
    .inst_rd_type  (cache_rd_req ? cache_rd_type : 3'b010),
    .inst_rd_addr  (cache_rd_req ? cache_rd_addr : inst_addr),
    .inst_rd_rdy   (inst_bus_rdy),
    .inst_ret_valid(inst_ret_valid),
    .inst_ret_last (inst_ret_last),
    .inst_ret_data (inst_ret_data),
    .data_req      (data_bus_req),
    .data_wr       (dcache_wr_req || (!dcache_rd_req && data_wr)),
    .data_type     (dcache_wr_req ? dcache_wr_type : dcache_rd_req ? dcache_rd_type : {1'b0, data_size}),
    .data_wstrb    (dcache_wr_req ? dcache_wr_wstrb : data_wstrb),
    .data_addr     (dcache_wr_req ? dcache_wr_addr : dcache_rd_req ? dcache_rd_addr : data_addr),
    .data_wdata    (dcache_wr_req ? dcache_wr_data : {96'b0, data_wdata}),
    .data_rdy      (data_bus_rdy),
    .data_ret_valid(data_ret_valid),
    .data_ret_last (data_ret_last),
    .data_write_done(data_write_done),
    .data_rdata    (data_ret_data),
    .arid          (arid),
    .araddr        (araddr),
    .arlen         (arlen),
    .arsize        (arsize),
    .arburst       (arburst),
    .arlock        (arlock),
    .arcache       (arcache),
    .arprot        (arprot),
    .arvalid       (arvalid),
    .arready       (arready),
    .rid           (rid),
    .rdata         (rdata),
    .rresp         (rresp),
    .rlast         (rlast),
    .rvalid        (rvalid),
    .rready        (rready),
    .awid          (awid),
    .awaddr        (awaddr),
    .awlen         (awlen),
    .awsize        (awsize),
    .awburst       (awburst),
    .awlock        (awlock),
    .awcache       (awcache),
    .awprot        (awprot),
    .awvalid       (awvalid),
    .awready       (awready),
    .wid           (wid),
    .wdata         (wdata),
    .wstrb         (wstrb),
    .wlast         (wlast),
    .wvalid        (wvalid),
    .wready        (wready),
    .bid           (bid),
    .bresp         (bresp),
    .bvalid        (bvalid),
    .bready        (bready)
);

endmodule
