module mycpu_top(
    input  wire        clk,
    input  wire        resetn,
    input  wire [7:0]  hw_int, //八路硬件中断输入，高电平有效
    // inst SRAM-like interface
    output wire        inst_sram_req,
    output wire        inst_sram_wr,
    output wire [1:0]  inst_sram_size,
    output wire [3:0]  inst_sram_wstrb,
    output wire [31:0] inst_sram_addr,
    output wire [31:0] inst_sram_wdata,
    input  wire        inst_sram_addr_ok,
    input  wire        inst_sram_data_ok,
    input  wire [31:0] inst_sram_rdata,
    // data SRAM-like interface
    output wire        data_sram_req,
    output wire        data_sram_wr,
    output wire [1:0]  data_sram_size,
    output wire [3:0]  data_sram_wstrb,
    output wire [31:0] data_sram_addr,
    output wire [31:0] data_sram_wdata,
    input  wire        data_sram_addr_ok,
    input  wire        data_sram_data_ok,
    input  wire [31:0] data_sram_rdata,
    // trace debug interface
    output wire [31:0] debug_wb_pc,
    output wire [ 3:0] debug_wb_rf_we,
    output wire [ 4:0] debug_wb_rf_wnum,
    output wire [31:0] debug_wb_rf_wdata
);
reg         reset;
always @(posedge clk) reset <= ~resetn;

reg         valid;
always @(posedge clk) begin
    if (reset) begin
        valid <= 1'b0;
    end
    else begin
        valid <= 1'b1;
    end
end

wire [31:0] seq_pc;
wire [31:0] nextpc;
wire        br_taken;
wire [31:0] br_target;
wire        stall;
wire        div_busy;   //exp10：EX段除法未完成（EX段阻塞，MEM/WB正常流走）
wire        mem_busy;   //exp14：MEM段等待类SRAM数据响应
reg  [31:0] pc;
reg  [31:0] id_pc;
reg  [31:0] id_inst;

wire [11:0] alu_op;
wire        load_op;
wire        src1_is_pc;
wire        src2_is_imm;
wire        res_from_mem;
wire        dst_is_r1;
wire        gr_we;
wire        mem_we;
wire        src_reg_is_rd;
wire [4: 0] dest;
wire [31:0] rj_value;
wire [31:0] rkd_value;
wire [31:0] imm;
wire [31:0] br_offs;
wire [31:0] jirl_offs;

wire [ 5:0] op_31_26;
wire [ 3:0] op_25_22;
wire [ 1:0] op_21_20;
wire [ 4:0] op_19_15;
wire [ 4:0] rd;
wire [ 4:0] rj;
wire [ 4:0] rk;
wire [11:0] i12;
wire [19:0] i20;
wire [15:0] i16;
wire [25:0] i26;

wire [63:0] op_31_26_d;
wire [15:0] op_25_22_d;
wire [ 3:0] op_21_20_d;
wire [31:0] op_19_15_d;

wire        inst_add_w;
wire        inst_sub_w;
wire        inst_slt;
wire        inst_sltu;
wire        inst_nor;
wire        inst_and;
wire        inst_or;
wire        inst_xor;
wire        inst_slli_w;
wire        inst_srli_w;
wire        inst_srai_w;
wire        inst_addi_w;
wire        inst_ld_w;
wire        inst_st_w;
wire        inst_jirl;
wire        inst_b;
wire        inst_bl;
wire        inst_beq;
wire        inst_bne;
wire        inst_lu12i_w;
//exp10新增：算术逻辑运算类指令
wire        inst_slti;
wire        inst_sltui;
wire        inst_andi;
wire        inst_ori;
wire        inst_xori;
wire        inst_sll_w;
wire        inst_srl_w;
wire        inst_sra_w;
wire        inst_pcaddu12i;
//exp10新增：乘除法运算类指令
wire        inst_mul_w;
wire        inst_mulh_w;
wire        inst_mulh_wu;
wire        inst_div_w;
wire        inst_div_wu;
wire        inst_mod_w;
wire        inst_mod_wu;
//exp11新增：转移指令
wire        inst_blt;
wire        inst_bge;
wire        inst_bltu;
wire        inst_bgeu;
//exp11新增：访存指令
wire        inst_ld_b;
wire        inst_ld_h;
wire        inst_ld_bu;
wire        inst_ld_hu;
wire        inst_st_b;
wire        inst_st_h;

wire        need_ui5;
wire        need_si12;
wire        need_ui12;
wire        need_si16;
wire        need_si20;
wire        need_si26;
wire        src2_is_4;

//exp10新增：乘除法流水控制标志（ID级组合）
wire        is_mul;         //乘法指令（EX级组合完成）
wire        is_div;         //除法指令（EX段阻塞至完成）
wire        is_mod;         //mod指令（除法结果选余数）
wire        div_signed;     //有符号除法
wire        mul_signed;     //有符号乘法（仅mulh.w需要，mul.w低32位与符号无关）
wire        mul_hi;         //取乘积高32位（mulh.w/mulh.wu）
//exp11新增：访存类型标志（ID级组合，随流水传递至MEM/WB）
wire [1:0]  mem_size;       //访存位宽：00=字(ld.w/st.w) 01=字节 10=半字
wire        mem_sign;       //load结果符号扩展（ld.b/ld.h），ld.bu/ld.hu零扩展

wire [ 4:0] rf_raddr1;
wire [31:0] rf_rdata1;
wire [ 4:0] rf_raddr2;
wire [31:0] rf_rdata2;
wire        rf_we   ;
wire [ 4:0] rf_waddr;
wire [31:0] rf_wdata;

wire [31:0] alu_src1   ;
wire [31:0] alu_src2   ;
wire [31:0] alu_result ;

wire [31:0] mem_result;

/* answer
 * bug：final_result未定义
 */
wire [31:0] final_result;

reg [31:0] ex_pc;
reg        ex_mem_we;
reg [1:0]  ex_mem_size;     //访存位宽：00=字 01=字节 10=半字
reg ex_res_from_mem;
//========== exp13新增：异常与中断控制 ==========
reg [31:0] w_pc;
wire wb_ex, ertn_flush, pipeline_flush;
wire [31:0] csr_rvalue, ex_entry, ex_return;
wire [31:0] flush_target = wb_ex ? ex_entry : ex_return;
wire has_int;
wire inst_csrrd, inst_csrwr, inst_csrxchg, inst_csr, inst_syscall, inst_ertn;
//异常和计时器指令译码
wire inst_break = id_inst[31:15] == 17'h54;
wire inst_rdcntid = id_inst[31:10] == 22'h18 && rd == 0;
wire inst_rdcntvl = id_inst[31:10] == 22'h18 && rj == 0 && !inst_rdcntid;
wire inst_rdcntvh = id_inst[31:10] == 22'h19 && rj == 0;
assign inst_csr = id_inst[31:24] == 8'h04;
assign inst_csrrd = inst_csr && rj == 0;
assign inst_csrwr = inst_csr && rj == 1;
assign inst_csrxchg = inst_csr && rj != 0 && rj != 1;
assign inst_syscall = id_inst[31:15] == 17'h56;
assign inst_ertn = id_inst == 32'h06483800;
reg id_valid, ex_valid, m_valid, w_valid;
// ID段异常判断集中在译码器模块中，顶层仅连接译码结果和异常流水信息。
wire [63:0] id_decoded_inst = {
    inst_add_w, inst_sub_w, inst_slt, inst_sltu, inst_nor,
    inst_and, inst_or, inst_xor, inst_slli_w, inst_srli_w, inst_srai_w,
    inst_addi_w, inst_ld_w, inst_st_w, inst_jirl, inst_b, inst_bl,
    inst_beq, inst_bne, inst_lu12i_w, inst_slti, inst_sltui, inst_andi,
    inst_ori, inst_xori, inst_sll_w, inst_srl_w, inst_sra_w, inst_pcaddu12i,
    inst_mul_w, inst_mulh_w, inst_mulh_wu, inst_div_w, inst_div_wu,
    inst_mod_w, inst_mod_wu, inst_blt, inst_bge, inst_bltu, inst_bgeu,
    inst_ld_b, inst_ld_h, inst_ld_bu, inst_ld_hu, inst_st_b, inst_st_h,
    inst_csr, inst_syscall, inst_break, inst_ertn,
    inst_rdcntid, inst_rdcntvl, inst_rdcntvh
};
wire inst_known;
wire id_adef;
wire id_exception;
wire [5:0] id_ecode;
id_exception_decoder u_id_exception_decoder(
    .decoded_inst (id_decoded_inst),
    .id_pc        (id_pc),
    .id_valid     (id_valid),
    .has_int      (has_int),
    .inst_syscall (inst_syscall),
    .inst_break   (inst_break),
    .inst_known   (inst_known),
    .id_adef      (id_adef),
    .id_exception (id_exception),
    .id_ecode     (id_ecode)
);
reg ex_exception, m_exception, w_exception;
reg [5:0] ex_ecode, m_ecode, w_ecode;
reg [31:0] m_badv, w_badv;
reg ex_csr, ex_csr_we, ex_ertn, m_csr, m_csr_we, m_ertn, w_csr, w_csr_we, w_ertn;
reg [13:0] ex_csr_num, m_csr_num, w_csr_num;
reg [31:0] ex_csr_mask, ex_csr_value, m_csr_mask, m_csr_value, w_csr_mask, w_csr_value;
reg ex_rdcntvl, ex_rdcntvh;
reg [63:0] stable_counter; //64位计时器
always @(posedge clk) begin
    if (reset) stable_counter <= 0;
    else stable_counter <= stable_counter + 1'b1;
end
//EX段检查访存地址对齐
wire ex_ale = ex_valid && (ex_mem_we || ex_res_from_mem) &&
             ((ex_mem_size == 0 && |alu_result[1:0]) ||
              (ex_mem_size == 2 && alu_result[0]));
wire ex_fault = ex_exception || ex_ale;
assign wb_ex = w_valid && w_exception && !reset;
assign ertn_flush = w_valid && w_ertn && !wb_ex && !reset;
assign pipeline_flush = wb_ex | ertn_flush;
csr u_csr(
    .clk(clk), .reset(reset), .num(w_csr_num),
    .we(w_valid && w_csr_we && !pipeline_flush && !reset),
    .wmask(w_csr_mask), .wvalue(w_csr_value), .rvalue(csr_rvalue),
    .wb_ex(wb_ex), .ertn_flush(ertn_flush), .wb_pc(w_pc),
    .wb_ecode(w_ecode), .wb_badv(w_badv), .hw_int(hw_int), .has_int(has_int),
    .ex_entry(ex_entry), .ex_return(ex_return)
);
//异常和CSR信息随流水线传递，气泡由valid标记
always @(posedge clk) begin
    if (reset || pipeline_flush) begin
        ex_valid <= 0; ex_exception <= 0; ex_ecode <= 0;
        ex_csr <= 0; ex_csr_we <= 0; ex_ertn <= 0;
        ex_csr_num <= 0; ex_csr_mask <= 0; ex_csr_value <= 0;
        ex_rdcntvl <= 0; ex_rdcntvh <= 0;
    end else if (mem_busy) begin
        // Older memory transaction owns the pipeline; retain the younger EX entry.
    end else if (!div_busy) begin
        ex_valid <= id_valid && !stall;
        ex_exception <= !stall && id_exception;
        ex_ecode <= id_ecode;
        ex_csr <= !stall && (inst_csr || inst_rdcntid);
        ex_csr_we <= !stall && (inst_csrwr || inst_csrxchg);
        ex_ertn <= !stall && inst_ertn;
        ex_csr_num <= inst_rdcntid ? 14'h040 : id_inst[23:10];
        ex_csr_mask <= inst_csrwr ? 32'hffffffff : rj_value;
        ex_csr_value <= rkd_value;
        ex_rdcntvl <= !stall && inst_rdcntvl;
        ex_rdcntvh <= !stall && inst_rdcntvh;
    end
    if (reset || pipeline_flush) begin
        m_valid <= 0; m_exception <= 0; m_ecode <= 0; m_badv <= 0;
        m_csr <= 0; m_csr_we <= 0; m_ertn <= 0;
        m_csr_num <= 0; m_csr_mask <= 0; m_csr_value <= 0;
    end else if (mem_busy) begin
        // Keep the outstanding memory instruction and its exception metadata.
    end else if (div_busy) begin
        m_valid <= 0; m_exception <= 0; m_ecode <= 0; m_badv <= 0;
        m_csr <= 0; m_csr_we <= 0; m_ertn <= 0;
        m_csr_num <= 0; m_csr_mask <= 0; m_csr_value <= 0;
    end else begin
        m_valid <= ex_valid; m_exception <= ex_fault;
        m_ecode <= ex_exception ? ex_ecode : 6'h09;
        m_badv <= ex_exception ? ex_pc : alu_result;
        m_csr <= ex_csr; m_csr_we <= ex_csr_we; m_ertn <= ex_ertn;
        m_csr_num <= ex_csr_num; m_csr_mask <= ex_csr_mask; m_csr_value <= ex_csr_value;
    end
    if (reset || pipeline_flush) begin
        w_valid <= 0; w_exception <= 0; w_ecode <= 0; w_badv <= 0;
        w_csr <= 0; w_csr_we <= 0; w_ertn <= 0;
        w_csr_num <= 0; w_csr_mask <= 0; w_csr_value <= 0;
    end else if (mem_busy) begin
        // The previous WB entry commits once; insert bubbles while MEM waits.
        w_valid <= 0; w_exception <= 0; w_ecode <= 0; w_badv <= 0;
        w_csr <= 0; w_csr_we <= 0; w_ertn <= 0;
        w_csr_num <= 0; w_csr_mask <= 0; w_csr_value <= 0;
    end else begin
        w_valid <= m_valid; w_exception <= m_exception;
        w_ecode <= m_ecode; w_badv <= m_badv;
        w_csr <= m_csr; w_csr_we <= m_csr_we; w_ertn <= m_ertn;
        w_csr_num <= m_csr_num; w_csr_mask <= m_csr_mask; w_csr_value <= m_csr_value;
    end
end

//========== exp14：类SRAM取指前端 ==========
// 保守地只允许一个未完成取指事务。返回的指令先进入单项缓存，再送入ID级；
// 因而ID阻塞时不会丢失仅维持一拍的data_ok/rdata。
reg         if_waiting;
reg  [31:0] if_waiting_pc;
reg         if_discard;
reg         if_buffer_valid;
reg  [31:0] if_buffer_pc;
reg  [31:0] if_buffer_inst;

wire id_ready_go = !stall && !div_busy && !mem_busy;
wire id_allowin  = !id_valid || id_ready_go;
wire fetch_idle  = !if_waiting && !if_buffer_valid;
wire [31:0] fetch_addr = br_taken ? br_target : pc;

assign seq_pc           = pc + 32'd4;
assign nextpc           = br_taken ? br_target : seq_pc;
assign inst_sram_req    = valid && fetch_idle && id_allowin
                        && !pipeline_flush && !reset;
assign inst_sram_wr     = 1'b0;
assign inst_sram_size   = 2'b10;
assign inst_sram_wstrb  = 4'b0000;
assign inst_sram_addr   = fetch_addr;
assign inst_sram_wdata  = 32'b0;

always @(posedge clk) begin
    if (reset) begin
        pc              <= 32'h1c000000;
        if_waiting      <= 1'b0;
        if_waiting_pc   <= 32'h1c000000;
        if_discard      <= 1'b0;
        if_buffer_valid <= 1'b0;
        if_buffer_pc    <= 32'h1c000000;
        if_buffer_inst  <= 32'b0;
    end else begin
        // A redirect invalidates every younger buffered instruction.  An
        // already accepted request cannot be withdrawn, so discard its reply.
        if (pipeline_flush) begin
            pc              <= flush_target;
            if_buffer_valid <= 1'b0;
            if (if_waiting && !inst_sram_data_ok)
                if_discard <= 1'b1;
        end else if (br_taken) begin
            // With the one-request policy there is no older outstanding fetch
            // when a branch in ID is resolved; issue/latch the target directly.
            pc <= (inst_sram_req && inst_sram_addr_ok)
                ? br_target + 32'd4 : br_target;
            if_buffer_valid <= 1'b0;
        end else if (inst_sram_req && inst_sram_addr_ok) begin
            pc <= fetch_addr + 32'd4;
        end

        if (inst_sram_req && inst_sram_addr_ok) begin
            if_waiting    <= 1'b1;
            if_waiting_pc <= fetch_addr;
        end

        if (if_waiting && inst_sram_data_ok) begin
            if_waiting <= 1'b0;
            if_discard <= 1'b0;
            if (!if_discard && !pipeline_flush) begin
                if_buffer_valid <= 1'b1;
                if_buffer_pc    <= if_waiting_pc;
                if_buffer_inst  <= inst_sram_rdata;
            end
        end

        if (id_ready_go && if_buffer_valid && !pipeline_flush) begin
            if_buffer_valid <= 1'b0;
        end
    end
end

always @(posedge clk) begin
    if (reset || pipeline_flush) begin
        id_valid <= 1'b0;
        id_pc    <= 32'h1c000000;
        id_inst  <= 32'b0;
    end else if (id_ready_go) begin
        id_valid <= if_buffer_valid;
        if (if_buffer_valid) begin
            id_pc   <= if_buffer_pc;
            id_inst <= if_buffer_inst;
        end else begin
            id_pc   <= 32'h1c000000;
            id_inst <= 32'b0;
        end
    end
end

assign op_31_26  = id_inst[31:26];
assign op_25_22  = id_inst[25:22];
assign op_21_20  = id_inst[21:20];
assign op_19_15  = id_inst[19:15];

assign rd   = id_inst[ 4: 0];
assign rj   = id_inst[ 9: 5];
assign rk   = id_inst[14:10];

assign i12  = id_inst[21:10];
assign i20  = id_inst[24: 5];
assign i16  = id_inst[25:10];
assign i26  = {id_inst[ 9: 0], id_inst[25:10]};

decoder_6_64 u_dec0(.in(op_31_26 ), .out(op_31_26_d ));
decoder_4_16 u_dec1(.in(op_25_22 ), .out(op_25_22_d ));
decoder_2_4  u_dec2(.in(op_21_20 ), .out(op_21_20_d ));
decoder_5_32 u_dec3(.in(op_19_15 ), .out(op_19_15_d ));

assign inst_add_w  = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h00];
assign inst_sub_w  = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h02];
assign inst_slt    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h04];
assign inst_sltu   = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h05];
assign inst_nor    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h08];
assign inst_and    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h09];
assign inst_or     = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h0a];
assign inst_xor    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h0b];
assign inst_slli_w = op_31_26_d[6'h00] & op_25_22_d[4'h1] & op_21_20_d[2'h0] & op_19_15_d[5'h01];
assign inst_srli_w = op_31_26_d[6'h00] & op_25_22_d[4'h1] & op_21_20_d[2'h0] & op_19_15_d[5'h09];
assign inst_srai_w = op_31_26_d[6'h00] & op_25_22_d[4'h1] & op_21_20_d[2'h0] & op_19_15_d[5'h11];
assign inst_addi_w = op_31_26_d[6'h00] & op_25_22_d[4'ha];
assign inst_ld_w   = op_31_26_d[6'h0a] & op_25_22_d[4'h2];
assign inst_st_w   = op_31_26_d[6'h0a] & op_25_22_d[4'h6];
assign inst_jirl   = op_31_26_d[6'h13];
assign inst_b      = op_31_26_d[6'h14];
assign inst_bl     = op_31_26_d[6'h15];
assign inst_beq    = op_31_26_d[6'h16];
assign inst_bne    = op_31_26_d[6'h17];
assign inst_lu12i_w= op_31_26_d[6'h05] & ~id_inst[25];

//exp10新增指令译码（编码依据func/obj/test.s反汇编验证）
//算术逻辑运算类：op_31_26=0的I型（op_25_22区分）与R型（op_21_20/op_19_15区分）
assign inst_slti     = op_31_26_d[6'h00] & op_25_22_d[4'h8];
assign inst_sltui    = op_31_26_d[6'h00] & op_25_22_d[4'h9];
assign inst_andi     = op_31_26_d[6'h00] & op_25_22_d[4'hd];
assign inst_ori      = op_31_26_d[6'h00] & op_25_22_d[4'he];
assign inst_xori     = op_31_26_d[6'h00] & op_25_22_d[4'hf];
//变量移位：R型，op_21_20=2'h1的算术空间（区别于slli.w族的op_25_22=1、op_21_20=0）
assign inst_sll_w    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h0e];
assign inst_srl_w    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h0f];
assign inst_sra_w    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h10];
assign inst_pcaddu12i= op_31_26_d[6'h07] & ~id_inst[25];
//乘除法：mul族op_21_20=2'h1，div族op_21_20=2'h2
assign inst_mul_w    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h18];
assign inst_mulh_w   = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h19];
assign inst_mulh_wu  = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h1a];
assign inst_div_w    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h2] & op_19_15_d[5'h00];
assign inst_div_wu   = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h2] & op_19_15_d[5'h02];
assign inst_mod_w    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h2] & op_19_15_d[5'h01];
assign inst_mod_wu   = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h2] & op_19_15_d[5'h03];

//exp11新增指令译码（编码依据func/obj/test.s反汇编验证）
//转移：blt/bge/bltu/bgeu，op_31_26=0x18~0x1b，比较rj与rd
assign inst_blt      = op_31_26_d[6'h18];
assign inst_bge      = op_31_26_d[6'h19];
assign inst_bltu     = op_31_26_d[6'h1a];
assign inst_bgeu     = op_31_26_d[6'h1b];
//访存：op_31_26=0x0a，op_25_22区分（ld.w=2/st.w=6已实现）：
//ld.b=0/ld.h=1/ld.bu=8/ld.hu=9/st.b=4/st.h=5
assign inst_ld_b     = op_31_26_d[6'h0a] & op_25_22_d[4'h0];
assign inst_ld_h     = op_31_26_d[6'h0a] & op_25_22_d[4'h1];
assign inst_ld_bu    = op_31_26_d[6'h0a] & op_25_22_d[4'h8];
assign inst_ld_hu    = op_31_26_d[6'h0a] & op_25_22_d[4'h9];
assign inst_st_b     = op_31_26_d[6'h0a] & op_25_22_d[4'h4];
assign inst_st_h     = op_31_26_d[6'h0a] & op_25_22_d[4'h5];

assign alu_op[ 0] = inst_add_w | inst_addi_w | inst_ld_w | inst_st_w
                    //exp11：新增load/store复用加法计算访存地址
                    | inst_ld_b | inst_ld_h | inst_ld_bu | inst_ld_hu
                    | inst_st_b | inst_st_h
                    | inst_jirl | inst_bl | inst_pcaddu12i;   //pcaddu12i: pc+si20<<12
assign alu_op[ 1] = inst_sub_w;
assign alu_op[ 2] = inst_slt  | inst_slti;          //slti复用有符号比较
assign alu_op[ 3] = inst_sltu | inst_sltui;         //sltui复用无符号比较
assign alu_op[ 4] = inst_and  | inst_andi;
assign alu_op[ 5] = inst_nor;
assign alu_op[ 6] = inst_or   | inst_ori;
assign alu_op[ 7] = inst_xor  | inst_xori;
assign alu_op[ 8] = inst_slli_w | inst_sll_w;       //变量移位复用移位器，src2来自rk
assign alu_op[ 9] = inst_srli_w | inst_srl_w;
assign alu_op[10] = inst_srai_w | inst_sra_w;
assign alu_op[11] = inst_lu12i_w;

assign need_ui5   =  inst_slli_w | inst_srli_w | inst_srai_w;
assign need_si12  =  inst_addi_w | inst_ld_w | inst_st_w
                   | inst_slti | inst_sltui        //slti/sltui用si12符号扩展
                   //exp11：新增load/store同样用si12符号扩展作地址偏移
                   | inst_ld_b | inst_ld_h | inst_ld_bu | inst_ld_hu
                   | inst_st_b | inst_st_h;
assign need_ui12  =  inst_andi | inst_ori | inst_xori;  //ui12零扩展
//exp11：新转移指令用si16<<2作相对偏移
assign need_si16  =  inst_jirl | inst_beq | inst_bne
                   | inst_blt | inst_bge | inst_bltu | inst_bgeu;
assign need_si20  =  inst_lu12i_w | inst_pcaddu12i;
assign need_si26  =  inst_b | inst_bl;
assign src2_is_4  =  inst_jirl | inst_bl;

assign imm = src2_is_4 ? 32'h4                      :
             need_si20 ? {i20[19:0], 12'b0}         :
             need_ui12 ? {20'b0, i12[11:0]}         :
/*need_ui5 || need_si12*/{{20{i12[11]}}, i12[11:0]} ;

assign br_offs = need_si26 ? {{ 4{i26[25]}}, i26[25:0], 2'b0} :
                             {{14{i16[15]}}, i16[15:0], 2'b0} ;

assign jirl_offs = {{14{i16[15]}}, i16[15:0], 2'b0};

//exp11：新转移指令比较rj与rd、新store数据来自rd
//exp12：CSR写数据来自原rd，复用第二读端口；csrxchg掩码来自第一读端口rj
assign src_reg_is_rd = inst_csrwr | inst_csrxchg | inst_beq | inst_bne | inst_st_w
                    | inst_blt | inst_bge | inst_bltu | inst_bgeu
                    | inst_st_b | inst_st_h;

assign src1_is_pc    = inst_jirl | inst_bl | inst_pcaddu12i;

assign src2_is_imm   = inst_slli_w |
                       inst_srli_w |
                       inst_srai_w |
                       inst_addi_w |
                       inst_ld_w   |
                       inst_st_w   |
                       inst_lu12i_w|
                       inst_jirl   |
                       inst_bl     |
                       //exp10新增：I型算逻指令与pcaddu12i用立即数；
                       //变量移位、乘除法用寄存器rk，不在此列
                       inst_slti   |
                       inst_sltui  |
                       inst_andi   |
                       inst_ori    |
                       inst_xori   |
                       inst_pcaddu12i |
                       //exp11：新增load/store用立即数作地址偏移
                       inst_ld_b   |
                       inst_ld_h   |
                       inst_ld_bu  |
                       inst_ld_hu  |
                       inst_st_b   |
                       inst_st_h;

//exp11：新增load指令结果均来自内存
assign res_from_mem  = inst_ld_w | inst_ld_b | inst_ld_h | inst_ld_bu | inst_ld_hu;
assign dst_is_r1     = inst_bl;
/* answer
 * bug：inst_bl需要写回通用寄存器堆
 */
//exp11：新store与新转移指令均不写回通用寄存器
//exp12：syscall和ertn不写通用寄存器；三种CSR指令均将CSR旧值写回rd
assign gr_we         = ~inst_st_w & ~inst_st_b & ~inst_st_h
                     & ~inst_beq & ~inst_bne & ~inst_b
                     & ~inst_blt & ~inst_bge & ~inst_bltu & ~inst_bgeu
                     & ~inst_syscall & ~inst_ertn;
assign mem_we        = inst_st_w | inst_st_b | inst_st_h;
assign dest          = inst_rdcntid ? rj : (dst_is_r1 ? 5'd1 : rd);

//exp10新增：乘除法标志（乘除法指令均写回通用寄存器堆，gr_we天然为1）
assign is_mul       = inst_mul_w | inst_mulh_w | inst_mulh_wu;
assign is_div       = inst_div_w | inst_div_wu | inst_mod_w | inst_mod_wu;
assign is_mod       = inst_mod_w | inst_mod_wu;
assign div_signed   = inst_div_w | inst_mod_w;       //div.w/mod.w有符号
assign mul_signed   = inst_mulh_w;                   //仅mulh.w需有符号扩展
assign mul_hi       = inst_mulh_w | inst_mulh_wu;    //取乘积高32位

//exp11新增：访存类型（ID级组合，随流水传递至MEM/WB）
//字节/半字标志供MEM段store字节写使能与写数据复制、WB段load选择扩展使用
assign mem_size     = (inst_ld_b | inst_ld_bu | inst_st_b) ? 2'b01 :
                      (inst_ld_h | inst_ld_hu | inst_st_h) ? 2'b10 :
                                                              2'b00;
assign mem_sign     = inst_ld_b | inst_ld_h;           //符号扩展装载

assign rf_raddr1 = rj;
assign rf_raddr2 = src_reg_is_rd ? rd :rk;
regfile u_regfile(
    .clk    (clk      ),
    .raddr1 (rf_raddr1),
    .rdata1 (rf_rdata1),
    .raddr2 (rf_raddr2),
    .rdata2 (rf_rdata2),
    .we     (rf_we    ),
    .waddr  (rf_waddr ),
    .wdata  (rf_wdata )
    );

//rj_value/rkd_value由文件末尾的"数据前递"逻辑驱动：
//EX/MEM/WB级已产生的结果优先于寄存器堆读出值送入ID级操作数入口

wire rj_eq_rd;  //soc顶层泄漏default_nettype none，须显式声明
assign rj_eq_rd = (rj_value == rkd_value);
//exp11新增：rj与rd的大小比较（blt/bge有符号，bltu/bgeu无符号）
//bge/bgeu通过取反复用（rj>=rd 等价于 !(rj<rd)）
wire rj_lt_rd_s;
wire rj_lt_rd_u;
assign rj_lt_rd_u = rj_value < rkd_value;
//exp12：符号不同时负数更小，符号相同时复用无符号比较结果
assign rj_lt_rd_s = (rj_value[31] ^ rkd_value[31]) ? rj_value[31] : rj_lt_rd_u;
//阻塞期间源操作数未就绪，分支暂不解析，防止用旧值改写PC
//除法冻结期间ID操作数的前递源仍在变化（EX级alu_result为除法垃圾值），
//同样不能解析分支；且防止br_taken_r在冻结期间累积造成解冻后多冲刷一拍
//exp12：WB冲刷当拍禁止ID段年轻分支解析，由异常/返回目标统一控制PC
assign br_taken = (   inst_beq  &&  rj_eq_rd
                   || inst_bne  && !rj_eq_rd
                   //exp11新增：blt/bge/bltu/bgeu转移条件
                   || inst_blt  &&  rj_lt_rd_s
                   || inst_bge  && !rj_lt_rd_s
                   || inst_bltu &&  rj_lt_rd_u
                   || inst_bgeu && !rj_lt_rd_u
                   || inst_jirl
                   || inst_bl
                   || inst_b
                  ) && id_valid && !id_exception && !stall && !div_busy
                    && !mem_busy && !pipeline_flush;
//分支在ID段解析，此时pc已前进，须用id_pc
//exp11：新转移指令与beq族同样为PC相对偏移（br_offs由need_si26/need_si16选出）
assign br_target = (inst_beq || inst_bne || inst_bl || inst_b
                    || inst_blt || inst_bge || inst_bltu || inst_bgeu) ? (id_pc + br_offs) :
                                                   /*inst_jirl*/ (rj_value + jirl_offs);

//ID/EX流水寄存器
//exp12：pipeline_flush与复位一样清除执行控制，且优先于除法冻结，取消年轻EX指令
reg [31:0] ex_imm;
reg [31:0] ex_rj_value;
reg [31:0] ex_rkd_value;
reg [11:0] ex_alu_op;
reg        ex_src1_is_pc;
reg        ex_src2_is_imm;
reg        ex_gr_we;
reg [ 4:0] ex_dest;
//exp10新增：乘除法标志
reg        ex_is_mul;       //EX段为乘法（当拍从mul_result选出结果）
reg        ex_is_div;       //EX段为除法（阻塞至div_complete）
reg        ex_is_mod;       //除法结果选余数（mod指令）
reg        ex_div_signed;   //有符号除法
reg        ex_mul_signed;   //有符号乘法
reg        ex_mul_hi;       //取乘积高32位
//exp11新增：访存类型
reg        ex_mem_sign;     //load符号扩展

always @(posedge clk) begin
    if (reset || pipeline_flush) begin
        ex_pc <= 32'h1c000000; ex_imm <= 32'h0;
        ex_rj_value <= 32'h0; ex_rkd_value <= 32'h0;
        ex_alu_op <= 12'h0;
        ex_src1_is_pc <= 1'b0; ex_src2_is_imm <= 1'b0;
        ex_res_from_mem <= 1'b0; ex_gr_we <= 1'b0; ex_mem_we <= 1'b0;
        ex_dest <= 5'h0;
        ex_is_mul <= 1'b0; ex_is_div <= 1'b0; ex_is_mod <= 1'b0;
        ex_div_signed <= 1'b0; ex_mul_signed <= 1'b0; ex_mul_hi <= 1'b0;
        ex_mem_size <= 2'b00; ex_mem_sign <= 1'b0;
    end
    else if (mem_busy) begin
        // Older MEM request is still outstanding; retain the younger EX entry.
    end
    else if (div_busy) begin
        //除法冻结：EX段保持除法指令（含操作数），不能被气泡覆盖
        ex_pc <= ex_pc; ex_imm <= ex_imm;
        ex_rj_value <= ex_rj_value; ex_rkd_value <= ex_rkd_value;
        ex_alu_op <= ex_alu_op;
        ex_src1_is_pc <= ex_src1_is_pc; ex_src2_is_imm <= ex_src2_is_imm;
        ex_res_from_mem <= ex_res_from_mem; ex_gr_we <= ex_gr_we; ex_mem_we <= ex_mem_we;
        ex_dest <= ex_dest;
        ex_is_mul <= ex_is_mul; ex_is_div <= ex_is_div; ex_is_mod <= ex_is_mod;
        ex_div_signed <= ex_div_signed; ex_mul_signed <= ex_mul_signed; ex_mul_hi <= ex_mul_hi;
        ex_mem_size <= ex_mem_size; ex_mem_sign <= ex_mem_sign;
    end
    else if (stall) begin
        //阻塞：向EX段插入一拍气泡
        ex_pc <= 32'h1c000000; ex_imm <= 32'h0;
        ex_rj_value <= 32'h0; ex_rkd_value <= 32'h0;
        ex_alu_op <= 12'h0;
        ex_src1_is_pc <= 1'b0; ex_src2_is_imm <= 1'b0;
        ex_res_from_mem <= 1'b0; ex_gr_we <= 1'b0; ex_mem_we <= 1'b0;
        ex_dest <= 5'h0;
        ex_is_mul <= 1'b0; ex_is_div <= 1'b0; ex_is_mod <= 1'b0;
        ex_div_signed <= 1'b0; ex_mul_signed <= 1'b0; ex_mul_hi <= 1'b0;
        ex_mem_size <= 2'b00; ex_mem_sign <= 1'b0;
    end
    else begin
        ex_pc           <= id_pc;
        ex_imm          <= imm;
        ex_rj_value     <= rj_value;
        ex_rkd_value    <= rkd_value;
        ex_alu_op       <= alu_op;
        ex_src1_is_pc   <= src1_is_pc;
        ex_src2_is_imm  <= src2_is_imm;
        ex_res_from_mem <= res_from_mem && id_valid && !id_exception;
        ex_gr_we        <= gr_we && id_valid && !id_exception;
        ex_mem_we       <= mem_we && id_valid && !id_exception;
        ex_dest         <= dest;
        ex_is_mul       <= is_mul;
        ex_is_div       <= is_div && id_valid && !id_exception;
        ex_is_mod       <= is_mod;
        ex_div_signed   <= div_signed;
        ex_mul_signed   <= mul_signed;
        ex_mul_hi       <= mul_hi;
        ex_mem_size     <= mem_size;
        ex_mem_sign     <= mem_sign;
    end
end

assign alu_src1 = ex_src1_is_pc  ? ex_pc : ex_rj_value;
assign alu_src2 = ex_src2_is_imm ? ex_imm : ex_rkd_value;

/* answer
 * bug：alu_src1连接错误
 */
alu u_alu(
    .alu_op     (ex_alu_op ),
    .alu_src1   (alu_src1  ),
    .alu_src2   (alu_src2  ),
    .alu_result (alu_result)
    );

//========== exp12修改：乘法器（仅占EX一级流水） ==========
//符号扩展与乘法在EX当拍组合完成，EX末拍捕获结果，并支持EX到ID前递
wire signed [63:0] mul_result;
mul u_mul(
    .mul_signed (ex_mul_signed),
    .x          (ex_rj_value  ),
    .y          (ex_rkd_value ),
    .result     (mul_result   )
    );
//计时器读数在EX段取出
wire [31:0] ex_result = ex_rdcntvl ? stable_counter[31:0] :
                                 ex_rdcntvh ? stable_counter[63:32] : ex_is_mul ? (ex_mul_hi ? mul_result[63:32] : mul_result[31:0])
                                 : alu_result;

//========== exp10新增：除法器（书6.2.1.2，调用Xilinx div_gen IP） ==========
//div=ex_is_div在除法冻结期间保持为1，complete后流水推进、EX换新指令
//异常冲刷时取消除法请求
wire [31:0] div_s;         //商
wire [31:0] div_r;         //余数
wire        div_complete;  //除法完成（单拍）
div u_div(
    .div_clk    (clk          ),
    .resetn     (resetn),
    .cancel     (pipeline_flush),
    .div        (ex_is_div && !mem_busy && !ex_fault && !m_exception && !m_ertn && !pipeline_flush),
    .div_signed (ex_div_signed),
    .x          (ex_rj_value  ),
    .y          (ex_rkd_value ),
    .s          (div_s        ),
    .r          (div_r        ),
    .complete   (div_complete )
    );
//EX段除法未完成：阻塞取指/ID/EX，MEM/WB段正常流走（EX/MEM插气泡）
assign div_busy = ex_is_div & ~div_complete;

//EX/MEM流水寄存器
//exp12：冲刷清除MEM段年轻指令的访存/写回使能，避免取消指令在下一拍继续生效
reg [31:0] m_pc;
reg [31:0] m_alu_result;
reg [31:0] m_st_data;
reg        m_gr_we;
reg        m_mem_we;
reg        m_mem_re;
reg        m_res_from_mem;
reg [ 4:0] m_dest;
//exp11新增：访存类型
reg [1:0]  m_mem_size;  //访存位宽：00=字 01=字节 10=半字
reg        m_mem_sign;  //load符号扩展

always @(posedge clk) begin
    if (reset || pipeline_flush) begin
        m_pc <= 32'h1c000000; m_alu_result <= 32'h0; m_st_data <= 32'h0;
        m_gr_we <= 1'b0; m_mem_we <= 1'b0; m_mem_re <= 1'b0; m_res_from_mem <= 1'b0;
        m_dest <= 5'h0;
        m_mem_size <= 2'b00; m_mem_sign <= 1'b0;
    end
    else if (mem_busy) begin
        // Hold the memory operation until its data response arrives.
    end
    else if (div_busy) begin
        //除法冻结：EX段不放行，向MEM段插气泡（MEM/WB正常流走，
        //避免MEM段指令冻结导致的data_sram重复访问副作用）
        m_pc <= 32'h1c000000; m_alu_result <= 32'h0; m_st_data <= 32'h0;
        m_gr_we <= 1'b0; m_mem_we <= 1'b0; m_mem_re <= 1'b0; m_res_from_mem <= 1'b0;
        m_dest <= 5'h0;
        m_mem_size <= 2'b00; m_mem_sign <= 1'b0;
    end
    else begin
        m_pc           <= ex_pc;
        //除法结果在complete拍就绪（div_busy=0），此处捕获div_s/div_r
        m_alu_result   <= ex_is_div ? (ex_is_mod ? div_r : div_s) : ex_result;
        m_st_data      <= ex_rkd_value;
        m_gr_we        <= ex_gr_we && !ex_fault;
        m_mem_we       <= ex_mem_we && !ex_fault;
        m_mem_re       <= ex_res_from_mem && !ex_fault;
        m_res_from_mem <= ex_res_from_mem && !ex_fault;
        m_dest         <= ex_dest;
        m_mem_size     <= ex_mem_size;
        m_mem_sign     <= ex_mem_sign;
    end
end

//MEM段：类SRAM请求与响应握手
//exp11：store按访存位宽与地址低2位生成字节写使能（st.w恒1111），
//写数据采用复制法（书6.4.2：{4{byte}}/{2{half}}），逻辑更少时序更好
wire [3:0] st_we_mask;
assign st_we_mask = (m_mem_size == 2'b01) ? (4'b0001 << m_alu_result[1:0]) :   //st.b
                    (m_mem_size == 2'b10) ? (m_alu_result[1] ? 4'b1100        //st.h
                                                             : 4'b0011)
                                          : 4'b1111;                           //st.w
wire m_mem_access = m_valid && (m_mem_re || m_mem_we);
reg  data_req_sent;

// 所有load/store都等待data_ok；这样下一条load不会误收上一条store的响应。
assign mem_busy        = m_mem_access && !data_sram_data_ok;
assign data_sram_req   = m_mem_access && !data_req_sent && !pipeline_flush;
assign data_sram_wr    = m_mem_we;
assign data_sram_size  = (m_mem_size == 2'b01) ? 2'b00 :  // byte
                         (m_mem_size == 2'b10) ? 2'b01 :  // half
                                                2'b10;   // word
assign data_sram_wstrb = (m_mem_we && !pipeline_flush) ? st_we_mask : 4'b0000;
assign data_sram_addr  = m_alu_result;
assign data_sram_wdata = (m_mem_size == 2'b01) ? {4{m_st_data[ 7:0]}} :
                         (m_mem_size == 2'b10) ? {2{m_st_data[15:0]}} :
                                                 m_st_data;

always @(posedge clk) begin
    if (reset || pipeline_flush || !m_mem_access || data_sram_data_ok)
        data_req_sent <= 1'b0;
    else if (data_sram_req && data_sram_addr_ok)
        data_req_sent <= 1'b1;
end

//ALU、乘法、除法结果均已在EX/MEM捕获进m_alu_result
wire [31:0] m_final;
assign m_final = m_alu_result;

//MEM/WB流水寄存器
//exp12：冲刷时不再接收MEM段年轻结果，并清除WB写回使能，防止错误路径写寄存器
reg [31:0] w_alu_result;
reg        w_gr_we;
reg        w_res_from_mem;
reg [ 4:0] w_dest;
//exp11新增：访存类型与地址低2位（供WB段load字节/半字选择扩展）
reg [1:0]  w_mem_size;
reg        w_mem_sign;
reg [1:0]  w_addr_low;
reg [31:0] w_mem_rdata;

always @(posedge clk) begin
    if (reset || pipeline_flush) begin
        w_pc <= 32'h1c000000; w_alu_result <= 32'h0;
        w_gr_we <= 1'b0; w_res_from_mem <= 1'b0;
        w_dest <= 5'h0;
        w_mem_size <= 2'b00; w_mem_sign <= 1'b0; w_addr_low <= 2'b00;
        w_mem_rdata <= 32'b0;
    end
    else if (mem_busy) begin
        // Commit the old WB entry once, then keep WB as a bubble while MEM waits.
        w_pc <= 32'h1c000000; w_alu_result <= 32'h0;
        w_gr_we <= 1'b0; w_res_from_mem <= 1'b0;
        w_dest <= 5'h0;
        w_mem_size <= 2'b00; w_mem_sign <= 1'b0; w_addr_low <= 2'b00;
        w_mem_rdata <= 32'b0;
    end
    else begin
        w_pc           <= m_pc;
        w_alu_result   <= m_final;   //含EX级已捕获的乘除法结果
        w_gr_we        <= m_gr_we;
        w_res_from_mem <= m_res_from_mem;
        w_dest         <= m_dest;
        w_mem_size     <= m_mem_size;
        w_mem_sign     <= m_mem_sign;
        w_addr_low     <= m_alu_result[1:0];
        w_mem_rdata    <= data_sram_rdata;
    end
end

//========== 数据前递（exp9，exp10扩展乘除法） ==========
//将EX、MEM、WB级已产生的结果前递到ID级操作数入口
//优先级选择：EX(最新) > MEM > WB > 寄存器堆
//EX段普通ALU与乘法结果当拍就绪，从ex_result前递；
//除法仍在complete后阻塞RAW后继1拍，再从MEM段前递；
//MEM段仅非load指令结果已就绪(~res_from_mem)；
//WB段load数据本拍已从BRAM返回，ALU与load结果均可前递
//距离≥4的RAW由寄存器堆天然满足（WB末写回，下一拍即可读出新值）
//exp12：CSR读结果直到WB段才产生，EX/MEM前递必须排除CSR指令，不能前递其ALU占位值
//WB前递统一使用final_result，CSR返回的旧值与普通算术/load结果一样可供ID段使用
wire ex_fwd1 = ex_gr_we & ~ex_res_from_mem & ~ex_is_div & ~ex_csr & (ex_dest == rj)        & (rj != 5'd0);
wire m_fwd1  = m_gr_we  & ~m_res_from_mem & ~m_csr & (m_dest  == rj)        & (rj != 5'd0);
wire w_fwd1  = w_gr_we                    & (w_dest  == rj)        & (rj != 5'd0);
wire ex_fwd2 = ex_gr_we & ~ex_res_from_mem & ~ex_is_div & ~ex_csr & (ex_dest == rf_raddr2) & (rf_raddr2 != 5'd0);
wire m_fwd2  = m_gr_we  & ~m_res_from_mem & ~m_csr & (m_dest  == rf_raddr2) & (rf_raddr2 != 5'd0);
wire w_fwd2  = w_gr_we                    & (w_dest  == rf_raddr2) & (rf_raddr2 != 5'd0);

assign rj_value  = ex_fwd1 ? ex_result    :
                   m_fwd1  ? m_final      :
                   w_fwd1  ? final_result : rf_rdata1;

assign rkd_value = ex_fwd2 ? ex_result    :
                   m_fwd2  ? m_final      :
                   w_fwd2  ? final_result : rf_rdata2;

//load-use/除法RAW数据冒险；乘法已支持EX段前递，无需额外阻塞
//  load：数据WB拍才返回，EX/MEM拍无法前递
//  除法：结果complete拍才就绪；解冻拍(complete=1, div_busy=0)若ID为RAW后继，
//        ex_fwd仍给不出div结果（alu_result为垃圾值），必须再阻塞1拍，
//        之后div进MEM由m_fwd前递
//EX段已有更新的可前递结果(ex_fwd)时，MEM段旧load不再造成阻塞
//按实际使用门控：uses_rj = ~(lu12i|b|bl|pcaddu12i)，
//uses_rkd = src_reg_is_rd | R型三操作数指令（含变量移位与乘除法）
//exp12：CSR返回值在EX/MEM尚未就绪，RAW后继阻塞到WB再前递，处理方法与load类似
//CSR编码中的rj=0/1仅用于区分csrrd/csrwr，不是真实源操作数；只有csrxchg读取rj掩码
//csrwr/csrxchg还需通过uses_rkd检查原rd写数据的相关；syscall/ertn不读取rj
wire id_uses_rj = (inst_rdcntid | inst_rdcntvl | inst_rdcntvh | inst_break) ? 1'b0 : inst_csr ? inst_csrxchg : (~inst_lu12i_w & ~inst_b & ~inst_bl & ~inst_pcaddu12i & ~inst_syscall & ~inst_ertn);
wire id_uses_rkd = src_reg_is_rd | inst_add_w | inst_sub_w
                 | inst_slt | inst_sltu | inst_nor | inst_and
                 | inst_or  | inst_xor
                 | inst_sll_w | inst_srl_w | inst_sra_w
                 | inst_mul_w | inst_mulh_w | inst_mulh_wu
                 | inst_div_w | inst_div_wu | inst_mod_w | inst_mod_wu;
wire id_src1_hazard = id_uses_rj  & (rj != 5'd0) &
                      ( (ex_gr_we & (ex_res_from_mem | ex_is_div | ex_csr) & (ex_dest == rj))
                      | (~ex_fwd1 & m_gr_we & (m_res_from_mem | m_csr) & (m_dest == rj)) );
wire id_src2_hazard = id_uses_rkd & (rf_raddr2 != 5'd0) &
                      ( (ex_gr_we & (ex_res_from_mem | ex_is_div | ex_csr) & (ex_dest == rf_raddr2))
                      | (~ex_fwd2 & m_gr_we & (m_res_from_mem | m_csr) & (m_dest == rf_raddr2)) );
//等待前面的CSR写完成后再判断中断
wire csr_int_hazard = (ex_valid && ex_csr_we) || (m_valid && m_csr_we) || (w_valid && w_csr_we);
assign stall = id_valid && (id_src1_hazard | id_src2_hazard | csr_int_hazard);

//WB段：load数据本拍已从BRAM返回，组合选出后拍末写回
//exp11：load字节/半字按MEM段地址低2位从32位返回值中选取（多路选择器），
//再依指令做符号/零扩展（ld.b/ld.h符号扩展，ld.bu/ld.hu零扩展）
//扩展结果作用于final_result，写回与w_fwd前递自动获得正确的扩展值
wire [7:0]  ld_byte;
wire [15:0] ld_half;
assign ld_byte = (w_addr_low == 2'd0) ? w_mem_rdata[ 7: 0] :
                 (w_addr_low == 2'd1) ? w_mem_rdata[15: 8] :
                 (w_addr_low == 2'd2) ? w_mem_rdata[23:16] :
                                        w_mem_rdata[31:24];
assign ld_half = w_addr_low[1] ? w_mem_rdata[31:16] : w_mem_rdata[15:0];
wire [31:0] ld_data;
assign ld_data = (w_mem_size == 2'b01) ? (w_mem_sign ? {{24{ld_byte[ 7]}}, ld_byte  }
                                                          : {24'b0, ld_byte}        ) :
                 (w_mem_size == 2'b10) ? (w_mem_sign ? {{16{ld_half[15]}}, ld_half}
                                                          : {16'b0, ld_half}        ) :
                                          w_mem_rdata;
assign mem_result   = ld_data;
//exp12：CSR指令选择CSR组合读出的旧值，同时供通用寄存器写回与WB到ID前递
//CSR新值在拍末才更新，因此csrwr/csrxchg返回的仍是本条指令更新前的值
assign final_result = w_csr ? csr_rvalue : (w_res_from_mem ? mem_result : w_alu_result);

//exp12：异常/返回及复位期间禁止写回，debug写使能同步取rf_we，取消指令不会进入trace
assign rf_we    = w_gr_we && (w_dest != 5'd0) && !pipeline_flush && !reset;
assign rf_waddr = w_dest;
assign rf_wdata = final_result;

// debug info generate
/* answer
 * bug：debug_wb_rf_we拼写错误
 */
assign debug_wb_pc       = w_pc;
assign debug_wb_rf_we    = {4{rf_we}};
assign debug_wb_rf_wnum  = w_dest;
assign debug_wb_rf_wdata = final_result;

endmodule
