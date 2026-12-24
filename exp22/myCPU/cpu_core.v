module cpu_core(
    input  wire        clk,
    input  wire        resetn,
    input  wire [7:0]  hw_int, //八路硬件中断输入，高电平有效
    // inst SRAM-like interface
    output wire        inst_sram_req,
    output wire        inst_sram_wr,
    output wire [1:0]  inst_sram_size,
    output wire [3:0]  inst_sram_wstrb,
    output wire [31:0] inst_sram_addr,
    output wire [11:0] inst_sram_vaddr_low,
    output wire [1:0]  inst_sram_mat,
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
    output wire [11:0] data_sram_vaddr_low,
    output wire [1:0]  data_sram_mat,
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

wire        br_taken;
wire [31:0] br_target;
wire        stall;
wire        div_busy;   //exp10：EX段除法未完成（EX段阻塞，MEM/WB正常流走）
wire        mem_busy;   //exp14：MEM段等待类SRAM数据响应
reg  [31:0] pc;
reg  [31:0] id_pc;
reg  [31:0] id_inst;
reg         id_fetch_exception;
reg  [5:0]  id_fetch_ecode;

wire [11:0] alu_op;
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
// 状态更新在WB提交，随后清除年轻指令并从PC+4重新取指。
wire wb_commit = w_valid && !wb_ex && !ertn_flush && !reset;
wire refetch_flush;
wire [31:0] flush_target = wb_ex ? ex_entry : ertn_flush ? ex_return : w_pc + 32'd4;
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
// exp18：TLB维护指令；INVTLB的rd域是操作码，不是通用寄存器目的地址。
wire inst_tlbsrch = id_inst == 32'h06482800;
wire inst_tlbrd   = id_inst == 32'h06482c00;
wire inst_tlbwr   = id_inst == 32'h06483000;
wire inst_tlbfill = id_inst == 32'h06483400;
wire inst_invtlb  = id_inst[31:15] == 17'h0c93 && rd <= 5'd6;
wire inst_tlb = inst_tlbsrch | inst_tlbrd | inst_tlbwr | inst_tlbfill | inst_invtlb;
wire [4:0] id_tlb_op = {inst_invtlb, inst_tlbfill, inst_tlbwr, inst_tlbrd, inst_tlbsrch};
reg [4:0] ex_tlb_op, m_tlb_op, w_tlb_op;
reg [4:0] ex_invtlb_op, m_invtlb_op, w_invtlb_op;
reg [9:0] m_invtlb_asid, w_invtlb_asid;
reg [18:0] m_invtlb_vppn, w_invtlb_vppn;
reg m_tlb_found, w_tlb_found;
reg [3:0] m_tlb_index, w_tlb_index;
reg id_valid, ex_valid, m_valid, w_valid;
//ID段异常判断由译码器完成，核内连接译码结果并传递异常信息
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
    inst_rdcntid, inst_rdcntvl, inst_rdcntvh,
    inst_tlbsrch, inst_tlbrd, inst_tlbwr, inst_tlbfill, inst_invtlb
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
    .fetch_exception(id_fetch_exception), .fetch_ecode(id_fetch_ecode),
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
wire ex_mmu_fault;
wire [5:0] ex_mmu_ecode;
wire [31:0] ex_paddr;
wire [1:0] ex_mat;
wire ex_mem_access = ex_valid && (ex_mem_we || ex_res_from_mem);
wire ex_fault = ex_exception || ex_ale || (ex_mem_access && ex_mmu_fault);
assign wb_ex = w_valid && w_exception && !reset;
assign ertn_flush = w_valid && w_ertn && !wb_ex && !reset;
assign refetch_flush = wb_commit && (w_csr_we || |w_tlb_op);
assign pipeline_flush = wb_ex | ertn_flush | refetch_flush;
// exp19：取指和访存分别使用TLB的0/1号端口，维护指令复用1号端口。
wire [31:0] csr_crmd, csr_dmw0, csr_dmw1;
wire tlb_s0_found, tlb_s0_d, tlb_s0_v, tlb_s1_d, tlb_s1_v;
wire [19:0] tlb_s0_ppn, tlb_s1_ppn;
wire [5:0] tlb_s0_ps, tlb_s1_ps;
wire [1:0] tlb_s0_plv, tlb_s0_mat, tlb_s1_plv, tlb_s1_mat;
wire [31:0] csr_tlbidx, csr_tlbehi, csr_tlbelo0, csr_tlbelo1, csr_asid;
wire tlb_write_e;
wire tlb_s1_found;
wire [3:0] tlb_s1_index;
wire tlb_r_e, tlb_r_g;
wire [18:0] tlb_r_vppn;
wire [5:0] tlb_r_ps;
wire [9:0] tlb_r_asid;
wire [19:0] tlb_r_ppn0, tlb_r_ppn1;
wire [1:0] tlb_r_plv0, tlb_r_plv1, tlb_r_mat0, tlb_r_mat1;
wire tlb_r_d0, tlb_r_d1, tlb_r_v0, tlb_r_v1;
wire [31:0] tlb_r_tlbehi = {tlb_r_vppn, 13'b0};
wire [31:0] tlb_r_tlbelo0 = {4'b0, tlb_r_ppn0, 1'b0, tlb_r_g,
                            tlb_r_mat0, tlb_r_plv0, tlb_r_d0, tlb_r_v0};
wire [31:0] tlb_r_tlbelo1 = {4'b0, tlb_r_ppn1, 1'b0, tlb_r_g,
                            tlb_r_mat1, tlb_r_plv1, tlb_r_d1, tlb_r_v1};
// 伪随机替换索引随时钟推进，TLBFILL只在WB提交时采样。
reg [15:0] tlb_random;
always @(posedge clk) begin
    if (reset) tlb_random <= 16'h0001;
    else tlb_random <= {tlb_random[14:0],
                       tlb_random[15] ^ tlb_random[13] ^ tlb_random[12] ^ tlb_random[10]};
end
wire wb_invtlb = wb_commit && w_tlb_op[4];
tlb #(.TLBNUM(16)) u_tlb (
    .clk(clk),
    .s0_vppn(fetch_addr[31:13]), .s0_va_bit12(fetch_addr[12]), .s0_asid(csr_asid[9:0]),
    .s0_found(tlb_s0_found), .s0_index(), .s0_ppn(tlb_s0_ppn), .s0_ps(tlb_s0_ps),
    .s0_plv(tlb_s0_plv), .s0_mat(tlb_s0_mat), .s0_d(tlb_s0_d), .s0_v(tlb_s0_v),
    .s1_vppn(wb_invtlb ? w_invtlb_vppn : ex_tlb_op[0] ? csr_tlbehi[31:13] : alu_result[31:13]),
    .s1_va_bit12(alu_result[12]), .s1_asid(wb_invtlb ? w_invtlb_asid : csr_asid[9:0]),
    .s1_found(tlb_s1_found), .s1_index(tlb_s1_index),
    .s1_ppn(tlb_s1_ppn), .s1_ps(tlb_s1_ps), .s1_plv(tlb_s1_plv),
    .s1_mat(tlb_s1_mat), .s1_d(tlb_s1_d), .s1_v(tlb_s1_v),
    .invtlb_valid(wb_invtlb), .invtlb_op(w_invtlb_op),
    .we(wb_commit && (w_tlb_op[2] || w_tlb_op[3])),
    .w_index(w_tlb_op[3] ? tlb_random[3:0] : csr_tlbidx[3:0]),
    .w_e(tlb_write_e), .w_vppn(csr_tlbehi[31:13]), .w_ps(csr_tlbidx[29:24]),
    .w_asid(csr_asid[9:0]), .w_g(csr_tlbelo0[6] && csr_tlbelo1[6]),
    .w_ppn0(csr_tlbelo0[27:8]), .w_plv0(csr_tlbelo0[3:2]), .w_mat0(csr_tlbelo0[5:4]),
    .w_d0(csr_tlbelo0[1]), .w_v0(csr_tlbelo0[0]),
    .w_ppn1(csr_tlbelo1[27:8]), .w_plv1(csr_tlbelo1[3:2]), .w_mat1(csr_tlbelo1[5:4]),
    .w_d1(csr_tlbelo1[1]), .w_v1(csr_tlbelo1[0]),
    .r_index(csr_tlbidx[3:0]), .r_e(tlb_r_e), .r_vppn(tlb_r_vppn), .r_ps(tlb_r_ps),
    .r_asid(tlb_r_asid), .r_g(tlb_r_g),
    .r_ppn0(tlb_r_ppn0), .r_plv0(tlb_r_plv0), .r_mat0(tlb_r_mat0),
    .r_d0(tlb_r_d0), .r_v0(tlb_r_v0),
    .r_ppn1(tlb_r_ppn1), .r_plv1(tlb_r_plv1), .r_mat1(tlb_r_mat1),
    .r_d1(tlb_r_d1), .r_v1(tlb_r_v1)
);

// TLBSRCH在EX使用1号查找口，其结果与指令一起送到WB更新TLBIDX。
// INVTLB的源操作数也随流水锁存，但失效操作推迟到WB，避免年轻指令提前改动TLB。
always @(posedge clk) begin
    if (reset || pipeline_flush) begin
        ex_tlb_op <= 0; ex_invtlb_op <= 0;
    end else if (!mem_busy && !div_busy) begin
        ex_tlb_op <= (id_valid && !stall && !id_exception) ? id_tlb_op : 5'b0;
        ex_invtlb_op <= rd;
    end
    if (reset || pipeline_flush) begin
        m_tlb_op <= 0; m_invtlb_op <= 0; m_invtlb_asid <= 0; m_invtlb_vppn <= 0;
        m_tlb_found <= 0; m_tlb_index <= 0;
    end else if (!mem_busy) begin
        m_tlb_op <= (!div_busy && ex_valid && !ex_fault) ? ex_tlb_op : 5'b0;
        m_invtlb_op <= ex_invtlb_op;
        m_invtlb_asid <= ex_rj_value[9:0]; m_invtlb_vppn <= ex_rkd_value[31:13];
        m_tlb_found <= tlb_s1_found; m_tlb_index <= tlb_s1_index;
    end
    if (reset || pipeline_flush || mem_busy) begin
        w_tlb_op <= 0; w_invtlb_op <= 0; w_invtlb_asid <= 0; w_invtlb_vppn <= 0;
        w_tlb_found <= 0; w_tlb_index <= 0;
    end else begin
        w_tlb_op <= m_tlb_op; w_invtlb_op <= m_invtlb_op;
        w_invtlb_asid <= m_invtlb_asid; w_invtlb_vppn <= m_invtlb_vppn;
        w_tlb_found <= m_tlb_found; w_tlb_index <= m_tlb_index;
    end
end
csr u_csr(
    .clk(clk), .reset(reset), .num(w_csr_num),
    .we(wb_commit && w_csr_we),
    .wmask(w_csr_mask), .wvalue(w_csr_value), .rvalue(csr_rvalue),
    .wb_ex(wb_ex), .ertn_flush(ertn_flush), .wb_pc(w_pc),
    .wb_ecode(w_ecode), .wb_badv(w_badv), .hw_int(hw_int), .has_int(has_int),
    .ex_entry(ex_entry), .ex_return(ex_return),
    .csr_tlbidx(csr_tlbidx), .csr_tlbehi(csr_tlbehi),
    .csr_tlbelo0(csr_tlbelo0), .csr_tlbelo1(csr_tlbelo1),
    .csr_asid(csr_asid), .tlb_write_e(tlb_write_e),
    .csr_crmd(csr_crmd), .csr_dmw0(csr_dmw0), .csr_dmw1(csr_dmw1),
    .tlbsrch_we(wb_commit && w_tlb_op[0]),
    .tlbsrch_found(w_tlb_found), .tlbsrch_index(w_tlb_index),
    .tlbrd_we(wb_commit && w_tlb_op[1]), .tlb_r_e(tlb_r_e),
    .tlb_r_ps(tlb_r_ps), .tlb_r_asid(tlb_r_asid),
    .tlb_r_tlbehi(tlb_r_tlbehi),
    .tlb_r_tlbelo0(tlb_r_tlbelo0), .tlb_r_tlbelo1(tlb_r_tlbelo1)
);
//异常和CSR信息随流水线传递，气泡由valid标记
always @(posedge clk) begin
    if (reset || pipeline_flush) begin
        ex_valid <= 0; ex_exception <= 0; ex_ecode <= 0;
        ex_csr <= 0; ex_csr_we <= 0; ex_ertn <= 0;
        ex_csr_num <= 0; ex_csr_mask <= 0; ex_csr_value <= 0;
        ex_rdcntvl <= 0; ex_rdcntvh <= 0;
    end else if (mem_busy) begin
        //访存等待：保持EX段年轻指令及异常、CSR信息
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
        //访存等待：保持MEM段指令及异常、CSR信息
    end else if (div_busy) begin
        m_valid <= 0; m_exception <= 0; m_ecode <= 0; m_badv <= 0;
        m_csr <= 0; m_csr_we <= 0; m_ertn <= 0;
        m_csr_num <= 0; m_csr_mask <= 0; m_csr_value <= 0;
    end else begin
        m_valid <= ex_valid; m_exception <= ex_fault;
        m_ecode <= ex_exception ? ex_ecode : ex_ale ? 6'h09 : ex_mmu_ecode;
        m_badv <= ex_exception ? ex_pc : alu_result;
        m_csr <= ex_csr; m_csr_we <= ex_csr_we; m_ertn <= ex_ertn;
        m_csr_num <= ex_csr_num; m_csr_mask <= ex_csr_mask; m_csr_value <= ex_csr_value;
    end
    if (reset || pipeline_flush) begin
        w_valid <= 0; w_exception <= 0; w_ecode <= 0; w_badv <= 0;
        w_csr <= 0; w_csr_we <= 0; w_ertn <= 0;
        w_csr_num <= 0; w_csr_mask <= 0; w_csr_value <= 0;
    end else if (mem_busy) begin
        //访存等待：旧WB指令提交一次，随后向WB插入气泡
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
//只允许一个未完成取指事务，响应先存入单项缓存，再送入ID段
//ID阻塞时保留缓存，避免丢失仅维持一拍的data_ok/rdata
reg         if_waiting;       //取指地址已接收，等待数据响应
reg  [31:0] if_waiting_pc;
reg         if_discard;       //已接收的取指被冲刷，返回时丢弃
reg         if_buffer_valid;  //缓存中存在待送入ID段的指令
reg  [31:0] if_buffer_pc;
reg  [31:0] if_buffer_inst;
reg         if_buffer_exception;
reg  [5:0]  if_buffer_ecode;

wire id_ready_go = !stall && !div_busy && !mem_busy;
wire id_allowin  = !id_valid || id_ready_go;
wire fetch_idle  = !if_waiting && !if_buffer_valid;
wire [31:0] fetch_addr = br_taken ? br_target : pc;

// 翻译和异常检测发生在发出请求之前；故障取指只向流水线送异常，不访问总线。
wire [31:0] fetch_paddr;
wire fetch_mmu_fault;
wire [5:0] fetch_mmu_ecode;
wire fetch_fault = (|fetch_addr[1:0]) || fetch_mmu_fault;
wire [5:0] fetch_ecode = (|fetch_addr[1:0]) ? 6'h08 : fetch_mmu_ecode;
wire fetch_ready = valid && fetch_idle && id_allowin && !pipeline_flush && !reset;
wire fetch_fault_accept = fetch_ready && fetch_fault;
wire fetch_accept = (inst_sram_req && inst_sram_addr_ok) || fetch_fault_accept;
mmu u_if_mmu (
    .vaddr(fetch_addr), .crmd(csr_crmd), .dmw0(csr_dmw0), .dmw1(csr_dmw1),
    .is_fetch(1'b1), .is_store(1'b0), .tlb_found(tlb_s0_found),
    .tlb_ppn(tlb_s0_ppn), .tlb_ps(tlb_s0_ps), .tlb_plv(tlb_s0_plv),
    .tlb_mat(tlb_s0_mat), .tlb_d(tlb_s0_d), .tlb_v(tlb_s0_v),
    .paddr(fetch_paddr), .mat(inst_sram_mat), .fault(fetch_mmu_fault), .ecode(fetch_mmu_ecode)
);
mmu u_data_mmu (
    .vaddr(alu_result), .crmd(csr_crmd), .dmw0(csr_dmw0), .dmw1(csr_dmw1),
    .is_fetch(1'b0), .is_store(ex_mem_we), .tlb_found(tlb_s1_found),
    .tlb_ppn(tlb_s1_ppn), .tlb_ps(tlb_s1_ps), .tlb_plv(tlb_s1_plv),
    .tlb_mat(tlb_s1_mat), .tlb_d(tlb_s1_d), .tlb_v(tlb_s1_v),
    .paddr(ex_paddr), .mat(ex_mat), .fault(ex_mmu_fault), .ecode(ex_mmu_ecode)
);
assign inst_sram_req    = fetch_ready && !fetch_fault;
assign inst_sram_wr     = 1'b0;
assign inst_sram_size   = 2'b10;
assign inst_sram_wstrb  = 4'b0000;
assign inst_sram_addr   = fetch_paddr;
assign inst_sram_vaddr_low = fetch_addr[11:0];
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
        if_buffer_exception <= 0; if_buffer_ecode <= 0;
    end else begin
        //异常/返回冲刷清除年轻取指缓存；已接收的请求仍需等待响应并丢弃
        if (pipeline_flush) begin
            pc              <= flush_target;
            if_buffer_valid <= 1'b0;
            if (if_waiting && !inst_sram_data_ok)
                if_discard <= 1'b1;
        end else if (br_taken) begin
            //分支在ID段解析，当拍若目标地址被接收，PC直接推进到目标的下一条
            pc <= fetch_accept ? br_target + 32'd4 : br_target;
            if_buffer_valid <= 1'b0;
        end else if (fetch_accept) begin
            pc <= fetch_addr + 32'd4;
        end

        if (inst_sram_req && inst_sram_addr_ok) begin
            if_waiting    <= 1'b1;
            if_waiting_pc <= fetch_addr;
        end

        if (fetch_fault_accept) begin
            if_buffer_valid <= 1'b1;
            if_buffer_pc <= fetch_addr;
            if_buffer_inst <= 32'b0;
            if_buffer_exception <= 1'b1;
            if_buffer_ecode <= fetch_ecode;
        end

        if (if_waiting && inst_sram_data_ok) begin
            if_waiting <= 1'b0;
            if_discard <= 1'b0;
            if (!if_discard && !pipeline_flush) begin
                if_buffer_valid <= 1'b1;
                if_buffer_pc    <= if_waiting_pc;
                if_buffer_inst  <= inst_sram_rdata;
                if_buffer_exception <= 1'b0;
                if_buffer_ecode <= 0;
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
        id_fetch_exception <= 0; id_fetch_ecode <= 0;
    end else if (id_ready_go) begin
        id_valid <= if_buffer_valid;
        if (if_buffer_valid) begin
            id_pc   <= if_buffer_pc;
            id_inst <= if_buffer_inst;
            id_fetch_exception <= if_buffer_exception;
            id_fetch_ecode <= if_buffer_ecode;
        end else begin
            id_pc   <= 32'h1c000000;
            id_inst <= 32'b0;
            id_fetch_exception <= 0; id_fetch_ecode <= 0;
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
                     & ~inst_syscall & ~inst_ertn & ~inst_tlb;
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
        //访存等待：保持EX段指令及操作数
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
reg [31:0] m_paddr;  // EX翻译后的物理地址，MEM等待时与事务一起保持
reg [1:0] m_mat;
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
        m_pc <= 32'h1c000000; m_alu_result <= 32'h0; m_st_data <= 32'h0; m_paddr <= 0; m_mat <= 0;
        m_gr_we <= 1'b0; m_mem_we <= 1'b0; m_mem_re <= 1'b0; m_res_from_mem <= 1'b0;
        m_dest <= 5'h0;
        m_mem_size <= 2'b00; m_mem_sign <= 1'b0;
    end
    else if (mem_busy) begin
        //访存等待：保持MEM段指令，直到data_ok返回
    end
    else if (div_busy) begin
        //除法冻结：EX段不放行，向MEM段插气泡（MEM/WB正常流走，
        //避免MEM段指令冻结导致的data_sram重复访问副作用）
        m_pc <= 32'h1c000000; m_alu_result <= 32'h0; m_st_data <= 32'h0; m_paddr <= 0; m_mat <= 0;
        m_gr_we <= 1'b0; m_mem_we <= 1'b0; m_mem_re <= 1'b0; m_res_from_mem <= 1'b0;
        m_dest <= 5'h0;
        m_mem_size <= 2'b00; m_mem_sign <= 1'b0;
    end
    else begin
        m_pc           <= ex_pc;
        m_paddr        <= ex_paddr;
        m_mat          <= ex_mat;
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
reg  data_req_sent;  //访存地址已接收，等待响应期间不重复发出请求

//load/store均等待data_ok后推进，防止后续load误收前一条store的响应
assign mem_busy        = m_mem_access && !data_sram_data_ok;
assign data_sram_req   = m_mem_access && !data_req_sent && !pipeline_flush;
assign data_sram_wr    = m_mem_we;
assign data_sram_size  = (m_mem_size == 2'b01) ? 2'b00 :  //字节
                         (m_mem_size == 2'b10) ? 2'b01 :  //半字
                                                2'b10;   //字
assign data_sram_wstrb = (m_mem_we && !pipeline_flush) ? st_we_mask : 4'b0000;
assign data_sram_addr  = m_paddr;
assign data_sram_vaddr_low = m_alu_result[11:0];
assign data_sram_mat   = m_mat;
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
    //访存等待时旧WB指令仅提交一次，随后清空WB，处理方式与复位/冲刷相同
    if (reset || pipeline_flush || mem_busy) begin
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
//load响应在MEM结束时锁存至w_mem_rdata，WB段可前递扩展后的结果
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
//  load：MEM等待响应，数据锁存到WB后才能前递
//  除法：结果complete拍才就绪；解冻拍(complete=1, div_busy=0)若ID为RAW后继，
//        ex_fwd仍给不出div结果（alu_result为垃圾值），必须再阻塞1拍，
//        之后div进MEM由m_fwd前递
//EX段已有更新的可前递结果(ex_fwd)时，MEM段旧load不再造成阻塞
//按实际使用门控：uses_rj = ~(lu12i|b|bl|pcaddu12i)，
//uses_rkd = src_reg_is_rd | R型三操作数指令（含变量移位与乘除法）
//exp12：CSR返回值在EX/MEM尚未就绪，RAW后继阻塞到WB再前递，处理方法与load类似
//CSR编码中的rj=0/1仅用于区分csrrd/csrwr，不是真实源操作数；只有csrxchg读取rj掩码
//csrwr/csrxchg还需通过uses_rkd检查原rd写数据的相关；syscall/ertn不读取rj
wire id_uses_rj = inst_tlb ? inst_invtlb : (inst_rdcntid | inst_rdcntvl | inst_rdcntvh | inst_break) ? 1'b0 : inst_csr ? inst_csrxchg : (~inst_lu12i_w & ~inst_b & ~inst_bl & ~inst_pcaddu12i & ~inst_syscall & ~inst_ertn);
wire id_uses_rkd = src_reg_is_rd | inst_add_w | inst_sub_w
                 | inst_slt | inst_sltu | inst_nor | inst_and
                 | inst_or  | inst_xor
                 | inst_sll_w | inst_srl_w | inst_sra_w
                 | inst_mul_w | inst_mulh_w | inst_mulh_wu
                 | inst_div_w | inst_div_wu | inst_mod_w | inst_mod_wu | inst_invtlb;
wire id_src1_hazard = id_uses_rj  & (rj != 5'd0) &
                      ( (ex_gr_we & (ex_res_from_mem | ex_is_div | ex_csr) & (ex_dest == rj))
                      | (~ex_fwd1 & m_gr_we & (m_res_from_mem | m_csr) & (m_dest == rj)) );
wire id_src2_hazard = id_uses_rkd & (rf_raddr2 != 5'd0) &
                      ( (ex_gr_we & (ex_res_from_mem | ex_is_div | ex_csr) & (ex_dest == rf_raddr2))
                      | (~ex_fwd2 & m_gr_we & (m_res_from_mem | m_csr) & (m_dest == rf_raddr2)) );
// CSR写与TLB维护串行化：后继在ID等待旧指令提交，状态变更后刷新并重取。
// 同时处理TLBSRCH/TLBRD与后续CSR指令之间的数据相关。
wire csr_int_hazard = (ex_valid && (ex_csr_we || |ex_tlb_op))
                   || (m_valid && (m_csr_we || |m_tlb_op))
                   || (w_valid && (w_csr_we || |w_tlb_op));
assign stall = id_valid && (id_src1_hazard | id_src2_hazard | csr_int_hazard);

//WB段：从已锁存的load响应中组合选择并扩展，拍末写回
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
// refetch只取消年轻指令，不能取消当前CSRWR/CSRXCHG返回旧值的写回。
assign rf_we    = w_gr_we && (w_dest != 5'd0) && !wb_ex && !ertn_flush && !reset;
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
