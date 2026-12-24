module mycpu_top(
    input  wire        clk,
    input  wire        resetn,
    // inst sram interface
    output wire        inst_sram_en,
    output wire [ 3:0] inst_sram_we,
    output wire [31:0] inst_sram_addr,
    output wire [31:0] inst_sram_wdata,
    input  wire [31:0] inst_sram_rdata,
    // data sram interface
    output wire        data_sram_en,
    output wire [ 3:0] data_sram_we,
    output wire [31:0] data_sram_addr,
    output wire [31:0] data_sram_wdata,
    input  wire [31:0] data_sram_rdata,
    // trace debug interface
    output wire [31:0] debug_wb_pc,
    output wire [ 3:0] debug_wb_rf_we,
    output wire [ 4:0] debug_wb_rf_wnum,
    output wire [31:0] debug_wb_rf_wdata
);
reg         reset;
always @(posedge clk) reset <= ~resetn;

// IF stage
reg  [31:0] pc;
reg         fs_valid;
wire [31:0] seq_pc;
wire [31:0] nextpc;
wire        br_taken;
wire [31:0] br_target;
wire        stall;

assign seq_pc = pc + 32'h4;
assign nextpc = br_taken ? br_target : seq_pc;

always @(posedge clk) begin
    if (reset) begin
        pc <= 32'h1bfffffc;     // make nextpc be 0x1c000000 during reset
    end
    else if (stall) begin
        pc <= pc;
    end
    else begin
        pc <= nextpc;
    end
end

assign inst_sram_en    = 1'b1;
assign inst_sram_we    = 4'b0000;
assign inst_sram_addr  = stall ? pc : nextpc;
assign inst_sram_wdata = 32'b0;

// IF/ID pipeline register. inst_sram_rdata is from the address issued last cycle.
reg         id_valid;
reg  [31:0] id_pc;
reg  [31:0] id_inst;

always @(posedge clk) begin
    if (reset) begin
        fs_valid <= 1'b0;
        id_valid <= 1'b0;
        id_pc    <= 32'b0;
        id_inst  <= 32'b0;
    end
    else if (stall) begin
        fs_valid <= fs_valid;
        id_valid <= id_valid;
        id_pc    <= id_pc;
        id_inst  <= id_inst;
    end
    else if (br_taken) begin
        fs_valid <= 1'b1;
        id_valid <= 1'b0;
        id_pc    <= 32'b0;
        id_inst  <= 32'b0;
    end
    else begin
        fs_valid <= 1'b1;
        id_valid <= fs_valid;
        id_pc    <= pc;
        id_inst  <= inst_sram_rdata;
    end
end

// ID stage
wire [31:0] inst;
assign inst = id_inst;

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

wire        need_ui5;
wire        need_si12;
wire        need_si16;
wire        need_si20;
wire        need_si26;
wire        src2_is_4;

wire [ 4:0] rf_raddr1;
wire [31:0] rf_rdata1;
wire [ 4:0] rf_raddr2;
wire [31:0] rf_rdata2;
wire        rf_we;
wire [ 4:0] rf_waddr;
wire [31:0] rf_wdata;
wire [31:0] final_result;

wire        rj_eq_rd;
wire        src1_need;
wire        src2_need;
wire [ 4:0] src2_reg;
wire [31:0] rj_forward_value;
wire [31:0] rkd_forward_value;
wire [31:0] alu_src1_pre;
wire [31:0] alu_src2_pre;
wire        raw_stall;

assign op_31_26  = inst[31:26];
assign op_25_22  = inst[25:22];
assign op_21_20  = inst[21:20];
assign op_19_15  = inst[19:15];

assign rd   = inst[ 4: 0];
assign rj   = inst[ 9: 5];
assign rk   = inst[14:10];

assign i12  = inst[21:10];
assign i20  = inst[24: 5];
assign i16  = inst[25:10];
assign i26  = {inst[ 9: 0], inst[25:10]};

decoder_6_64 u_dec0(.in(op_31_26 ), .out(op_31_26_d ));
decoder_4_16 u_dec1(.in(op_25_22 ), .out(op_25_22_d ));
decoder_2_4  u_dec2(.in(op_21_20 ), .out(op_21_20_d ));
decoder_5_32 u_dec3(.in(op_19_15 ), .out(op_19_15_d ));

assign inst_add_w   = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h00];
assign inst_sub_w   = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h02];
assign inst_slt     = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h04];
assign inst_sltu    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h05];
assign inst_nor     = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h08];
assign inst_and     = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h09];
assign inst_or      = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h0a];
assign inst_xor     = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h0b];
assign inst_slli_w  = op_31_26_d[6'h00] & op_25_22_d[4'h1] & op_21_20_d[2'h0] & op_19_15_d[5'h01];
assign inst_srli_w  = op_31_26_d[6'h00] & op_25_22_d[4'h1] & op_21_20_d[2'h0] & op_19_15_d[5'h09];
assign inst_srai_w  = op_31_26_d[6'h00] & op_25_22_d[4'h1] & op_21_20_d[2'h0] & op_19_15_d[5'h11];
assign inst_addi_w  = op_31_26_d[6'h00] & op_25_22_d[4'ha];
assign inst_ld_w    = op_31_26_d[6'h0a] & op_25_22_d[4'h2];
assign inst_st_w    = op_31_26_d[6'h0a] & op_25_22_d[4'h6];
assign inst_jirl    = op_31_26_d[6'h13];
assign inst_b       = op_31_26_d[6'h14];
assign inst_bl      = op_31_26_d[6'h15];
assign inst_beq     = op_31_26_d[6'h16];
assign inst_bne     = op_31_26_d[6'h17];
assign inst_lu12i_w = op_31_26_d[6'h05] & ~inst[25];

assign alu_op[ 0] = inst_add_w | inst_addi_w | inst_ld_w | inst_st_w
                    | inst_jirl | inst_bl;
assign alu_op[ 1] = inst_sub_w;
assign alu_op[ 2] = inst_slt;
assign alu_op[ 3] = inst_sltu;
assign alu_op[ 4] = inst_and;
assign alu_op[ 5] = inst_nor;
assign alu_op[ 6] = inst_or;
assign alu_op[ 7] = inst_xor;
assign alu_op[ 8] = inst_slli_w;
assign alu_op[ 9] = inst_srli_w;
assign alu_op[10] = inst_srai_w;
assign alu_op[11] = inst_lu12i_w;

assign need_ui5  = inst_slli_w | inst_srli_w | inst_srai_w;
assign need_si12 = inst_addi_w | inst_ld_w | inst_st_w;
assign need_si16 = inst_jirl | inst_beq | inst_bne;
assign need_si20 = inst_lu12i_w;
assign need_si26 = inst_b | inst_bl;
assign src2_is_4 = inst_jirl | inst_bl;

assign imm = src2_is_4 ? 32'h4                      :
             need_si20 ? {i20[19:0], 12'b0}         :
                         {{20{i12[11]}}, i12[11:0]} ;

assign br_offs = need_si26 ? {{ 4{i26[25]}}, i26[25:0], 2'b0} :
                             {{14{i16[15]}}, i16[15:0], 2'b0} ;

assign jirl_offs = {{14{i16[15]}}, i16[15:0], 2'b0};

assign src_reg_is_rd = inst_beq | inst_bne | inst_st_w;
assign src1_is_pc    = inst_jirl | inst_bl;
assign src2_is_imm   = inst_slli_w |
                       inst_srli_w |
                       inst_srai_w |
                       inst_addi_w |
                       inst_ld_w   |
                       inst_st_w   |
                       inst_lu12i_w|
                       inst_jirl   |
                       inst_bl     ;

assign res_from_mem = inst_ld_w;
assign dst_is_r1    = inst_bl;
assign gr_we        = ~inst_st_w & ~inst_beq & ~inst_bne & ~inst_b;
assign mem_we       = inst_st_w;
assign dest         = dst_is_r1 ? 5'd1 : rd;

assign rf_raddr1 = rj;
assign rf_raddr2 = src_reg_is_rd ? rd : rk;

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

assign rj_value  = rf_rdata1;
assign rkd_value = rf_rdata2;

assign src1_need = inst_add_w  | inst_sub_w | inst_slt  | inst_sltu |
                   inst_nor    | inst_and   | inst_or   | inst_xor  |
                   inst_slli_w | inst_srli_w| inst_srai_w |
                   inst_addi_w | inst_ld_w  | inst_st_w |
                   inst_jirl   | inst_beq   | inst_bne;
assign src2_need = inst_add_w  | inst_sub_w | inst_slt  | inst_sltu |
                   inst_nor    | inst_and   | inst_or   | inst_xor  |
                   inst_st_w   | inst_beq   | inst_bne;
assign src2_reg  = src_reg_is_rd ? rd : rk;

assign rj_forward_value  = (src1_need && (rj       != 5'b0) && ex_valid  && ex_gr_we  && !ex_res_from_mem  && (rj       == ex_dest )) ? alu_result     :
                           (src1_need && (rj       != 5'b0) && mem_valid && mem_gr_we && !mem_res_from_mem && (rj       == mem_dest)) ? mem_alu_result :
                           (src1_need && (rj       != 5'b0) && wb_valid  && wb_gr_we                       && (rj       == wb_dest )) ? final_result    :
                                                                                                                                        rj_value;
assign rkd_forward_value = (src2_need && (src2_reg != 5'b0) && ex_valid  && ex_gr_we  && !ex_res_from_mem  && (src2_reg == ex_dest )) ? alu_result     :
                           (src2_need && (src2_reg != 5'b0) && mem_valid && mem_gr_we && !mem_res_from_mem && (src2_reg == mem_dest)) ? mem_alu_result :
                           (src2_need && (src2_reg != 5'b0) && wb_valid  && wb_gr_we                       && (src2_reg == wb_dest )) ? final_result    :
                                                                                                                                        rkd_value;
assign alu_src1_pre = src1_is_pc  ? id_pc : (src1_need ? rj_forward_value  : 32'b0);
assign alu_src2_pre = src2_is_imm ? imm   : (src2_need ? rkd_forward_value : 32'b0);

assign rj_eq_rd = (rj_forward_value == rkd_forward_value);
assign br_taken = (   inst_beq  &&  rj_eq_rd
                   || inst_bne  && !rj_eq_rd
                   || inst_jirl
                   || inst_bl
                   || inst_b
                  ) && id_valid && !stall;
assign br_target = (inst_beq || inst_bne || inst_bl || inst_b) ? (id_pc + br_offs) :
                                                             (rj_forward_value + jirl_offs);

// ID/EX pipeline register
reg         ex_valid;
reg  [31:0] ex_pc;
reg  [11:0] ex_alu_op;
reg  [31:0] ex_alu_src1;
reg  [31:0] ex_alu_src2;
reg  [31:0] ex_rkd_value;
reg         ex_res_from_mem;
reg         ex_gr_we;
reg         ex_mem_we;
reg  [ 4:0] ex_dest;

always @(posedge clk) begin
    if (reset) begin
        ex_valid        <= 1'b0;
        ex_pc           <= 32'b0;
        ex_alu_op       <= 12'b0;
        ex_alu_src1     <= 32'b0;
        ex_alu_src2     <= 32'b0;
        ex_rkd_value    <= 32'b0;
        ex_res_from_mem <= 1'b0;
        ex_gr_we        <= 1'b0;
        ex_mem_we       <= 1'b0;
        ex_dest         <= 5'b0;
    end
    else if (stall) begin
        ex_valid        <= 1'b0;
        ex_pc           <= 32'b0;
        ex_alu_op       <= 12'b0;
        ex_alu_src1     <= 32'b0;
        ex_alu_src2     <= 32'b0;
        ex_rkd_value    <= 32'b0;
        ex_res_from_mem <= 1'b0;
        ex_gr_we        <= 1'b0;
        ex_mem_we       <= 1'b0;
        ex_dest         <= 5'b0;
    end
    else begin
        ex_valid        <= id_valid;
        ex_pc           <= id_pc;
        ex_alu_op       <= alu_op;
        ex_alu_src1     <= alu_src1_pre;
        ex_alu_src2     <= alu_src2_pre;
        ex_rkd_value    <= rkd_forward_value;
        ex_res_from_mem <= res_from_mem;
        ex_gr_we        <= gr_we;
        ex_mem_we       <= mem_we;
        ex_dest         <= dest;
    end
end

// EX stage
wire [31:0] alu_result;

alu u_alu(
    .alu_op     (ex_alu_op  ),
    .alu_src1   (ex_alu_src1),
    .alu_src2   (ex_alu_src2),
    .alu_result (alu_result )
    );

// EX/MEM pipeline register
reg         mem_valid;
reg  [31:0] mem_pc;
reg  [31:0] mem_alu_result;
reg  [31:0] mem_rkd_value;
reg         mem_res_from_mem;
reg         mem_gr_we;
reg         mem_mem_we;
reg  [ 4:0] mem_dest;

always @(posedge clk) begin
    if (reset) begin
        mem_valid        <= 1'b0;
        mem_pc           <= 32'b0;
        mem_alu_result   <= 32'b0;
        mem_rkd_value    <= 32'b0;
        mem_res_from_mem <= 1'b0;
        mem_gr_we        <= 1'b0;
        mem_mem_we       <= 1'b0;
        mem_dest         <= 5'b0;
    end
    else begin
        mem_valid        <= ex_valid;
        mem_pc           <= ex_pc;
        mem_alu_result   <= alu_result;
        mem_rkd_value    <= ex_rkd_value;
        mem_res_from_mem <= ex_res_from_mem;
        mem_gr_we        <= ex_gr_we;
        mem_mem_we       <= ex_mem_we;
        mem_dest         <= ex_dest;
    end
end

// MEM stage
assign data_sram_en    = mem_valid && (mem_res_from_mem || mem_mem_we);
assign data_sram_we    = (mem_valid && mem_mem_we) ? 4'b1111 : 4'b0000;
assign data_sram_addr  = mem_alu_result;
assign data_sram_wdata = mem_rkd_value;

// MEM/WB pipeline register
reg         wb_valid;
reg  [31:0] wb_pc;
reg  [31:0] wb_alu_result;
reg         wb_res_from_mem;
reg         wb_gr_we;
reg  [ 4:0] wb_dest;

always @(posedge clk) begin
    if (reset) begin
        wb_valid        <= 1'b0;
        wb_pc           <= 32'b0;
        wb_alu_result   <= 32'b0;
        wb_res_from_mem <= 1'b0;
        wb_gr_we        <= 1'b0;
        wb_dest         <= 5'b0;
    end
    else begin
        wb_valid        <= mem_valid;
        wb_pc           <= mem_pc;
        wb_alu_result   <= mem_alu_result;
        wb_res_from_mem <= mem_res_from_mem;
        wb_gr_we        <= mem_gr_we;
        wb_dest         <= mem_dest;
    end
end

assign raw_stall = id_valid &&
                  ((src1_need && (rj       != 5'b0) && ex_valid  && ex_gr_we  && ex_res_from_mem  && (rj       == ex_dest )) ||
                   (src1_need && (rj       != 5'b0) && mem_valid && mem_gr_we && mem_res_from_mem && (rj       == mem_dest)) ||
                   (src2_need && (src2_reg != 5'b0) && ex_valid  && ex_gr_we  && ex_res_from_mem  && (src2_reg == ex_dest )) ||
                   (src2_need && (src2_reg != 5'b0) && mem_valid && mem_gr_we && mem_res_from_mem && (src2_reg == mem_dest)));
assign stall = raw_stall;

// WB stage. BRAM read data is valid one cycle after the MEM request.
assign final_result = wb_res_from_mem ? data_sram_rdata : wb_alu_result;

assign rf_we    = wb_valid && wb_gr_we;
assign rf_waddr = wb_dest;
assign rf_wdata = final_result;

reg  [31:0] debug_wb_pc_r;
reg  [ 3:0] debug_wb_rf_we_r;
reg  [ 4:0] debug_wb_rf_wnum_r;
reg  [31:0] debug_wb_rf_wdata_r;

always @(posedge clk) begin
    if (reset) begin
        debug_wb_pc_r       <= 32'b0;
        debug_wb_rf_we_r    <= 4'b0;
        debug_wb_rf_wnum_r  <= 5'b0;
        debug_wb_rf_wdata_r <= 32'b0;
    end
    else begin
        debug_wb_pc_r       <= wb_pc;
        debug_wb_rf_we_r    <= {4{rf_we}};
        debug_wb_rf_wnum_r  <= wb_dest;
        debug_wb_rf_wdata_r <= rf_wdata;
    end
end

assign debug_wb_pc       = debug_wb_pc_r;
assign debug_wb_rf_we    = debug_wb_rf_we_r;
assign debug_wb_rf_wnum  = debug_wb_rf_wnum_r;
assign debug_wb_rf_wdata = debug_wb_rf_wdata_r;

endmodule
