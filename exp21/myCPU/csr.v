`timescale 1ns / 1ps
//========== exp13新增：异常、中断和定时器CSR ==========
module csr(
    input wire clk, reset,
    input wire [13:0] num,
    input wire we,
    input wire [31:0] wmask, wvalue,
    output reg [31:0] rvalue,
    input wire wb_ex, ertn_flush,
    input wire [31:0] wb_pc,
    input wire [5:0] wb_ecode,
    input wire [31:0] wb_badv,
    input wire [7:0] hw_int,
    output wire has_int,
    output wire [31:0] ex_entry, ex_return,
    // exp18：CSR与TLB维护接口，提交使能由CPU的WB段产生。
    output wire [31:0] csr_tlbidx, csr_tlbehi, csr_tlbelo0, csr_tlbelo1, csr_asid,
    output wire [31:0] csr_crmd, csr_dmw0, csr_dmw1,
    output wire tlb_write_e,
    input wire tlbsrch_we, tlbsrch_found,
    input wire [3:0] tlbsrch_index,
    input wire tlbrd_we, tlb_r_e,
    input wire [5:0] tlb_r_ps,
    input wire [9:0] tlb_r_asid,
    input wire [31:0] tlb_r_tlbehi, tlb_r_tlbelo0, tlb_r_tlbelo1
);
reg [8:0] crmd;
reg [2:0] prmd;
reg [12:0] ecfg_lie;
reg [1:0] estat_sw;
reg [7:0] estat_hw;
reg estat_timer;
reg [5:0] estat_ecode;
reg [31:0] era, badv, tid, tcfg, timer_cnt;
reg [25:0] eentry;
reg [31:0] save0, save1, save2, save3;
reg [31:0] tlbidx, tlbehi, tlbelo0, tlbelo1;
reg [9:0] asid;
reg [25:0] tlbrentry;
reg [31:0] dmw0, dmw1;
assign csr_crmd = {23'b0, crmd};
assign csr_dmw0 = dmw0;
assign csr_dmw1 = dmw1;
wire tlb_exception = wb_ecode == 6'h3f || wb_ecode == 6'h01 || wb_ecode == 6'h02
                  || wb_ecode == 6'h03 || wb_ecode == 6'h04 || wb_ecode == 6'h07;
assign csr_tlbidx = tlbidx;
assign csr_tlbehi = tlbehi;
assign csr_tlbelo0 = tlbelo0;
assign csr_tlbelo1 = tlbelo1;
assign csr_asid = {8'b0, 8'd10, 6'b0, asid};
// 重填异常处理时强制填入有效项，其余情况由TLBIDX.NE决定E。
assign tlb_write_e = (estat_ecode == 6'h3f) || !tlbidx[31];
wire [12:0] estat_is = {1'b0, estat_timer, 1'b0, estat_hw, estat_sw};
wire [31:0] merged = (wmask & wvalue) | (~wmask & rvalue);
wire sw_write = we && !wb_ex && !ertn_flush;
assign ex_entry = (wb_ecode == 6'h3f) ? {tlbrentry, 6'b0} : {eentry, 6'b0};
assign ex_return = era;
//全局和局部中断使能都有效时响应中断
assign has_int = crmd[2] && |(estat_is & ecfg_lie);
//CSR读出
always @(*) begin
    case (num)
        14'h000: rvalue = csr_crmd;
        14'h001: rvalue = {29'b0, prmd};
        14'h004: rvalue = {19'b0, ecfg_lie};
        14'h005: rvalue = {1'b0, 9'b0, estat_ecode, 3'b0, estat_is};
        14'h006: rvalue = era;
        14'h007: rvalue = badv;
        14'h00c: rvalue = {eentry, 6'b0};
        14'h010: rvalue = tlbidx;
        14'h011: rvalue = tlbehi;
        14'h012: rvalue = tlbelo0;
        14'h013: rvalue = tlbelo1;
        14'h018: rvalue = csr_asid;
        14'h088: rvalue = {tlbrentry, 6'b0};
        14'h180: rvalue = dmw0;
        14'h181: rvalue = dmw1;
        14'h030: rvalue = save0;
        14'h031: rvalue = save1;
        14'h032: rvalue = save2;
        14'h033: rvalue = save3;
        14'h040: rvalue = tid;
        14'h041: rvalue = tcfg;
        14'h042: rvalue = timer_cnt;
        14'h044: rvalue = 0; //TICLR读出恒0
        default: rvalue = 0;
    endcase
end
//CSR更新
always @(posedge clk) begin
    if (reset) begin
        crmd <= 9'h008; prmd <= 0; ecfg_lie <= 0;
        estat_sw <= 0; estat_hw <= 0; estat_timer <= 0; estat_ecode <= 0;
        era <= 0; badv <= 0; eentry <= 0; tid <= 0;
        save0 <= 0; save1 <= 0; save2 <= 0; save3 <= 0;
        tcfg <= 0; timer_cnt <= 32'hffffffff;
        tlbidx <= 0; tlbehi <= 0; tlbelo0 <= 0; tlbelo1 <= 0;
        asid <= 0; tlbrentry <= 0;
        dmw0 <= 0; dmw1 <= 0;
    end else begin
        estat_hw <= hw_int;
        //定时器中断
        if (timer_cnt == 0) estat_timer <= 1;
        else if (sw_write && num == 14'h044 && wmask[0] && wvalue[0]) estat_timer <= 0;
        //定时器计数
        if (sw_write && num == 14'h041 && merged[0])
            timer_cnt <= {merged[31:2], 2'b0};
        else if (tcfg[0] && timer_cnt != 32'hffffffff) begin
            if (timer_cnt == 0 && tcfg[1]) timer_cnt <= {tcfg[31:2], 2'b0};
            else timer_cnt <= timer_cnt - 1'b1;
        end
        //异常和ertn
        if (wb_ex) begin
            prmd <= crmd[2:0]; crmd[2:0] <= 0;
            // 重填处理入口必须使用直接地址，ERTN后恢复页映射模式。
            if (wb_ecode == 6'h3f) begin crmd[3] <= 1; crmd[4] <= 0; end
            era <= wb_pc; estat_ecode <= wb_ecode;
            if (wb_ecode == 6'h08 || wb_ecode == 6'h09 || tlb_exception) badv <= wb_badv;
        end else if (ertn_flush) begin
            crmd[2:0] <= prmd;
            if (estat_ecode == 6'h3f) begin crmd[3] <= 0; crmd[4] <= 1; end
        end
        //CSR软件写
        if (sw_write) begin
            case (num)
                14'h000: crmd <= merged[8:0];
                14'h001: prmd <= merged[2:0];
                14'h004: ecfg_lie <= merged[12:0] & 13'h1bff;
                14'h005: estat_sw <= merged[1:0];
                14'h006: era <= merged;
                14'h00c: eentry <= merged[31:6];
                14'h010: tlbidx <= merged & 32'hbf00000f;
                14'h011: tlbehi <= merged & 32'hffffe000;
                14'h012: tlbelo0 <= merged & 32'h0fffff7f;
                14'h013: tlbelo1 <= merged & 32'h0fffff7f;
                14'h018: asid <= merged[9:0];
                14'h088: tlbrentry <= merged[31:6];
                14'h180: dmw0 <= merged & 32'hee000039;
                14'h181: dmw1 <= merged & 32'hee000039;
                14'h030: save0 <= merged;
                14'h031: save1 <= merged;
                14'h032: save2 <= merged;
                14'h033: save3 <= merged;
                14'h040: tid <= merged;
                14'h041: tcfg <= merged;
            endcase
        end
        // TLBSRCH只修改NE和命中索引，未命中时保留原索引和PS。
        else if (tlbsrch_we) begin
            tlbidx[31] <= !tlbsrch_found;
            if (tlbsrch_found) tlbidx[3:0] <= tlbsrch_index;
        end
        // TLBRD无效项时必须清空映射信息，Index域仍保持不变。
        else if (tlbrd_we) begin
            tlbidx[31] <= !tlb_r_e;
            tlbidx[29:24] <= tlb_r_e ? tlb_r_ps : 6'b0;
            asid <= tlb_r_e ? tlb_r_asid : 10'b0;
            tlbehi <= tlb_r_e ? tlb_r_tlbehi : 32'b0;
            tlbelo0 <= tlb_r_e ? tlb_r_tlbelo0 : 32'b0;
            tlbelo1 <= tlb_r_e ? tlb_r_tlbelo1 : 32'b0;
        end
        // TLB相关异常记录故障虚页号，优先于软件写和TLB读回。
        if (wb_ex && tlb_exception) tlbehi <= {wb_badv[31:13], 13'b0};
    end
end
endmodule
