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
    output wire [31:0] ex_entry, ex_return
);
reg [2:0] crmd, prmd;
reg [12:0] ecfg_lie;
reg [1:0] estat_sw;
reg [7:0] estat_hw;
reg estat_timer;
reg [5:0] estat_ecode;
reg [31:0] era, badv, tid, tcfg, timer_cnt;
reg [25:0] eentry;
reg [31:0] save0, save1, save2, save3;
wire [12:0] estat_is = {1'b0, estat_timer, 1'b0, estat_hw, estat_sw};
wire [31:0] merged = (wmask & wvalue) | (~wmask & rvalue);
wire sw_write = we && !wb_ex && !ertn_flush;
assign ex_entry = {eentry, 6'b0};
assign ex_return = era;
//全局和局部中断使能都有效时响应中断
assign has_int = crmd[2] && |(estat_is & ecfg_lie);
//CSR读出
always @(*) begin
    case (num)
        14'h000: rvalue = {28'b0, 1'b1, crmd};
        14'h001: rvalue = {29'b0, prmd};
        14'h004: rvalue = {19'b0, ecfg_lie};
        14'h005: rvalue = {1'b0, 9'b0, estat_ecode, 3'b0, estat_is};
        14'h006: rvalue = era;
        14'h007: rvalue = badv;
        14'h00c: rvalue = {eentry, 6'b0};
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
        crmd <= 0; prmd <= 0; ecfg_lie <= 0;
        estat_sw <= 0; estat_hw <= 0; estat_timer <= 0; estat_ecode <= 0;
        era <= 0; badv <= 0; eentry <= 0; tid <= 0;
        save0 <= 0; save1 <= 0; save2 <= 0; save3 <= 0;
        tcfg <= 0; timer_cnt <= 32'hffffffff;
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
            prmd <= crmd; crmd <= 0;
            era <= wb_pc; estat_ecode <= wb_ecode;
            if (wb_ecode == 6'h08 || wb_ecode == 6'h09) badv <= wb_badv;
        end else if (ertn_flush) crmd <= prmd;
        //CSR软件写
        if (sw_write) begin
            case (num)
                14'h000: crmd <= merged[2:0];
                14'h001: prmd <= merged[2:0];
                14'h004: ecfg_lie <= merged[12:0] & 13'h1bff;
                14'h005: estat_sw <= merged[1:0];
                14'h006: era <= merged;
                14'h00c: eentry <= merged[31:6];
                14'h030: save0 <= merged;
                14'h031: save1 <= merged;
                14'h032: save2 <= merged;
                14'h033: save3 <= merged;
                14'h040: tid <= merged;
                14'h041: tcfg <= merged;
            endcase
        end
    end
end
endmodule
