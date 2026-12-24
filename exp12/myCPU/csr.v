`timescale 1ns / 1ps
//========== exp12新增：控制状态寄存器（书7.3.3） ==========
//CSR指令读写、syscall异常响应和ertn返回均在WB段处理，保证按程序顺序更新状态
//csrrd只读；csrwr/csrxchg在写CSR的同时，将更新前的旧值返回通用寄存器rd
module csr(
    input wire clk, reset,
    input wire [13:0] num,             //CSR编号：来自指令的[23:10]位
    input wire we,                    //WB段CSR写使能，异常/返回冲刷时禁止软件写
    input wire [31:0] wmask, wvalue,   //写掩码与写数据：mask为1的位更新，为0的位保持
    output reg [31:0] rvalue,          //组合读出CSR旧值，供WB写回和掩码合并使用
    input wire wb_ex, ertn_flush,      //WB段syscall异常、ertn返回提交标志
    input wire [31:0] wb_pc,           //异常指令PC，写入ERA（硬件不自动加4）
    output wire [31:0] ex_entry, ex_return //异常入口EENTRY、异常返回地址ERA
);
reg [2:0] crmd, prmd;    //CRMD：[2]=IE、[1:0]=PLV；PRMD：[2]=PIE、[1:0]=PPLV
reg [1:0] estat_is;      //ESTAT软件中断状态IS[1:0]，exp12只维护状态，不响应中断
reg [5:0] estat_ecode;   //ESTAT异常码ECODE[21:16]，仅由硬件异常响应更新
reg [31:0] era;         //异常返回地址，异常时记录PC，也允许软件通过CSR指令修改
reg [25:0] eentry;      //异常入口只保存[31:6]，低6位恒0，保证64字节对齐
reg [31:0] save0, save1, save2, save3; //软件保存临时数据，无硬件自动更新行为
//csrwr的wmask为全1；csrxchg按rj提供的掩码更新，其余位保留CSR旧值
wire [31:0] merged = (wmask & wvalue) | (~wmask & rvalue);
assign ex_entry = {eentry, 6'b0};
assign ex_return = era;
//CSR组合读出：未实现字段和保留位均返回0，不存在的CSR编号读0、写无效
//当前仅支持直接地址翻译，按书7.3.3固定CRMD.DA=1、PG/DATF/DATM=0
always @(*) begin
    case (num)
        14'h000: rvalue = {28'b0, 1'b1, crmd}; //CRMD：DA位于[3]，低3位为IE/PLV
        14'h001: rvalue = {29'b0, prmd};
        14'h005: rvalue = {1'b0, 9'b0, estat_ecode, 14'b0, estat_is}; //ESTAT：ESUBCODE及其余IS位恒0
        14'h006: rvalue = era;
        14'h00c: rvalue = {eentry, 6'b0};
        14'h030: rvalue = save0;
        14'h031: rvalue = save1;
        14'h032: rvalue = save2;
        14'h033: rvalue = save3;
        default: rvalue = 32'b0;
    endcase
end
//更新优先级：复位 > syscall异常 > ertn返回 > CSR软件写，避免同拍多来源覆盖
always @(posedge clk) begin
    if (reset) begin
        crmd <= 0; prmd <= 0; estat_is <= 0; estat_ecode <= 0;
        era <= 0; eentry <= 0;
        save0 <= 0; save1 <= 0; save2 <= 0; save3 <= 0;
    end else begin
        if (wb_ex) begin
            //syscall：保存原特权等级与中断使能，再进入PLV0并关闭中断
            //ERA记录syscall自身PC；软件处理后按需将ERA加4，再执行ertn
            prmd <= crmd;
            crmd <= 0;
            era <= wb_pc;
            estat_ecode <= 6'h0b; //系统调用异常SYS，异常子码ESUBCODE读出固定为0
        end else if (ertn_flush) begin
            //ertn：恢复异常前的PLV/IE；跳转ERA与流水冲刷由mycpu_top同步完成
            crmd <= prmd;
        end else if (we) begin
            //软件写只更新各CSR允许写入的字段，固定字段/只读字段不受掩码写影响
            case (num)
                14'h000: crmd <= merged[2:0];
                14'h001: prmd <= merged[2:0];
                14'h005: estat_is <= merged[1:0]; //ESTAT仅IS[1:0]可写，ECODE/ESUBCODE只读
                14'h006: era <= merged;
                14'h00c: eentry <= merged[31:6];
                14'h030: save0 <= merged;
                14'h031: save1 <= merged;
                14'h032: save2 <= merged;
                14'h033: save3 <= merged;
            endcase
        end
    end
end
endmodule
