// mmu.v：组合地址翻译和页权限检查（书9.4）
// 取指、访存各使用一份；TLB查找在外部完成，此处选择直接地址、DMW或TLB结果。
module mmu(
    input wire [31:0] vaddr,
    input wire [31:0] crmd, dmw0, dmw1,
    input wire is_fetch, is_store,
    input wire tlb_found,
    input wire [19:0] tlb_ppn,
    input wire [5:0] tlb_ps,
    input wire [1:0] tlb_plv, tlb_mat,
    input wire tlb_d, tlb_v,
    output wire [31:0] paddr,
    output wire [1:0] mat,
    output wire fault,
    output wire [5:0] ecode
);
    wire [1:0] plv = crmd[1:0];
    wire mapped = !crmd[3] && crmd[4];
    wire hit0 = mapped && (vaddr[31:29] == dmw0[31:29])
                      && ((plv == 0 && dmw0[0]) || (plv == 3 && dmw0[3]));
    wire hit1 = mapped && (vaddr[31:29] == dmw1[31:29])
                      && ((plv == 0 && dmw1[0]) || (plv == 3 && dmw1[3]));
    wire use_tlb = mapped && !hit0 && !hit1;
    wire [31:0] tlb_paddr = (tlb_ps == 6'd21)
                         ? {tlb_ppn[19:9], vaddr[20:0]} : {tlb_ppn, vaddr[11:0]};

    // DA/PG的合法组合只有10和01；保留组合按直接地址处理。
    assign paddr = !mapped ? vaddr : hit0 ? {dmw0[27:25], vaddr[28:0]}
                                  : hit1 ? {dmw1[27:25], vaddr[28:0]} : tlb_paddr;
    assign mat = !mapped ? (is_fetch ? crmd[6:5] : crmd[8:7])
                         : hit0 ? dmw0[5:4] : hit1 ? dmw1[5:4] : tlb_mat;
    // LA32的虚地址空间没有非法地址空洞；异常顺序为重填、无效、权限、修改。
    assign fault = use_tlb && (!tlb_found || !tlb_v || plv > tlb_plv || (is_store && !tlb_d));
    assign ecode = !tlb_found ? 6'h3f : !tlb_v ? (is_fetch ? 6'h03 : is_store ? 6'h02 : 6'h01)
                                           : (plv > tlb_plv) ? 6'h07 : 6'h04;
endmodule
