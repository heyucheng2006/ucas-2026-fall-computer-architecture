// tlb.v：16项全相联TLB（书9.2、实践任务17）
// 双路组合查找、组合索引读、时钟沿写入；E控制表项存在，V保留给外部页无效异常判断。
// 大页PS=21，匹配VPPN[18:9]，以VA[21]选择奇偶页；小页PS=12，以VA[12]选择。
// 不增加复位端口，初始化由软件INVTLB或逐项写入完成，与教材接口保持一致。
module tlb #(
    parameter TLBNUM = 16
)(
    input wire clk,
    input wire [18:0] s0_vppn,
    input wire s0_va_bit12,
    input wire [9:0] s0_asid,
    output wire s0_found,
    output wire [$clog2(TLBNUM)-1:0] s0_index,
    output wire [19:0] s0_ppn,
    output wire [5:0] s0_ps,
    output wire [1:0] s0_plv,
    output wire [1:0] s0_mat,
    output wire s0_d,
    output wire s0_v,
    input wire [18:0] s1_vppn,
    input wire s1_va_bit12,
    input wire [9:0] s1_asid,
    output wire s1_found,
    output wire [$clog2(TLBNUM)-1:0] s1_index,
    output wire [19:0] s1_ppn,
    output wire [5:0] s1_ps,
    output wire [1:0] s1_plv,
    output wire [1:0] s1_mat,
    output wire s1_d,
    output wire s1_v,
    input wire invtlb_valid,
    input wire [4:0] invtlb_op,
    input wire we,
    input wire [$clog2(TLBNUM)-1:0] w_index,
    input wire w_e,
    input wire [18:0] w_vppn,
    input wire [5:0] w_ps,
    input wire [9:0] w_asid,
    input wire w_g,
    input wire [19:0] w_ppn0,
    input wire [1:0] w_plv0,
    input wire [1:0] w_mat0,
    input wire w_d0,
    input wire w_v0,
    input wire [19:0] w_ppn1,
    input wire [1:0] w_plv1,
    input wire [1:0] w_mat1,
    input wire w_d1,
    input wire w_v1,
    input wire [$clog2(TLBNUM)-1:0] r_index,
    output wire r_e,
    output wire [18:0] r_vppn,
    output wire [5:0] r_ps,
    output wire [9:0] r_asid,
    output wire r_g,
    output wire [19:0] r_ppn0,
    output wire [1:0] r_plv0,
    output wire [1:0] r_mat0,
    output wire r_d0,
    output wire r_v0,
    output wire [19:0] r_ppn1,
    output wire [1:0] r_plv1,
    output wire [1:0] r_mat1,
    output wire r_d1,
    output wire r_v1
);

    reg [TLBNUM-1:0] tlb_e;
    reg [TLBNUM-1:0] tlb_ps_large;
    reg [18:0] tlb_vppn [TLBNUM-1:0];
    reg [9:0] tlb_asid [TLBNUM-1:0];
    reg tlb_g [TLBNUM-1:0];
    reg [19:0] tlb_ppn0 [TLBNUM-1:0];
    reg [1:0] tlb_plv0 [TLBNUM-1:0];
    reg [1:0] tlb_mat0 [TLBNUM-1:0];
    reg tlb_d0 [TLBNUM-1:0];
    reg tlb_v0 [TLBNUM-1:0];
    reg [19:0] tlb_ppn1 [TLBNUM-1:0];
    reg [1:0] tlb_plv1 [TLBNUM-1:0];
    reg [1:0] tlb_mat1 [TLBNUM-1:0];
    reg tlb_d1 [TLBNUM-1:0];
    reg tlb_v1 [TLBNUM-1:0];

    wire [TLBNUM-1:0] match0, match1;
    wire [TLBNUM-1:0] inv_match;
    genvar i;
    generate for (i = 0; i < TLBNUM; i = i + 1) begin: gen_match
        // 两路独立并行比较全部表项；大页不比较VPPN低9位。
        wire va_match0 = (s0_vppn[18:9] == tlb_vppn[i][18:9])
                      && (tlb_ps_large[i] || s0_vppn[8:0] == tlb_vppn[i][8:0]);
        wire va_match1 = (s1_vppn[18:9] == tlb_vppn[i][18:9])
                      && (tlb_ps_large[i] || s1_vppn[8:0] == tlb_vppn[i][8:0]);
        wire asid_match = s1_asid == tlb_asid[i];
        assign match0[i] = tlb_e[i] && va_match0 && (tlb_g[i] || s0_asid == tlb_asid[i]);
        assign match1[i] = tlb_e[i] && va_match1 && (tlb_g[i] || asid_match);

        // INVTLB复用1号端口的ASID和VPPN；只清E，不改变其余表项内容。
        assign inv_match[i] = (invtlb_op == 5'd0) || (invtlb_op == 5'd1)
                            || ((invtlb_op == 5'd2) &&  tlb_g[i])
                            || ((invtlb_op == 5'd3) && !tlb_g[i])
                            || ((invtlb_op == 5'd4) && !tlb_g[i] && asid_match)
                            || ((invtlb_op == 5'd5) && !tlb_g[i] && asid_match && va_match1)
                            || ((invtlb_op == 5'd6) && (tlb_g[i] || asid_match) && va_match1);
    end endgenerate

    // 合法TLB内容对同一查询至多命中一项，以独热结果编码索引。
    reg [$clog2(TLBNUM)-1:0] index0, index1;
    integer j;
    always @(*) begin
        index0 = 0;
        index1 = 0;
        for (j = 0; j < TLBNUM; j = j + 1) begin
            index0 = index0 | ({$clog2(TLBNUM){match0[j]}} & j[$clog2(TLBNUM)-1:0]);
            index1 = index1 | ({$clog2(TLBNUM){match1[j]}} & j[$clog2(TLBNUM)-1:0]);
        end
    end
    assign s0_found = |match0;
    assign s1_found = |match1;
    assign s0_index = index0;
    assign s1_index = index1;

    // 未命中时只有found有意义；命中后按页大小选择奇页或偶页属性。
    wire odd0 = tlb_ps_large[index0] ? s0_vppn[8] : s0_va_bit12;
    wire odd1 = tlb_ps_large[index1] ? s1_vppn[8] : s1_va_bit12;
    assign s0_ps = tlb_ps_large[index0] ? 6'd21 : 6'd12;
    assign s0_ppn = odd0 ? tlb_ppn1[index0] : tlb_ppn0[index0];
    assign s0_plv = odd0 ? tlb_plv1[index0] : tlb_plv0[index0];
    assign s0_mat = odd0 ? tlb_mat1[index0] : tlb_mat0[index0];
    assign s0_d = odd0 ? tlb_d1[index0] : tlb_d0[index0];
    assign s0_v = odd0 ? tlb_v1[index0] : tlb_v0[index0];
    assign s1_ps = tlb_ps_large[index1] ? 6'd21 : 6'd12;
    assign s1_ppn = odd1 ? tlb_ppn1[index1] : tlb_ppn0[index1];
    assign s1_plv = odd1 ? tlb_plv1[index1] : tlb_plv0[index1];
    assign s1_mat = odd1 ? tlb_mat1[index1] : tlb_mat0[index1];
    assign s1_d = odd1 ? tlb_d1[index1] : tlb_d0[index1];
    assign s1_v = odd1 ? tlb_v1[index1] : tlb_v0[index1];

    // 索引读口直接读出整项，不受E或V影响。
    assign r_e = tlb_e[r_index];
    assign r_vppn = tlb_vppn[r_index];
    assign r_ps = tlb_ps_large[r_index] ? 6'd21 : 6'd12;
    assign r_asid = tlb_asid[r_index];
    assign r_g = tlb_g[r_index];
    assign r_ppn0 = tlb_ppn0[r_index];
    assign r_plv0 = tlb_plv0[r_index];
    assign r_mat0 = tlb_mat0[r_index];
    assign r_d0 = tlb_d0[r_index];
    assign r_v0 = tlb_v0[r_index];
    assign r_ppn1 = tlb_ppn1[r_index];
    assign r_plv1 = tlb_plv1[r_index];
    assign r_mat1 = tlb_mat1[r_index];
    assign r_d1 = tlb_d1[r_index];
    assign r_v1 = tlb_v1[r_index];

    // 写入和失效均在上升沿提交；正常指令互斥，若同时有效则写入优先。
    integer k;
    always @(posedge clk) begin
        if (we) begin
            tlb_ps_large[w_index] <= (w_ps == 6'd21);
            tlb_e[w_index] <= w_e;
            tlb_vppn[w_index] <= w_vppn;
            tlb_asid[w_index] <= w_asid;
            tlb_g[w_index] <= w_g;
            tlb_ppn0[w_index] <= w_ppn0;
            tlb_plv0[w_index] <= w_plv0;
            tlb_mat0[w_index] <= w_mat0;
            tlb_d0[w_index] <= w_d0;
            tlb_v0[w_index] <= w_v0;
            tlb_ppn1[w_index] <= w_ppn1;
            tlb_plv1[w_index] <= w_plv1;
            tlb_mat1[w_index] <= w_mat1;
            tlb_d1[w_index] <= w_d1;
            tlb_v1[w_index] <= w_v1;
        end
        else if (invtlb_valid) begin
            for (k = 0; k < TLBNUM; k = k + 1) begin
                if (inv_match[k]) tlb_e[k] <= 1'b0;
            end
        end
    end
endmodule
