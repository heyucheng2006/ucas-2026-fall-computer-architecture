// mul.v : 32位乘法器模块（书6.2.1.1，调用Xilinx IP方法）
// 功能：支持有符号/无符号32位乘法，统一转化为33位有符号乘法实现
// 时序：模块延迟1拍（输入寄存一拍，组合乘法输出），占用EX/MEM两级流水
// 结果：result[63:0]为64位乘积（有符号/无符号乘积低64位相同）
module mul(
    input  wire         mul_clk,
    input  wire         resetn,
    input  wire         mul_signed,   //1: 有符号乘(mulh.w/mulh.wu按需) 0: 无符号乘
    input  wire  [31:0] x,
    input  wire  [31:0] y,
    output wire signed [63:0] result
);

    // 统一转化为33位有符号操作数：有符号时扩展符号位，无符号时高位补0
    wire signed [32:0] x_e;
    wire signed [32:0] y_e;
    assign x_e = {mul_signed & x[31], x};
    assign y_e = {mul_signed & y[31], y};

    // 第一级流水：输入寄存（EX级末拍捕获，冻结/阻塞时由外部保持EX级操作数）
    reg signed [32:0] x_r;
    reg signed [32:0] y_r;
    always @(posedge mul_clk) begin
        if (!resetn) begin
            x_r <= 33'sd0;
            y_r <= 33'sd0;
        end
        else begin
            x_r <= x_e;
            y_r <= y_e;
        end
    end

    // 第二级流水：组合乘法（MEM级可用），Vivado自动推导DSP48
    wire signed [65:0] prod;
    assign prod = x_r * y_r;

    // 66位乘积最高2位为符号扩展，可忽略
    assign result = prod[63:0];

endmodule
