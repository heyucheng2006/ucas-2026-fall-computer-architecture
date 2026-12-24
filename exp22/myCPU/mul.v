// mul.v : 32位组合乘法器模块
// 功能：支持有符号/无符号32位乘法，统一转化为33位有符号乘法实现
// 时序：符号扩展与乘法均在EX级组合完成，结果由EX/MEM寄存器捕获
// 结果：result[63:0]为64位乘积（有符号/无符号乘积低64位相同）
module mul(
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

    // EX级组合乘法，Vivado自动推导DSP48；不再单独寄存扩展后的操作数
    wire signed [65:0] prod;
    assign prod = x_e * y_e;

    // 66位乘积最高2位为符号扩展，可忽略
    assign result = prod[63:0];

endmodule
