// div.v : 32位除法器模块（书6.2.1.2，调用Xilinx div_gen IP）
// 功能：支持有符号/无符号32位除法，统一转化为绝对值无符号除法 + 结果符号修正实现
//       有符号时：商符号 = 被除数符号^除数符号，余数符号 = 被除数符号（LoongArch语义）
// 流控：busy状态机 + 单拍启动请求；NonBlocking IP无tready，不存在valid/ready握手
//       两个输入tvalid同时置起一拍，防止同一条除法指令被重复提交
// 时序：div置起后的时钟沿采样启动请求，IP运算（Manual latency=32拍）后complete单拍脉冲
//       complete优先清busy：除法冻结的CPU中back-to-back除法时，防止complete拍用旧
//       操作数重复提交（complete拍末流水推进，EX级操作数更新）
module div(
    input  wire        div_clk,
    input  wire        resetn,
    input  wire        cancel,       //取消当前请求
    input  wire        div,          //除法请求（除法冻结期间保持为1）
    input  wire        div_signed,   //1:有符号除法 0:无符号除法
    input  wire  [31:0] x,           //被除数
    input  wire  [31:0] y,           //除数
    output wire  [31:0] s,           //商
    output wire  [31:0] r,           //余数
    output wire        complete      //除法完成，单拍脉冲
);

    // 第一步：求x/y的绝对值并判断商、余数符号（无符号除法时符号位视为0）
    wire x_signed = x[31] & div_signed;
    wire y_signed = y[31] & div_signed;
    wire s_signed = x_signed ^ y_signed;   //商的符号
    wire r_signed = x_signed;              //余数的符号

    wire [31:0] x_abs;
    wire [31:0] y_abs;
    assign x_abs = ({32{x_signed}} ^ x) + {31'd0, x_signed};  //负数取反加1
    assign y_abs = ({32{y_signed}} ^ y) + {31'd0, y_signed};

    //单拍启动请求
    wire m_axis_dout_tvalid;
    reg busy;
    reg canceled;
    wire div_start = div & ~busy & ~cancel & resetn;

    //取消后等待IP返回，防止旧结果进入下一次除法
    always @(posedge div_clk) begin
        if (!resetn) begin
            busy <= 1'b0;
            canceled <= 1'b0;
        end
        else if (m_axis_dout_tvalid) begin
            busy <= 1'b0;
            canceled <= 1'b0;
        end
        else if (cancel && busy) begin
            canceled <= 1'b1;
        end
        else if (div_start) begin
            busy <= 1'b1;
            canceled <= 1'b0;
        end
    end

    // 与IP采样启动请求同沿锁存符号（IP运算期间x/y可能被流水线推进改变）
    reg s_signed_r;
    reg r_signed_r;
    always @(posedge div_clk) begin
        if (!resetn) begin
            s_signed_r <= 1'b0;
            r_signed_r <= 1'b0;
        end
        else if (div_start) begin
            s_signed_r <= s_signed;
            r_signed_r <= r_signed;
        end
    end

    //取消的结果不产生complete
    wire [63:0] m_axis_dout_tdata;
    assign complete = m_axis_dout_tvalid && busy && !canceled && !cancel;

    // div_gen IP：Radix2 / 32-32位 / 无符号 / Remainder / NonBlocking / 无除0检测
    // Manual latency = 32拍（Automatic为34拍，超出div_tb的34拍超时限制）
    div_gen_0 u_div_gen (
        .aclk(div_clk),
        .s_axis_divisor_tvalid (div_start),
        .s_axis_divisor_tdata  (y_abs),
        .s_axis_dividend_tvalid(div_start),
        .s_axis_dividend_tdata (x_abs),
        .m_axis_dout_tvalid    (m_axis_dout_tvalid),
        .m_axis_dout_tdata     (m_axis_dout_tdata)
    );

    // 第二步：从IP取绝对值商、余数（[63:32]=商，[31:0]=余数，见书6.2.1.2）
    wire [31:0] s_abs = m_axis_dout_tdata[63:32];
    wire [31:0] r_abs = m_axis_dout_tdata[31:0];

    // 第三步：依据锁存的符号位修正结果（负数取反加1）
    assign s = ({32{s_signed_r}} ^ s_abs) + {31'd0, s_signed_r};
    assign r = ({32{r_signed_r}} ^ r_abs) + {31'd0, r_signed_r};

endmodule
