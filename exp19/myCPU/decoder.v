//ID段异常译码：中断 > 取指异常 > syscall > break > 非法指令
module id_exception_decoder(
    input  wire [63:0] decoded_inst,
    input  wire [31:0] id_pc,
    input  wire        id_valid,
    input  wire        has_int,
    input  wire        inst_syscall,
    input  wire        inst_break,
    input  wire        fetch_exception,
    input  wire [ 5:0] fetch_ecode,
    output wire        inst_known,
    output wire        id_adef,
    output wire        id_exception,
    output wire [ 5:0] id_ecode
);

//有效指令才产生异常；异常码按同一优先级选择
assign inst_known  = |decoded_inst;
assign id_adef     = |id_pc[1:0];
assign id_exception = id_valid
                    && (has_int || id_adef || fetch_exception || inst_syscall
                                  || inst_break || !inst_known);
assign id_ecode = has_int      ? 6'h00 :
                  id_adef       ? 6'h08 :
                  fetch_exception ? fetch_ecode :
                  inst_syscall  ? 6'h0b :
                  inst_break    ? 6'h0c :
                                  6'h0d;

endmodule
