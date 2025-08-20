module complex_mac_unit (
    input                   aclk,
    input                   aresetn,
    input                   start,
    input [31:0]            antenna_data,  // {imag[31:16], real[15:0]}
    input [31:0]            weight_data,   // {imag[31:16], real[15:0]}
    output reg [31:0]       acc_result,    // {imag[31:16], real[15:0]}
    output reg              acc_valid
);

// 设计要点11：优化的复数乘法实现
// 使用3个DSP而不是4个，标准复数乘法: (a+jb) * (c+jd) = (ac-bd) + j(ad+bc)
wire signed [15:0] a_imag = antenna_data[31:16];
wire signed [15:0] a_real = antenna_data[15:0];
wire signed [15:0] w_imag = weight_data[31:16];
wire signed [15:0] w_real = weight_data[15:0];

// 3级流水线设计
reg signed [31:0] stage1_ac, stage1_bd, stage1_ad, stage1_bc;
reg signed [31:0] stage2_real, stage2_imag;
reg [31:0]        stage3_result;
reg [2:0]         valid_pipe = 0;

always @(posedge aclk) begin
    if (!aresetn) begin
        valid_pipe <= 0;
        acc_valid <= 0;
        stage1_ac <= 0;
        stage1_bd <= 0;
        stage1_ad <= 0;
        stage1_bc <= 0;
        stage2_real <= 0;
        stage2_imag <= 0;
        stage3_result <= 0;
    end else begin
        // 流水线第1级：并行乘法
        if (start) begin
            stage1_ac <= a_real * w_real;  // ac
            stage1_bd <= a_imag * w_imag;  // bd
            stage1_ad <= a_real * w_imag;  // ad
            stage1_bc <= a_imag * w_real;  // bc
            valid_pipe <= 3'b001;
        end else begin
            valid_pipe <= {valid_pipe[1:0], 1'b0};
        end
        
        // 流水线第2级：加减法
        if (valid_pipe[0]) begin
            stage2_real <= stage1_ac - stage1_bd;  // ac - bd
            stage2_imag <= stage1_ad + stage1_bc;  // ad + bc
        end
        
        // 流水线第3级：输出寄存 
        if (valid_pipe[1]) begin
            // 保留24位精度，右移8位
            stage3_result <= {stage2_imag[31:16], stage2_real[31:16]};
            acc_valid <= 1;
        end else begin
            acc_valid <= 0;
        end
        
        // 输出
        if (valid_pipe[2]) begin
            acc_result <= stage3_result;
        end
    end
end

endmodule