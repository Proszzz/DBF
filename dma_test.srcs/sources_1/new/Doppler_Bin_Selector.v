module Doppler_Bin_Selector (
    input                   aclk,
    input                   aresetn,
    
    // 来自Multi_Antenna_2D_FFT的输入接口
    input [31:0]            s_axis_tdata,
    input                   s_axis_tvalid,
    output                  s_axis_tready,
    input                   s_axis_tlast,
    input [7:0]             s_axis_tuser,           // 天线索引 {TX[3:0], RX[3:0]}
    input [11:0]            s_axis_range_doppler,   // {range[7:0], doppler[3:0]}
    
    // 到DBF_Processor的输出接口
    output [31:0]           m_axis_tdata,
    output                  m_axis_tvalid,
    input                   m_axis_tready,
    output                  m_axis_tlast,
    output [7:0]            m_axis_range_bin        // 当前输出的range bin
);

//=============================================================================
// 参数定义
//=============================================================================
parameter NUM_ANTENNAS = 192;       // 天线数量
parameter NUM_SAMPLES = 256;        // Range bin数量
parameter DOPPLER_BIN_0 = 4'd0;    // 目标Doppler bin

//=============================================================================
// 状态机定义
//=============================================================================
localparam IDLE = 2'd0;
localparam COLLECT = 2'd1;         // 收集D0数据
localparam OUTPUT = 2'd2;          // 输出重组后的数据

reg [1:0] current_state = IDLE;
reg [1:0] next_state;

//=============================================================================
// 输入信号解析
//=============================================================================
wire [7:0] input_range_bin = s_axis_range_doppler[11:4];
wire [3:0] input_doppler_bin = s_axis_range_doppler[3:0];
wire [7:0] input_antenna_idx = s_axis_tuser[7:0];
wire is_d0_data = (input_doppler_bin == DOPPLER_BIN_0);

//=============================================================================
// 控制信号
//=============================================================================
reg collection_complete;
reg output_active;  // 添加output_active信号，类似Multi_Antenna_2D_FFT

//=============================================================================
// 输出地址和索引控制
//=============================================================================
reg [7:0] output_range_bin;    // 当前输出的range bin索引
reg [7:0] output_antenna_idx;   // 当前输出的天线索引
reg [15:0] read_addr_reg;       // 读地址寄存器

//=============================================================================
// BRAM接口信号
//=============================================================================
wire [15:0] write_addr = input_range_bin * NUM_ANTENNAS + input_antenna_idx;
wire write_enable = (current_state == COLLECT) && s_axis_tvalid && s_axis_tready && is_d0_data;
wire [31:0] bram_dout;

// BRAM实例化 (带primitive output register，读延迟为2个周期)
d0_data_buffer u_bram (
    .clka(aclk),            // 写时钟 (Port A)
    .wea(write_enable),     // 写使能
    .addra(write_addr),     // 写地址
    .dina(s_axis_tdata),    // 写数据
    .clkb(aclk),            // 读时钟 (Port B)
    .enb(1'b1),             // 读使能始终为高（简化设计）
    .addrb(read_addr_reg),  // 读地址使用寄存器
    .doutb(bram_dout)       // 读数据输出
);

//=============================================================================
// 状态机转换逻辑
//=============================================================================
always @(posedge aclk) begin
    if (!aresetn) begin
        current_state <= IDLE;
    end else begin
        current_state <= next_state;
    end
end

always @(*) begin
    next_state = current_state;
    
    case (current_state)
        IDLE: begin
            if (s_axis_tvalid) begin
                next_state = COLLECT;
            end
        end
        
        COLLECT: begin
            if (collection_complete) begin
                next_state = OUTPUT;
            end
        end
        
        OUTPUT: begin
            // 所有数据输出完成
            if (output_cnt == NUM_SAMPLES * NUM_ANTENNAS - 1 && 
                output_valid && m_axis_tready) begin
                next_state = IDLE;
            end
        end
        
        default: next_state = IDLE;
    endcase
end

//=============================================================================
// 数据收集控制逻辑
//=============================================================================
always @(posedge aclk) begin
    if (!aresetn) begin
        collection_complete <= 1'b0;
    end else begin
        case (current_state)
            IDLE: begin
                collection_complete <= 1'b0;
            end
            
            COLLECT: begin
                // 检测到最后一个数据
                if (s_axis_tlast && s_axis_tvalid && s_axis_tready) begin
                    collection_complete <= 1'b1;
                end
            end
            
            OUTPUT: begin
                collection_complete <= 1'b0;
            end
        endcase
    end
end

//=============================================================================
// 输出控制逻辑（参考Multi_Antenna_2D_FFT的方式）
//=============================================================================
reg [15:0] output_cnt;  // 输出计数器


always @(posedge aclk) begin
    if (!aresetn) begin
        output_active <= 1'b0;
        read_addr_reg <= 16'd0;
        output_cnt <= 16'd0;
        output_range_bin <= 8'd0;
        output_antenna_idx <= 8'd0;
    end else begin
        case (current_state)
            OUTPUT: begin
                if (!output_active) begin
                    // 开始输出处理
                    output_active <= 1'b1;
                    read_addr_reg <= 16'd0;
                    output_cnt <= 16'd0;
                    output_range_bin <= 8'd0;
                    output_antenna_idx <= 8'd0;
                end else begin
                    // 只有在第一个数据准备好后，且握手成功时才更新地址
                    if (first_data_ready  && m_axis_tready) begin
                        // 更新读地址
                        if (output_cnt == NUM_SAMPLES * NUM_ANTENNAS - 1) begin
                            output_active <= 1'b0;
                            output_cnt <= 16'd0;
                            read_addr_reg <= 16'd0;
                        end else begin
                            output_cnt <= output_cnt + 1'b1;
                            read_addr_reg <= read_addr_reg + 1'b1;
                        end
                        
                        // 更新输出索引（用于跟踪当前输出位置）
                        if (output_antenna_idx == NUM_ANTENNAS - 1) begin
                            output_antenna_idx <= 8'd0;
                            if (output_range_bin == NUM_SAMPLES - 1) begin
                                output_range_bin <= 8'd0;
                            end else begin
                                output_range_bin <= output_range_bin + 1'b1;
                            end
                        end else begin
                            output_antenna_idx <= output_antenna_idx + 1'b1;
                        end
                    end
                end
            end
            
            default: begin
                output_active <= 1'b0;
                read_addr_reg <= 16'd0;
                output_cnt <= 16'd0;
                output_range_bin <= 8'd0;
                output_antenna_idx <= 8'd0;
            end
        endcase
    end
end

// 输出有效信号生成（考虑BRAM的2周期延迟）
reg [1:0] output_delay_cnt;
reg [1:0] valid_delay_cnt; 
reg first_data_ready;  // 标记第一个数据是否准备好
reg output_valid_internal;
reg output_valid_delayed_fall;

always @(posedge aclk) begin
    if (!aresetn) begin
        output_delay_cnt <= 2'd0;        
        first_data_ready <= 1'b0;
		output_valid_internal<=1'b0;
		output_valid_delayed_fall<=1'b0;
		valid_delay_cnt <= 2'd0;
    end else begin
        if (current_state == OUTPUT && output_active) begin
            // 延迟计数器只在开始时计数到2
            if (output_delay_cnt < 2'd2) begin
                output_delay_cnt <= output_delay_cnt + 1'b1;
                output_valid_internal <= 1'b0;
                first_data_ready <= 1'b0;
            end else begin
                // 第一个数据准备好
                first_data_ready <= 1'b1;
                // 只有当有数据可输出时才设置valid
                // valid延迟逻辑 - 等待2个额外周期
                if (valid_delay_cnt < 2'd2) begin
                    valid_delay_cnt <= valid_delay_cnt + 1'b1;
                    output_valid_internal <= 1'b0;
                end else begin
                    // 只有当有数据可输出时才设置valid
                    output_valid_internal <= (output_cnt <= NUM_SAMPLES * NUM_ANTENNAS - 1);
                end
            end
        end else begin
            output_delay_cnt <= 2'd0;
            output_valid_internal <= 1'b0;
            first_data_ready <= 1'b0;
			valid_delay_cnt <= 2'd0;
        end
		   // --- 第2步: 实现延迟拉低逻辑 ---
        // 记住上一个周期的valid状态
        output_valid_delayed_fall <= output_valid_internal; 

        // --- 第3步: 生成最终的output_valid信号 ---
        // 最终的valid是 "内部valid" 或 "上个周期的最终valid"
        // 这样当内部valid从1变0时，最终的valid还能保持一周期
     
    end
end
wire  output_valid = output_valid_internal | (output_valid_delayed_fall & ~output_valid_internal);
//=============================================================================
// 输出时序控制（range_bin和tlast需要延迟2周期以匹配BRAM数据）
//=============================================================================
// 延迟链用于同步控制信号和BRAM数据
reg [7:0] range_bin_d1, range_bin_d2;
reg [7:0] antenna_idx_d1, antenna_idx_d2;
reg tlast_condition;

always @(posedge aclk) begin
    if (!aresetn) begin
        range_bin_d1 <= 8'd0;
        range_bin_d2 <= 8'd0;
        antenna_idx_d1 <= 8'd0;
        antenna_idx_d2 <= 8'd0;
    end else begin
        // 第一级延迟
        range_bin_d1 <= output_range_bin;
        antenna_idx_d1 <= output_antenna_idx;
        
        // 第二级延迟
        range_bin_d2 <= range_bin_d1;
        antenna_idx_d2 <= antenna_idx_d1;
    end
end

// tlast信号生成（需要延迟2周期以匹配BRAM输出）
reg tlast_d1, tlast_d2;

always @(posedge aclk) begin
    if (!aresetn) begin
        tlast_d1 <= 1'b0;
        tlast_d2 <= 1'b0;
    end else begin
        // 原始tlast条件
        tlast_d1 <= (output_antenna_idx == NUM_ANTENNAS - 1) && 
                    (output_range_bin == NUM_SAMPLES - 1) &&
                    output_active;
        
        // 延迟以匹配BRAM数据
        tlast_d2 <= tlast_d1;
    end
end

//=============================================================================
// ILA调试接口
//=============================================================================
ila_doppler u_ila_doppler (
    .clk(aclk),
    
    // d0_data_buffer BRAM IP监控
    .probe0(output_valid),                        // 1-bit: 写使能
    .probe1(write_addr),                          // 16-bit: 写地址
    .probe2(s_axis_tdata),                        // 32-bit: 写数据
    .probe3(output_active),                       // 1-bit: 输出活跃
    .probe4(read_addr_reg),                       // 16-bit: 读地址
    .probe5(bram_dout),                           // 32-bit: 读数据
    
    // 控制信号
    .probe6(current_state),                       // 2-bit: 状态机
    .probe7(m_axis_tready),                       // 1-bit: 握手信号
    
    .probe8(range_bin_d2)                     // 8-bit: 当前range bin
);

//=============================================================================
// 输出接口信号
//=============================================================================
// 输入握手
assign s_axis_tready = ((current_state == COLLECT) && !collection_complete);

// 输出接口
assign m_axis_tdata = bram_dout;
assign m_axis_tvalid = output_valid;
assign m_axis_tlast = tlast_d2 && output_valid;
assign m_axis_range_bin = range_bin_d2;

endmodule