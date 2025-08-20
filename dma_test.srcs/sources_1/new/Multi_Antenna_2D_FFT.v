module Multi_Antenna_2D_FFT (
    input                   aclk,
    input                   aresetn,
    // 输入接口
    input [31:0]            s_axis_tdata,
    input                   s_axis_tvalid,
    output                  s_axis_tready,
    input                   s_axis_tlast,
    // 输出接口
    output [31:0]           m_axis_tdata,
    output                  m_axis_tvalid,
    input                   m_axis_tready,
    output                  m_axis_tlast,
    output [7:0]            m_axis_tuser,          // 天线索引
    output [11:0]           m_axis_range_doppler   // [11:4] range_bin, [3:0] doppler_bin
);

// 参数配置
parameter NUM_RX = 16;              // 接收天线数量
parameter NUM_TX = 12;              // 发射天线数量  
parameter NUM_SAMPLES = 256;        // 每个chirp的采样点数（Range维度）
parameter NUM_CHIRPS = 16;          // Chirp数量（Doppler维度）
parameter TOTAL_ANTENNAS = NUM_RX * NUM_TX; // 192个虚拟天线

// 状态机定义
localparam IDLE     = 3'd0;
localparam COLLECT  = 3'd1;
localparam PROCESS  = 3'd2;
localparam OUTPUT   = 3'd3;

// 状态机
reg [2:0] current_state = IDLE;
reg [2:0] next_state;

// 天线计数器
reg [3:0] rx_cnt = 0;              // 0 ~ NUM_RX-1
reg [3:0] tx_cnt = 0;              // 0 ~ NUM_TX-1

// 数据收集计数器
reg [7:0] sample_cnt = 0;          // 0 ~ NUM_SAMPLES-1
reg [3:0] chirp_cnt = 0;           // 0 ~ NUM_CHIRPS-1

// Range-Doppler输出索引
reg [7:0] range_bin = 0;           // 0 ~ NUM_SAMPLES-1
reg [3:0] doppler_bin = 0;         // 0 ~ NUM_CHIRPS-1

// 数据缓冲区 - 存储单个天线的range-doppler数据
(* ram_style = "block" *) reg [31:0] antenna_data_buffer [0:NUM_SAMPLES*NUM_CHIRPS-1];
reg [12:0] buffer_write_addr = 0;
reg [12:0] buffer_read_addr = 0;
reg        buffer_full = 0;

// 2D FFT输出缓冲
(* ram_style = "block" *) reg [31:0] fft_output_buffer [0:NUM_SAMPLES*NUM_CHIRPS-1];
reg [12:0] fft_output_write_addr = 0;
reg [12:0] output_read_addr = 0;

// FFT核心接口信号
wire [31:0] fft_core_tdata_in;
wire        fft_core_tvalid_in;
wire        fft_core_tready_in;
wire        fft_core_tlast_in;
wire [31:0] fft_core_tdata_out;
wire        fft_core_tvalid_out;
wire        fft_core_tready_out;
wire        fft_core_tlast_out;

// FFT输入控制信号
reg [12:0] fft_input_cnt = 0;      // 使用13位以支持4096个数据点
reg        fft_active = 0;          // FFT处理激活标志
reg [31:0] fft_core_tdata_in_reg;
reg        fft_core_tvalid_in_reg;

// 输出控制信号
reg [31:0] m_axis_tdata_reg;
reg        m_axis_tvalid_reg;
reg        m_axis_tlast_reg;

// BRAM读取流水线寄存器
reg        output_valid_d1;     // 延迟一拍的有效信号
reg        output_last_d1;      // 延迟一拍的最后数据标志
reg [7:0]  range_bin_d1;        // 延迟一拍的range索引
reg [3:0]  doppler_bin_d1;      // 延迟一拍的doppler索引
reg [7:0]  antenna_idx_d1;      // 延迟一拍的天线索引

// FFT输入连接
assign fft_core_tdata_in = fft_core_tdata_in_reg;
assign fft_core_tvalid_in = fft_core_tvalid_in_reg;
assign fft_core_tlast_in = (fft_input_cnt == NUM_SAMPLES * NUM_CHIRPS - 1) && fft_core_tvalid_in;
assign fft_core_tready_out = (current_state == PROCESS);

// 实例化2D FFT核心模块
FFT_2D_Top u_fft_2d_core (
    .aclk(aclk),
    .aresetn(aresetn),
    // 输入接口
    .s_axis_data_tdata(fft_core_tdata_in),
    .s_axis_data_tvalid(fft_core_tvalid_in),
    .s_axis_data_tready(fft_core_tready_in),
    .s_axis_data_tlast(fft_core_tlast_in),
    // 输出接口
    .m_axis_data_tdata(fft_core_tdata_out),
    .m_axis_data_tvalid(fft_core_tvalid_out),
    .m_axis_data_tready(fft_core_tready_out),
    .m_axis_data_tlast(fft_core_tlast_out)
);

//=============================================================================
// 状态机控制
//=============================================================================

// 状态机更新
always @(posedge aclk) begin
    if (!aresetn) begin
        current_state <= IDLE;
    end else begin
        current_state <= next_state;
    end
end

// 状态机转换逻辑
always @(*) begin
    next_state = current_state;
    
    case (current_state)
        IDLE: begin
            if (s_axis_tvalid) begin
                next_state = COLLECT;
            end
        end
        
        COLLECT: begin
            if (buffer_full) begin
                next_state = PROCESS;
            end
        end
        
        PROCESS: begin
            if (fft_core_tlast_out && fft_core_tvalid_out && fft_core_tready_out) begin
                next_state = OUTPUT;
            end
        end
        
        OUTPUT: begin
            if (output_read_addr == NUM_SAMPLES * NUM_CHIRPS - 1 && m_axis_tvalid && m_axis_tready) begin
                if (tx_cnt == NUM_TX - 1 && rx_cnt == NUM_RX - 1) begin
                    next_state = IDLE;  // 所有天线处理完成
                end else begin
                    next_state = COLLECT;  // 继续处理下一个天线
                end
            end
        end
        
        default: next_state = IDLE;
    endcase
end

//=============================================================================
// 数据收集逻辑
//=============================================================================

always @(posedge aclk) begin
    if (!aresetn) begin
        sample_cnt <= 0;
        chirp_cnt <= 0;
        buffer_write_addr <= 0;
        buffer_full <= 0;
    end else begin
        case (current_state)
            IDLE: begin
                buffer_full <= 0;
                buffer_write_addr <= 0;
                sample_cnt <= 0;
                chirp_cnt <= 0;
            end
            
            COLLECT: begin
                if (s_axis_tvalid && s_axis_tready) begin
                    // 存储输入数据
                    antenna_data_buffer[buffer_write_addr] <= s_axis_tdata;
                    
                    // 更新写地址和buffer满标志
                    if (buffer_write_addr == NUM_SAMPLES * NUM_CHIRPS - 1) begin
                        buffer_full <= 1;
                        buffer_write_addr <= 0;
                    end else begin
                        buffer_write_addr <= buffer_write_addr + 1;
                    end
                    
                    // 更新采样和chirp计数器
                    if (sample_cnt == NUM_SAMPLES - 1) begin
                        sample_cnt <= 0;
                        if (chirp_cnt == NUM_CHIRPS - 1) begin
                            chirp_cnt <= 0;
                        end else begin
                            chirp_cnt <= chirp_cnt + 1;
                        end
                    end else begin
                        sample_cnt <= sample_cnt + 1;
                    end
                end
            end
            
            PROCESS: begin
                buffer_full <= 0;  // 清除buffer满标志，为下一次收集做准备
            end
            
            default: begin
                buffer_full <= 0;
            end
        endcase
    end
end

//=============================================================================
// FFT处理控制
//=============================================================================

// FFT有效信号生成
always @(posedge aclk) begin
    if (!aresetn) begin
        fft_core_tvalid_in_reg <= 0;
    end else begin
        fft_core_tvalid_in_reg <= fft_active && (current_state == PROCESS);
    end
end

// FFT输入数据控制
always @(posedge aclk) begin
    if (!aresetn) begin
        buffer_read_addr <= 0;
        fft_input_cnt <= 0;
        fft_active <= 0;
        fft_core_tdata_in_reg <= 0;
    end else begin
        case (current_state)
            PROCESS: begin
                if (!fft_active) begin
                    // 开始FFT处理
                    fft_active <= 1;
                    buffer_read_addr <= 0;
                    fft_input_cnt <= 0;
                end else if (fft_core_tvalid_in_reg && fft_core_tready_in) begin
                    // 更新计数器和地址
                    if (fft_input_cnt == NUM_SAMPLES * NUM_CHIRPS - 1) begin
                        fft_active <= 0;
                        fft_input_cnt <= 0;
                        buffer_read_addr <= 0;
                    end else begin
                        fft_input_cnt <= fft_input_cnt + 1;
                        buffer_read_addr <= buffer_read_addr + 1;
                    end
                end
                
                // 读取数据（提前一个周期读取）
                if (fft_active) begin
                    fft_core_tdata_in_reg <= antenna_data_buffer[buffer_read_addr];
                end
            end
            
            default: begin
                fft_active <= 0;
                buffer_read_addr <= 0;
                fft_input_cnt <= 0;
                fft_core_tdata_in_reg <= 0;
            end
        endcase
    end
end

// FFT输出缓冲
always @(posedge aclk) begin
    if (!aresetn) begin
        fft_output_write_addr <= 0;
    end else begin
        case (current_state)
            PROCESS: begin
                if (fft_core_tvalid_out && fft_core_tready_out) begin
                    // 存储FFT输出数据
                    fft_output_buffer[fft_output_write_addr] <= fft_core_tdata_out;
                    
                    // 更新写地址
                    if (fft_core_tlast_out) begin
                        fft_output_write_addr <= 0;
                    end else begin
                        fft_output_write_addr <= fft_output_write_addr + 1;
                    end
                end
            end
            
            default: begin
                fft_output_write_addr <= 0;
            end
        endcase
    end
end

//=============================================================================
// 输出控制和天线管理
//=============================================================================

reg output_active = 0;

// 输出控制和天线管理
always @(posedge aclk) begin
    if (!aresetn) begin
        output_read_addr <= 0;
        output_active <= 0;
        m_axis_tvalid_reg <= 0;
        m_axis_tdata_reg <= 0;
        m_axis_tlast_reg <= 0;
        rx_cnt <= 0;
        tx_cnt <= 0;
        range_bin <= 0;
        doppler_bin <= 0;
    end else begin
        case (current_state)
            OUTPUT: begin
                if (!output_active) begin
                    // 开始输出处理
                    output_active <= 1;
                    output_read_addr <= 0;
                    range_bin <= 0;
                    doppler_bin <= 0;
                end else if (m_axis_tvalid_reg && m_axis_tready) begin
                    // 更新读地址
                    if (output_read_addr == NUM_SAMPLES * NUM_CHIRPS - 1) begin
                        output_active <= 0;
                        output_read_addr <= 0;
                        
                        // 更新天线计数器
                        if (rx_cnt == NUM_RX - 1) begin
                            rx_cnt <= 0;
                            if (tx_cnt == NUM_TX - 1) begin
                                tx_cnt <= 0;  // 所有天线完成
                            end else begin
                                tx_cnt <= tx_cnt + 1;
                            end
                        end else begin
                            rx_cnt <= rx_cnt + 1;
                        end
                    end else begin
                        output_read_addr <= output_read_addr + 1;
                        
                        // 更新range和doppler索引
                        if (doppler_bin == NUM_CHIRPS - 1) begin
                            doppler_bin <= 0;
                            range_bin <= range_bin + 1;
                        end else begin
                            doppler_bin <= doppler_bin + 1;
                        end
                    end
                end
                
                // 读取数据（提前一个周期读取）
                if (output_active) begin
                    m_axis_tdata_reg <= fft_output_buffer[output_read_addr];
                    m_axis_tvalid_reg <= 1;
                    // 设置最后数据标志
                    m_axis_tlast_reg <= (output_read_addr == NUM_SAMPLES * NUM_CHIRPS - 1) && 
                                       (tx_cnt == NUM_TX - 1) && (rx_cnt == NUM_RX - 1);
                end
            end
            
            default: begin
                output_active <= 0;
                output_read_addr <= 0;
                m_axis_tvalid_reg <= 0;
                m_axis_tlast_reg <= 0;
            end
        endcase
    end
end

// 由于BRAM读取有一个周期延迟，需要延迟控制信号
reg [7:0] antenna_idx_delayed;
reg [7:0] range_bin_delayed;
reg [3:0] doppler_bin_delayed;

always @(posedge aclk) begin
    if (!aresetn) begin
        antenna_idx_delayed <= 0;
        range_bin_delayed <= 0;
        doppler_bin_delayed <= 0;
    end else begin
        // 延迟一拍以匹配BRAM数据
        antenna_idx_delayed <= tx_cnt * NUM_RX + rx_cnt;
        range_bin_delayed <= range_bin;
        doppler_bin_delayed <= doppler_bin;
    end
end




//=============================================================================
// ILA调试接口（可选）
//=============================================================================

ila_2d_fft_bram u_ila_2d_fft (
    .clk(aclk),
    
    // antenna_data_buffer BRAM监控
    .probe0(buffer_read_addr),                     // 13-bit: 写地址
    .probe1(fft_core_tdata_in_reg),                          // 32-bit: 写数据
    .probe2(fft_active ),        // 1-bit: 写使能
    .probe3(buffer_read_addr),                      // 13-bit: 读地址
    .probe4(doppler_bin_delayed), // 4-bit: 读数据
    .probe5(range_bin_delayed),                            // 8-bit: 读使能
    
    // fft_output_buffer BRAM监控
    .probe6(m_axis_range_doppler),                 // 12-bit: FFT输出写地址
    .probe7(fft_core_tdata_out),                    // 32-bit: FFT输出写数据
    .probe8(fft_core_tvalid_out ), // 1-bit: FFT输出写使能
    .probe9(output_read_addr),                      // 13-bit: 输出读地址
    .probe10(m_axis_tdata_reg),  // 32-bit: 输出读数据
    .probe11(m_axis_tvalid ),       // 1-bit: 输出读使能
    
    // 状态和控制信号
    .probe12(current_state),                        // 3-bit: 状态机
    .probe13({rx_cnt, tx_cnt}),                    // 8-bit: 天线计数
    .probe14(m_axis_tlast)              // 12-bit: 样本/chirp计数
);

//=============================================================================
// 输出接口连接
//=============================================================================

assign s_axis_tready = (current_state == COLLECT) && !buffer_full;
assign m_axis_tdata = m_axis_tdata_reg;
assign m_axis_tvalid = m_axis_tvalid_reg;
assign m_axis_tlast = m_axis_tlast_reg;
assign m_axis_tuser = antenna_idx_delayed;
assign m_axis_range_doppler = {range_bin_delayed[7:0], doppler_bin_delayed[3:0]};

endmodule