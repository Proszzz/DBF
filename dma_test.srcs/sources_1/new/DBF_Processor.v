module DBF_Processor (
    input                   aclk,
    input                   aresetn,
    
    // 输入接口
    input [31:0]            s_axis_tdata,
    input                   s_axis_tvalid,
    output                  s_axis_tready,
    input                   s_axis_tlast,
    input  [7:0]            s_axis_range,
    
    // 输出接口
    output [31:0]           m_axis_tdata,
    output                  m_axis_tvalid,
    input                   m_axis_tready,
    output                  m_axis_tlast,
    output [7:0]            m_axis_beam_idx,       // 波束索引
    output [7:0]            m_axis_range_bin       // 当前处理的range bin
);

// DBF参数配置
parameter BEAM_AZ_NUM = 32;         // 方位角波束数
parameter BEAM_EL_NUM = 8;         // 俯仰角波束数
parameter ANT_NUM = 192;            // 虚拟天线数
parameter NUM_SAMPLES = 256;        // Range bins数
parameter TOTAL_BEAMS = BEAM_AZ_NUM + BEAM_EL_NUM; // 12个总波束

// 天线阵列配置
parameter RX_NUM = 16;         // 接收天线数
parameter TX_NUM = 12;         // 发射天线数

// 简化的DBF计算流水线
localparam DBF_IDLE        = 3'd0;
localparam DBF_WAIT_WEIGHT = 3'd1;
localparam DBF_LOAD        = 3'd2;
localparam DBF_CALC        = 3'd3;
localparam DBF_ACC         = 3'd4;
localparam DBF_NEXT_BEAM   = 3'd5;

// 内部信号
(* ram_style = "block" *) reg [31:0] antenna_buffer [0:ANT_NUM-1];
reg [7:0]  ant_cnt = 0; 
reg        buffer_ready = 0;

// 波束索引管理
reg [5:0]  beam_idx = 0;           
reg        current_mode = 0;       // 0: 方位角DBF, 1: 俯仰角DBF
reg [4:0]  beam_az_idx = 0;        
reg [2:0]  beam_el_idx = 0; 

// 并行MAC配置
localparam MAC_NUM = 8;  // 并行MAC单元数
wire [31:0] mac_result [0:MAC_NUM-1];
wire [MAC_NUM-1:0] mac_valid;
reg  [31:0] weight_data [0:MAC_NUM-1];
reg  [31:0] antenna_data [0:MAC_NUM-1];
reg         mac_start = 0;

// 权重缓存优化
(* ram_style = "block" *) reg [31:0] weight_cache [0:ANT_NUM-1];
reg [5:0]  cached_beam_idx = 6'b111111;
reg        weight_cache_valid = 0;
reg        weight_loading = 0;

// 权重加载状态机
localparam WEIGHT_IDLE = 2'd0;
localparam WEIGHT_LOAD = 2'd1;
localparam WEIGHT_DONE = 2'd2;

reg [1:0] weight_state = WEIGHT_IDLE;
reg [7:0]  weight_load_cnt = 0;    
reg [7:0]  mac_ant_idx = 0;   

reg [2:0] dbf_state = DBF_IDLE;
reg signed [31:0] beam_acc_real ;
reg signed [31:0] beam_acc_imag ;
reg        dbf_complete = 0;
reg [3:0]  acc_cnt = 0;       

// 预计算的权重存储
(* rom_style = "block" *) reg [31:0] dbf_weights_az [0:BEAM_AZ_NUM*ANT_NUM-1];
(* rom_style = "block" *) reg [31:0] dbf_weights_el [0:BEAM_EL_NUM*ANT_NUM-1];

// 包含预计算的权重文件
`include "dbf_weights_az.vh"
`include "dbf_weights_el.vh"

// MAC单元实例化
genvar i;
generate
    for (i = 0; i < MAC_NUM; i = i + 1) begin : mac_array
        complex_mac_unit u_mac (
            .aclk(aclk),
            .aresetn(aresetn),
            .start(mac_start),
            .antenna_data(antenna_data[i]),
            .weight_data(weight_data[i]),
            .acc_result(mac_result[i]),
            .acc_valid(mac_valid[i])
        );
    end
endgenerate

// 权重按需加载逻辑
always @(posedge aclk) begin
    if (!aresetn) begin
        weight_state <= WEIGHT_IDLE;
        cached_beam_idx <= 6'b111111;
        weight_cache_valid <= 0;
        weight_loading <= 0;
        weight_load_cnt <= 0;
    end else begin
        case (weight_state)
            WEIGHT_IDLE: begin
                if (buffer_ready && (cached_beam_idx != beam_idx)) begin
                    weight_state <= WEIGHT_LOAD;
                    weight_loading <= 1;
                    weight_cache_valid <= 0;
                    weight_load_cnt <= 0;
                end
            end
            
            WEIGHT_LOAD: begin
                if (current_mode == 0) begin // 方位角权重
                    weight_cache[weight_load_cnt] <= dbf_weights_az[beam_az_idx * ANT_NUM + weight_load_cnt];
                end else begin // 俯仰角权重
                    weight_cache[weight_load_cnt] <= dbf_weights_el[beam_el_idx * ANT_NUM + weight_load_cnt];
                end
                
                if (weight_load_cnt == ANT_NUM-1) begin
                    weight_state <= WEIGHT_DONE;
                    cached_beam_idx <= beam_idx;
                    weight_cache_valid <= 1;
                    weight_loading <= 0;                   
                end else begin
                    weight_load_cnt <= weight_load_cnt + 1;
                end
            end
            
            WEIGHT_DONE: begin
                weight_state <= WEIGHT_IDLE;
            end
        endcase
    end
end
reg [7:0] processing_range_bin;
// 天线数据收集
always @(posedge aclk) begin
    if (!aresetn) begin
        ant_cnt <= 0;
        buffer_ready <= 0;
		processing_range_bin<=0;		
    end else if (s_axis_tvalid && s_axis_tready) begin
        antenna_buffer[ant_cnt] <= s_axis_tdata;
        
        if (ant_cnt == ANT_NUM - 1) begin
            ant_cnt <= 0;
            buffer_ready <= 1;
			processing_range_bin <= s_axis_range; // 锁存range索引
        end else begin
            ant_cnt <= ant_cnt + 1;
        end
    end else if (dbf_complete) begin
        buffer_ready <= 0;
    end
end

localparam ACCUM_BIT_GROWTH = $clog2(RX_NUM*TX_NUM);
reg signed [15:0] scaled_real;
reg signed [15:0] scaled_imag;



// 输出控制信号
reg [31:0] m_axis_tdata_reg = 0;
reg        m_axis_tvalid_reg = 0;
reg        m_axis_tlast_reg = 0;
reg [7:0]  m_axis_beam_idx_reg = 0;
reg [7:0]  m_axis_range_bin_reg = 0;

integer j;
always @(posedge aclk) begin
    if (!aresetn) begin
        dbf_state <= DBF_IDLE;
        beam_idx <= 0;
        beam_az_idx <= 0;
        beam_el_idx <= 0;
        current_mode <= 0;
        mac_ant_idx <= 0;
        beam_acc_real <= 0;
        beam_acc_imag <= 0;
        dbf_complete <= 0;
        acc_cnt <= 0;
        
        // 输出寄存器复位
        m_axis_tdata_reg <= 0;
        m_axis_tvalid_reg <= 0;
        m_axis_tlast_reg <= 0;
        m_axis_beam_idx_reg <= 0;
        m_axis_range_bin_reg <= 0;
    end else begin
        // 默认清除输出valid信号
        m_axis_tvalid_reg <= 0;
		m_axis_tlast_reg  <= 0; 
        
        case (dbf_state)
            DBF_IDLE: begin
                dbf_complete <= 0;
                if (buffer_ready) begin                  
                        dbf_state <= DBF_WAIT_WEIGHT;
                    end else begin
                        dbf_state <= DBF_IDLE; 
                    end               
            end
            
            DBF_WAIT_WEIGHT: begin
                if (weight_cache_valid && !weight_loading) begin
                    dbf_state <= DBF_LOAD;
                    mac_ant_idx <= 0;
                    beam_acc_real <= 0;
                    beam_acc_imag <= 0;
                end
            end
            
            DBF_LOAD: begin
                // 加载天线数据和权重到MAC单元
                for (j = 0; j < MAC_NUM; j = j + 1) begin
                    if (mac_ant_idx + j < ANT_NUM) begin
                        antenna_data[j] <= antenna_buffer[mac_ant_idx + j];
                        weight_data[j] <= weight_cache[mac_ant_idx + j];
                    end else begin
                        antenna_data[j] <= 32'h0;
                        weight_data[j] <= 32'h0;
                    end
                end
                mac_start <= 1;
                acc_cnt <= 0;  // 重置累加计数器
                dbf_state <= DBF_CALC;
            end
            
            DBF_CALC: begin
                mac_start <= 0;
                if (&mac_valid) begin  // 等待MAC计算完成
                    dbf_state <= DBF_ACC;
                    acc_cnt <= 0;
                end
            end
            
            DBF_ACC: begin
                // 分时累加MAC结果
                if (acc_cnt < MAC_NUM && (mac_ant_idx + acc_cnt < ANT_NUM)) begin                  
                    beam_acc_real <= beam_acc_real + {{8{mac_result[acc_cnt][15]}}, mac_result[acc_cnt][15:0]};
                    beam_acc_imag <= beam_acc_imag + {{8{mac_result[acc_cnt][31]}}, mac_result[acc_cnt][31:16]};
                    acc_cnt <= acc_cnt + 1;
                end else begin
                    // 累加完成，检查是否需要处理更多天线
                    if (mac_ant_idx + MAC_NUM >= ANT_NUM) begin
                        // 所有天线处理完成，准备输出
                        if (m_axis_tready || !m_axis_tvalid_reg) begin
                           //    对24位累加结果进行算术右移，将其缩放回接近原始的动态范围
                           //    Verilog中对 signed 类型的 >> 操作符就是算术右移，会自动保持符号位
                           scaled_real = beam_acc_real >> 8;
                           scaled_imag = beam_acc_imag >> 8;
                            // 直接输出累加结果
                            m_axis_tdata_reg <= {scaled_real, scaled_imag};
                            m_axis_tvalid_reg <= 1;
                            m_axis_beam_idx_reg <= beam_idx;
                            m_axis_range_bin_reg <= processing_range_bin;
                            m_axis_tlast_reg <= (processing_range_bin == NUM_SAMPLES-1) && 
                                              (beam_idx == TOTAL_BEAMS-1);
                            
                            dbf_state <= DBF_NEXT_BEAM;
                        end
                        // 如果下游没准备好，等待
                    end else begin
                        // 继续处理下一批天线
                        mac_ant_idx <= mac_ant_idx + MAC_NUM;
                        dbf_state <= DBF_LOAD;
                    end
                end
            end
            
            DBF_NEXT_BEAM: begin
                // 只有在输出被接受后才更新波束索引
                if (!m_axis_tvalid_reg || m_axis_tready) begin
                    // 更新波束索引
                    if (current_mode == 0) begin // 方位角模式
                        if (beam_az_idx == BEAM_AZ_NUM - 1) begin
                            beam_az_idx <= 0;
                            current_mode <= 1; // 切换到俯仰角
                            beam_idx <= BEAM_AZ_NUM;
                        end else begin
                            beam_az_idx <= beam_az_idx + 1;
                            beam_idx <= beam_idx + 1;
                        end
                    end else begin // 俯仰角模式
                        if (beam_el_idx == BEAM_EL_NUM - 1) begin
                            dbf_complete <= 1;
                            beam_el_idx <= 0;
                            current_mode <= 0; // 回到方位角
                            beam_idx <= 0;                     
                        end else begin
                            beam_el_idx <= beam_el_idx + 1;
                            beam_idx <= beam_idx + 1;
                        end
                    end
                    dbf_state <= DBF_IDLE;
                end
            end
        endcase
    end
end

ila_dbf_bram u_ila_dbf (
    .clk(aclk),
    
    // antenna_buffer BRAM监控
    .probe0(ant_cnt),                             // 8-bit: 天线缓冲写地址
    .probe1(s_axis_tdata),                        // 32-bit: 天线缓冲写数据
    .probe2(mac_ant_idx),      // 1-bit: 天线缓冲写使能
    .probe3( acc_cnt),               // 8-bit: 天线缓冲读地址（用于MAC）
    .probe4(beam_acc_real), // 32-bit: 天线缓冲读数据
    
    // weight_cache BRAM监控  
    .probe5(weight_load_cnt),                     // 5-bit: 权重缓存写地址
    .probe6(m_axis_tdata), // 32-bit: 权重写数据
    .probe7( scaled_real),         // 1-bit: 权重写使能
    .probe8(m_axis_range_bin),               // 8-bit: 权重读地址
    .probe9(beam_acc_imag), // 32-bit: 权重读数据
    
    // DBF处理状态
    .probe10(dbf_state),                          // 3-bit: DBF状态机
    .probe11(weight_state),                       // 2-bit: 权重加载状态
    .probe12({beam_idx, current_mode}),           // 7-bit: 波束索引和模式
    .probe13(m_axis_tlast),                       // 1-bit: 缓冲区就绪
    .probe14(weight_cache_valid)   ,               // 1-bit: 权重缓存有效
	.probe15(weight_data[0]),//32bit
	.probe16(antenna_data[0]),
	.probe17(weight_data[1]),
	.probe18(antenna_data[1])
);


// 输出接口分配
assign s_axis_tready = (ant_cnt < ANT_NUM) && !buffer_ready;  
assign m_axis_tdata = m_axis_tdata_reg;
assign m_axis_tvalid = m_axis_tvalid_reg;
assign m_axis_tlast = m_axis_tlast_reg;
assign m_axis_beam_idx = m_axis_beam_idx_reg;
assign m_axis_range_bin = m_axis_range_bin_reg;

endmodule