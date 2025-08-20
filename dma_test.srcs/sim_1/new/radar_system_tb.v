`timescale 1ns / 1ps

module radar_system_tb();

// 参数定义
parameter CLK_PERIOD = 10;         // 100MHz时钟
parameter NUM_RX = 16;              // 原16 -> 8
parameter NUM_TX = 12;              // 原12 -> 4
parameter NUM_SAMPLES = 256;        // 原256 -> 64
parameter NUM_CHIRPS = 16;          // 原16 -> 8
parameter TOTAL_POINTS = NUM_SAMPLES * NUM_CHIRPS * NUM_RX * NUM_TX; // 16,384点
parameter BEAM_AZ_NUM = 32;         // 原32 -> 8 (方位角波束数)
parameter BEAM_EL_NUM = 8;         // 原8 -> 4 (俯仰角波束数)
// 时钟和复位
reg aclk;
reg aresetn;

// 输入接口
reg [31:0] s_axis_raw_tdata;
reg        s_axis_raw_tvalid;
wire       s_axis_raw_tready;
reg        s_axis_raw_tlast;

// 配置接口
reg [3:0]  doppler_select;
reg        dbf_enable_az;
reg        dbf_enable_el;

// 输出接口
wire [31:0] m_axis_dbf_tdata;
wire        m_axis_dbf_tvalid;
reg         m_axis_dbf_tready;
wire        m_axis_dbf_tlast;
wire [7:0]  m_axis_beam_idx;



// 测试变量
integer i, j, k, l;
integer data_count;
integer output_count;
reg [31:0] test_data_mem [0:TOTAL_POINTS-1];
reg [31:0] output_data_mem [0:TOTAL_POINTS-1];
real start_time, end_time;
real throughput;

// 性能统计
integer valid_cycles;
integer ready_cycles;
integer idle_cycles;

// DUT实例化
Radar_Processing_System DUT (
    .aclk(aclk),
    .aresetn(aresetn),
    // 输入
    .s_axis_raw_tdata(s_axis_raw_tdata),
    .s_axis_raw_tvalid(s_axis_raw_tvalid),
    .s_axis_raw_tready(s_axis_raw_tready),
    .s_axis_raw_tlast(s_axis_raw_tlast),
    // 配置
    .doppler_select(doppler_select),
    .dbf_enable_az(dbf_enable_az),
    .dbf_enable_el(dbf_enable_el),
    // 输出
    .m_axis_dbf_tdata(m_axis_dbf_tdata),
    .m_axis_dbf_tvalid(m_axis_dbf_tvalid),
    .m_axis_dbf_tready(m_axis_dbf_tready),
    .m_axis_dbf_tlast(m_axis_dbf_tlast),
    .m_axis_beam_idx(m_axis_beam_idx)
   
);

// 时钟生成
initial begin
    aclk = 0;
    forever #(CLK_PERIOD/2) aclk = ~aclk;
end

// 初始化测试数据 - 生成复数SAR数据
initial begin
    for (i = 0; i < TOTAL_POINTS; i = i + 1) begin
        // 生成具有特定模式的复数数据
        // 使用简单的测试模式替代三角函数
        // 实部：线性递增 + 天线相关偏移
        // 虚部：线性递减 + 天线相关偏移
        test_data_mem[i] = {
            16'h1000 + i[15:0],     // 实部：基础值 + 递增
            16'h2000 - i[15:0]      // 虚部：基础值 - 递增
        };
    end
end

// 主测试任务
initial begin
    // 初始化
    aresetn = 0;
    s_axis_raw_tdata = 0;
    s_axis_raw_tvalid = 0;
    s_axis_raw_tlast = 0;
    doppler_select = 4'd0;  // 选择多普勒bin 0
    dbf_enable_az = 1;      // 使能方位角DBF
    dbf_enable_el = 1;      // 使能俯仰角DBF
    m_axis_dbf_tready = 1;  // 输出始终准备接收
    
    data_count = 0;
    output_count = 0;
    valid_cycles = 0;
    ready_cycles = 0;
    idle_cycles = 0;
    
    // 复位
    #(CLK_PERIOD*10);
    aresetn = 1;
    #(CLK_PERIOD*10);
    
    $display("========================================");
    $display("Starting Radar Processing System Test");
    $display("Total data points: %d", TOTAL_POINTS);
    $display("Data size: %.2f MB", TOTAL_POINTS * 4.0 / (1024*1024));
    $display("========================================");
    
    // 记录开始时间
    start_time = $realtime;
    
    // 测试1：一次性传输模式
    $display("\nTest 1: Single Transfer Mode");
    fork
        // 发送进程
        begin
            send_all_data_continuous();
        end
        
        // 接收进程
        begin
            receive_all_output();
        end
        
        // 性能监控进程
        begin
            monitor_performance();
        end
    join
    
    // 记录结束时间
    end_time = $realtime;
    
    // 打印性能统计
    print_performance_stats();
    
    #(CLK_PERIOD*100);
    
    // 测试2：分批传输模式
    $display("\nTest 2: Batch Transfer Mode");
    test_batch_mode();
    
    #(CLK_PERIOD*100);
    $finish;
end

// 任务：连续发送所有数据
task send_all_data_continuous;
    integer sample_idx, chirp_idx, rx_idx, tx_idx;
    integer linear_idx;
begin
    $display("Starting continuous data transmission at %t", $realtime);
    
    for (tx_idx = 0; tx_idx < NUM_TX; tx_idx = tx_idx + 1) begin
        for (rx_idx = 0; rx_idx < NUM_RX; rx_idx = rx_idx + 1) begin
            for (chirp_idx = 0; chirp_idx < NUM_CHIRPS; chirp_idx = chirp_idx + 1) begin
                for (sample_idx = 0; sample_idx < NUM_SAMPLES; sample_idx = sample_idx + 1) begin
                    // 计算线性索引
                    linear_idx = tx_idx * (NUM_RX * NUM_CHIRPS * NUM_SAMPLES) +
                                rx_idx * (NUM_CHIRPS * NUM_SAMPLES) +
                                chirp_idx * NUM_SAMPLES +
                                sample_idx;
                    
					// 发送数据
                    s_axis_raw_tdata = test_data_mem[linear_idx];
                    s_axis_raw_tvalid = 1;
					
					 // 最后一个数据设置tlast
                    if (linear_idx == TOTAL_POINTS - 1) begin
                        s_axis_raw_tlast = 1;
                    end
                    
                    // 等待握手成功
                    while (!(s_axis_raw_tvalid && s_axis_raw_tready)) begin
                        @(posedge aclk);
                        idle_cycles = idle_cycles + 1;
                    end
                                      
                    
                   
                    
                    @(posedge aclk);
                    data_count = data_count + 1;
                    
                    // 每发送10000个点打印进度
                    if (data_count % 10000 == 0) begin
                        $display("  Sent %d/%d points (%.1f%%)", 
                                data_count, TOTAL_POINTS, 
                                100.0 * data_count / TOTAL_POINTS);
                    end
                end
            end
        end
    end
    
    s_axis_raw_tvalid = 0;
    s_axis_raw_tlast = 0;
    $display("Data transmission completed at %t", $realtime);
end
endtask

// 任务：接收所有输出数据
task receive_all_output;
begin
    $display("Starting output data reception at %t", $realtime);
    
    while (output_count < (NUM_SAMPLES * (BEAM_AZ_NUM + BEAM_EL_NUM))) begin  // 64*12=768个输出
        if (m_axis_dbf_tvalid && m_axis_dbf_tready) begin
            output_data_mem[output_count] = m_axis_dbf_tdata;
            output_count = output_count + 1;
            
            // 打印波束信息
            if (output_count % NUM_SAMPLES == 0) begin
                $display("  Beam %d completed", m_axis_beam_idx);
            end
            
            // 检测最后数据
            if (m_axis_dbf_tlast) begin
                $display("DBF processing completed at %t", $realtime);
                $display("Total output points: %d", output_count);
            end
        end
        @(posedge aclk);
    end
end
endtask

// 任务：性能监控
task monitor_performance;
begin
    while (output_count < 10240) begin
        if (s_axis_raw_tvalid && s_axis_raw_tready) begin
            valid_cycles = valid_cycles + 1;
        end
        if (s_axis_raw_tready) begin
            ready_cycles = ready_cycles + 1;
        end
        @(posedge aclk);
    end
end
endtask

// 任务：分批传输测试
task test_batch_mode;
    integer batch_size;
    integer batch_num;
    integer batch_idx;
    real batch_start_time, batch_end_time;
begin
    batch_size = 512;  // 原4096 -> 512 (每批512个点)
    batch_num = TOTAL_POINTS / batch_size;
    
    $display("Starting batch mode test with batch size: %d", batch_size);
    
    for (batch_idx = 0; batch_idx < batch_num; batch_idx = batch_idx + 1) begin
        batch_start_time = $realtime;
        
        // 发送一批数据
        send_batch_data(batch_idx * batch_size, batch_size, 
                       (batch_idx == batch_num - 1));
        
        // 等待处理完成
        #(CLK_PERIOD * 200);  // 原1000 -> 200
        
        batch_end_time = $realtime;
        
        $display("  Batch %d/%d completed in %.2f us", 
                batch_idx + 1, batch_num,
                (batch_end_time - batch_start_time) / 1000.0);
    end
end
endtask

// 任务：发送一批数据
task send_batch_data;
    input integer start_idx;
    input integer size;
    input last_batch;
    integer i;
begin
    for (i = 0; i < size; i = i + 1) begin
        while (!s_axis_raw_tready) @(posedge aclk);
        
        s_axis_raw_tdata = test_data_mem[start_idx + i];
        s_axis_raw_tvalid = 1;
        
        if (last_batch && (i == size - 1)) begin
            s_axis_raw_tlast = 1;
        end
        
        @(posedge aclk);
    end
    
    s_axis_raw_tvalid = 0;
    s_axis_raw_tlast = 0;
end
endtask

// 任务：打印性能统计
task print_performance_stats;
    real total_time_us;
    real data_rate_mbps;
    real efficiency;
begin
    total_time_us = (end_time - start_time) / 1000.0;
    data_rate_mbps = (TOTAL_POINTS * 32.0) / total_time_us;  // Mbps
    efficiency = 100.0 * valid_cycles / ready_cycles;
    
    $display("\n========================================");
    $display("Performance Statistics:");
    $display("========================================");
    $display("Total processing time: %.2f us", total_time_us);
    $display("Data points processed: %d", data_count);
    $display("Valid cycles: %d", valid_cycles);
    $display("Ready cycles: %d", ready_cycles);
    $display("Idle cycles: %d", idle_cycles);
    $display("Interface efficiency: %.1f%%", efficiency);
    $display("Data rate: %.1f Mbps", data_rate_mbps);
    $display("Throughput: %.2f MB/s", data_rate_mbps / 8.0);
    $display("========================================");
end
endtask

// 波形转储
initial begin
    $dumpfile("radar_processing_tb.vcd");
    $dumpvars(0, Radar_Processing_System_tb);
end

endmodule