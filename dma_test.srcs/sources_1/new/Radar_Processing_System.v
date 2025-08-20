module Radar_Processing_System (
    input                   aclk,
    input                   aresetn,
    // 原始ADC数据输入
    input [31:0]            s_axis_raw_tdata,
    input                   s_axis_raw_tvalid,
    output                  s_axis_raw_tready,
    input                   s_axis_raw_tlast,
    // 配置接口
    input [3:0]             doppler_select,      // 多普勒bin选择
    input                   dbf_enable_az,       // 方位角DBF使能
    input                   dbf_enable_el,       // 俯仰角DBF使能
    
    // DBF结果输出
    output [31:0]           m_axis_dbf_tdata,
    output                  m_axis_dbf_tvalid,
    input                   m_axis_dbf_tready,
    output                  m_axis_dbf_tlast,
    output [7:0]            m_axis_beam_idx

);

parameter NUM_RX = 16;              // 原16 -> 8 (接收天线数)
parameter NUM_TX = 12;              // 原12 -> 4 (发射天线数)  
parameter NUM_SAMPLES = 256;        // 原256 -> 64 (距离采样点数)
parameter NUM_CHIRPS = 16;          // 原16 -> 8 (多普勒采样点数)
parameter NUM_VIRTUAL_ANT = 192;    // 原192 -> 32 (8×4=32个虚拟天线)
parameter BEAM_AZ_NUM = 32;         // 原32 -> 8 (方位角波束数)
parameter BEAM_EL_NUM = 8;         // 原8 -> 4 (俯仰角波束数)

// 设计要点2：模块间接口定义
// 使用带元数据的AXI-Stream接口传递天线索引信息


// 模块间连接信号
// 修改顶层连接
wire [31:0] fft_to_reorder_tdata;
wire        fft_to_reorder_tvalid;
wire        fft_to_reorder_tready;
wire        fft_to_reorder_tlast;
wire [7:0]  fft_to_reorder_tuser;
wire [11:0] fft_to_reorder_range_doppler;


wire [31:0] selector_to_dbf_tdata;
wire        selector_to_dbf_tvalid;
wire        selector_to_dbf_tready;
wire        selector_to_dbf_tlast;
wire [7:0] selector_to_range_bin;

wire [31:0] m_axis_fifo_tdata;
wire        m_axis_fifo_tvalid;
wire        m_axis_fifo_tready;
wire        m_axis_fifo_tlast;
wire [7:0]  m_axis_tuser;




// 修改的2D FFT模块 - 处理多天线数据
Multi_Antenna_2D_FFT u_fft_2d (
    .aclk(aclk),
    .aresetn(aresetn),
    // 输入接口
    .s_axis_tdata(s_axis_raw_tdata),
    .s_axis_tvalid(s_axis_raw_tvalid),
    .s_axis_tready(s_axis_raw_tready),
    .s_axis_tlast(s_axis_raw_tlast),
    
    // 输出接口
    .m_axis_tdata(fft_to_reorder_tdata),
    .m_axis_tvalid(fft_to_reorder_tvalid),
    .m_axis_tready(fft_to_reorder_tready),
    .m_axis_tlast(fft_to_reorder_tlast),
    .m_axis_tuser(fft_to_reorder_tuser),
    .m_axis_range_doppler(fft_to_reorder_range_doppler)
   
);


// 实例化多普勒bin选择器
Doppler_Bin_Selector u_doppler_selector (
    .aclk(aclk),
    .aresetn(aresetn),
    // 输入接口
    .s_axis_tdata(fft_to_reorder_tdata),
    .s_axis_tvalid(fft_to_reorder_tvalid),
    .s_axis_tready(fft_to_reorder_tready),
    .s_axis_tlast(fft_to_reorder_tlast),
    .s_axis_tuser(fft_to_reorder_tuser),
    .s_axis_range_doppler(fft_to_reorder_range_doppler),
    
    // 输出接口
    .m_axis_tdata(selector_to_dbf_tdata),
    .m_axis_tvalid(selector_to_dbf_tvalid),
    .m_axis_tready(selector_to_dbf_tready),
    .m_axis_tlast(selector_to_dbf_tlast),
	.m_axis_range_bin(selector_to_range_bin)
    
);

axis_data_fifo_0 fifo (
  .s_axis_aresetn(aresetn),  // input wire s_axis_aresetn
  .s_axis_aclk(aclk),        // input wire s_axis_aclk
  .s_axis_tvalid(selector_to_dbf_tvalid),    // input wire s_axis_tvalid
  .s_axis_tready(selector_to_dbf_tready),    // output wire s_axis_tready
  .s_axis_tdata(selector_to_dbf_tdata),      // input wire [31 : 0] s_axis_tdata
  .s_axis_tlast(selector_to_dbf_tlast),      // input wire s_axis_tlast
  .s_axis_tuser(selector_to_range_bin),
  .m_axis_tvalid(m_axis_fifo_tvalid),    // output wire m_axis_tvalid
  .m_axis_tready(m_axis_fifo_tready),    // input wire m_axis_tready
  .m_axis_tdata(m_axis_fifo_tdata),      // output wire [31 : 0] m_axis_tdata
  .m_axis_tlast(m_axis_fifo_tlast),      // output wire m_axis_tlast
  .m_axis_tuser(m_axis_tuser)
);


// DBF处理器
DBF_Processor u_dbf (
    .aclk(aclk),
    .aresetn(aresetn),
    // 输入接口
    .s_axis_tdata(m_axis_fifo_tdata),
    .s_axis_tvalid(m_axis_fifo_tvalid),
    .s_axis_tready(m_axis_fifo_tready),
    .s_axis_tlast(m_axis_fifo_tlast),
	.s_axis_range(m_axis_tuser),
  
    
    // 输出接口
    .m_axis_tdata(m_axis_dbf_tdata),
    .m_axis_tvalid(m_axis_dbf_tvalid),
    .m_axis_tready(m_axis_dbf_tready),
    .m_axis_tlast(m_axis_dbf_tlast),
    .m_axis_beam_idx(m_axis_beam_idx),
	.m_axis_range_bin()
);






endmodule
