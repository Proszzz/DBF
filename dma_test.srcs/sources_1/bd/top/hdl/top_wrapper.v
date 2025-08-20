module top_wrapper
   (DDR_addr,
    DDR_ba,
    DDR_cas_n,
    DDR_ck_n,
    DDR_ck_p,
    DDR_cke,
    DDR_cs_n,
    DDR_dm,
    DDR_dq,
    DDR_dqs_n,
    DDR_dqs_p,
    DDR_odt,
    DDR_ras_n,
    DDR_reset_n,
    DDR_we_n,
    FIXED_IO_ddr_vrn,
    FIXED_IO_ddr_vrp,
    FIXED_IO_mio,
    FIXED_IO_ps_clk,
    FIXED_IO_ps_porb,
    FIXED_IO_ps_srstb
   );
   
   
// 配置信号（可以从PS端配置）
wire [3:0] doppler_select = 4'd8; // 默认选择零多普勒bin
wire dbf_enable_az = 1'b1;
wire dbf_enable_el = 1'b1;
wire enable_antenna_reorder = 1'b1;

// 状态和调试信号
wire [7:0]  beam_idx;
wire [15:0] system_status;
wire [31:0] debug_counters;
wire [15:0] throughput_monitor;
wire [7:0]  error_flags;


  // DDR接口
  inout [14:0]DDR_addr;
  inout [2:0]DDR_ba;
  inout DDR_cas_n;
  inout DDR_ck_n;
  inout DDR_ck_p;
  inout DDR_cke;
  inout DDR_cs_n;
  inout [3:0]DDR_dm;
  inout [31:0]DDR_dq;
  inout [3:0]DDR_dqs_n;
  inout [3:0]DDR_dqs_p;
  inout DDR_odt;
  inout DDR_ras_n;
  inout DDR_reset_n;
  inout DDR_we_n;
  
  // 固定IO
  inout FIXED_IO_ddr_vrn;
  inout FIXED_IO_ddr_vrp;
  inout [53:0]FIXED_IO_mio;
  inout FIXED_IO_ps_clk;
  inout FIXED_IO_ps_porb;
  inout FIXED_IO_ps_srstb;

  // 内部信号声明
  wire FCLK_CLK0;
  wire FCLK_RESET0_N;
  wire [31:0]M_AXIS_TO_PL_tdata;
  wire M_AXIS_TO_PL_tlast;
  wire M_AXIS_TO_PL_tready;
  wire M_AXIS_TO_PL_tvalid;
  wire [31:0]S_AXIS_TO_PS_tdata;
  wire S_AXIS_TO_PS_tlast;
  wire S_AXIS_TO_PS_tready;
  wire S_AXIS_TO_PS_tvalid;

  // PS系统实例化
  top top_i
       (.DDR_addr(DDR_addr),
        .DDR_ba(DDR_ba),
        .DDR_cas_n(DDR_cas_n),
        .DDR_ck_n(DDR_ck_n),
        .DDR_ck_p(DDR_ck_p),
        .DDR_cke(DDR_cke),
        .DDR_cs_n(DDR_cs_n),
        .DDR_dm(DDR_dm),
        .DDR_dq(DDR_dq),
        .DDR_dqs_n(DDR_dqs_n),
        .DDR_dqs_p(DDR_dqs_p),
        .DDR_odt(DDR_odt),
        .DDR_ras_n(DDR_ras_n),
        .DDR_reset_n(DDR_reset_n),
        .DDR_we_n(DDR_we_n),
        .FCLK_CLK0(FCLK_CLK0),
        .FCLK_RESET0_N(FCLK_RESET0_N),
        .FIXED_IO_ddr_vrn(FIXED_IO_ddr_vrn),
        .FIXED_IO_ddr_vrp(FIXED_IO_ddr_vrp),
        .FIXED_IO_mio(FIXED_IO_mio),
        .FIXED_IO_ps_clk(FIXED_IO_ps_clk),
        .FIXED_IO_ps_porb(FIXED_IO_ps_porb),
        .FIXED_IO_ps_srstb(FIXED_IO_ps_srstb),
        .M_AXIS_TO_PL_tdata(M_AXIS_TO_PL_tdata),
        .M_AXIS_TO_PL_tlast(M_AXIS_TO_PL_tlast),
        .M_AXIS_TO_PL_tready(M_AXIS_TO_PL_tready),
        .M_AXIS_TO_PL_tvalid(M_AXIS_TO_PL_tvalid),
        .S_AXIS_TO_PS_tdata(S_AXIS_TO_PS_tdata),
        .S_AXIS_TO_PS_tlast(S_AXIS_TO_PS_tlast),
        .S_AXIS_TO_PS_tready(S_AXIS_TO_PS_tready),
        .S_AXIS_TO_PS_tvalid(S_AXIS_TO_PS_tvalid));

  // 雷达处理链实例化
  Radar_Processing_System u_radar_system (
    .aclk(FCLK_CLK0),
    .aresetn(FCLK_RESET0_N),
    // 原始数据接口
    .s_axis_raw_tdata(M_AXIS_TO_PL_tdata),
    .s_axis_raw_tvalid(M_AXIS_TO_PL_tvalid),
    .s_axis_raw_tready(M_AXIS_TO_PL_tready),
    .s_axis_raw_tlast(M_AXIS_TO_PL_tlast),
    // 配置接口
    .doppler_select(doppler_select),
    .dbf_enable_az(dbf_enable_az),
    .dbf_enable_el(dbf_enable_el),
   
    // DBF结果输出
    .m_axis_dbf_tdata(S_AXIS_TO_PS_tdata),
    .m_axis_dbf_tvalid(S_AXIS_TO_PS_tvalid),
    .m_axis_dbf_tready(S_AXIS_TO_PS_tready),
    .m_axis_dbf_tlast(S_AXIS_TO_PS_tlast),
    .m_axis_beam_idx(beam_idx)
    
  );

endmodule