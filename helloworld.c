#include <stdio.h>
#include "xaxidma.h"
#include "xparameters.h"
#include "xil_printf.h"
#include "xil_cache.h"
#include "xtime_l.h"
#include "sleep.h"
#include <math.h>
#include "ff.h"       // FatFS file system
#include "cfar_detection.h"  // 添加CFAR检测头文件
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

// SAR data parameters - 保持原有参数
#define SAMPLES_PER_LOOP    256
#define NUM_LOOPS           16
#define NUM_RX_CHANNELS     16
#define NUM_TX_CHANNELS     12
#define TOTAL_POINTS        (SAMPLES_PER_LOOP * NUM_LOOPS * NUM_RX_CHANNELS * NUM_TX_CHANNELS)
#define HEADER_SIZE         16

#define BEAM_AZ_NUM         32
#define BEAM_EL_NUM         8
#define TOTAL_BEAMS         (BEAM_AZ_NUM + BEAM_EL_NUM)
#define NUM_OUTPUT_POINTS   (SAMPLES_PER_LOOP * TOTAL_BEAMS) // 256 * 40 = 10240

// DMA configuration (使用正确的输出大小)
#define RX_TRANSFER_SIZE    (NUM_OUTPUT_POINTS * sizeof(u32)) // 接收大小
#define TX_TRANSFER_SIZE    (TOTAL_POINTS * sizeof(u32))      // 发送大小

// DMA configuration
#define DMA_DEV_ID          XPAR_AXIDMA_0_DEVICE_ID
#define DDR_BASE_ADDR       XPAR_PS7_DDR_0_S_AXI_BASEADDR
#define TX_BUFFER_BASE      (DDR_BASE_ADDR + 0x01000000)  // 16MB offset
#define RX_BUFFER_BASE      (DDR_BASE_ADDR + 0x02000000)  // 32MB offset
#define FILE_BUFFER_BASE    (DDR_BASE_ADDR + 0x03000000)  // 48MB offset
#define RESULT_BUFFER_BASE  (DDR_BASE_ADDR + 0x04000000)  // 64MB offset
#define CFAR_BUFFER_BASE     (DDR_BASE_ADDR + 0x05000000)  // 为CFAR检测图分配内存
#define CFAR_INDICES_BASE    (CFAR_BUFFER_BASE + 0x00100000) // 检测图后1MB处
#define CFAR_POWERS_BASE     (CFAR_INDICES_BASE + 0x00100000) // 索引后1MB处

// 一次性传输配置
#define TOTAL_TRANSFER_SIZE (TOTAL_POINTS * sizeof(u32))  // 3,145,728 bytes
#define TIMEOUT_LIMIT       0x20000000  // 增加超时限制

// File configuration
#define SAR_DATA_FILENAME   "sar_data.bin"
#define RESULT_FILENAME     "result.bin"
#define CFAR_RESULT_FILENAME "cfar.bin"  

// Global variables
XAxiDma AxiDma;
static FATFS fatfs;

// Statistics structure
typedef struct {
    u32 total_points_processed;
    u32 processing_time_ms;
    u32 file_read_time_ms;
    u32 dma_transfer_time_ms;
    u32 cfar_processing_time_ms;  // 新增：CFAR处理时间
    u32 cfar_detections_count;     // 新增：CFAR检测数量
    u32 error_count;
    float throughput_mbps;
} sar_stats_t;

// ========== SD Card and File Operations (保持原有函数) ==========
static int init_sd_card(void)
{
    FRESULT result;

    xil_printf("\n=== Initializing SD Card File System ===\r\n");

    result = f_mount(&fatfs, "0:/", 1);
    if (result != FR_OK) {
        xil_printf("ERROR: SD card mount failed, error code: %d\r\n", result);
        return XST_FAILURE;
    }

    xil_printf("SUCCESS: SD card mounted successfully\r\n");

    // List files in SD card root directory
    DIR dir;
    FILINFO fno;

    result = f_opendir(&dir, "/");
    if (result == FR_OK) {
        xil_printf("SD card root directory files:\r\n");
        while (1) {
            result = f_readdir(&dir, &fno);
            if (result != FR_OK || fno.fname[0] == 0) break;
            xil_printf("   %s (%lu bytes)\r\n", fno.fname, fno.fsize);
        }
        f_closedir(&dir);
    }

    return XST_SUCCESS;
}

static int verify_sar_file(const char *filename)
{
    FRESULT result;
    FIL file;
    u32 expected_size = TOTAL_POINTS * sizeof(u32) + HEADER_SIZE;

    xil_printf("\n=== Verifying SAR Data File ===\r\n");

    result = f_open(&file, filename, FA_READ);
    if (result != FR_OK) {
        xil_printf("ERROR: Cannot open file: %s (error code: %d)\r\n", filename, result);
        return XST_FAILURE;
    }

    u32 file_size = f_size(&file);
    f_close(&file);

    xil_printf("File information:\r\n");
    xil_printf("   Filename: %s\r\n", filename);
    xil_printf("   File size: %lu bytes (%.2f MB)\r\n", file_size, (float)file_size / (1024*1024));
    xil_printf("   Expected size: %lu bytes (%.2f MB)\r\n", expected_size, (float)expected_size / (1024*1024));
    xil_printf("   Header size: %d bytes\r\n", HEADER_SIZE);
    xil_printf("   Data points: %d\r\n", TOTAL_POINTS);

    if (file_size != expected_size) {
        xil_printf("WARNING: File size mismatch!\r\n");
        if (abs((long)file_size - (long)expected_size) > 1024) {
            xil_printf("ERROR: File size difference too large\r\n");
            return XST_FAILURE;
        }
    }

    return XST_SUCCESS;
}

static int load_sar_data_from_sd(u32 *buffer, const char *filename, sar_stats_t *stats)
{
    FRESULT result;
    FIL file;
    UINT bytes_read;
    u32 expected_data_size = TOTAL_POINTS * sizeof(u32);
    u32 header_buffer[4];
    XTime start_time, end_time;

    xil_printf("\n=== Loading SAR Data from SD Card ===\r\n");

    XTime_GetTime(&start_time);

    result = f_open(&file, filename, FA_READ);
    if (result != FR_OK) {
        xil_printf("ERROR: Cannot open file: %s\r\n", filename);
        return XST_FAILURE;
    }

    // 读取16字节头部
    result = f_read(&file, header_buffer, HEADER_SIZE, &bytes_read);
    if (result != FR_OK || bytes_read != HEADER_SIZE) {
        xil_printf("ERROR: Header read failed\r\n");
        f_close(&file);
        return XST_FAILURE;
    }

    xil_printf("Header information:\r\n");
    for(int i = 0; i < 4; i++) {
        xil_printf("   Header[%d]: 0x%08X\r\n", i, header_buffer[i]);
    }

    // 一次性读取所有SAR数据
    xil_printf("Loading entire SAR data (%.2f MB) in one read...\r\n",
               (float)expected_data_size / (1024*1024));

    result = f_read(&file, buffer, expected_data_size, &bytes_read);
    if (result != FR_OK || bytes_read != expected_data_size) {
        xil_printf("ERROR: Data read failed, read %lu bytes\r\n", bytes_read);
        f_close(&file);
        return XST_FAILURE;
    }

    f_close(&file);

    XTime_GetTime(&end_time);
    stats->file_read_time_ms = (u32)((end_time - start_time) / (COUNTS_PER_SECOND / 1000));

    xil_printf("SUCCESS: SAR data loaded\r\n");
    xil_printf("   Data size: %lu bytes\r\n", bytes_read);
    xil_printf("   Read time: %lu ms\r\n", stats->file_read_time_ms);
    xil_printf("   Read speed: %.2f MB/s\r\n",
               (float)bytes_read / (1024*1024) / (stats->file_read_time_ms / 1000.0));

    // 显示前几个数据点
    xil_printf("SAR data preview (first 8 complex points):\r\n");
    for(int i = 0; i < 8; i++) {
        int16_t real = (int16_t)(buffer[i] >> 16);
        int16_t imag = (int16_t)(buffer[i] & 0xFFFF);
        xil_printf("   [%d]: %6d + %6di\r\n", i, real, imag);
    }

    return XST_SUCCESS;
}

// ========== DMA Operations ==========
static int init_dma(void)
{
    XAxiDma_Config *Config;
    int Status;

    xil_printf("\n=== Initializing DMA Controller ===\r\n");

    Config = XAxiDma_LookupConfig(DMA_DEV_ID);
    if (!Config) {
        xil_printf("ERROR: Cannot find DMA configuration\r\n");
        return XST_FAILURE;
    }

    Status = XAxiDma_CfgInitialize(&AxiDma, Config);
    if (Status != XST_SUCCESS) {
        xil_printf("ERROR: DMA initialization failed\r\n");
        return XST_FAILURE;
    }

    if(XAxiDma_HasSg(&AxiDma)){
        xil_printf("ERROR: DMA configured in SG mode\r\n");
        return XST_FAILURE;
    }

    // Reset DMA
    XAxiDma_Reset(&AxiDma);
    int reset_timeout = 1000;
    while (!XAxiDma_ResetIsDone(&AxiDma) && reset_timeout > 0) {
        usleep(100);
        reset_timeout--;
    }

    if (reset_timeout <= 0) {
        xil_printf("ERROR: DMA reset timeout\r\n");
        return XST_FAILURE;
    }

    xil_printf("SUCCESS: DMA initialized\r\n");
    xil_printf("   Max transfer size: 2^26 = 67,108,864 bytes\r\n");
    xil_printf("   Required transfer: %lu bytes\r\n", TOTAL_TRANSFER_SIZE);

    return XST_SUCCESS;
}

// 新增：一次性传输函数
static int single_dma_transfer(u32 *src_buffer, u32 tx_size, u32 *dst_buffer, u32 rx_size, sar_stats_t *stats)
{
    int Status;
    volatile int Timeout;
    XTime start_time, end_time;

    xil_printf("\n=== Starting Single DMA Transfer ===\r\n");
    xil_printf("Transfer size: %lu bytes (%.2f MB)\r\n",
               TOTAL_TRANSFER_SIZE, (float)TOTAL_TRANSFER_SIZE / (1024*1024));

    // 刷新缓存
    Xil_DCacheFlushRange((UINTPTR)src_buffer, TOTAL_TRANSFER_SIZE);
    Xil_DCacheInvalidateRange((UINTPTR)dst_buffer, TOTAL_TRANSFER_SIZE);

    XTime_GetTime(&start_time);

    // 启动接收DMA (S2MM)
    Status = XAxiDma_SimpleTransfer(&AxiDma, (UINTPTR)dst_buffer,
                                   rx_size, XAXIDMA_DEVICE_TO_DMA);
    if (Status != XST_SUCCESS) {
        xil_printf("ERROR: RX DMA start failed\r\n");
        return XST_FAILURE;
    }

    // 启动发送DMA (MM2S)
    Status = XAxiDma_SimpleTransfer(&AxiDma, (UINTPTR)src_buffer,
                                   tx_size, XAXIDMA_DMA_TO_DEVICE);
    if (Status != XST_SUCCESS) {
        xil_printf("ERROR: TX DMA start failed\r\n");
        return XST_FAILURE;
    }

    xil_printf("DMA transfer started, waiting for completion...\r\n");

    // 等待传输完成，带进度显示
    Timeout = TIMEOUT_LIMIT;
    u32 progress_counter = 0;
    while (Timeout) {
        if (!(XAxiDma_Busy(&AxiDma, XAXIDMA_DMA_TO_DEVICE) ||
              XAxiDma_Busy(&AxiDma, XAXIDMA_DEVICE_TO_DMA))) {
            break;
        }
        Timeout--;
        progress_counter++;

        // 定期显示状态
        if (progress_counter % 0x1000000 == 0) {
            xil_printf("   DMA transfer in progress...\r\n");
        }
    }

    if (!Timeout) {
        xil_printf("ERROR: DMA transfer timeout\r\n");
        return XST_FAILURE;
    }

    XTime_GetTime(&end_time);
    stats->dma_transfer_time_ms = (u32)((end_time - start_time) / (COUNTS_PER_SECOND / 1000));

    // 使接收缓存无效
    Xil_DCacheInvalidateRange((UINTPTR)dst_buffer, TOTAL_TRANSFER_SIZE);

    xil_printf("SUCCESS: DMA transfer completed!\r\n");
    xil_printf("   Transfer time: %lu ms\r\n", stats->dma_transfer_time_ms);
    xil_printf("   Throughput: %.1f MB/s\r\n",
               (float)TOTAL_TRANSFER_SIZE / (1024*1024) / (stats->dma_transfer_time_ms / 1000.0));

    return XST_SUCCESS;
}

// 分析处理结果
static void analyze_processing_results(u32 *input_buffer, u32 *result_buffer)
{
    xil_printf("\n=== Processing Result Analysis ===\r\n");

    // 分析处理后的数据特征
    int sample_count = 1000; // 分析前1000个点
    int zero_count = 0;
    float avg_magnitude = 0;

    for(int i = 0; i < sample_count && i < TOTAL_POINTS; i++) {
        if(result_buffer[i] == 0) zero_count++;

        int16_t real = (int16_t)(result_buffer[i] >> 16);
        int16_t imag = (int16_t)(result_buffer[i] & 0xFFFF);
        float magnitude = sqrt(real * real + imag * imag);
        avg_magnitude += magnitude;
    }
    avg_magnitude /= sample_count;

    xil_printf("Analysis results:\r\n");
    xil_printf("   Zero outputs: %d/%d\r\n", zero_count, sample_count);
    xil_printf("   Average magnitude: %.2f\r\n", avg_magnitude);

    // 显示部分结果对比
    xil_printf("\nInput vs Output comparison (first 5 points):\r\n");
    for(int i = 0; i < 5; i++) {
        int16_t in_real = (int16_t)(input_buffer[i] >> 16);
        int16_t in_imag = (int16_t)(input_buffer[i] & 0xFFFF);
        int16_t out_real = (int16_t)(result_buffer[i] >> 16);
        int16_t out_imag = (int16_t)(result_buffer[i] & 0xFFFF);

        xil_printf("   [%d] In: %6d+%6di -> Out: %6d+%6di\r\n",
                   i, in_real, in_imag, out_real, out_imag);
    }
}

// 保存结果
static int save_results_to_sd(u32 *result_buffer, const char *filename)
{
    FRESULT result;
    FIL file;
    UINT bytes_written;
    u32 data_size = NUM_OUTPUT_POINTS  * sizeof(u32);

    xil_printf("\n=== Saving Results to SD Card ===\r\n");

    result = f_open(&file, filename, FA_CREATE_ALWAYS | FA_WRITE);
    if (result != FR_OK) {
        xil_printf("ERROR: Cannot create file: %s\r\n", filename);
        return XST_FAILURE;
    }

    // 一次性写入所有数据
    result = f_write(&file, result_buffer, data_size, &bytes_written);
    if (result != FR_OK || bytes_written != data_size) {
        xil_printf("ERROR: File write failed\r\n");
        f_close(&file);
        return XST_FAILURE;
    }

    f_close(&file);
    xil_printf("SUCCESS: Results saved: %s (%lu bytes)\r\n", filename, bytes_written);
    return XST_SUCCESS;
}

// 打印系统横幅

// 保存CFAR检测结果到SD卡
static int save_cfar_results_to_sd(u8 *detection_map, u32 map_size, const char *filename)
{
    FRESULT result;
    FIL file;
    UINT bytes_written;

    xil_printf("\n=== Saving CFAR Detection Results to SD Card ===\r\n");

    result = f_open(&file, filename, FA_CREATE_ALWAYS | FA_WRITE);
    if (result != FR_OK) {
        xil_printf("ERROR: Cannot create file: %s\r\n", filename);
        return XST_FAILURE;
    }

    // 写入检测图
    result = f_write(&file, detection_map, map_size, &bytes_written);
    if (result != FR_OK || bytes_written != map_size) {
        xil_printf("ERROR: File write failed\r\n");
        f_close(&file);
        return XST_FAILURE;
    }

    f_close(&file);
    xil_printf("SUCCESS: CFAR results saved: %s (%lu bytes)\r\n", filename, bytes_written);
    return XST_SUCCESS;
}

// 执行完整的CFAR检测流程
static int perform_complete_cfar_detection(u32 *dbf_output, sar_stats_t *stats)
{
    cfar_params_t cfar_params;
    cfar_result_t cfar_results;
    u8 *detection_map;
    int status;
    XTime start_time, end_time;
    
    // 定义数据维度
    u32 num_range_bins = SAMPLES_PER_LOOP;    // 256个距离门
    u32 num_azimuth_beams = BEAM_AZ_NUM;      // 32个方位波束
    u32 detection_map_size = num_range_bins * num_azimuth_beams;
    
    xil_printf("\n=== Starting CFAR Target Detection ===\r\n");
    xil_printf("Data dimensions: %lu range bins x %lu azimuth beams\r\n", 
               num_range_bins, num_azimuth_beams);
    
    XTime_GetTime(&start_time);
    
    // 1. 初始化CFAR参数
    status = init_cfar_params(&cfar_params);
    if (status != 0) {
        xil_printf("ERROR: Failed to initialize CFAR parameters\r\n");
        return XST_FAILURE;
    }
    
    // 2. 分配检测图内存（使用预定义的内存区域）
    detection_map = (u8 *)CFAR_BUFFER_BASE;
    memset(detection_map, 0, detection_map_size);
    
    xil_printf("CFAR detection map allocated at 0x%08X\r\n", CFAR_BUFFER_BASE);
    
    // 3. 执行2D OS-CFAR检测
    xil_printf("Performing OS-CFAR detection...\r\n");
    status = perform_os_cfar_2d(dbf_output, num_range_bins, num_azimuth_beams, 
                                &cfar_params, detection_map);
    if (status != 0) {
        xil_printf("ERROR: CFAR detection failed\r\n");
        return XST_FAILURE;
    }
    
    // 4. 准备结果分析结构
    cfar_results.max_detections = 1000;  // 最多存储1000个检测点
    cfar_results.detection_indices = (u32 *)CFAR_INDICES_BASE; // 直接指向预定义地址
    cfar_results.detection_powers = (float *)CFAR_POWERS_BASE; // 直接指向预定义地址
    
    
    
    // 5. 分析检测结果
    analyze_cfar_results(detection_map, num_range_bins, num_azimuth_beams, &cfar_results);
    
    // 6. 更新统计信息
    stats->cfar_detections_count = cfar_results.num_detections;
    
    // 7. 打印详细统计
    print_cfar_statistics(&cfar_results);
    
    // 8. 保存检测结果到SD卡
    if (cfar_results.num_detections > 0) {
        status = save_cfar_results_to_sd(detection_map, detection_map_size, CFAR_RESULT_FILENAME);
        if (status != XST_SUCCESS) {
            xil_printf("WARNING: Failed to save CFAR results to SD card\r\n");
        }
    }
    
    
    
    XTime_GetTime(&end_time);
    stats->cfar_processing_time_ms = (u32)((end_time - start_time) / (COUNTS_PER_SECOND / 1000));
    
    xil_printf("CFAR detection completed in %lu ms\r\n", stats->cfar_processing_time_ms);
    
    return XST_SUCCESS;
}




int main(void)
{
    int Status;
    sar_stats_t stats = {0};
    XTime total_start_time, total_end_time;

    // 内存分配
    u32 *input_buffer = (u32 *)FILE_BUFFER_BASE;
    u32 *result_buffer = (u32 *)RESULT_BUFFER_BASE;

    print_system_banner();

    XTime_GetTime(&total_start_time);

    // 1. 初始化SD卡
    xil_printf("\nStep 1: Initialize SD card file system\r\n");
    Status = init_sd_card();
    if (Status != XST_SUCCESS) {
        xil_printf("ERROR: SD card initialization failed\r\n");
        return XST_FAILURE;
    }

    // 2. 验证SAR数据文件
    xil_printf("\nStep 2: Verify SAR data file\r\n");
    Status = verify_sar_file(SAR_DATA_FILENAME);
    if (Status != XST_SUCCESS) {
        xil_printf("ERROR: SAR data file verification failed\r\n");
        return XST_FAILURE;
    }

    // 3. 初始化DMA
    xil_printf("\nStep 3: Initialize DMA controller\r\n");
    Status = init_dma();
    if (Status != XST_SUCCESS) {
        xil_printf("ERROR: DMA initialization failed\r\n");
        return XST_FAILURE;
    }

    // 4. 加载SAR数据
    xil_printf("\nStep 4: Load SAR data from SD card\r\n");
    Status = load_sar_data_from_sd(input_buffer, SAR_DATA_FILENAME, &stats);
    if (Status != XST_SUCCESS) {
        xil_printf("ERROR: SAR data loading failed\r\n");
        return XST_FAILURE;
    }

    // 5. 执行一次性DMA传输和处理
    xil_printf("\nStep 5: Execute single DMA transfer for SAR processing\r\n");
    Status = single_dma_transfer(input_buffer, TX_TRANSFER_SIZE, result_buffer, RX_TRANSFER_SIZE, &stats);
    if (Status != XST_SUCCESS) {
        xil_printf("ERROR: DMA transfer failed\r\n");
        return XST_FAILURE;
    }

    stats.total_points_processed = TOTAL_POINTS;

    // 6. 分析处理结果
    xil_printf("\nStep 6: Analyze processing results\r\n");
    analyze_processing_results(input_buffer, result_buffer);

    // 7. 执行CFAR目标检测（修正：使用正确的函数名）
    xil_printf("\nStep 7: Perform CFAR target detection\r\n");
    // 修正这里！使用 perform_complete_cfar_detection 而不是 perform_cfar_detection
    Status = perform_complete_cfar_detection(result_buffer, &stats);
    if (Status != XST_SUCCESS) {
        xil_printf("WARNING: CFAR detection failed\r\n");
    }
    
    // 8. 保存结果到SD卡（原步骤7）
    xil_printf("\nStep 8: Save results to SD card\r\n");
    Status = save_results_to_sd(result_buffer, RESULT_FILENAME);

    // 8. 计算总体统计
    XTime_GetTime(&total_end_time);
    stats.processing_time_ms = (u32)((total_end_time - total_start_time) / (COUNTS_PER_SECOND / 1000));

    // 9. 显示最终统计
    print_final_statistics(&stats);

    xil_printf("\nSUCCESS: SAR data processing completed!\r\n");
    xil_printf("All %d data points processed in a single DMA transfer.\r\n", TOTAL_POINTS);

    return XST_SUCCESS;
}
