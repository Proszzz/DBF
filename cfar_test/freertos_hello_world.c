/**
 * @file main_freertos.c
 * @brief SAR数据处理系统 - FreeRTOS版本
 * @details 使用FreeRTOS实现SAR数据的2D-FFT、DBF和OS-CFAR处理
 */

#include <stdio.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "event_groups.h"
#include "xaxidma.h"
#include "xparameters.h"
#include "xil_printf.h"
#include "xil_cache.h"
#include "xtime_l.h"
#include "ff.h"
#include "cfar_detection.h"
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>

/* ==================== 系统参数定义 ==================== */
// SAR数据参数
#define SAMPLES_PER_LOOP    256
#define NUM_LOOPS           16
#define NUM_RX_CHANNELS     16
#define NUM_TX_CHANNELS     12
#define TOTAL_POINTS        (SAMPLES_PER_LOOP * NUM_LOOPS * NUM_RX_CHANNELS * NUM_TX_CHANNELS)
#define HEADER_SIZE         16

// 波束形成参数
#define BEAM_AZ_NUM         32
#define BEAM_EL_NUM         8
#define TOTAL_BEAMS         (BEAM_AZ_NUM + BEAM_EL_NUM)
#define NUM_OUTPUT_POINTS   (SAMPLES_PER_LOOP * TOTAL_BEAMS)

// DMA配置（根据您提供的配置）
#define DMA_DEV_ID          XPAR_AXIDMA_0_DEVICE_ID
#define RX_TRANSFER_SIZE    (NUM_OUTPUT_POINTS * sizeof(u32))
#define TX_TRANSFER_SIZE    (TOTAL_POINTS * sizeof(u32))
#define DMA_MAX_BURST_SIZE  256  // 根据配置的Max Burst Size

// 内存映射
#define DDR_BASE_ADDR       XPAR_PS7_DDR_0_S_AXI_BASEADDR
#define TX_BUFFER_BASE      (DDR_BASE_ADDR + 0x01000000)
#define RX_BUFFER_BASE      (DDR_BASE_ADDR + 0x02000000)
#define FILE_BUFFER_BASE    (DDR_BASE_ADDR + 0x03000000)
#define RESULT_BUFFER_BASE  (DDR_BASE_ADDR + 0x04000000)
#define CFAR_BUFFER_BASE    (DDR_BASE_ADDR + 0x05000000)

// 文件配置
#define SAR_DATA_FILENAME   "sar_data.bin"
#define RESULT_FILENAME     "result.bin"
#define CFAR_AZ_RESULT_FILENAME "cfar_az.bin"  // 修改原文件名
#define CFAR_EL_RESULT_FILENAME "cfar_el.bin"  // 新增俯仰角结果文件名

/* ==================== FreeRTOS配置 ==================== */
// 任务优先级（数字越大优先级越高）
#define TASK_PRIORITY_DMA_CTRL      (tskIDLE_PRIORITY + 4)  // DMA控制任务 - 最高优先级
#define TASK_PRIORITY_DATA_PROC     (tskIDLE_PRIORITY + 3)  // 数据处理任务
#define TASK_PRIORITY_CFAR          (tskIDLE_PRIORITY + 2)  // CFAR检测任务
#define TASK_PRIORITY_SD_WRITE      (tskIDLE_PRIORITY + 1)  // SD卡写入任务
#define TASK_PRIORITY_SD_READ       (tskIDLE_PRIORITY + 1)  // SD卡读取任务

// 任务栈大小
#define TASK_STACK_SIZE_DMA        2048
#define TASK_STACK_SIZE_PROC       2048
#define TASK_STACK_SIZE_CFAR       1024
#define TASK_STACK_SIZE_SD         1024

// 队列大小
#define QUEUE_SIZE_DMA_CMD          5
#define QUEUE_SIZE_PROC_DATA        2
#define QUEUE_SIZE_CFAR_DATA        2
#define QUEUE_SIZE_SD_WRITE         5

// 事件组位定义
#define EVENT_DMA_TX_COMPLETE       (1 << 0)
#define EVENT_DMA_RX_COMPLETE       (1 << 1)
#define EVENT_PROC_COMPLETE         (1 << 2)
#define EVENT_CFAR_COMPLETE         (1 << 3)
#define EVENT_SD_READ_COMPLETE      (1 << 4)
#define EVENT_SD_WRITE_COMPLETE     (1 << 5)
#define EVENT_ERROR_OCCURRED        (1 << 7)

/* ==================== 数据结构定义 ==================== */
// DMA命令结构
typedef struct {
    u32 *src_addr;
    u32 *dst_addr;
    u32 tx_size;
    u32 rx_size;
    u8 transfer_id;
} dma_command_t;

// 处理数据包结构
typedef struct {
    u32 *data_ptr;
    u32 data_size;
    u8 packet_id;
    u8 process_type;  // 0: FFT/DBF, 1: CFAR
} process_packet_t;

// SD卡写入请求结构
typedef struct {
    u32 *data_ptr;
    u32 data_size;
    char filename[32];
    u8 write_type;  // 0: 处理结果, 1: CFAR结果
} sd_write_request_t;

// 系统统计结构
typedef struct {
    u32 total_points_processed;
    u32 dma_transfers_count;
    u32 cfar_detections_count;
    u32 sd_read_time_ms;
    u32 dma_transfer_time_ms;
    u32 processing_time_ms;
    u32 cfar_time_ms;
    u32 sd_write_time_ms;
    u32 error_count;
} system_stats_t;

/* ==================== 全局变量 ==================== */
// FreeRTOS对象，句柄
static TaskHandle_t xDmaControlTask = NULL;
static TaskHandle_t xDataProcessTask = NULL;
static TaskHandle_t xCfarDetectionTask = NULL;
static TaskHandle_t xSdReadTask = NULL;
static TaskHandle_t xSdWriteTask = NULL;

static QueueHandle_t xDmaCommandQueue = NULL;
static QueueHandle_t xProcessDataQueue = NULL;
static QueueHandle_t xCfarDataQueue = NULL;
static QueueHandle_t xSdWriteQueue = NULL;

static SemaphoreHandle_t xDmaMutex = NULL;
static SemaphoreHandle_t xSdCardMutex = NULL;
static SemaphoreHandle_t xMemoryMutex = NULL;

static EventGroupHandle_t xSystemEventGroup = NULL;

// 硬件和文件系统对象
static XAxiDma AxiDma;
static FATFS fatfs;
static system_stats_t g_system_stats = {0};

// 内存缓冲区指针
static u32 *g_input_buffer = (u32 *)FILE_BUFFER_BASE;
static u32 *g_result_buffer = (u32 *)RESULT_BUFFER_BASE;
static u8 *g_cfar_detection_map = (u8 *)CFAR_BUFFER_BASE;

/* ==================== DMA控制任务 ==================== */
/**
 * @brief DMA控制任务 - 负责管理所有DMA传输
 * @details 最高优先级任务，确保DMA传输的实时性
 */
static void vDmaControlTask(void *pvParameters)
{
    dma_command_t dma_cmd;
    BaseType_t xStatus;
    XTime start_time, end_time;

    xil_printf("[DMA任务] DMA控制任务启动，优先级=%d\r\n", TASK_PRIORITY_DMA_CTRL);

    while(1) {
        // 等待DMA命令队列
        if(xQueueReceive(xDmaCommandQueue, &dma_cmd, portMAX_DELAY) == pdTRUE) {

            xil_printf("[DMA任务] 收到DMA传输命令，ID=%d，大小=TX:%lu/RX:%lu\r\n",
                      dma_cmd.transfer_id, dma_cmd.tx_size, dma_cmd.rx_size);

            // 获取DMA互斥锁
            if(xSemaphoreTake(xDmaMutex, portMAX_DELAY) == pdTRUE) {

                XTime_GetTime(&start_time);

                // 刷新缓存
                Xil_DCacheFlushRange((UINTPTR)dma_cmd.src_addr, dma_cmd.tx_size);
                Xil_DCacheInvalidateRange((UINTPTR)dma_cmd.dst_addr, dma_cmd.rx_size);

                // 启动接收DMA (S2MM)
                xStatus = XAxiDma_SimpleTransfer(&AxiDma, (UINTPTR)dma_cmd.dst_addr,
                                               dma_cmd.rx_size, XAXIDMA_DEVICE_TO_DMA);
                if(xStatus != XST_SUCCESS) {
                    xil_printf("[DMA任务] 错误：接收DMA启动失败\r\n");
                    xEventGroupSetBits(xSystemEventGroup, EVENT_ERROR_OCCURRED);
                    xSemaphoreGive(xDmaMutex);
                    continue;
                }

                // 启动发送DMA (MM2S)
                xStatus = XAxiDma_SimpleTransfer(&AxiDma, (UINTPTR)dma_cmd.src_addr,
                                               dma_cmd.tx_size, XAXIDMA_DMA_TO_DEVICE);
                if(xStatus != XST_SUCCESS) {
                    xil_printf("[DMA任务] 错误：发送DMA启动失败\r\n");
                    xEventGroupSetBits(xSystemEventGroup, EVENT_ERROR_OCCURRED);
                    xSemaphoreGive(xDmaMutex);
                    continue;
                }

                // 等待DMA传输完成（使用轮询，也可改为中断方式）
                while(XAxiDma_Busy(&AxiDma, XAXIDMA_DMA_TO_DEVICE) ||
                      XAxiDma_Busy(&AxiDma, XAXIDMA_DEVICE_TO_DMA)) {
                    vTaskDelay(pdMS_TO_TICKS(1));
                }

                // 使接收缓存无效
                Xil_DCacheInvalidateRange((UINTPTR)dma_cmd.dst_addr, dma_cmd.rx_size);

                XTime_GetTime(&end_time);
                g_system_stats.dma_transfer_time_ms =
                    (u32)((end_time - start_time) / (COUNTS_PER_SECOND / 1000));
                g_system_stats.dma_transfers_count++;

                xil_printf("[DMA任务] DMA传输完成，耗时=%lu ms\r\n",
                          g_system_stats.dma_transfer_time_ms);

                // 设置完成事件
                xEventGroupSetBits(xSystemEventGroup, EVENT_DMA_TX_COMPLETE | EVENT_DMA_RX_COMPLETE);

                // 释放DMA互斥锁
                xSemaphoreGive(xDmaMutex);

                // 将处理后的数据发送到处理队列
                process_packet_t proc_packet = {
                    .data_ptr = dma_cmd.dst_addr,
                    .data_size = dma_cmd.rx_size,
                    .packet_id = dma_cmd.transfer_id,
                    .process_type = 0
                };
                xQueueSend(xProcessDataQueue, &proc_packet, portMAX_DELAY);
            }
        }
    }
}

/* ==================== 数据处理任务 ==================== */
/**
 * @brief 数据处理任务 - 处理FFT/DBF后的数据
 */
static void vDataProcessTask(void *pvParameters)
{
    process_packet_t proc_packet;
    XTime start_time, end_time;

    xil_printf("[处理任务] 数据处理任务启动，优先级=%d\r\n", TASK_PRIORITY_DATA_PROC);

    while(1) {
        // 等待处理数据队列
        if(xQueueReceive(xProcessDataQueue, &proc_packet, portMAX_DELAY) == pdTRUE) {

            xil_printf("[处理任务] 收到处理数据包，ID=%d，大小=%lu\r\n",
                      proc_packet.packet_id, proc_packet.data_size);

            XTime_GetTime(&start_time);

            // 这里可以添加额外的数据处理逻辑
            // 例如：数据格式转换、预处理等

            // 分析处理结果
            int sample_count = 100;
            float avg_magnitude = 0;
            for(int i = 0; i < sample_count && i < NUM_OUTPUT_POINTS; i++) {
                int16_t real = (int16_t)(proc_packet.data_ptr[i] >> 16);
                int16_t imag = (int16_t)(proc_packet.data_ptr[i] & 0xFFFF);
                float magnitude = sqrt(real * real + imag * imag);
                avg_magnitude += magnitude;
            }
            avg_magnitude /= sample_count;

            xil_printf("[处理任务] 数据分析：平均幅度=%.2f\r\n", avg_magnitude);

            XTime_GetTime(&end_time);
            g_system_stats.processing_time_ms +=
                (u32)((end_time - start_time) / (COUNTS_PER_SECOND / 1000));

            // 发送到CFAR检测队列
            process_packet_t cfar_packet = proc_packet;
            cfar_packet.process_type = 1;
            xQueueSend(xCfarDataQueue, &cfar_packet, portMAX_DELAY);

            // 设置处理完成事件
            xEventGroupSetBits(xSystemEventGroup, EVENT_PROC_COMPLETE);
        }
    }
}

/* ==================== CFAR检测任务 ==================== */
/**
 * @brief CFAR检测任务 - 执行OS-CFAR目标检测
 */
static void vCfarDetectionTask(void *pvParameters)
{
    process_packet_t cfar_packet;
    cfar_params_t cfar_params_az, cfar_params_el; // 两套参数
    cfar_result_t cfar_results;
    XTime start_time, end_time, total_start_time;
    int status;

    xil_printf("[CFAR任务] CFAR检测任务启动\r\n");

    // 初始化两套CFAR参数
    init_cfar_params_az(&cfar_params_az);
    init_cfar_params_el(&cfar_params_el);

    // 配置CFAR结果结构 (可复用)
    // 最大检测数可以根据需要调整
    cfar_results.max_detections = 2000;
    cfar_results.detection_indices = (u32 *)pvPortMalloc(cfar_results.max_detections * sizeof(u32));
    cfar_results.detection_powers = (float *)pvPortMalloc(cfar_results.max_detections * sizeof(float));

    while(1) {
        if(xQueueReceive(xCfarDataQueue, &cfar_packet, portMAX_DELAY) == pdTRUE) {

            XTime_GetTime(&total_start_time);
            xil_printf("\n[CFAR任务] 开始CFAR检测，数据包ID=%d\r\n", cfar_packet.packet_id);

            // ---------------------------------------------------------------
            // 1. 处理方位角 (Azimuth)
            // ---------------------------------------------------------------
            xil_printf("--- CFAR on Azimuth Plane ---\r\n");
            XTime_GetTime(&start_time);

            uint32_t* az_data_ptr = cfar_packet.data_ptr;
            uint32_t num_range_bins = SAMPLES_PER_LOOP;
            uint32_t num_azimuth_beams = BEAM_AZ_NUM;
            uint32_t az_map_size = num_range_bins * num_azimuth_beams;

            // 使用CFAR全局缓冲区的前半部分
            uint8_t* az_detection_map = g_cfar_detection_map;
            memset(az_detection_map, 0, az_map_size);

            status = perform_os_cfar_2d(az_data_ptr, num_range_bins,
                                       num_azimuth_beams, &cfar_params_az,
                                       az_detection_map);

            XTime_GetTime(&end_time);
            xil_printf("Azimuth CFAR finished in %lu ms.\r\n", (u32)((end_time - start_time) / (COUNTS_PER_SECOND / 1000)));

            if(status == 0) {
                analyze_cfar_results(az_detection_map, num_range_bins, num_azimuth_beams, &cfar_results);
                xil_printf("Azimuth Detections: %lu\r\n", cfar_results.num_detections);
                g_system_stats.cfar_detections_count += cfar_results.num_detections;

                if(cfar_results.num_detections > 0) {
                    sd_write_request_t write_req = {
                        .data_ptr = (u32*)az_detection_map,
                        .data_size = az_map_size, // 注意这里是字节大小
                        .write_type = 1
                    };
                    strcpy(write_req.filename, CFAR_AZ_RESULT_FILENAME);
                    xQueueSend(xSdWriteQueue, &write_req, pdMS_TO_TICKS(100));
                }
            } else {
                xil_printf("[CFAR任务] 警告：方位角CFAR检测失败\r\n");
            }

            // ---------------------------------------------------------------
            // 2. 处理俯仰角 (Elevation)
            // ---------------------------------------------------------------
            xil_printf("--- CFAR on Elevation Plane ---\r\n");
            XTime_GetTime(&start_time);

            // 计算俯仰角数据块的起始地址
            uint32_t* el_data_ptr = az_data_ptr + az_map_size;
            uint32_t num_elevation_beams = BEAM_EL_NUM;
            uint32_t el_map_size = num_range_bins * num_elevation_beams;

            // 使用CFAR全局缓冲区的后半部分
            uint8_t* el_detection_map = az_detection_map + az_map_size;
            memset(el_detection_map, 0, el_map_size);

            status = perform_os_cfar_2d(el_data_ptr, num_range_bins,
                                       num_elevation_beams, &cfar_params_el,
                                       el_detection_map);

            XTime_GetTime(&end_time);
            xil_printf("Elevation CFAR finished in %lu ms.\r\n", (u32)((end_time - start_time) / (COUNTS_PER_SECOND / 1000)));

            if(status == 0) {
                analyze_cfar_results(el_detection_map, num_range_bins, num_elevation_beams, &cfar_results);
                xil_printf("Elevation Detections: %lu\r\n", cfar_results.num_detections);
                g_system_stats.cfar_detections_count += cfar_results.num_detections;

                if(cfar_results.num_detections > 0) {
                    sd_write_request_t write_req = {
                        .data_ptr = (u32*)el_detection_map,
                        .data_size = el_map_size,
                        .write_type = 1
                    };
                    strcpy(write_req.filename, CFAR_EL_RESULT_FILENAME);
                    xQueueSend(xSdWriteQueue, &write_req, pdMS_TO_TICKS(100));
                }
            } else {
                xil_printf("[CFAR任务] 警告：俯仰角CFAR检测失败\r\n");
            }

            // ---------------------------------------------------------------
            // 3. 任务收尾
            // ---------------------------------------------------------------
            XTime_GetTime(&end_time);
            g_system_stats.cfar_time_ms += (u32)((end_time - total_start_time) / (COUNTS_PER_SECOND / 1000));

            xEventGroupSetBits(xSystemEventGroup, EVENT_CFAR_COMPLETE);

            // 发送完整的DBF处理结果到SD卡写入队列
            sd_write_request_t result_req = {
                .data_ptr = cfar_packet.data_ptr,
                .data_size = cfar_packet.data_size,
                .write_type = 0
            };
            strcpy(result_req.filename, RESULT_FILENAME);
            xQueueSend(xSdWriteQueue, &result_req, pdMS_TO_TICKS(100));
        }
    }
}

/* ==================== SD卡读取任务 ==================== */
/**
 * @brief SD卡读取任务 - 从SD卡读取SAR数据
 */
static void vSdReadTask(void *pvParameters)
{
    FRESULT result;
    FIL file;
    UINT bytes_read;
    u32 expected_data_size = TOTAL_POINTS * sizeof(u32);
    u32 header_buffer[4];
    XTime start_time, end_time;

    xil_printf("[SD读取任务] SD卡读取任务启动，优先级=%d\r\n", TASK_PRIORITY_SD_READ);

    // 等待系统初始化完成
    vTaskDelay(pdMS_TO_TICKS(1000));

    // 获取SD卡互斥锁
    if(xSemaphoreTake(xSdCardMutex, portMAX_DELAY) == pdTRUE) {

        xil_printf("[SD读取任务] 开始从SD卡读取SAR数据\r\n");

        XTime_GetTime(&start_time);

        // 打开文件
        result = f_open(&file, SAR_DATA_FILENAME, FA_READ);
        if(result != FR_OK) {
            xil_printf("[SD读取任务] 错误：无法打开文件 %s\r\n", SAR_DATA_FILENAME);
            xEventGroupSetBits(xSystemEventGroup, EVENT_ERROR_OCCURRED);
            xSemaphoreGive(xSdCardMutex);
            vTaskDelete(NULL);
        }

        // 读取文件头
        result = f_read(&file, header_buffer, HEADER_SIZE, &bytes_read);
        if(result != FR_OK || bytes_read != HEADER_SIZE) {
            xil_printf("[SD读取任务] 错误：文件头读取失败\r\n");
            f_close(&file);
            xEventGroupSetBits(xSystemEventGroup, EVENT_ERROR_OCCURRED);
            xSemaphoreGive(xSdCardMutex);
            vTaskDelete(NULL);
        }

        xil_printf("[SD读取任务] 文件头信息：\r\n");
        for(int i = 0; i < 4; i++) {
            xil_printf("  Header[%d]: 0x%08X\r\n", i, header_buffer[i]);
        }

        // 读取SAR数据
        xil_printf("[SD读取任务] 读取SAR数据 (%.2f MB)...\r\n",
                  (float)expected_data_size / (1024*1024));

        result = f_read(&file, g_input_buffer, expected_data_size, &bytes_read);
        if(result != FR_OK || bytes_read != expected_data_size) {
            xil_printf("[SD读取任务] 错误：数据读取失败，读取了%lu字节\r\n", bytes_read);
            f_close(&file);
            xEventGroupSetBits(xSystemEventGroup, EVENT_ERROR_OCCURRED);
            xSemaphoreGive(xSdCardMutex);
            vTaskDelete(NULL);
        }

        f_close(&file);

        XTime_GetTime(&end_time);
        g_system_stats.sd_read_time_ms =
            (u32)((end_time - start_time) / (COUNTS_PER_SECOND / 1000));

        xil_printf("[SD读取任务] SAR数据读取完成\r\n");
        xil_printf("  数据大小：%lu 字节\r\n", bytes_read);
        xil_printf("  读取时间：%lu ms\r\n", g_system_stats.sd_read_time_ms);
        xil_printf("  读取速度：%.2f MB/s\r\n",
                  (float)bytes_read / (1024*1024) / (g_system_stats.sd_read_time_ms / 1000.0));

        // 释放SD卡互斥锁
        xSemaphoreGive(xSdCardMutex);

        // 设置读取完成事件
        xEventGroupSetBits(xSystemEventGroup, EVENT_SD_READ_COMPLETE);

        // 创建DMA传输命令
        dma_command_t dma_cmd = {
            .src_addr = g_input_buffer,
            .dst_addr = g_result_buffer,
            .tx_size = TX_TRANSFER_SIZE,
            .rx_size = RX_TRANSFER_SIZE,
            .transfer_id = 1
        };

        // 发送DMA命令
        xQueueSend(xDmaCommandQueue, &dma_cmd, portMAX_DELAY);

        xil_printf("[SD读取任务] 已发送DMA传输命令\r\n");
    }

    // 任务完成，删除自己
    vTaskDelete(NULL);
}

/* ==================== SD卡写入任务 ==================== */
/**
 * @brief SD卡写入任务 - 将结果写入SD卡
 */
static void vSdWriteTask(void *pvParameters)
{
    sd_write_request_t write_req;
    FRESULT result;
    FIL file;
    UINT bytes_written;
    XTime start_time, end_time;

    xil_printf("[SD写入任务] SD卡写入任务启动，优先级=%d\r\n", TASK_PRIORITY_SD_WRITE);

    while(1) {
        // 等待写入请求队列
        if(xQueueReceive(xSdWriteQueue, &write_req, portMAX_DELAY) == pdTRUE) {

            xil_printf("[SD写入任务] 收到写入请求：文件=%s，大小=%lu\r\n",
                      write_req.filename, write_req.data_size);

            // 获取SD卡互斥锁
            if(xSemaphoreTake(xSdCardMutex, portMAX_DELAY) == pdTRUE) {

                XTime_GetTime(&start_time);

                // 打开/创建文件
                result = f_open(&file, write_req.filename, FA_CREATE_ALWAYS | FA_WRITE);
                if(result != FR_OK) {
                    xil_printf("[SD写入任务] 错误：无法创建文件 %s\r\n", write_req.filename);
                    xSemaphoreGive(xSdCardMutex);
                    continue;
                }

                // 写入数据
                result = f_write(&file, write_req.data_ptr, write_req.data_size, &bytes_written);
                if(result != FR_OK || bytes_written != write_req.data_size) {
                    xil_printf("[SD写入任务] 错误：文件写入失败\r\n");
                    f_close(&file);
                    xSemaphoreGive(xSdCardMutex);
                    continue;
                }

                f_close(&file);

                XTime_GetTime(&end_time);
                u32 write_time = (u32)((end_time - start_time) / (COUNTS_PER_SECOND / 1000));
                g_system_stats.sd_write_time_ms += write_time;

                xil_printf("[SD写入任务] 文件写入成功：%s (%lu字节，%lu ms)\r\n",
                          write_req.filename, bytes_written, write_time);

                // 释放SD卡互斥锁
                xSemaphoreGive(xSdCardMutex);

                // 设置写入完成事件
                xEventGroupSetBits(xSystemEventGroup, EVENT_SD_WRITE_COMPLETE);
            }
        }
    }
}

/* ==================== 系统初始化函数 ==================== */
/**
 * @brief 初始化SD卡文件系统
 */
static int init_sd_card(void)
{
    FRESULT result;

    xil_printf("\n=== 初始化SD卡文件系统 ===\r\n");

    result = f_mount(&fatfs, "0:/", 1);
    if(result != FR_OK) {
        xil_printf("错误：SD卡挂载失败，错误码：%d\r\n", result);
        return XST_FAILURE;
    }

    xil_printf("成功：SD卡挂载成功\r\n");

    // 列出SD卡根目录文件
    DIR dir;
    FILINFO fno;

    result = f_opendir(&dir, "/");
    if(result == FR_OK) {
        xil_printf("SD卡根目录文件：\r\n");
        while(1) {
            result = f_readdir(&dir, &fno);
            if(result != FR_OK || fno.fname[0] == 0) break;
            xil_printf("   %s (%lu 字节)\r\n", fno.fname, fno.fsize);
        }
        f_closedir(&dir);
    }

    return XST_SUCCESS;
}

/**
 * @brief 初始化DMA控制器
 */
static int init_dma(void)
{
    XAxiDma_Config *Config;
    int Status;

    xil_printf("\n=== 初始化DMA控制器 ===\r\n");

    Config = XAxiDma_LookupConfig(DMA_DEV_ID);
    if(!Config) {
        xil_printf("错误：找不到DMA配置\r\n");
        return XST_FAILURE;
    }

    Status = XAxiDma_CfgInitialize(&AxiDma, Config);
    if(Status != XST_SUCCESS) {
        xil_printf("错误：DMA初始化失败\r\n");
        return XST_FAILURE;
    }

    if(XAxiDma_HasSg(&AxiDma)) {
        xil_printf("错误：DMA配置为SG模式\r\n");
        return XST_FAILURE;
    }

    // 复位DMA
    XAxiDma_Reset(&AxiDma);
    int reset_timeout = 1000;
    while(!XAxiDma_ResetIsDone(&AxiDma) && reset_timeout > 0) {
        vTaskDelay(pdMS_TO_TICKS(1));
        reset_timeout--;
    }

    if(reset_timeout <= 0) {
        xil_printf("错误：DMA复位超时\r\n");
        return XST_FAILURE;
    }

    xil_printf("成功：DMA初始化完成\r\n");
    xil_printf("  最大传输大小：2^26 = 67,108,864 字节\r\n");
    xil_printf("  需要传输：%lu 字节\r\n", TX_TRANSFER_SIZE);

    return XST_SUCCESS;
}

/**
 * @brief 创建FreeRTOS对象（队列、信号量、事件组）
 */
static int create_freertos_objects(void)
{
    xil_printf("\n=== 创建FreeRTOS对象 ===\r\n");

    // 创建队列
    xDmaCommandQueue = xQueueCreate(QUEUE_SIZE_DMA_CMD, sizeof(dma_command_t));
    xProcessDataQueue = xQueueCreate(QUEUE_SIZE_PROC_DATA, sizeof(process_packet_t));
    xCfarDataQueue = xQueueCreate(QUEUE_SIZE_CFAR_DATA, sizeof(process_packet_t));
    xSdWriteQueue = xQueueCreate(QUEUE_SIZE_SD_WRITE, sizeof(sd_write_request_t));

    if(!xDmaCommandQueue || !xProcessDataQueue || !xCfarDataQueue || !xSdWriteQueue) {
        xil_printf("错误：队列创建失败\r\n");
        return XST_FAILURE;
    }

    // 创建互斥信号量
    xDmaMutex = xSemaphoreCreateMutex();
    xSdCardMutex = xSemaphoreCreateMutex();
    xMemoryMutex = xSemaphoreCreateMutex();

    if(!xDmaMutex || !xSdCardMutex || !xMemoryMutex) {
        xil_printf("错误：互斥信号量创建失败\r\n");
        return XST_FAILURE;
    }

    // 创建事件组
    xSystemEventGroup = xEventGroupCreate();
    if(!xSystemEventGroup) {
        xil_printf("错误：事件组创建失败\r\n");
        return XST_FAILURE;
    }

    xil_printf("成功：所有FreeRTOS对象创建完成\r\n");
    return XST_SUCCESS;
}

/**
 * @brief 创建系统任务
 */
static int create_system_tasks(void)
{
    BaseType_t xStatus;

    xil_printf("\n=== 创建系统任务 ===\r\n");

    // 创建DMA控制任务
    xStatus = xTaskCreate(vDmaControlTask,
                         "DMA_Control",
                         TASK_STACK_SIZE_DMA,
                         NULL,
                         TASK_PRIORITY_DMA_CTRL,
                         &xDmaControlTask);
    if(xStatus != pdPASS) {
        xil_printf("错误：DMA控制任务创建失败\r\n");
        return XST_FAILURE;
    }

    // 创建数据处理任务
    xStatus = xTaskCreate(vDataProcessTask,
                         "Data_Process",
                         TASK_STACK_SIZE_PROC,
                         NULL,
                         TASK_PRIORITY_DATA_PROC,
                         &xDataProcessTask);
    if(xStatus != pdPASS) {
        xil_printf("错误：数据处理任务创建失败\r\n");
        return XST_FAILURE;
    }

    // 创建CFAR检测任务
    xStatus = xTaskCreate(vCfarDetectionTask,
                         "CFAR_Detection",
                         TASK_STACK_SIZE_CFAR,
                         NULL,
                         TASK_PRIORITY_CFAR,
                         &xCfarDetectionTask);
    if(xStatus != pdPASS) {
        xil_printf("错误：CFAR检测任务创建失败\r\n");
        return XST_FAILURE;
    }

    // 创建SD卡读取任务
    xStatus = xTaskCreate(vSdReadTask,
                         "SD_Read",
                         TASK_STACK_SIZE_SD,
                         NULL,
                         TASK_PRIORITY_SD_READ,
                         &xSdReadTask);
    if(xStatus != pdPASS) {
        xil_printf("错误：SD卡读取任务创建失败\r\n");
        return XST_FAILURE;
    }

    // 创建SD卡写入任务
    xStatus = xTaskCreate(vSdWriteTask,
                         "SD_Write",
                         TASK_STACK_SIZE_SD,
                         NULL,
                         TASK_PRIORITY_SD_WRITE,
                         &xSdWriteTask);
    if(xStatus != pdPASS) {
        xil_printf("错误：SD卡写入任务创建失败\r\n");
        return XST_FAILURE;
    }

    xil_printf("成功：所有任务创建完成\r\n");
    xil_printf("  - DMA控制任务 (优先级 %d)\r\n", TASK_PRIORITY_DMA_CTRL);
    xil_printf("  - 数据处理任务 (优先级 %d)\r\n", TASK_PRIORITY_DATA_PROC);
    xil_printf("  - CFAR检测任务 (优先级 %d)\r\n", TASK_PRIORITY_CFAR);
    xil_printf("  - SD卡读取任务 (优先级 %d)\r\n", TASK_PRIORITY_SD_READ);
    xil_printf("  - SD卡写入任务 (优先级 %d)\r\n", TASK_PRIORITY_SD_WRITE);

    return XST_SUCCESS;
}

/**
 * @brief 打印系统横幅
 */
static void print_system_banner(void)
{
    xil_printf("\n");
    xil_printf("====================================================\r\n");
    xil_printf("       SAR 2D-FFT和DBF处理系统 (FreeRTOS版本)      \r\n");
    xil_printf("====================================================\r\n");
    xil_printf("平台：ZYNQ-7020 (FreeRTOS)\r\n");
    xil_printf("构建时间：%s %s\r\n", __DATE__, __TIME__);
    xil_printf("数据配置：\r\n");
    xil_printf("  每循环采样数：%d\r\n", SAMPLES_PER_LOOP);
    xil_printf("  循环数：%d\r\n", NUM_LOOPS);
    xil_printf("  接收通道：%d\r\n", NUM_RX_CHANNELS);
    xil_printf("  发送通道：%d\r\n", NUM_TX_CHANNELS);
    xil_printf("  总数据点数：%d\r\n", TOTAL_POINTS);
    xil_printf("  总数据大小：%.2f MB\r\n", (float)TX_TRANSFER_SIZE / (1024 * 1024));
    xil_printf("FreeRTOS配置：\r\n");
    xil_printf("  任务数：5\r\n");
    xil_printf("  队列数：4\r\n");
    xil_printf("  互斥量数：3\r\n");
    xil_printf("====================================================\r\n");
}

/**
 * @brief 打印最终统计信息
 */
static void print_final_statistics(void)
{
    xil_printf("\n====================================================\r\n");
    xil_printf("                处理完成统计信息                     \r\n");
    xil_printf("====================================================\r\n");
    xil_printf("数据统计：\r\n");
    xil_printf("  处理的数据点：%lu\r\n", g_system_stats.total_points_processed);
    xil_printf("  DMA传输次数：%lu\r\n", g_system_stats.dma_transfers_count);
    xil_printf("  CFAR检测数：%lu\r\n", g_system_stats.cfar_detections_count);

    xil_printf("时间统计：\r\n");
    xil_printf("  SD卡读取时间：%lu ms\r\n", g_system_stats.sd_read_time_ms);
    xil_printf("  DMA传输时间：%lu ms\r\n", g_system_stats.dma_transfer_time_ms);
    xil_printf("  数据处理时间：%lu ms\r\n", g_system_stats.processing_time_ms);
    xil_printf("  CFAR检测时间：%lu ms\r\n", g_system_stats.cfar_time_ms);
    xil_printf("  SD卡写入时间：%lu ms\r\n", g_system_stats.sd_write_time_ms);

    if(g_system_stats.dma_transfer_time_ms > 0) {
        float dma_throughput = (float)TX_TRANSFER_SIZE * 8 /
                              (g_system_stats.dma_transfer_time_ms * 1000.0);
        xil_printf("性能统计：\r\n");
        xil_printf("  DMA吞吐量：%.1f Mbps\r\n", dma_throughput);
        xil_printf("  数据速率：%.2f MB/s\r\n",
                  (float)TX_TRANSFER_SIZE / (1024*1024) /
                  (g_system_stats.dma_transfer_time_ms / 1000.0));
    }

    xil_printf("错误统计：\r\n");
    xil_printf("  错误计数：%lu\r\n", g_system_stats.error_count);
    xil_printf("====================================================\r\n");
}

/**
 * @brief 监控任务（可选）- 用于系统状态监控和调试
 */
static void vMonitorTask(void *pvParameters)
{
    EventBits_t xEventBits;

    while(1) {
        // 等待所有关键事件完成
        xEventBits = xEventGroupWaitBits(xSystemEventGroup,
                                         EVENT_SD_READ_COMPLETE |
                                         EVENT_DMA_RX_COMPLETE |
                                         EVENT_PROC_COMPLETE |
                                         EVENT_CFAR_COMPLETE |
                                         EVENT_SD_WRITE_COMPLETE |
                                         EVENT_ERROR_OCCURRED,
                                         pdFALSE,  // 不清除事件位
                                         pdFALSE,  // 等待任一事件
                                         pdMS_TO_TICKS(5000));

        // 检查是否所有处理完成
        if((xEventBits & (EVENT_SD_READ_COMPLETE | EVENT_DMA_RX_COMPLETE |
                         EVENT_PROC_COMPLETE | EVENT_CFAR_COMPLETE)) ==
           (EVENT_SD_READ_COMPLETE | EVENT_DMA_RX_COMPLETE |
            EVENT_PROC_COMPLETE | EVENT_CFAR_COMPLETE)) {

            xil_printf("\n[监控任务] 所有处理阶段完成！\r\n");

            // 等待所有写入完成
            vTaskDelay(pdMS_TO_TICKS(2000));

            // 打印最终统计
            g_system_stats.total_points_processed = TOTAL_POINTS;
            print_final_statistics();

            xil_printf("\n成功：SAR数据处理完成！\r\n");

            // 可以选择挂起所有任务或继续运行
            vTaskSuspend(xDmaControlTask);
            vTaskSuspend(xDataProcessTask);
            vTaskSuspend(xCfarDetectionTask);
            vTaskSuspend(xSdWriteTask);

            // 监控任务继续运行以便调试
            while(1) {
                vTaskDelay(pdMS_TO_TICKS(10000));
            }
        }

        // 检查错误
        if(xEventBits & EVENT_ERROR_OCCURRED) {
            xil_printf("\n[监控任务] 系统发生错误！\r\n");
            g_system_stats.error_count++;
        }
    }
}

/* ==================== 主函数 ==================== */
int main(void)
{
    int Status;

    // 打印系统横幅
    print_system_banner();

    // 初始化硬件
    xil_printf("\n>>> 系统初始化开始 <<<\r\n");

    // 1. 初始化SD卡
    xil_printf("\n第1步：初始化SD卡文件系统\r\n");
    Status = init_sd_card();
    if(Status != XST_SUCCESS) {
        xil_printf("致命错误：SD卡初始化失败\r\n");
        return XST_FAILURE;
    }

    // 2. 初始化DMA
    xil_printf("\n第2步：初始化DMA控制器\r\n");
    Status = init_dma();
    if(Status != XST_SUCCESS) {
        xil_printf("致命错误：DMA初始化失败\r\n");
        return XST_FAILURE;
    }

    // 3. 创建FreeRTOS对象
    xil_printf("\n第3步：创建FreeRTOS对象\r\n");
    Status = create_freertos_objects();
    if(Status != XST_SUCCESS) {
        xil_printf("致命错误：FreeRTOS对象创建失败\r\n");
        return XST_FAILURE;
    }

    // 4. 创建系统任务
    xil_printf("\n第4步：创建系统任务\r\n");
    Status = create_system_tasks();
    if(Status != XST_SUCCESS) {
        xil_printf("致命错误：系统任务创建失败\r\n");
        return XST_FAILURE;
    }

    // 5. 创建监控任务（可选）
    xTaskCreate(vMonitorTask,
               "Monitor",
               1024,
               NULL,
               tskIDLE_PRIORITY + 1,
               NULL);

    xil_printf("\n>>> 系统初始化完成，启动调度器 <<<\r\n\n");

    // 启动FreeRTOS调度器
    vTaskStartScheduler();

    // 如果调度器退出，说明出错
    xil_printf("错误：FreeRTOS调度器意外退出\r\n");

    return XST_FAILURE;
}
