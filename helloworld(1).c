#include <stdio.h>
#include "xaxidma.h"
#include "xparameters.h"
#include "xil_printf.h"
#include "xil_cache.h"
#include "xtime_l.h"
#include "sleep.h"
#include "ff.h"       // FatFS file system

// SAR data parameters
#define SAMPLES_PER_LOOP    256
#define NUM_LOOPS           16
#define NUM_RX_CHANNELS     16
#define NUM_TX_CHANNELS     12
#define TOTAL_POINTS        (SAMPLES_PER_LOOP * NUM_LOOPS * NUM_RX_CHANNELS * NUM_TX_CHANNELS)

#define HEADER_SIZE 16

// DMA configuration
#define DMA_DEV_ID          XPAR_AXIDMA_0_DEVICE_ID
#define DDR_BASE_ADDR       XPAR_PS7_DDR_0_S_AXI_BASEADDR
#define TX_BUFFER_BASE      (DDR_BASE_ADDR + 0x01000000)  // 16MB
#define RX_BUFFER_BASE      (DDR_BASE_ADDR + 0x02000000)  // 32MB
#define FILE_BUFFER_BASE    (DDR_BASE_ADDR + 0x03000000)  // 48MB
#define RESULT_BUFFER_BASE  (DDR_BASE_ADDR + 0x04000000)  // 64MB

// Batch processing configuration
#define BATCH_SIZE          (256 * 1024)    // 256KB per batch
#define POINTS_PER_BATCH    (BATCH_SIZE / 4)  // 64K complex points per batch
#define NUM_BATCHES         ((TOTAL_POINTS + POINTS_PER_BATCH - 1) / POINTS_PER_BATCH)

// Timeout and file configuration
#define TIMEOUT_LIMIT       0x10000000
#define SAR_DATA_FILENAME   "sar_data.bin"
#define RESULT_FILENAME     "sar_result.bin"

// Global variables
XAxiDma AxiDma;
static FATFS fatfs;

// Statistics structure
typedef struct {
    u32 total_points_processed;
    u32 total_batches_processed;
    u32 processing_time_ms;
    u32 file_read_time_ms;
    u32 dma_transfer_time_ms;
    u32 error_count;
    float throughput_mbps;
} sar_stats_t;

// ========== SD Card and File Operations ==========

static int init_sd_card(void)
{
    FRESULT result;

    xil_printf("\n=== Initializing SD Card File System ===\r\n");

    result = f_mount(&fatfs, "0:/", 1);
    if (result != FR_OK) {
        xil_printf("ERROR: SD card mount failed, error code: %d\r\n", result);
        xil_printf("Please check:\r\n");
        xil_printf("  1. SD card is properly inserted\r\n");
        xil_printf("  2. SD card is formatted as FAT32\r\n");
        xil_printf("  3. Hardware connections are correct\r\n");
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
    u32 expected_size = TOTAL_POINTS * sizeof(u32) + HEADER_SIZE; // ����ͷ����С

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
        xil_printf("   Difference: %ld bytes\r\n", (long)file_size - (long)expected_size);

        // ����һ�����ݴ����������û�
        if (abs((long)file_size - (long)expected_size) > 1024) {
            xil_printf("ERROR: File size difference too large, file may be corrupted\r\n");
            return XST_FAILURE;
        } else {
            xil_printf("WARNING: File size slightly different, continuing processing\r\n");
        }
    } else {
        xil_printf("SUCCESS: File size verification passed\r\n");
    }

    return XST_SUCCESS;
}

static int load_sar_data_from_sd(u32 *buffer, const char *filename, sar_stats_t *stats)
{
    FRESULT result;
    FIL file;
    UINT bytes_read;
    u32 expected_data_size = TOTAL_POINTS * sizeof(u32);
    u32 header_buffer[4]; // 16�ֽ�ͷ����4��32λ����
    XTime start_time, end_time;

    xil_printf("\n=== Loading SAR Data from SD Card ===\r\n");

    XTime_GetTime(&start_time);

    result = f_open(&file, filename, FA_READ);
    if (result != FR_OK) {
        xil_printf("ERROR: Cannot open file: %s\r\n", filename);
        return XST_FAILURE;
    }

    u32 file_size = f_size(&file);
    xil_printf("Total file size: %lu bytes\r\n", file_size);

    // ���ȶ�ȡ16�ֽ�ͷ��
    xil_printf("Reading 16-byte header...\r\n");
    result = f_read(&file, header_buffer, HEADER_SIZE, &bytes_read);
    if (result != FR_OK || bytes_read != HEADER_SIZE) {
        xil_printf("ERROR: Header read failed, read %lu bytes\r\n", bytes_read);
        f_close(&file);
        return XST_FAILURE;
    }

    // ��ʾͷ����Ϣ
    xil_printf("Header information:\r\n");
    for(int i = 0; i < 4; i++) {
        xil_printf("   Header[%d]: 0x%08X (%d)\r\n", i, header_buffer[i], header_buffer[i]);
    }

    // ��֤�ļ�ʣ���С�Ƿ�ƥ�����ݴ�С
    u32 remaining_size = file_size - HEADER_SIZE;
    if (remaining_size < expected_data_size) {
        xil_printf("ERROR: Insufficient data after header\r\n");
        xil_printf("   Available data: %lu bytes\r\n", remaining_size);
        xil_printf("   Required data: %lu bytes\r\n", expected_data_size);
        f_close(&file);
        return XST_FAILURE;
    }

    u32 actual_data_size = (remaining_size < expected_data_size) ? remaining_size : expected_data_size;

    // ��ȡSAR���ݣ�����ͷ��������ݣ�
    u32 chunk_size = 512 * 1024; // 512KB per chunk
    u32 total_read = 0;
    u8 *buffer_ptr = (u8*)buffer;

    xil_printf("Starting SAR data read (data size: %lu bytes, chunk size: %lu KB)...\r\n",
               actual_data_size, chunk_size / 1024);

    while (total_read < actual_data_size) {
        u32 to_read = (actual_data_size - total_read > chunk_size) ?
                      chunk_size : (actual_data_size - total_read);

        result = f_read(&file, buffer_ptr + total_read, to_read, &bytes_read);
        if (result != FR_OK) {
            xil_printf("ERROR: Data read failed, error code: %d\r\n", result);
            f_close(&file);
            return XST_FAILURE;
        }

        if (bytes_read != to_read) {
            xil_printf("ERROR: Read bytes mismatch: expected %lu, actual %lu\r\n", to_read, bytes_read);
            f_close(&file);
            return XST_FAILURE;
        }

        total_read += bytes_read;

        // ��ʾ��ȡ����
        float progress = 100.0 * total_read / actual_data_size;
        if (total_read % (1024 * 1024) == 0 || total_read == actual_data_size) {
            xil_printf("   Progress: %lu/%lu bytes (%.1f%%)\r\n", total_read, actual_data_size, progress);
        }
    }

    f_close(&file);

    XTime_GetTime(&end_time);
    stats->file_read_time_ms = (u32)((end_time - start_time) / (COUNTS_PER_SECOND / 1000));

    xil_printf("SUCCESS: SAR data read completed\r\n");
    xil_printf("   Header size: %d bytes\r\n", HEADER_SIZE);
    xil_printf("   Data size: %lu bytes\r\n", total_read);
    xil_printf("   Total read time: %lu ms\r\n", stats->file_read_time_ms);
    xil_printf("   Read speed: %.2f MB/s\r\n",
               (float)total_read / (1024*1024) / (stats->file_read_time_ms / 1000.0));

    // ��ʾǰ�������ݵ������֤������Ӧ������ȷ��SAR���ݣ�
    xil_printf("SAR data preview (first 8 complex points, after skipping header):\r\n");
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
        xil_printf("ERROR: Cannot find DMA configuration, device ID: %d\r\n", DMA_DEV_ID);
        return XST_FAILURE;
    }

    Status = XAxiDma_CfgInitialize(&AxiDma, Config);
    if (Status != XST_SUCCESS) {
        xil_printf("ERROR: DMA initialization failed, status: %d\r\n", Status);
        return XST_FAILURE;
    }

    if(XAxiDma_HasSg(&AxiDma)){
        xil_printf("ERROR: DMA configured in SG mode, please use Simple mode\r\n");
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

    xil_printf("SUCCESS: DMA initialized successfully\r\n");
    xil_printf("   Device ID: %d\r\n", DMA_DEV_ID);
    xil_printf("   Base address: 0x%08X\r\n", Config->BaseAddr);

    return XST_SUCCESS;
}

static void print_dma_status(void)
{
    xil_printf("DMA Status:\r\n");
    xil_printf("   TX channel: %s\r\n",
               XAxiDma_Busy(&AxiDma, XAXIDMA_DMA_TO_DEVICE) ? "Busy" : "Idle");
    xil_printf("   RX channel: %s\r\n",
               XAxiDma_Busy(&AxiDma, XAXIDMA_DEVICE_TO_DMA) ? "Busy" : "Idle");
}

static int transfer_data_batch(u32 *src_buffer, u32 *dst_buffer,
                              u32 points_to_transfer, int batch_id, int total_batches)
{
    int Status;
    volatile int Timeout;
    u32 transfer_size = points_to_transfer * sizeof(u32);
    u32 *tx_buffer = (u32 *)TX_BUFFER_BASE;
    u32 *rx_buffer = (u32 *)RX_BUFFER_BASE;
    XTime start_time, end_time;

    // Copy data to DMA transmit buffer
    memcpy(tx_buffer, src_buffer, transfer_size);

    // Flush cache
    Xil_DCacheFlushRange((UINTPTR)tx_buffer, transfer_size);
    Xil_DCacheFlushRange((UINTPTR)rx_buffer, transfer_size);

    XTime_GetTime(&start_time);

    // Start receive DMA
    Status = XAxiDma_SimpleTransfer(&AxiDma, (UINTPTR)rx_buffer,
                                   transfer_size, XAXIDMA_DEVICE_TO_DMA);
    if (Status != XST_SUCCESS) {
        xil_printf("ERROR: Batch %d: RX DMA start failed\r\n", batch_id);
        return XST_FAILURE;
    }

    // Start transmit DMA
    Status = XAxiDma_SimpleTransfer(&AxiDma, (UINTPTR)tx_buffer,
                                   transfer_size, XAXIDMA_DMA_TO_DEVICE);
    if (Status != XST_SUCCESS) {
        xil_printf("ERROR: Batch %d: TX DMA start failed\r\n", batch_id);
        return XST_FAILURE;
    }

    // Wait for transfer completion
    Timeout = TIMEOUT_LIMIT;
    u32 progress_counter = 0;
    while (Timeout) {
        if (!(XAxiDma_Busy(&AxiDma, XAXIDMA_DMA_TO_DEVICE) ||
              XAxiDma_Busy(&AxiDma, XAXIDMA_DEVICE_TO_DMA))) {
            break;
        }
        Timeout--;
        progress_counter++;

        // Display batch progress periodically
        if (progress_counter % 0x200000 == 0) {
            float batch_progress = 100.0 * (batch_id + 1) / total_batches;
            xil_printf("   Processing batch %d/%d... (%.1f%%)\r\n",
                       batch_id + 1, total_batches, batch_progress);
        }
    }

    if (!Timeout) {
        xil_printf("ERROR: Batch %d: Transfer timeout\r\n", batch_id);
        print_dma_status();
        return XST_FAILURE;
    }

    XTime_GetTime(&end_time);
    u32 batch_time = (u32)((end_time - start_time) / (COUNTS_PER_SECOND / 1000));

    // Invalidate receive cache and copy results
    Xil_DCacheInvalidateRange((UINTPTR)rx_buffer, transfer_size);
    memcpy(dst_buffer, rx_buffer, transfer_size);

    // Display batch completion info
    if ((batch_id + 1) % 5 == 0 || batch_id == total_batches - 1) {
        float throughput = (float)(transfer_size * 8) / (batch_time * 1000.0);
        xil_printf("SUCCESS: Batch %d/%d completed (time: %lu ms, throughput: %.1f Mbps)\r\n",
                   batch_id + 1, total_batches, batch_time, throughput);
    }

    return XST_SUCCESS;
}

// ========== Result Analysis and Save ==========

static void analyze_processing_results(u32 *input_buffer, u32 *result_buffer, int sample_size)
{
    xil_printf("\n=== Processing Result Analysis ===\r\n");

    // Analyze sample data
    int sample_count = (sample_size < TOTAL_POINTS) ? sample_size : TOTAL_POINTS;
    int zero_count = 0;
    int identical_count = 0;
    float input_power = 0, output_power = 0;

    for(int i = 0; i < sample_count; i++) {
        if(result_buffer[i] == 0) zero_count++;
        if(result_buffer[i] == input_buffer[i]) identical_count++;

        int16_t in_real = (int16_t)(input_buffer[i] >> 16);
        int16_t in_imag = (int16_t)(input_buffer[i] & 0xFFFF);
        int16_t out_real = (int16_t)(result_buffer[i] >> 16);
        int16_t out_imag = (int16_t)(result_buffer[i] & 0xFFFF);

        input_power += (float)(in_real * in_real + in_imag * in_imag);
        output_power += (float)(out_real * out_real + out_imag * out_imag);
    }

    input_power /= sample_count;
    output_power /= sample_count;

    xil_printf("Analysis results (sample size: %d):\r\n", sample_count);
    xil_printf("   Zero outputs: %d (%.1f%%)\r\n", zero_count, 100.0 * zero_count / sample_count);
    xil_printf("   Input-output identical: %d (%.1f%%)\r\n", identical_count, 100.0 * identical_count / sample_count);
    xil_printf("   Average input power: %.1f\r\n", input_power);
    xil_printf("   Average output power: %.1f\r\n", output_power);
    if(input_power > 0) {
        xil_printf("   Power ratio: %.3f\r\n", output_power / input_power);
    }

    // Display partial result comparison
    xil_printf("Input-output comparison (first 8 points):\r\n");
    for(int i = 0; i < 8 && i < sample_count; i++) {
        int16_t in_real = (int16_t)(input_buffer[i] >> 16);
        int16_t in_imag = (int16_t)(input_buffer[i] & 0xFFFF);
        int16_t out_real = (int16_t)(result_buffer[i] >> 16);
        int16_t out_imag = (int16_t)(result_buffer[i] & 0xFFFF);

        xil_printf("   [%d] In: %6d+%6di -> Out: %6d+%6di\r\n",
                   i, in_real, in_imag, out_real, out_imag);
    }
}

static int save_results_to_sd(u32 *result_buffer, const char *filename)
{
    FRESULT result;
    FIL file;
    UINT bytes_written;
    u32 data_size = TOTAL_POINTS * sizeof(u32);

    xil_printf("\n=== Saving Results to SD Card ===\r\n");

    result = f_open(&file, filename, FA_CREATE_ALWAYS | FA_WRITE);
    if (result != FR_OK) {
        xil_printf("ERROR: Cannot create file: %s\r\n", filename);
        return XST_FAILURE;
    }

    // Write large file in chunks
    u32 chunk_size = 512 * 1024; // 512KB per chunk
    u32 total_written = 0;
    u8 *buffer_ptr = (u8*)result_buffer;

    while (total_written < data_size) {
        u32 to_write = (data_size - total_written > chunk_size) ? chunk_size : (data_size - total_written);

        result = f_write(&file, buffer_ptr + total_written, to_write, &bytes_written);
        if (result != FR_OK || bytes_written != to_write) {
            xil_printf("ERROR: File write failed\r\n");
            f_close(&file);
            return XST_FAILURE;
        }

        total_written += bytes_written;

        float progress = 100.0 * total_written / data_size;
        if (total_written % (1024 * 1024) == 0 || total_written == data_size) {
            xil_printf("   Progress: %lu/%lu bytes (%.1f%%)\r\n", total_written, data_size, progress);
        }
    }

    f_close(&file);
    xil_printf("SUCCESS: Results saved: %s (%lu bytes)\r\n", filename, total_written);
    return XST_SUCCESS;
}

// ========== Main Program ==========

static void print_system_banner(void)
{
    xil_printf("\n");
    xil_printf("====================================================\r\n");
    xil_printf("           SAR 2D-FFT and DBF Processing System\r\n");
    xil_printf("====================================================\r\n");
    xil_printf("Platform: ZYNQ-7020 (Bare Metal)\r\n");
    xil_printf("Build time: %s %s\r\n", __DATE__, __TIME__);
    xil_printf("Data configuration:\r\n");
    xil_printf("   Samples per loop: %d\r\n", SAMPLES_PER_LOOP);
    xil_printf("   Number of loops: %d\r\n", NUM_LOOPS);
    xil_printf("   RX channels: %d\r\n", NUM_RX_CHANNELS);
    xil_printf("   TX channels: %d\r\n", NUM_TX_CHANNELS);
    xil_printf("   Total data points: %d\r\n", TOTAL_POINTS);
    xil_printf("   Data size: %.2f MB\r\n", (float)(TOTAL_POINTS * 4) / (1024 * 1024));
    xil_printf("Processing configuration:\r\n");
    xil_printf("   Batch size: %d points/batch\r\n", POINTS_PER_BATCH);
    xil_printf("   Number of batches: %d\r\n", NUM_BATCHES);
    xil_printf("====================================================\r\n");
}

static void print_final_statistics(sar_stats_t *stats)
{
    xil_printf("\n====================================================\r\n");
    xil_printf("              Processing Completion Statistics\r\n");
    xil_printf("====================================================\r\n");
    xil_printf("Data statistics:\r\n");
    xil_printf("   Processed data points: %lu\r\n", stats->total_points_processed);
    xil_printf("   Batch count: %lu\r\n", stats->total_batches_processed);
    xil_printf("   Error count: %lu\r\n", stats->error_count);

    xil_printf("Time statistics:\r\n");
    xil_printf("   File read time: %lu ms\r\n", stats->file_read_time_ms);
    xil_printf("   DMA transfer time: %lu ms\r\n", stats->dma_transfer_time_ms);
    xil_printf("   Total processing time: %lu ms\r\n", stats->processing_time_ms);

    if(stats->processing_time_ms > 0) {
        float data_throughput = (float)(stats->total_points_processed * 4) / (1024*1024) / (stats->processing_time_ms / 1000.0);
        float point_throughput = (float)stats->total_points_processed / (stats->processing_time_ms / 1000.0);

        xil_printf("Performance statistics:\r\n");
        xil_printf("   Data throughput: %.2f MB/s\r\n", data_throughput);
        xil_printf("   Point processing rate: %.1f K points/sec\r\n", point_throughput / 1000);
        xil_printf("   Overall efficiency: %.1f%%\r\n",
                   (stats->error_count == 0) ? 100.0 :
                   100.0 * (stats->total_points_processed - stats->error_count) / stats->total_points_processed);
    }

    xil_printf("====================================================\r\n");
}

int main(void)
{
    int Status;
    sar_stats_t stats = {0};
    XTime total_start_time, total_end_time;

    // Memory allocation
    u32 *input_buffer = (u32 *)FILE_BUFFER_BASE;
    u32 *result_buffer = (u32 *)RESULT_BUFFER_BASE;

    print_system_banner();

    XTime_GetTime(&total_start_time);

    // 1. Initialize SD card
    xil_printf("\nStep 1: Initialize SD card file system\r\n");
    Status = init_sd_card();
    if (Status != XST_SUCCESS) {
        xil_printf("ERROR: System initialization failed - SD card error\r\n");
        return XST_FAILURE;
    }

    // 2. Verify SAR data file
    xil_printf("\nStep 2: Verify SAR data file\r\n");
    Status = verify_sar_file(SAR_DATA_FILENAME);
    if (Status != XST_SUCCESS) {
        xil_printf("ERROR: SAR data file verification failed\r\n");
        return XST_FAILURE;
    }

    // 3. Initialize DMA
    xil_printf("\nStep 3: Initialize DMA controller\r\n");
    Status = init_dma();
    if (Status != XST_SUCCESS) {
        xil_printf("ERROR: System initialization failed - DMA error\r\n");
        return XST_FAILURE;
    }

    // 4. Load SAR data
    xil_printf("\nStep 4: Load SAR data from SD card\r\n");
    Status = load_sar_data_from_sd(input_buffer, SAR_DATA_FILENAME, &stats);
    if (Status != XST_SUCCESS) {
        xil_printf("ERROR: SAR data loading failed\r\n");
        return XST_FAILURE;
    }

    // 5. Process SAR data in batches
    xil_printf("\nStep 5: Start SAR data batch processing\r\n");
    xil_printf("Processing %d batches, %d data points per batch\r\n", NUM_BATCHES, POINTS_PER_BATCH);

    XTime dma_start_time, dma_end_time;
    XTime_GetTime(&dma_start_time);

    for(int batch = 0; batch < NUM_BATCHES; batch++) {
        u32 start_point = batch * POINTS_PER_BATCH;
        u32 points_in_batch;

        // Calculate points in current batch
        if(batch == NUM_BATCHES - 1) {
            points_in_batch = TOTAL_POINTS - start_point;
        } else {
            points_in_batch = POINTS_PER_BATCH;
        }

        // Execute batch transfer and processing
        Status = transfer_data_batch(&input_buffer[start_point],
                                   &result_buffer[start_point],
                                   points_in_batch, batch, NUM_BATCHES);

        if(Status != XST_SUCCESS) {
            xil_printf("ERROR: Batch %d processing failed\r\n", batch);
            stats.error_count++;
            return XST_FAILURE;
        }

        stats.total_batches_processed++;
        stats.total_points_processed += points_in_batch;
    }

    XTime_GetTime(&dma_end_time);
    stats.dma_transfer_time_ms = (u32)((dma_end_time - dma_start_time) / (COUNTS_PER_SECOND / 1000));

    xil_printf("SUCCESS: All batches processed successfully!\r\n");

    // 6. Analyze processing results
    xil_printf("\nStep 6: Analyze processing results\r\n");
    analyze_processing_results(input_buffer, result_buffer, 1000);

    // 7. Save results to SD card
    xil_printf("\nStep 7: Save results to SD card\r\n");
    Status = save_results_to_sd(result_buffer, RESULT_FILENAME);
    if (Status != XST_SUCCESS) {
        xil_printf("WARNING: Result save failed, but processing completed\r\n");
    }

    // 8. Calculate overall statistics
    XTime_GetTime(&total_end_time);
    stats.processing_time_ms = (u32)((total_end_time - total_start_time) / (COUNTS_PER_SECOND / 1000));

    // 9. Display final statistics
    print_final_statistics(&stats);

    if(stats.error_count == 0) {
        xil_printf("\nSUCCESS: SAR data processing system completed! All data processed successfully!\r\n");
        return XST_SUCCESS;
    } else {
        xil_printf("\nWARNING: SAR data processing completed with %lu errors\r\n", stats.error_count);
        return XST_FAILURE;
    }
}
