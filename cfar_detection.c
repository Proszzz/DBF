#include "cfar_detection.h"

// 蹇�熸帓搴忔瘮杈冨嚱鏁�
static int compare_float(const void* a, const void* b) {
    float fa = *(const float*)a;
    float fb = *(const float*)b;
    return (fa > fb) - (fa < fb);
}

// 浠庡鏁版暟鎹绠楀姛鐜�
static float compute_power(uint32_t complex_val) {
    int16_t real = (int16_t)(complex_val >> 16);
    int16_t imag = (int16_t)(complex_val & 0xFFFF);
    return (float)(real * real + imag * imag);
}

// 鍒濆鍖朇FAR鍙傛暟锛堜笌MATLAB鍙傛暟淇濇寔涓�鑷达級
int init_cfar_params(cfar_params_t* params) {
    if (params == NULL) {
        return -1;
    }
    
    // --- 配置2D参数 ---
    params->training_cells_y = 8;  // 例如：垂直方向半边8个
    params->guard_cells_y = 2;     // 例如：垂直方向半边5个
    params->training_cells_x = 4;  // 例如：水平方向半边2个
    params->guard_cells_x = 2;     // 例如：水平方向半边1个

    params->offset_db = 22.0f;     // 偏移量，根据需要调整

    // --- 动态计算总训练单元数 ---
    // 整个大窗口的面积
    uint32_t full_window_size = (2 * params->training_cells_y + 2 * params->guard_cells_y + 1) *
                                (2 * params->training_cells_x + 2 * params->guard_cells_x + 1);
    // 保护区+CUT的面积
    uint32_t guard_window_size = (2 * params->guard_cells_y + 1) * (2 * params->guard_cells_x + 1);
    // 实际的训练单元总数
    uint32_t total_training_cells = full_window_size - guard_window_size;

    // --- 根据总数计算Rank ---
    // 例如，我们仍然取75%的rank
    params->rank = (uint32_t)(total_training_cells * 0.65);
    
    xil_printf("2D-CFAR Parameters initialized:\r\n");
    xil_printf("  Training Window (Y,X): (%lu, %lu)\r\n", params->training_cells_y, params->training_cells_x);
    xil_printf("  Guard Window (Y,X): (%lu, %lu)\r\n", params->guard_cells_y, params->guard_cells_x);
    xil_printf("  Offset (dB): %.1f\r\n", params->offset_db);
    xil_printf("  Total Training Cells: %lu\r\n", total_training_cells);
    xil_printf("  Calculated OS-CFAR Rank: %lu\r\n", params->rank);

    if (params->rank == 0) {
        xil_printf("ERROR: CFAR Rank is 0. Check window sizes.\r\n");
        return -1;
    }
    
    return 0;
}

// 1D OS-CFAR妫�娴嬶紙瀵瑰崟涓尝鏉�/鍗曚釜璺濈鍒囩墖锛�
int perform_os_cfar_1d(uint32_t* input_data, uint32_t num_samples, 
                        cfar_params_t* params, uint8_t* detection_map) {
    if (input_data == NULL || params == NULL || detection_map == NULL) {
        return -1;
    }
    
    // 娓呴浂妫�娴嬬粨鏋�
    memset(detection_map, 0, num_samples * sizeof(uint8_t));
    
    // 鍒嗛厤璁粌鍗曞厓缂撳啿鍖�
    uint32_t max_training_cells = 2 * params->training_cells;
    float* training_cells_power = (float*)malloc(max_training_cells * sizeof(float));
    if (training_cells_power == NULL) {
        xil_printf("ERROR: Memory allocation failed for training cells\r\n");
        return -1;
    }
    
    // 璁＄畻绾挎�ч棬闄愪箻瀛�
    float threshold_multiplier = powf(10.0f, params->offset_db / 10.0f);
    
    // 瀵规瘡涓窛绂诲崟鍏冭繘琛孫S-CFAR妫�娴�
    for (uint32_t cut_idx = 0; cut_idx < num_samples; cut_idx++) {
        // 瀹氫箟璁粌绐楀彛绱㈠紩
        int32_t left_start = cut_idx - params->guard_cells - params->training_cells;
        int32_t left_end = cut_idx - params->guard_cells - 1;
        int32_t right_start = cut_idx + params->guard_cells + 1;
        int32_t right_end = cut_idx + params->guard_cells + params->training_cells;
        
        // 鏀堕泦鏈夋晥鐨勮缁冨崟鍏�
        uint32_t num_training = 0;
        
        // 宸︿晶璁粌鍗曞厓
        if (left_start >= 0) {
            for (int32_t i = left_start; i <= left_end && i >= 0; i++) {
                training_cells_power[num_training++] = compute_power(input_data[i]);
            }
        }
        
        // 鍙充晶璁粌鍗曞厓
        if (right_end < num_samples) {
            for (int32_t i = right_start; i <= right_end && i < num_samples; i++) {
                training_cells_power[num_training++] = compute_power(input_data[i]);
            }
        }
        
        // 妫�鏌ユ槸鍚︽湁瓒冲鐨勮缁冨崟鍏�
        if (num_training < params->rank) {
            continue;  // 璺宠繃杈圭晫鐐�
        }
        
        // OS-CFAR鏍稿績閫昏緫
        // 1. 瀵硅缁冨崟鍏冨姛鐜囪繘琛屾帓搴�
        qsort(training_cells_power, num_training, sizeof(float), compare_float);
        
        // 2. 閫夊彇绗琸涓�间綔涓哄櫔澹颁及璁�
        float noise_estimate = training_cells_power[params->rank - 1];
        
        // 3. 璁＄畻妫�娴嬮棬闄�
        float threshold = noise_estimate * threshold_multiplier;
        
        // 4. 姣旇緝鍜屾娴�
        float power_cut = compute_power(input_data[cut_idx]);
        if (power_cut > threshold) {
            detection_map[cut_idx] = 1;
        }
    }
    
    free(training_cells_power);
    return 0;
}

// 2D OS-CFAR妫�娴嬶紙瀵瑰畬鏁寸殑璺濈-鏂逛綅鍥撅級
int perform_os_cfar_2d(uint32_t* input_data, uint32_t num_range_bins, 
                        uint32_t num_azimuth_beams, cfar_params_t* params, 
                        uint8_t* detection_map) {
    if (input_data == NULL || params == NULL || detection_map == NULL) {
        return -1;
    }
    
    xil_printf("\n=== Starting TRUE 2D OS-CFAR Processing ===\r\n");
    xil_printf("Processing %lu range bins x %lu azimuth beams\r\n", 
               num_range_bins, num_azimuth_beams);
    
    // 清零检测结果
    memset(detection_map, 0, num_range_bins * num_azimuth_beams * sizeof(uint8_t));
    
    // 动态计算最大训练单元数并分配内存 (只分配一次)
    uint32_t full_window_size = (2 * params->training_cells_y + 2 * params->guard_cells_y + 1) *
                                (2 * params->training_cells_x + 2 * params->guard_cells_x + 1);
    uint32_t guard_window_size = (2 * params->guard_cells_y + 1) * (2 * params->guard_cells_x + 1);
    uint32_t max_training_cells = full_window_size - guard_window_size;

    float* training_cells_power = (float*)malloc(max_training_cells * sizeof(float));
    if (training_cells_power == NULL) {
        xil_printf("ERROR: Memory allocation failed for training cells\r\n");
        return -1;
    }

    // 计算线性门限乘子
    float threshold_multiplier = powf(10.0f, params->offset_db / 10.0f);
    uint32_t total_detections = 0;

    // 遍历每一个单元格作为待测单元(CUT)
    for (uint32_t cut_y = 0; cut_y < num_range_bins; cut_y++) {
        for (uint32_t cut_x = 0; cut_x < num_azimuth_beams; cut_x++) {

            uint32_t num_training = 0;

            // 定义整个训练窗口的边界
            int32_t win_y_start = cut_y - params->training_cells_y - params->guard_cells_y;
            int32_t win_y_end   = cut_y + params->training_cells_y + params->guard_cells_y;
            int32_t win_x_start = cut_x - params->training_cells_x - params->guard_cells_x;
            int32_t win_x_end   = cut_x + params->training_cells_x + params->guard_cells_x;

            // 在训练窗口内收集单元
            for (int32_t y = win_y_start; y <= win_y_end; y++) {
                for (int32_t x = win_x_start; x <= win_x_end; x++) {

                    // --- 边界检查 ---
                    if (y < 0 || y >= num_range_bins || x < 0 || x >= num_azimuth_beams) {
                        continue; // 跳过图像外的点
                    }

                    // --- 保护区检查 ---
                    // 检查当前点(y,x)是否在保护区内
                    int32_t guard_y_start = cut_y - params->guard_cells_y;
                    int32_t guard_y_end   = cut_y + params->guard_cells_y;
                    int32_t guard_x_start = cut_x - params->guard_cells_x;
                    int32_t guard_x_end   = cut_x + params->guard_cells_x;

                    if (y >= guard_y_start && y <= guard_y_end && x >= guard_x_start && x <= guard_x_end) {
                        continue; // 跳过保护区内的点 (包括CUT本身)
                    }

                    // --- 收集有效的训练单元 ---
                    training_cells_power[num_training++] = compute_power(input_data[y * num_azimuth_beams + x]);
                }
            }

            // 检查是否有足够的训练单元进行排序
            if (num_training < params->rank) {
                continue;
            }

            // --- OS-CFAR核心逻辑 ---
            // 1. 对训练单元功率进行排序
            qsort(training_cells_power, num_training, sizeof(float), compare_float);

            // 2. 选取第k个值作为噪声估计 (注意rank是从1开始的，数组索引从0开始)
            float noise_estimate = training_cells_power[params->rank - 1];

            // 3. 计算检测门限
            float threshold = noise_estimate * threshold_multiplier;

            // 4. 比较和检测
            float power_cut = compute_power(input_data[cut_y * num_azimuth_beams + cut_x]);
            if (power_cut > threshold) {
                detection_map[cut_y * num_azimuth_beams + cut_x] = 1;
                total_detections++;
            }
        }
    }
    
    free(training_cells_power); // 释放内存
    xil_printf("TRUE 2D-CFAR processing complete. Total detections: %lu\r\n", total_detections);
    return 0;
}

// 鍒嗘瀽CFAR妫�娴嬬粨鏋�
void analyze_cfar_results(uint8_t* detection_map, uint32_t num_range_bins, 
                          uint32_t num_azimuth_beams, cfar_result_t* results) {
    if (detection_map == NULL || results == NULL) {
        return;
    }
    
    results->num_detections = 0;
    
    xil_printf("\n=== CFAR Detection Results Analysis ===\r\n");
    
    // 缁熻妫�娴嬬偣
    for (uint32_t range_idx = 0; range_idx < num_range_bins; range_idx++) {
        for (uint32_t beam_idx = 0; beam_idx < num_azimuth_beams; beam_idx++) {
            uint32_t idx = range_idx * num_azimuth_beams + beam_idx;
            if (detection_map[idx]) {
                if (results->num_detections < results->max_detections) {
                    results->detection_indices[results->num_detections] = idx;
                    results->num_detections++;
                }
            }
        }
    }
    
    // 鎵撳嵃妫�娴嬬粺璁�
    xil_printf("Detection Statistics:\r\n");
    xil_printf("  Total cells: %lu\r\n", num_range_bins * num_azimuth_beams);
    xil_printf("  Detected targets: %lu\r\n", results->num_detections);
    xil_printf("  Detection rate: %.2f%%\r\n", 
               100.0f * results->num_detections / (num_range_bins * num_azimuth_beams));
    
    // 鎵撳嵃鍓嶅嚑涓娴嬬偣鐨勪綅缃�
    if (results->num_detections > 0) {
        xil_printf("First few detection locations:\r\n");
        uint32_t display_count = (results->num_detections < 10) ? results->num_detections : 10;
        for (uint32_t i = 0; i < display_count; i++) {
            uint32_t idx = results->detection_indices[i];
            uint32_t range_bin = idx / num_azimuth_beams;
            uint32_t azimuth_beam = idx % num_azimuth_beams;
            xil_printf("  Detection %lu: Range bin %lu, Azimuth beam %lu\r\n", 
                      i, range_bin, azimuth_beam);
        }
    }
}

// 鎵撳嵃CFAR缁熻淇℃伅
void print_cfar_statistics(cfar_result_t* results) {
    if (results == NULL) {
        return;
    }
    
    xil_printf("\n=== Final CFAR Statistics ===\r\n");
    xil_printf("Total detections: %lu\r\n", results->num_detections);
    
    if (results->num_detections > 0) {
        // 鍙互娣诲姞鏇村缁熻淇℃伅锛屽妫�娴嬬偣鐨勫垎甯冪瓑
        xil_printf("Detection indices stored: %lu\r\n", 
                  (results->num_detections < results->max_detections) ? 
                  results->num_detections : results->max_detections);
    } else {
        xil_printf("No targets detected\r\n");
    }
}
