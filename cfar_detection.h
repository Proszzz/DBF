#ifndef CFAR_DETECTION_H
#define CFAR_DETECTION_H

#include <stdint.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "xil_printf.h"

// CFAR鍙傛暟缁撴瀯浣�
typedef struct {
    uint32_t training_cells;    // 璁粌鍗曞厓鏁帮紙鍗曚晶锛�
    uint32_t guard_cells;        // 淇濇姢鍗曞厓鏁帮紙鍗曚晶锛�
    float offset_db;            // 闂ㄩ檺鍋忕Щ閲� (dB)
    uint32_t rank;              // OS-CFAR鐨勯樁鏁� (k)
    // --- 新增的2D-CFAR专用参数 ---
      uint32_t training_cells_y; // 距离维 (垂直方向) 的训练单元数 (半边)
      uint32_t guard_cells_y;    // 距离维 (垂直方向) 的保护单元数 (半边)
      uint32_t training_cells_x; // 方位角维 (水平方向) 的训练单元数 (半边)
      uint32_t guard_cells_x;    // 方位角维 (水平方向) 的保护单元数 (半边)
      // --- -------------------- ---
} cfar_params_t;

// CFAR妫�娴嬬粨鏋滅粨鏋勪綋
typedef struct {
    uint32_t num_detections;     // 妫�娴嬪埌鐨勭洰鏍囨暟閲�
    uint32_t* detection_indices; // 妫�娴嬬偣鐨勭储寮�
    float* detection_powers;     // 妫�娴嬬偣鐨勫姛鐜囧��
    uint32_t max_detections;     // 鏈�澶ф娴嬫暟閲�
} cfar_result_t;

// 鍑芥暟澹版槑
int init_cfar_params(cfar_params_t* params);
int perform_os_cfar_1d(uint32_t* input_data, uint32_t num_samples, 
                        cfar_params_t* params, uint8_t* detection_map);
int perform_os_cfar_2d(uint32_t* input_data, uint32_t num_range_bins, 
                        uint32_t num_azimuth_beams, cfar_params_t* params, 
                        uint8_t* detection_map);
void analyze_cfar_results(uint8_t* detection_map, uint32_t num_range_bins, 
                          uint32_t num_azimuth_beams, cfar_result_t* results);
void print_cfar_statistics(cfar_result_t* results);

#endif // CFAR_DETECTION_H
