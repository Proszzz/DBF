#ifndef CFAR_DETECTION_H
#define CFAR_DETECTION_H

#include <stdint.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "xil_printf.h"

// CFAR閸欏倹鏆熺紒鎾寸�担锟�
typedef struct {
    uint32_t training_cells;    // 鐠侇厾绮岄崡鏇炲帗閺佸府绱欓崡鏇氭櫠閿涳拷
    uint32_t guard_cells;        // 娣囨繃濮㈤崡鏇炲帗閺佸府绱欓崡鏇氭櫠閿涳拷
    float offset_db;            // 闂傘劑妾洪崑蹇曅╅柌锟� (dB)
    float rank_percentage;
    uint32_t rank;              // OS-CFAR閻ㄥ嫰妯侀弫锟� (k)
    // --- 鏂板鐨�2D-CFAR涓撶敤鍙傛暟 ---
      uint32_t training_cells_y; // 璺濈缁� (鍨傜洿鏂瑰悜) 鐨勮缁冨崟鍏冩暟 (鍗婅竟)
      uint32_t guard_cells_y;    // 璺濈缁� (鍨傜洿鏂瑰悜) 鐨勪繚鎶ゅ崟鍏冩暟 (鍗婅竟)
      uint32_t training_cells_x; // 鏂逛綅瑙掔淮 (姘村钩鏂瑰悜) 鐨勮缁冨崟鍏冩暟 (鍗婅竟)
      uint32_t guard_cells_x;    // 鏂逛綅瑙掔淮 (姘村钩鏂瑰悜) 鐨勪繚鎶ゅ崟鍏冩暟 (鍗婅竟)
      // --- -------------------- ---
} cfar_params_t;

// CFAR濡拷濞村绮ㄩ弸婊呯波閺嬪嫪缍�
typedef struct {
    uint32_t num_detections;     // 濡拷濞村鍩岄惃鍕窗閺嶅洦鏆熼柌锟�
    uint32_t* detection_indices; // 濡拷濞村鍋ｉ惃鍕偍瀵拷
    float* detection_powers;     // 濡拷濞村鍋ｉ惃鍕閻滃洤锟斤拷
    uint32_t max_detections;     // 閺堬拷婢堆勵梾濞村鏆熼柌锟�
} cfar_result_t;

// 閸戣姤鏆熸竟鐗堟
int init_cfar_params_az(cfar_params_t* params);
int init_cfar_params_el(cfar_params_t* params);
int perform_os_cfar_1d(uint32_t* input_data, uint32_t num_samples, 
                        cfar_params_t* params, uint8_t* detection_map);
int perform_os_cfar_2d(uint32_t* input_data, uint32_t num_range_bins, 
                        uint32_t num_azimuth_beams, cfar_params_t* params, 
                        uint8_t* detection_map);
void analyze_cfar_results(uint8_t* detection_map, uint32_t num_range_bins, 
                          uint32_t num_azimuth_beams, cfar_result_t* results);
void print_cfar_statistics(cfar_result_t* results);

#endif // CFAR_DETECTION_H
