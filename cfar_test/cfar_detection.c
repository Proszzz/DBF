#include "cfar_detection.h"

// 韫囶偊锟界喐甯撴惔蹇旂槷鏉堝啫鍤遍弫锟�
static int compare_float(const void* a, const void* b) {
    float fa = *(const float*)a;
    float fb = *(const float*)b;
    return (fa > fb) - (fa < fb);
}

// 娴犲骸顦查弫鐗堟殶閹诡喛顓哥粻妤�濮涢悳锟�
static float compute_power(uint32_t complex_val) {
    // 解包
    int16_t real_s16 = (int16_t)(complex_val >> 16);
    int16_t imag_s16 = (int16_t)(complex_val & 0xFFFF);

    // 为了乘法，显式地将它们转换为64位整数
    int64_t real_s64 = (int64_t)real_s16;
    int64_t imag_s64 = (int64_t)imag_s16;

    // 在64位整数域内进行乘法和加法，确保绝不溢出
    int64_t power_s64 = (real_s64 * real_s64) + (imag_s64 * imag_s64);

    // 最后才转换为浮点数返回
    return (float)power_s64;
}
// 閸掓繂顫愰崠鏈嘑AR閸欏倹鏆熼敍鍫滅瑢MATLAB閸欏倹鏆熸穱婵囧瘮娑擄拷閼疯揪绱�
int init_cfar_params_az(cfar_params_t* params) {
    if (params == NULL) return -1;

    // 方位角参数 (窗口较大)
    params->training_cells_y = 12;
    params->guard_cells_y = 4;
    params->training_cells_x = 12;
    params->guard_cells_x = 4;
    params->offset_db = 22.0f;
    params->rank_percentage = 0.75f; // 使用MATLAB中的百分比

    uint32_t full_window_size = (2 * params->training_cells_y + 2 * params->guard_cells_y + 1) *
                                (2 * params->training_cells_x + 2 * params->guard_cells_x + 1);
    uint32_t guard_window_size = (2 * params->guard_cells_y + 1) * (2 * params->guard_cells_x + 1);
    uint32_t total_training_cells = full_window_size - guard_window_size;
    params->rank = (uint32_t)(total_training_cells * params->rank_percentage);
    
    xil_printf("AZIMUTH 2D-CFAR Params Initialized:\r\n");
    xil_printf("  Training (Y,X): (%lu, %lu), Rank: %lu\r\n", params->training_cells_y, params->training_cells_x, params->rank);

    if (params->rank == 0) return -1;
    return 0;
}

// 新增：初始化俯仰角CFAR参数
int init_cfar_params_el(cfar_params_t* params) {
    if (params == NULL) return -1;

    // 俯仰角参数 (X方向窗口较小)
    params->training_cells_y = 8;
    params->guard_cells_y = 2;
    params->training_cells_x = 1; // !! 关键修改 !!
    params->guard_cells_x = 1;    // !! 关键修改 !!
    params->offset_db = 22.0f;
    params->rank_percentage = 0.35f;

    uint32_t full_window_size = (2 * params->training_cells_y + 2 * params->guard_cells_y + 1) *
                                (2 * params->training_cells_x + 2 * params->guard_cells_x + 1);
    uint32_t guard_window_size = (2 * params->guard_cells_y + 1) * (2 * params->guard_cells_x + 1);
    uint32_t total_training_cells = full_window_size - guard_window_size;
    params->rank = (uint32_t)(total_training_cells * params->rank_percentage);
    
    xil_printf("ELEVATION 2D-CFAR Params Initialized:\r\n");
    xil_printf("  Training (Y,X): (%lu, %lu), Rank: %lu\r\n", params->training_cells_y, params->training_cells_x, params->rank);
    
    if (params->rank == 0) return -1;
    return 0;
}

// 1D OS-CFAR濡拷濞村绱欑�电懓宕熸稉顏呭皾閺夛拷/閸楁洑閲滅捄婵堫瀲閸掑洨澧栭敍锟�
int perform_os_cfar_1d(uint32_t* input_data, uint32_t num_samples, 
                        cfar_params_t* params, uint8_t* detection_map) {
    if (input_data == NULL || params == NULL || detection_map == NULL) {
        return -1;
    }
    
    // 濞撳懘娴傚Λ锟藉ù瀣波閺嬶拷
    memset(detection_map, 0, num_samples * sizeof(uint8_t));
    
    // 閸掑棝鍘ょ拋顓犵矊閸楁洖鍘撶紓鎾冲暱閸栵拷
    uint32_t max_training_cells = 2 * params->training_cells;
    float* training_cells_power = (float*)malloc(max_training_cells * sizeof(float));
    if (training_cells_power == NULL) {
        xil_printf("ERROR: Memory allocation failed for training cells\r\n");
        return -1;
    }
    
    // 鐠侊紕鐣荤痪鎸庯拷褔妫梽鎰鐎涳拷
    float threshold_multiplier = powf(10.0f, params->offset_db / 10.0f);
    
    // 鐎佃鐦℃稉顏囩獩缁傝宕熼崗鍐箻鐞涘S-CFAR濡拷濞达拷
    for (uint32_t cut_idx = 0; cut_idx < num_samples; cut_idx++) {
        // 鐎规矮绠熺拋顓犵矊缁愭褰涚槐銏犵穿
        int32_t left_start = cut_idx - params->guard_cells - params->training_cells;
        int32_t left_end = cut_idx - params->guard_cells - 1;
        int32_t right_start = cut_idx + params->guard_cells + 1;
        int32_t right_end = cut_idx + params->guard_cells + params->training_cells;
        
        // 閺�鍫曟肠閺堝鏅ラ惃鍕唲缂佸啫宕熼崗锟�
        uint32_t num_training = 0;
        
        // 瀹革缚鏅剁拋顓犵矊閸楁洖鍘�
        if (left_start >= 0) {
            for (int32_t i = left_start; i <= left_end && i >= 0; i++) {
                training_cells_power[num_training++] = compute_power(input_data[i]);
            }
        }
        
        // 閸欏厖鏅剁拋顓犵矊閸楁洖鍘�
        if (right_end < num_samples) {
            for (int32_t i = right_start; i <= right_end && i < num_samples; i++) {
                training_cells_power[num_training++] = compute_power(input_data[i]);
            }
        }
        
        // 濡拷閺屻儲妲搁崥锔芥箒鐡掑啿顧勯惃鍕唲缂佸啫宕熼崗锟�
        if (num_training < params->rank) {
            continue;  // 鐠哄疇绻冩潏鍦櫕閻愶拷
        }
        
        // OS-CFAR閺嶇绺鹃柅鏄忕帆
        // 1. 鐎电顔勭紒鍐ㄥ礋閸忓啫濮涢悳鍥箻鐞涘本甯撴惔锟�
        qsort(training_cells_power, num_training, sizeof(float), compare_float);
        
        // 2. 闁褰囩粭鐞告稉顏勶拷闂寸稊娑撳搫娅旀竟棰佸強鐠侊拷
        float noise_estimate = training_cells_power[params->rank - 1];
        
        // 3. 鐠侊紕鐣诲Λ锟藉ù瀣，闂勶拷
        float threshold = noise_estimate * threshold_multiplier;
        
        // 4. 濮ｆ棁绶濋崪灞绢梾濞达拷
        float power_cut = compute_power(input_data[cut_idx]);
        if (power_cut > threshold) {
            detection_map[cut_idx] = 1;
        }
    }
    
    free(training_cells_power);
    return 0;
}

// 2D OS-CFAR濡拷濞村绱欑�电懓鐣弫瀵告畱鐠烘繄顬�-閺傞�涚秴閸ユ拝绱�
int perform_os_cfar_2d(uint32_t* input_data, uint32_t num_range_bins, 
                        uint32_t num_azimuth_beams, cfar_params_t* params, 
                        uint8_t* detection_map) {
    if (input_data == NULL || params == NULL || detection_map == NULL) {
        return -1;
    }
    
    xil_printf("\n=== Starting TRUE 2D OS-CFAR Processing ===\r\n");
    xil_printf("Processing %lu range bins x %lu  beams\r\n",
               num_range_bins, num_azimuth_beams);
    
    // 娓呴浂妫�娴嬬粨鏋�
    memset(detection_map, 0, num_range_bins * num_azimuth_beams * sizeof(uint8_t));
    
    // 鍔ㄦ�佽绠楁渶澶ц缁冨崟鍏冩暟骞跺垎閰嶅唴瀛� (鍙垎閰嶄竴娆�)
    uint32_t full_window_size = (2 * params->training_cells_y + 2 * params->guard_cells_y + 1) *
                                (2 * params->training_cells_x + 2 * params->guard_cells_x + 1);
    uint32_t guard_window_size = (2 * params->guard_cells_y + 1) * (2 * params->guard_cells_x + 1);
    uint32_t max_training_cells = full_window_size - guard_window_size;

    float* training_cells_power = (float*)malloc(max_training_cells * sizeof(float));
    if (training_cells_power == NULL) {
        xil_printf("ERROR: Memory allocation failed for training cells\r\n");
        return -1;
    }

    // 璁＄畻绾挎�ч棬闄愪箻瀛�
    float threshold_multiplier = powf(10.0f, params->offset_db / 10.0f);
    uint32_t total_detections = 0;

    // 閬嶅巻姣忎竴涓崟鍏冩牸浣滀负寰呮祴鍗曞厓(CUT)
    for (uint32_t cut_y = 0; cut_y < num_range_bins; cut_y++) {
        for (uint32_t cut_x = 0; cut_x < num_azimuth_beams; cut_x++) {

            uint32_t num_training = 0;

            // 瀹氫箟鏁翠釜璁粌绐楀彛鐨勮竟鐣�
            int32_t win_y_start = cut_y - params->training_cells_y - params->guard_cells_y;
            int32_t win_y_end   = cut_y + params->training_cells_y + params->guard_cells_y;
            int32_t win_x_start = cut_x - params->training_cells_x - params->guard_cells_x;
            int32_t win_x_end   = cut_x + params->training_cells_x + params->guard_cells_x;

            // 鍦ㄨ缁冪獥鍙ｅ唴鏀堕泦鍗曞厓
            for (int32_t y = win_y_start; y <= win_y_end; y++) {
                for (int32_t x = win_x_start; x <= win_x_end; x++) {

                    // --- 杈圭晫妫�鏌� ---
                    if (y < 0 || y >= num_range_bins || x < 0 || x >= num_azimuth_beams) {
                        continue; // 璺宠繃鍥惧儚澶栫殑鐐�
                    }

                    // --- 淇濇姢鍖烘鏌� ---
                    // 妫�鏌ュ綋鍓嶇偣(y,x)鏄惁鍦ㄤ繚鎶ゅ尯鍐�
                    int32_t guard_y_start = cut_y - params->guard_cells_y;
                    int32_t guard_y_end   = cut_y + params->guard_cells_y;
                    int32_t guard_x_start = cut_x - params->guard_cells_x;
                    int32_t guard_x_end   = cut_x + params->guard_cells_x;

                    if (y >= guard_y_start && y <= guard_y_end && x >= guard_x_start && x <= guard_x_end) {
                        continue; // 璺宠繃淇濇姢鍖哄唴鐨勭偣 (鍖呮嫭CUT鏈韩)
                    }

                    // --- 鏀堕泦鏈夋晥鐨勮缁冨崟鍏� ---
                    training_cells_power[num_training++] = compute_power(input_data[y * num_azimuth_beams + x]);
                }
            }

            // 妫�鏌ユ槸鍚︽湁瓒冲鐨勮缁冨崟鍏冭繘琛屾帓搴�
            if (num_training < params->rank) {
                continue;
            }

            // --- OS-CFAR鏍稿績閫昏緫 ---
            // 1. 瀵硅缁冨崟鍏冨姛鐜囪繘琛屾帓搴�
            qsort(training_cells_power, num_training, sizeof(float), compare_float);

            // 2. 閫夊彇绗琸涓�间綔涓哄櫔澹颁及璁� (娉ㄦ剰rank鏄粠1寮�濮嬬殑锛屾暟缁勭储寮曚粠0寮�濮�)
            float noise_estimate = training_cells_power[params->rank - 1];

            // 3. 璁＄畻妫�娴嬮棬闄�
            float threshold = noise_estimate * threshold_multiplier;

            // 4. 姣旇緝鍜屾娴�
            float power_cut = compute_power(input_data[cut_y * num_azimuth_beams + cut_x]);
            if (power_cut > threshold) {
                detection_map[cut_y * num_azimuth_beams + cut_x] = 1;
                total_detections++;
            }
        }
    }
    
    free(training_cells_power); // 閲婃斁鍐呭瓨
    xil_printf("TRUE 2D-CFAR processing complete. Total detections: %lu\r\n", total_detections);
    return 0;
}

// 閸掑棙鐎紺FAR濡拷濞村绮ㄩ弸锟�
void analyze_cfar_results(uint8_t* detection_map, uint32_t num_range_bins, 
                          uint32_t num_azimuth_beams, cfar_result_t* results) {
    if (detection_map == NULL || results == NULL) {
        return;
    }
    
    results->num_detections = 0;
    
    xil_printf("\n=== CFAR Detection Results Analysis ===\r\n");
    
    // 缂佺喕顓稿Λ锟藉ù瀣仯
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
    
    // 閹垫挸宓冨Λ锟藉ù瀣埠鐠侊拷
    xil_printf("Detection Statistics:\r\n");
    xil_printf("  Total cells: %lu\r\n", num_range_bins * num_azimuth_beams);
    xil_printf("  Detected targets: %lu\r\n", results->num_detections);
    xil_printf("  Detection rate: %.2f%%\r\n", 
               100.0f * results->num_detections / (num_range_bins * num_azimuth_beams));
    
    // 閹垫挸宓冮崜宥呭殤娑擃亝顥呭ù瀣仯閻ㄥ嫪缍呯純锟�
    if (results->num_detections > 0) {
        xil_printf("First few detection locations:\r\n");
        uint32_t display_count = (results->num_detections < 20) ? results->num_detections : 20;
        for (uint32_t i = 0; i < display_count; i++) {
            uint32_t idx = results->detection_indices[i];
            uint32_t range_bin = idx / num_azimuth_beams;
            uint32_t azimuth_beam = idx % num_azimuth_beams;
            xil_printf("  Detection %lu: Range bin %lu, Azimuth beam %lu\r\n", 
                      i, range_bin, azimuth_beam);
        }
    }
}

// 閹垫挸宓僀FAR缂佺喕顓告穱鈩冧紖
void print_cfar_statistics(cfar_result_t* results) {
    if (results == NULL) {
        return;
    }
    
    xil_printf("\n=== Final CFAR Statistics ===\r\n");
    xil_printf("Total detections: %lu\r\n", results->num_detections);
    
    if (results->num_detections > 0) {
        // 閸欘垯浜掑ǎ璇插閺囨潙顦跨紒鐔活吀娣団剝浼呴敍灞筋洤濡拷濞村鍋ｉ惃鍕瀻鐢啰鐡�
        xil_printf("Detection indices stored: %lu\r\n", 
                  (results->num_detections < results->max_detections) ? 
                  results->num_detections : results->max_detections);
    } else {
        xil_printf("No targets detected\r\n");
    }
}
