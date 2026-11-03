#pragma once

// ============================================================================
// aidlux_arm_shm.h — 关节目标共享内存对外头文件（三方最小接口）
//
// 仅暴露三方所需的最小接口：打开（无参）、读取（固定 14 关节）、关闭。
// 创建 / 写入 / 卸载由机器人侧内部使用，不在此头文件中暴露。
// ============================================================================

#ifdef __cplusplus
extern "C" {
#endif

typedef void* aidlux_arm_shm_handle;

/* 半区有效性掩码 */
#define AIDLUX_ARM_SHM_VALID_LEFT   (1 << 0)  /* 左半区有效 */
#define AIDLUX_ARM_SHM_VALID_RIGHT  (1 << 1)  /* 右半区有效 */

/* 打开固定块（14 槽、只读），无需传参。失败返回 NULL。 */
aidlux_arm_shm_handle aidlux_arm_shm_open(void);

/* 读取全部 14 个关节到 out[14]，valid_mask 输出半区有效性（bit0=left, bit1=right）。
 * 成功返回 14，失败返回负 errno。 */
int aidlux_arm_shm_read(aidlux_arm_shm_handle handle, double out[14], int* valid_mask);

void aidlux_arm_shm_close(aidlux_arm_shm_handle handle);

#ifdef __cplusplus
}
#endif
