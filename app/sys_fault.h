#ifndef SYS_FAULT_H
#define SYS_FAULT_H

#include "axis.h"

typedef enum {
    SYS_OK,
    SYS_WARNING,             // 存储异常等非运动类问题
    SYS_STOPPED,             // Axis 已停机，按故障类型恢复
    SYS_RESET_REQUIRED,      // 硬件刹车或启动配置错误，软件不得重新开桥
} sys_severity_t;

typedef struct {
    sys_severity_t severity;
    uint32_t params_failed;
    uint32_t trips;
    axis_fb_t last_trip;     // 最近一次停机后的首份反馈，清故障后仍保留
} sys_fault_status_t;

extern sys_fault_status_t sys_fault_status;

// 仅主任务调用，保护动作由平台及 Axis 完成，不等待本函数。
void sys_fault_update(const axis_fb_t *fb, uint32_t params_failed);

#endif
