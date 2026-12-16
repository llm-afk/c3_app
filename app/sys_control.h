#pragma once
#include "axis.h"

// 系统动作。失能优先，其他操作每次只提交一项。
typedef enum {
    SYS_ENABLE = 1, SYS_DISABLE = 2, SYS_ZERO = 4, SYS_CALIBRATE = 8,
    SYS_IDENTIFY = 32, SYS_CLEAR = 64
} sys_action_t;

enum { SYS_INIT, SYS_SELF_CHECK, SYS_READY, SYS_SERVICE, SYS_FAULT };
enum { OP_IDLE, OP_RUNNING, OP_SUCCESS, OP_FAILED, OP_REJECTED, OP_INTERRUPTED };
enum { OP_ZERO, OP_CALIB, OP_IDENT, OP_SAVE, OP_COUNT };

typedef struct {
    bool encoder_dirty, storage_error, updating;
    uint16_t action;
    uint8_t phase;
    uint8_t result;
    uint8_t op[OP_COUNT];
} sys_status_t;

extern sys_status_t sys_fb;

bool sys_request(sys_action_t action);
void sys_invalid_target(void);
bool sys_save_request(void);
bool sys_retry_encoder_save(void);
bool sys_apply_ident(void);

void sys_loop(void);
bool sys_update_permitted(void);
bool sys_write_param(void *ram, const uint8_t *data, unsigned size);
