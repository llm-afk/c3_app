#include "sys_update.h"
#include "sys_params.h"
#include "axis.h"

#include "FreeRTOS.h"
#include "task.h"
#include "flashdb.h"
#include <stdatomic.h>
#include <string.h>

static const sys_field_t *selected;

typedef enum {
    COLD, BOOT_LOAD, IDLE, WRITING, RELEASING
} storage_state_t;

static _Atomic storage_state_t state;
static _Atomic(TaskHandle_t) worker;

static struct fdb_kvdb params_db;
static bool db_ready;
static _Atomic unsigned idle_ticks;
volatile sys_params_status_t sys_params_status;
#define ALL_PARAMS ((1u << PARAM_COUNT) - 1u)
_Static_assert(PARAM_COUNT < 32, "parameter mask overflow");

static bool read_value(const sys_field_t *p, void *dest)
{
    struct fdb_kv kv;
    if (!fdb_kv_get_obj(&params_db, p->key, &kv) || kv.value_len != p->size) return false;
    struct fdb_blob blob;
    fdb_blob_make(&blob, dest, p->size);
    fdb_kv_to_blob(&kv, &blob);
    return fdb_blob_read((fdb_db_t)&params_db, &blob) == p->size;
}

static void load_fields(const sys_field_t *fields, size_t count)
{
    uint8_t data[sizeof(axis_encoder_cfg_t)];
    for (size_t i = 0; i < count; ++i) {
        const sys_field_t *f = &fields[i];
        if (f->size > sizeof data || !read_value(f, data)) continue;
        if (f->valid && !f->valid(data)) continue;
        memcpy(f->ram, data, f->size);
        sys_params_status.loaded |= 1u << f->group;
    }
}

void sys_params_load(void)
{
    if (state != COLD) return;
    // 首次建库和恢复可能擦写，仅允许在启动 PWM 外设前执行一次。
    state = BOOT_LOAD;
    db_ready = fdb_kvdb_init(&params_db, "params", "params", NULL, NULL) == FDB_NO_ERR;
    state = IDLE;
    if (!db_ready) {
        sys_params_status.failed = ALL_PARAMS;
        return;
    }
    load_fields(legacy_fields, legacy_field_count);
    load_fields(sys_fields, sys_field_count);
    axis_encoder_calib_cfg.pole_pairs = axis_encoder_cfg.pole_pairs;
}

static bool idle_now(void)
{
    return axis_cmd.mode == AXIS_MODE_DISABLED && axis_cmd.request == AXIS_REQUEST_NONE &&
           axis_idle(&axis_fb) && !axis_fb.pwm_enabled && !axis_ops.read_pwm_state();
}

bool sys_params_busy(void)
{
    return state != IDLE || sys_params_status.request != 0 || sys_update_state() != UPDATE_IDLE;
}

bool sys_params_idle_confirmed(void)
{
    return idle_ticks >= 2 && idle_now();
}

static bool request_mask(uint32_t mask, const sys_field_t *field)
{
    taskENTER_CRITICAL();
    const bool accept = db_ready && !sys_params_busy() &&
                        sys_params_idle_confirmed();
    if (accept) {
        selected = field;
        sys_params_status.request = mask;
    }
    taskEXIT_CRITICAL();
    return accept;
}

bool sys_params_request_save(size_t index)
{
    return index < PARAM_COUNT && request_mask(1u << index, NULL);
}

bool sys_params_request_field(const sys_field_t *field)
{
    return field && field->group < PARAM_COUNT && request_mask(1u << field->group, field);
}

bool sys_params_request_all(void)
{
    return request_mask(ALL_PARAMS, NULL);
}

static bool save_value(const sys_field_t *p)
{
    // 仅存储任务调用，避免把两份整表放进任务栈。
    static uint8_t data[sizeof(axis_encoder_cfg_t)], check[sizeof(axis_encoder_cfg_t)];
    if (!db_ready || p->size > sizeof data) return false;
    memcpy(data, p->ram, p->size);
    if (read_value(p, check) && memcmp(check, data, p->size) == 0) return true;

    struct fdb_blob blob;
    fdb_blob_make(&blob, data, p->size);
    return fdb_kv_set_blob(&params_db, p->key, &blob) == FDB_NO_ERR &&
           read_value(p, check) && memcmp(check, data, p->size) == 0;
}

// 单参数和批量保存共用同一份字段表，每个键独立写入、回读。
static bool save_group(unsigned group)
{
    if (selected) return selected->group == group && save_value(selected);

    for (size_t i = 0; i < sys_field_count; ++i) {
        const sys_field_t *f = &sys_fields[i];
        if (f->group == group && !save_value(f)) return false;
    }
    return true;
}

static void reject_request(void)
{
    selected = NULL;
    sys_params_status.saved = 0;
    sys_params_status.failed |= sys_params_status.request;
    sys_params_status.request = 0;
}

static void save_pending(void)
{
    const uint32_t mask = sys_params_status.request;
    if (!mask) return;
    const bool valid = axis_config_valid();
    uint32_t saved = 0;
    uint32_t failed = mask & ~ALL_PARAMS;
    for (unsigned k = 0; k < PARAM_COUNT; ++k) {
        const uint32_t bit = 1u << k;
        if (!(mask & bit)) continue;
        if ((k == PARAM_NODE_ID || valid) && save_group(k))
            saved |= bit;
        else
            failed |= bit;
    }
    selected = NULL;
    sys_params_status.saved = saved;
    sys_params_status.failed = (sys_params_status.failed & ~mask) | failed;
    sys_params_status.request &= ~mask;
}

bool sys_params_poll(bool fresh)
{
    const storage_state_t s = state;
    if (s == WRITING) return true;
    if (s == RELEASING) {
        // 写入过程中到达的动作不能在写完后自行启动。
        if (sys_params_status.request) reject_request();
        if (axis_cmd.mode != AXIS_MODE_DISABLED || axis_cmd.request != AXIS_REQUEST_NONE)
            return true;
        state = IDLE;
    }

    // 持续核对普通失能指令和新快照，避免把上次命令之前的旧反馈当成关桥确认。
    // 不为请求等待条件。无资格时本拍直接失败，之后必须重新提交。
    const bool idle = fresh && idle_now();
    const unsigned prior = idle_ticks;
    idle_ticks = idle ? (prior < 2 ? prior + 1 : 2) : 0;
    const bool upload = sys_update_queued();
    if (!sys_params_status.request && !upload) return sys_update_state() != UPDATE_IDLE;

    if (!db_ready || state != IDLE || !idle || prior < 2 ||
        (sys_params_status.request & ~ALL_PARAMS)) {
        if (upload) sys_update_work(false);
        else reject_request();
        return false;
    }

    state = WRITING;
    const TaskHandle_t task = worker;
    if (task) xTaskNotify(task, 0u, eNoAction);
    return true;
}

bool sys_params_write_allowed(void)
{
    const storage_state_t s = state;
    if (s == BOOT_LOAD) return true;
    if (s != WRITING) return false;
    taskENTER_CRITICAL();
    const bool allowed = axis_idle(&axis_fb) &&
                         !axis_fb.pwm_enabled && !axis_ops.read_pwm_state();
    taskEXIT_CRITICAL();
    return allowed;
}

void sys_params_task(void *argument)
{
    (void)argument;
    worker = xTaskGetCurrentTaskHandle();

    for (;;) {
        if (state == WRITING) {
            const bool allowed = sys_params_write_allowed() && idle_now();
            if (sys_update_queued()) sys_update_work(allowed);
            else if (allowed) save_pending();
            else reject_request();
            state = RELEASING;
        }
        // 通知先到时 FreeRTOS 会保留，启动前受理的请求由循环顶部处理。
        xTaskNotifyWait(0u, 0u, NULL, portMAX_DELAY);
    }
}
