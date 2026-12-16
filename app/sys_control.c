#include "sys_update.h"
#include "sys_control.h"
#include "sys_params.h"
#include "sys_fault.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

enum { NO_ACTION, ACCEPTED, DENIED, MALFORMED };

static uint16_t action_pending;
static bool invalid_target;
static bool pulse;

sys_status_t sys_fb;
static uint16_t last_action;
static uint8_t last_result;
static uint32_t saving;
typedef struct {
    sys_action_t action;
    axis_request_t request;
    axis_task_t task;
    uint8_t op;
    bool save_encoder;
} task_entry_t;

static const task_entry_t tasks[] = {
    {SYS_ZERO,      AXIS_REQUEST_ZERO,          AXIS_TASK_ZERO,          OP_ZERO,  true},
    {SYS_CALIBRATE, AXIS_REQUEST_ENCODER_CALIB, AXIS_TASK_ENCODER_CALIB, OP_CALIB, true},
    {SYS_IDENTIFY,  AXIS_REQUEST_OFFLINE_IDENT, AXIS_TASK_OFFLINE_IDENT, OP_IDENT, false},
};

static const task_entry_t *find_task(unsigned action)
{
    for (size_t i = 0; i < sizeof tasks / sizeof tasks[0]; ++i)
        if (tasks[i].action == action) return &tasks[i];
    return NULL;
}

static const task_entry_t *pending;
static bool skip_first_snapshot;
static bool dirty;
static bool finish_encoder;

static void *changed;
static uint8_t original[sizeof(axis_current_cfg_t)];
static unsigned changed_size;

// 调用方持有临界区。正在保存时保留原请求的状态，后续请求直接失败。
static bool begin_save(unsigned group, const sys_field_t *field)
{
    if (saving || finish_encoder || pending) return false;

    const bool all = group == PARAM_COUNT;
    const bool idle = !action_pending && !sys_params_busy() && axis_idle(&axis_fb) &&
                      !axis_fb.pwm_enabled && !axis_ops.read_pwm_state() &&
                      axis_cmd.mode == AXIS_MODE_DISABLED && axis_cmd.request == AXIS_REQUEST_NONE;
    const bool accepted = idle && (all ? sys_params_request_all() :
        field ? sys_params_request_field(field) : sys_params_request_save(group));

    if (accepted) saving = all ? (1u << PARAM_COUNT) - 1u : 1u << group;
    sys_fb.op[OP_SAVE] = accepted ? OP_RUNNING : OP_REJECTED;
    return accepted;
}

// 主任务已确认失能，后台核验失败时回滚本次修改。调用方持有临界区。
static bool change_param(unsigned group, void *ram, const void *value, unsigned size, const sys_field_t *field)
{
    if (size > sizeof original || !begin_save(group, field)) return false;
    changed = ram;
    changed_size = size;
    memcpy(original, ram, size);
    memcpy(ram, value, size);
    return true;
}

bool sys_write_param(void *ram, const uint8_t *data, unsigned size)
{
    const sys_field_t *field = sys_field_find(ram, size);
    if (!field || !data || (field->valid && !field->valid(data))) return false;
    const unsigned group = field->group;

    taskENTER_CRITICAL();
    const bool accepted = !(group == PARAM_ENCODER && dirty) && change_param(group, ram, data, size, field);
    if (accepted && group == PARAM_ENCODER)
        axis_encoder_calib_cfg.pole_pairs = axis_encoder_cfg.pole_pairs;
    taskEXIT_CRITICAL();

    return accepted;
}

bool sys_save_request(void)
{
    taskENTER_CRITICAL();
    const bool accepted = begin_save(PARAM_COUNT, NULL);
    taskEXIT_CRITICAL();

    return accepted;
}

bool sys_retry_encoder_save(void)
{
    taskENTER_CRITICAL();
    const bool accepted = dirty && begin_save(PARAM_ENCODER, NULL);
    taskEXIT_CRITICAL();
    return accepted;
}

// 只接受本机刚完成的辨识结果。分组保存，不从通信帧接收模型浮点数。
static bool apply_result(void)
{
    if (axis_fb.task != AXIS_TASK_OFFLINE_IDENT || axis_fb.task_status != AXIS_TASK_SUCCESS ||
        sys_fb.op[OP_IDENT] != OP_SUCCESS) return false;

    const axis_offline_ident_result_t *r = &axis_fb.result.motor;
    // 与辨识组件一致的物理范围，保留电流上限、带宽和调制等已有设置。
    if (!(r->resistance_ohm > 0 && r->resistance_ohm < 10 && r->ld_h > 0 && r->ld_h < .1f &&
          r->lq_h > 0 && r->lq_h < .1f && r->flux_wb > 0 && r->flux_wb < 1)) return false;
    axis_current_cfg_t motor = axis_current_cfg;
    motor.resistance_ohm = r->resistance_ohm;
    motor.ld_h = r->ld_h;
    motor.lq_h = r->lq_h;
    motor.flux_wb = r->flux_wb;
    return change_param(PARAM_CURRENT, &axis_current_cfg, &motor, sizeof motor, NULL);
}

bool sys_apply_ident(void)
{
    taskENTER_CRITICAL();
    const bool accepted = apply_result();
    taskEXIT_CRITICAL();
    return accepted;
}

// 调用方在临界区内保留升级窗口，禁止覆盖未落盘的标零或校准结果。
bool sys_update_permitted(void)
{
    return !pulse && !pending && !saving && !dirty && !finish_encoder &&
           !action_pending && !invalid_target && !sys_params_busy() && sys_params_idle_confirmed();
}

bool sys_request(sys_action_t action)
{
    if (action != SYS_ENABLE && action != SYS_DISABLE && action != SYS_CLEAR && !find_task(action))
        return false;
    taskENTER_CRITICAL();
    const bool ready = action == SYS_CLEAR ? axis_fb.fault_latched && !axis_fb.fault_active :
                                            axis_idle(&axis_fb);
    const bool accepted = action == SYS_DISABLE ||
        (ready && !action_pending && !invalid_target && axis_cmd.mode == AXIS_MODE_DISABLED && !pulse && !pending && !saving &&
         !finish_encoder && !sys_params_busy() && sys_update_state() == UPDATE_IDLE);
    if (accepted) {
        action_pending = action;
        invalid_target = false;
    }
    taskEXIT_CRITICAL();
    return accepted;
}

void sys_invalid_target(void)
{
    taskENTER_CRITICAL();
    invalid_target = true;
    taskEXIT_CRITICAL();
}

static void disable(void)
{
    axis_cmd = (axis_cmd_t){.request = AXIS_REQUEST_DISABLE, .mit = axis_cmd.mit};
    pulse = true;
}

static bool start_action(uint16_t action)
{
    if (saving || finish_encoder || pending || sys_params_busy()) return false;

    const bool idle = axis_idle(&axis_fb) && !axis_fb.pwm_enabled &&
                      axis_cmd.mode == AXIS_MODE_DISABLED && axis_cmd.request == AXIS_REQUEST_NONE;
    if (action == SYS_ENABLE) {
        if (!idle) return false;
        axis_cmd = (axis_cmd_t){.mode = AXIS_MODE_MIT, .mit = axis_cmd.mit};
        return true;
    }

    axis_request_t request;
    if (action == SYS_CLEAR) {
        if (!axis_fb.fault_latched || axis_fb.fault_active) return false;
        request = AXIS_REQUEST_CLEAR_FAULT;
    } else {
        if (!idle) return false;
        const task_entry_t *task = find_task(action);
        if (!task) return false;
        request = task->request;
    }

    axis_cmd = (axis_cmd_t){.request = request, .mit = axis_cmd.mit};
    pulse = true;
    return true;
}

static void apply_command(uint16_t action)
{
    if (action != SYS_DISABLE && invalid_target) {
        last_result = MALFORMED;
        disable();
        return;
    }

    if (action == SYS_DISABLE) {
        last_action = action;
        last_result = ACCEPTED;
        disable();
        return;
    }

    // 一次性请求只占一拍。
    if (pulse) {
        axis_cmd.request = AXIS_REQUEST_NONE;
        pulse = false;
        if (action) {
            last_action = action;
            last_result = DENIED;
        }
        return;
    }

    if (axis_fb.fault_latched && axis_cmd.mode != AXIS_MODE_DISABLED)
        axis_cmd = (axis_cmd_t){.mit = axis_cmd.mit};

    if (!action) return;
    last_action = action;
    last_result = start_action(action) ? ACCEPTED : DENIED;
}

static uint16_t sys_cmd_update(void)
{
    taskENTER_CRITICAL();
    const uint16_t action = action_pending;
    action_pending = 0;
    apply_command(action);
    invalid_target = false;
    taskEXIT_CRITICAL();
    return action;
}

static void update_request(uint16_t action)
{
    if (!action) return;
    const task_entry_t *task = find_task(action);
    if (!task) return;
    const unsigned op = task->op;

    if (last_result != ACCEPTED) {
        if (sys_fb.op[op] != OP_RUNNING) sys_fb.op[op] = OP_REJECTED;
        return;
    }

    sys_fb.op[op] = OP_RUNNING;
    pending = task;
    skip_first_snapshot = true; // 首份快照可能早于本拍发布的命令
}

static void update_task_status(bool fresh)
{
    if (!pending || !fresh) return;
    if (skip_first_snapshot) {
        skip_first_snapshot = false;
        return;
    }

    const unsigned op = pending->op;
    const axis_task_status_t status = axis_fb.task == pending->task ? axis_fb.task_status : AXIS_TASK_IDLE;
    if (status == AXIS_TASK_RUNNING) return;

    if (status == AXIS_TASK_SUCCESS) {
        sys_fb.op[op] = OP_SUCCESS;
        if (pending->save_encoder) {
            dirty = true;
            finish_encoder = true;
            sys_fb.op[OP_SAVE] = OP_RUNNING;
        }
    } else {
        sys_fb.op[op] = status == AXIS_TASK_INTERRUPTED ? OP_INTERRUPTED : OP_FAILED;
    }
    pending = NULL;
}

// 标零和校准的收尾只保存编码器组。失能确认后只尝试一次。
// 通信发起的普通写请求仍然即时判定，忙时不排队。
static void finish_encoder_task(bool fresh)
{
    if (!finish_encoder) return;
    if (!fresh || !axis_idle(&axis_fb) || axis_fb.pwm_enabled || axis_ops.read_pwm_state()) {
        finish_encoder = false;
        sys_fb.op[OP_SAVE] = OP_FAILED;
        return;
    }
    if (!sys_params_idle_confirmed()) return;

    finish_encoder = false;
    if (!begin_save(PARAM_ENCODER, NULL)) sys_fb.op[OP_SAVE] = OP_FAILED;
}

static void update_save_status(void)
{
    if (!saving || (sys_params_status.request & saving)) return;

    const bool ok = !(sys_params_status.failed & saving) && (sys_params_status.saved & saving) == saving;
    sys_fb.op[OP_SAVE] = ok ? OP_SUCCESS : OP_FAILED;

    if (!ok && changed) memcpy(changed, original, changed_size);
    if (changed && (saving & (1u << PARAM_ENCODER))) {
        axis_encoder_calib_cfg.pole_pairs = axis_encoder_cfg.pole_pairs;
        if (ok) axis_geometry_refresh();
    }
    if (ok && changed && (saving & ((1u << PARAM_CURRENT) | (1u << PARAM_RESISTANCE))))
        axis_motor_refresh();
    if (ok && (saving & (1u << PARAM_ENCODER))) dirty = false;
    changed = NULL;
    saving = 0;
}

static uint8_t system_phase(void)
{
    if (axis_fb.fault_latched) return SYS_FAULT;
    if (axis_fb.state == AXIS_INIT) return SYS_SELF_CHECK;
    if (finish_encoder || saving || sys_params_busy()) return SYS_SERVICE;
    return SYS_READY;
}

void sys_loop(void)
{
    static bool fresh;
    const axis_cmd_t disabled = {0};

    sys_update_tick();
    const uint16_t action = sys_cmd_update();
    const bool hold = sys_params_poll(fresh);

    // 同时发布系统状态和 Axis 慢环反馈。优先级 0 的 ADC 中断不受影响。
    taskENTER_CRITICAL();
    fresh = axis_slow_loop(hold ? &disabled : &axis_cmd);

    update_request(action);
    update_task_status(fresh);
    finish_encoder_task(fresh);
    update_save_status();

    sys_fb.action = last_action;
    sys_fb.result = last_result;
    sys_fb.phase = system_phase();
    sys_fb.encoder_dirty = dirty;
    sys_fb.storage_error = sys_params_status.failed != 0;
    sys_fb.updating = sys_update_state() != UPDATE_IDLE;
    taskEXIT_CRITICAL();

    sys_fault_update(&axis_fb, sys_params_status.failed);
}
