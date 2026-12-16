#include "sys_update.h"
#include "sys_control.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdatomic.h>
#include <string.h>

enum { EMPTY, PENDING, COMPLETE };
static _Atomic unsigned job;
static _Atomic unsigned state;
static struct {
    uint32_t value;
    uint8_t data[UPDATE_BLOCK_SIZE];
    unsigned command;
    bool success;
} block;

static uint32_t length, received;
static unsigned idle_ticks;

unsigned sys_update_state(void)
{
    return state;
}

bool sys_update_queued(void)
{
    return job == PENDING;
}

static bool allowed(unsigned command, uint32_t value, const uint8_t *data)
{
    if (job != EMPTY || !update_port.supported()) return false;
    if (command == UPDATE_BEGIN)
        return state == UPDATE_IDLE && c3_length_valid(value) && sys_update_permitted() &&
               !c3_request_valid(update_port.request);

    if (state != UPDATE_RECEIVING) return false;
    switch (command) {
        case UPDATE_BLOCK:
            return data && value == received && received < length;
        case UPDATE_COMMIT:
            return received == length;
        case UPDATE_ABORT:
            return value == 1;
        default:
            return false;
    }
}

bool sys_update_submit(unsigned command, uint32_t value, const uint8_t *data)
{
    taskENTER_CRITICAL();
    const bool ok = allowed(command, value, data);
    if (ok) {
        block.command = command;
        block.value = value;
        if (command == UPDATE_BLOCK) memcpy(block.data, data, sizeof block.data);
        if (command == UPDATE_BEGIN) {
            length = value;
            received = 0;
            state = UPDATE_RECEIVING;
        }
        job = PENDING;
    }
    taskEXIT_CRITICAL();
    return ok;
}

bool sys_update_result(bool *success, uint32_t *count)
{
    if (job != COMPLETE) return false;
    *success = block.success;
    *count = received;
    idle_ticks = 0;
    job = EMPTY;
    return true;
}

void sys_update_tick(void)
{
    if (state != UPDATE_RECEIVING) return;
    // 超时只放弃未提交的暂存数据，绝不自动重启。升级完成后锁定失能直至重启。
    taskENTER_CRITICAL();
    if (state == UPDATE_RECEIVING && job == EMPTY && ++idle_ticks >= pdMS_TO_TICKS(5000)) {
        state = UPDATE_IDLE;
        idle_ticks = 0;
    }
    taskEXIT_CRITICAL();
}

static bool write_block(void)
{
    const uint32_t left = length - received;
    const uint32_t size = left < UPDATE_BLOCK_SIZE ? left : UPDATE_BLOCK_SIZE;
    const uint32_t padded = (size + 7u) & ~7u;

    // 56 字节的帧可能横跨两个 8 KiB 页。整页仅在首次触及时擦除。
    const uint32_t next = (received + C3_PAGE_SIZE - 1u) & ~(C3_PAGE_SIZE - 1u);
    if (next < received + padded && !update_port.erase(C3_STAGE_BASE + next)) return false;
    if (padded > size) memset(block.data + size, 0xff, padded - size);

    if (!update_port.write(C3_STAGE_BASE + received, block.data, padded) ||
        memcmp(update_port.stage + received, block.data, padded) != 0) return false;
    received += size;
    return true;
}

static bool commit(void)
{
    const c3_request_t request = c3_request_make(length, block.value);
    if (!c3_image_valid(update_port.stage, &request)) return false;
    if (!update_port.erase(C3_REQUEST_BASE)) return false;
    const bool ok = update_port.write(C3_REQUEST_BASE, (const uint8_t *)&request, sizeof request);
    // 驱动报错时也要核对提交标记，不能对已提交的升级放开使能。
    if (c3_request_valid(update_port.request)) state = UPDATE_RESTART;
    return ok && !memcmp(update_port.request, &request, sizeof request);
}

void sys_update_work(bool permitted)
{
    if (job != PENDING) return;
    bool ok = false;
    if (permitted) {
        switch (block.command) {
            case UPDATE_BEGIN:
            case UPDATE_ABORT:
                ok = true;
                break;
            case UPDATE_BLOCK:
                ok = write_block();
                break;
            case UPDATE_COMMIT:
                ok = commit();
                break;
        }
    }
    if (state != UPDATE_RESTART && (!ok || block.command == UPDATE_ABORT)) state = UPDATE_IDLE;
    block.success = ok;
    job = COMPLETE;
}
