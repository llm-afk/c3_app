#include "sys_params.h"
#include "FreeRTOS.h"
#include "task.h"
#include "flashdb.h"
#include "fal_cfg.h"
#include <string.h>

typedef struct {
    const char *key;
    void *const *ram;
    size_t size;
} sys_param_t;

static const sys_param_t param_table[] = {
    { NULL, NULL, 0 },
};

/* The last entry marks the end of the table. */
static const size_t param_count = sizeof param_table / sizeof param_table[0] - 1u;
static struct fdb_kvdb params_db;
static bool save_pending[sizeof param_table / sizeof param_table[0]];
static TaskHandle_t params_task;

void sys_params_load(void)
{
    if (fdb_kvdb_init(&params_db, "params", "params", NULL, NULL) != FDB_NO_ERR) {
        return;
    }

    const sys_param_t *entry = param_table;
    while (entry->key != NULL) {
        const sys_param_t *param = entry++;
        struct fdb_kv kv;
        if (fdb_kv_get_obj(&params_db, param->key, &kv) == NULL) {
            continue;
        }
        if (kv.value_len != param->size) {
            continue;
        }

        struct fdb_blob blob;
        fdb_blob_make(&blob, *param->ram, param->size);
        fdb_kv_to_blob(&kv, &blob);
        fdb_blob_read((fdb_db_t)&params_db, &blob);
    }
}

void sys_params_request_save(size_t index)
{
    if (index >= param_count) {
        return;
    }

    taskENTER_CRITICAL();
    save_pending[index] = true;
    TaskHandle_t task = params_task;
    taskEXIT_CRITICAL();

    if (task != NULL) {
        xTaskNotify(task, 0u, eNoAction);
    }
}

void sys_params_task(void *argument)
{
    (void)argument;
    static _Alignas(uint32_t) uint8_t snapshot[FLASH_PAGE_SIZE];

    taskENTER_CRITICAL();
    params_task = xTaskGetCurrentTaskHandle();
    taskEXIT_CRITICAL();

    while (1) {
        size_t index = 0;
        while (index < param_count) {
            const size_t pending_index = index++;
            taskENTER_CRITICAL();
            const bool pending = save_pending[pending_index];
            taskEXIT_CRITICAL();

            if (!pending) {
                continue;
            }

            const sys_param_t *param = &param_table[pending_index];
            const bool fits = param->size <= sizeof snapshot;
            taskENTER_CRITICAL();
            save_pending[pending_index] = false;
            if (fits) {
                memcpy(snapshot, *param->ram, param->size);
            }
            taskEXIT_CRITICAL();

            if (fits) {
                struct fdb_blob blob;
                fdb_blob_make(&blob, snapshot, param->size);
                fdb_kv_set_blob(&params_db, param->key, &blob);
            }
        }
        xTaskNotifyWait(0u, 0u, NULL, portMAX_DELAY);
    }
}
