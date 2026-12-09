#include "sys_log.h"
#include "flashdb.h"
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

static struct fdb_tsdb log_db;
static bool log_ready;

/* TSDB uses the persisted sequence as its ordering key. */
static fdb_time_t next_sequence(void)
{
    return log_db.last_time == INT64_MAX ? INT64_MAX : log_db.last_time + 1;
}

void sys_log_printf(const char *format, ...)
{
    if (format == NULL) {
        return;
    }

    char message[256];
    va_list args;
    va_start(args, format);
    const int length = vsnprintf(message, sizeof message, format, args);
    va_end(args);

    if (length <= 0 || (size_t)length >= sizeof message) {
        return;
    }

    if (!log_ready) {
        if (fdb_tsdb_init(&log_db, "log", "log", next_sequence, sizeof message - 1u, NULL) != FDB_NO_ERR) {
            return;
        }
        log_ready = true;
    }

    struct fdb_blob blob;
    fdb_blob_make(&blob, message, (size_t)length);
    fdb_tsl_append(&log_db, &blob);
}
