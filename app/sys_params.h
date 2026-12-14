#ifndef SYS_PARAMS_H
#define SYS_PARAMS_H

#include <stddef.h>

/* Load registered values at startup. Missing keys retain their defaults. */
void sys_params_load(void);

/* Request an asynchronous save by table index. The value must stay stable during the write. */
void sys_params_request_save(size_t index);

void sys_params_task(void *argument);

#endif
