#ifndef SYS_PARAMS_H
#define SYS_PARAMS_H

#include <stddef.h>

/* Load registered values at startup. Missing keys retain their defaults. */
void sys_params_load(void);

/* Request a save by zero-based table index from task context. */
void sys_params_request_save(size_t index);

void sys_params_task(void *argument);

#endif
