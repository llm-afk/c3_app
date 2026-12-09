#ifndef SYS_LOG_H
#define SYS_LOG_H

/* Format and append a text entry of up to 255 bytes. */
void sys_log_printf(const char *format, ...) __attribute__((format(printf, 1, 2)));

#endif
