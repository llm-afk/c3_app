#ifndef SYS_LED_H
#define SYS_LED_H

typedef enum {
    SYS_LED_OFF,
    SYS_LED_ON,
    SYS_LED_ERR,  /* 50 ms on, 50 ms off */
} sys_led_state_t;

typedef struct {
    void (*on)(void);
    void (*off)(void);
} sys_led_ops_t;

/* Defined by the platform. The LED must start off. */
extern const sys_led_ops_t sys_led_ops;

/* 任务上下文调用。新状态打断当前灯效，同一状态重复请求不重播。 */
void sys_led_request_state(sys_led_state_t state);

void sys_led_task(void *argument);

#endif
