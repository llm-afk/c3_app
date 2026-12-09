#ifndef LED_H
#define LED_H

typedef struct {
    void (*on)(void);
    void (*off)(void);
} sys_led_ops_t;

/* Defined by the platform. The LED must start off. */
extern const sys_led_ops_t Platform_SysLedOps;

void led_task(void *argument);

#endif
