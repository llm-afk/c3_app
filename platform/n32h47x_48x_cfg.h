#ifndef N32H47X_48X_CFG_H
#define N32H47X_48X_CFG_H

#include <stdint.h>

extern volatile uint16_t analog_adc1[3], analog_adc2[2], analog_adc3[1];

void Peripherals_Init(void);
/* Starts the sampling time base after initialization, with the bridge disabled. */
void analog_start_sampling(void);

#endif
