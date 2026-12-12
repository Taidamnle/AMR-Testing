#ifndef SPEED_TEST_H
#define SPEED_TEST_H

void SpeedTest_Init(void);
void SpeedTest_Poll(void);
/* May be called from an interrupt. The foreground poll services the stop. */
void SpeedTest_RequestStop(void);

#endif
