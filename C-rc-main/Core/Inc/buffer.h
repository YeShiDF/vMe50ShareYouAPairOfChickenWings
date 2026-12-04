

#ifndef F103C8TX_BUFFER_H
#define F103C8TX_BUFFER_H

#define MIN_CMD_SIZE 4
#define MAX_BUFFER_SIZE 128
#include <stdint.h>

uint8_t cmdGet(uint8_t* data);
uint8_t cmdWrite(uint8_t* data, int len);


#endif //F103C8TX_BUFFER_H
