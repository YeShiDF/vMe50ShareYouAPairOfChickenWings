

#ifndef F103C8TX_BUFFER_H
#define F103C8TX_BUFFER_H

#define MIN_CMD_SIZE 6
#define MAX_FRAME_SIZE 32
#define MAX_BUFFER_SIZE 128
#include <stdint.h>

uint8_t bufGet(uint8_t* data);
uint8_t bufWriteCmd(uint8_t* data, int len);


#endif //F103C8TX_BUFFER_H
