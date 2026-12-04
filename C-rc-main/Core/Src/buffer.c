
#include "buffer.h"
#include "string.h"

#include <sys/_stdint.h>

uint8_t buffer[MAX_BUFFER_SIZE] = {};
uint8_t readIdx = 0;
uint8_t writeIdx = 0;

static void addReadIdx(int len) {
    readIdx += len;
    readIdx %= MAX_BUFFER_SIZE;
}

static uint8_t cmdRead(int i) {
    int idx = i%MAX_BUFFER_SIZE;
    return buffer[idx];
}

static uint8_t cmdGetLen() {
    return (writeIdx - readIdx + MAX_BUFFER_SIZE)%MAX_BUFFER_SIZE;
}

static uint8_t cmdGetRemain() {
    return MAX_BUFFER_SIZE - cmdGetLen();
}

uint8_t cmdWrite(uint8_t* data, int len) {
    if (cmdGetRemain() < len) {
        return 0;
    }

    if (writeIdx + len < MAX_BUFFER_SIZE) {
        memcpy(buffer + writeIdx, data, len);
        writeIdx += len;
    }
    else {
        uint8_t firstlen = MAX_BUFFER_SIZE - writeIdx;
        memcpy(buffer + writeIdx, data, firstlen);
        memcpy(buffer, data + firstlen,len - firstlen);
    }
    return len;
}

uint8_t cmdGet(uint8_t* data) {
    while (1) {
        if (cmdGetLen() < MIN_CMD_SIZE) {
            return 0;
        }

        if (cmdRead(readIdx) != 0x91) {
            addReadIdx(1);
            continue;
        }

        uint8_t len = cmdRead(readIdx+1);
        if (cmdGetLen()<len) {
            return 0;
        }

        uint8_t sum = 0;
        for (int i = 0; i < len; i++) {
            sum += cmdRead(i);
        }
        if (sum != cmdRead(readIdx + len - 1)) {
            addReadIdx(1);
            continue;
        }

        for (int i = 0; i < len; i++) {
            data[i] = cmdRead(readIdx + i);
        }
        addReadIdx(len);
        return len;
    }
}