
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

static uint8_t bufRead(int i) {
    int idx = i%MAX_BUFFER_SIZE;
    return buffer[idx];
}

static uint8_t bufGetLen() {
    return (writeIdx - readIdx + MAX_BUFFER_SIZE)%MAX_BUFFER_SIZE;
}

static uint8_t bufGetRemain() {
    return MAX_BUFFER_SIZE - bufGetLen();
}

uint8_t bufWriteCmd(uint8_t* data, int len) {
    if (bufGetRemain() < len) {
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
        writeIdx = len - firstlen;
    }
    return len;
}

uint8_t bufGet(uint8_t* data) {
    while (1) {
        if (bufGetLen() < MIN_CMD_SIZE) {
            return 0;
        }

        if (bufRead(readIdx) != 0x91) {
            addReadIdx(1);
            continue;
        }
        uint8_t len = bufRead(readIdx+1);
        if (len<MIN_CMD_SIZE || len > MAX_FRAME_SIZE) {
            addReadIdx(1);
            continue;//数据长度不合法，剔除
        }


        if (bufGetLen()<len) {//完整指令还没传完
            return 0;
        }

        uint8_t sum = 0;
        for (int i = 0; i < len - 1; i++) {
            sum += bufRead(i + readIdx);
        }
        if (sum != bufRead(readIdx + len - 1)) {
            addReadIdx(1);
            continue;
        }

        for (int i = 0; i < len; i++) {
            data[i] = bufRead(readIdx + i);
        }
        addReadIdx(len);
        return len;
    }
}