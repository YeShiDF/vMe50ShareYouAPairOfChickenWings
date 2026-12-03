#include "buffer.h"

#include <sys/_stdint.h>

class buffer {
    public:
    char buf[64] = {0};
    void bufferInit();

    protected:
    int writeIndex = 0;
    int readIndex = 0;

    void addWriteIndex(uint8_t len);
    uint8_t bufferRead();

};

//数据帧格式： 包头（0x91） + 包长 + 数据 + 校验和

void buffer::addWriteIndex(uint8_t len) {
    readIndex += len;
    readIndex %= MAX_BUFFER_SIZE;
}
