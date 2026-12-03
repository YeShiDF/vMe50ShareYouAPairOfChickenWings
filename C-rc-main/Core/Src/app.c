#include "app.h"
#include "lora.h"
#include "freertos_os2.h"
extern osMessageQueueId_t cmdQueueHandle;

void StartTaskCmd() {
    lora_init();
    uint8_t a = 0x00;
    for (;;) {
        a = 0x00;//0x00最好不要作指令码，或者作空闲码
        osMessageQueueGet(&a,cmdQueueHandle,NULL,100);

        if (a == 0x00) {
            //空闲
            continue;
        }


    }
}

/*指令表
 *0x10-0x1f 底盘运动
 *0x10 底盘初始化
 *0x11 按下前进按钮
 *0x12 按下后退按钮
 *0x13 按下左按钮
 *0x14 按下右按钮
 *0x15 按下右旋按钮
 *0x16 按下左旋按钮
 *0x17 按下刹车按钮
 *
 *
 *0x20-0x2f 机械臂
 *
 *0x30-0x3f 系统切换
 *
 */