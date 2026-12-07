
#ifndef C_CONTROLLER_MAIN_FREQ_DEF_H
#define C_CONTROLLER_MAIN_FREQ_DEF_H

#ifndef delay
#define delay(ms) HAL_Delay(ms)
#endif

#ifndef read()
#define read(port,pin) HAL_GPIO_ReadPin(port,pin)
#endif

#ifndef write
#define write(port,pin,value) HAL_GPIO_WritePin(port,pin,value)
#endif

#endif //C_CONTROLLER_MAIN_FREQ_DEF_H
