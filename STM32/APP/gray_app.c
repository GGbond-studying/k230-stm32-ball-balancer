#include "gray_app.h"

unsigned char Digtal; // 开关量

float g_line_position_error; // 循迹误差值

void Gray_Init(void)
{

}

void Gray_Task(void)
{
    //获取传感器开关量结果
    Digtal=~IIC_Get_Digtal();
    my_printf(&huart1, "Digtal %d-%d-%d-%d-%d-%d-%d-%d\r\n",(Digtal>>0)&0x01,(Digtal>>1)&0x01,(Digtal>>2)&0x01,(Digtal>>3)&0x01,(Digtal>>4)&0x01,(Digtal>>5)&0x01,(Digtal>>6)&0x01,(Digtal>>7)&0x01);
    IIC_Anolog_Normalize(0x00); //为了下一次循环是非归一化，所以清零
}
