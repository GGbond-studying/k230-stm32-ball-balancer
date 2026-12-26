#include "key_app.h"

void Key_Init()
{
    Ebtn_Init();
}

void Key_Task()
{
    ebtn_process(HAL_GetTick());
}

/* 处理按键事件的回调函数 */
// 函数原型: void (*ebtn_evt_fn)(struct ebtn_btn *btn, ebtn_evt_t evt);
void my_handle_key_event(struct ebtn_btn *btn, ebtn_evt_t evt) 
{
    uint16_t key_id = btn->key_id;                 // 获取触发事件的按键 ID
    switch (evt) 
		{
        case EBTN_EVT_ONPRESS: // 按下事件 (消抖成功后触发一次)
            break;
        case EBTN_EVT_ONRELEASE: // 释放事件 (消抖成功后触发一次)
            break;
        case EBTN_EVT_ONCLICK: // 单击/连击事件 (在释放后，或达到最大连击数，或超时后触发)
            break;
        case EBTN_EVT_KEEPALIVE: // 保持活动/长按事件 (按下持续时间超过阈值后，按周期触发)
            break;
        default: // 未知事件 (理论上不应发生)
            // printf(" - Unknown Event\n");
            break;
    }
}
