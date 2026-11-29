#include "tick.h"

/* 回调表容量。当前只用了 2 个（frame_tick 1 个），
 * 留到 8 是为传感器采样、超时计时等后续模块预留；满了会静默丢弃，
 * 调试时如果发现某个回调不执行，先怀疑是不是超了这里。 */
#define TICK_CB_MAX 8

static tick_cb_t s_tick_callbacks[TICK_CB_MAX];     //计数器注册表
static uint8_t s_tick_callback_count = 0;           //计数器'指针'

/* 注册一个 1ms 回调。
 * 只需在初始化阶段（main 的 while(1) 之前）调用一次，运行中增删不安全。
 * 传 NULL 会被挡掉，避免运行时判空遗漏导致 HardFault。 */
void tick_register(tick_cb_t cb)
{
    if (cb != NULL && s_tick_callback_count < TICK_CB_MAX)
    {
        s_tick_callbacks[s_tick_callback_count++] = cb;
    }
}

/* 由 SysTick_Handler 每 1ms 调用一次，按注册顺序依次执行。 */
void tick_handle(void)
{
    uint8_t i;
    for (i = 0; i < s_tick_callback_count; i++)
    {
        if (s_tick_callbacks[i] != NULL)
        {
            s_tick_callbacks[i]();  //执行函数指针指向的函数    未加括号数组存函数地址,加括号后
        }
    }
}
