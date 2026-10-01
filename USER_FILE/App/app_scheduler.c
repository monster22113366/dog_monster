#include "app_scheduler.h"
#include "app_motor.h"



/********** 全局变量 **********/
static uint8_t task_num;
static task_t tasks[] =
    {
        {motor_control_test, APP_MOTOR_PERIOD_MS, 0},
};
/********** 全局变量 **********/


/********** 1-外设数量初始化函数 **********/
void task_init(void)
{
  task_num = sizeof(tasks) / sizeof(task_t);
  app_motor_init();
}
/********** 1-外设数量初始化函数 **********/


/********** 3-外设调用函数 **********/
void task_run(void)
{
  for(uint8_t i = 0; i < task_num; i++)
  {
    uint32_t now_time = HAL_GetTick();
    if(now_time - tasks[i].task_last_runtime >= tasks[i].task_period)
    {
      tasks[i].task_last_runtime = now_time;
      tasks[i].task();
    }
  }
}
/********** 3-外设调用函数 **********/
