/**
 * @file dvc_sync.cpp
 * @brief BMI088 IMU数据同步与相机硬触发时基
 * @version 0.2
 * @date 2026-11-10
 *
 * @copyright ZLLC 2026
 *
 */

#include "dvc_sync.h"
#include "tim.h"

#include <math.h>
#include <string.h>

/* TIM2/TIM6 所在定时器时钟, 由 240MHz AHB 得到 */
#define TRIG_TIM_CLOCK_MHZ 240ULL

Class_Sync::Class_Sync(void)
{
    Unfiltered_Quat[0] = 1.0f;
    Unfiltered_Quat[1] = 0.0f;
    Unfiltered_Quat[2] = 0.0f;
    Unfiltered_Quat[3] = 0.0f;
    Unfiltered_Timestamp_us = 0ULL;
    Unfiltered_Update_Flag = 0U;
    nCycles_trig_timer = 0U;
    Unfiltered_Imu_Timestamp_us = 0ULL;
    Unfiltered_Frame_Cnt = 0U;
}

void Class_Sync::Start(TIM_HandleTypeDef *trig_htim, uint32_t channel)
{
    if (trig_htim == nullptr)
    {
        return;
    }

    Unfiltered_Quat[0] = 1.0f;
    Unfiltered_Quat[1] = 0.0f;
    Unfiltered_Quat[2] = 0.0f;
    Unfiltered_Quat[3] = 0.0f;
    Unfiltered_Timestamp_us = 0ULL;
    Unfiltered_Update_Flag = 0U;
    nCycles_trig_timer = 0U;

    /* 与触发同时起跑: IMU帧号与采样时间戳一并归零, 上位机看到的计数从0开始 */
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    Unfiltered_Frame_Cnt = 0U;
    Unfiltered_Imu_Timestamp_us = 0ULL;
    __set_PRIMASK(primask);

    /* 240MHz / 240 = 1MHz, 1个计数 = 1us; 周期5ms即200Hz, 脉宽1ms */
    __HAL_TIM_SET_PRESCALER(trig_htim, CAM_TRIG_TIM_PRESCALER);
    __HAL_TIM_SET_AUTORELOAD(trig_htim, CAM_TRIG_TIM_PERIOD);
    __HAL_TIM_SET_COUNTER(trig_htim, 0U);
    __HAL_TIM_SET_COMPARE(trig_htim, channel, CAM_TRIG_PULSE_COUNTS);

    HAL_TIM_PWM_Start(trig_htim, channel);
    /* 更新中断用于累加触发周期数, 与PWM同源 */
    __HAL_TIM_ENABLE_IT(trig_htim, TIM_IT_UPDATE);

    Trig_HTIM = trig_htim;
    Trig_Channel = channel;
    Trigger_Enabled = 1U;
}

void Class_Sync::Set_Trigger_Timer(TIM_HandleTypeDef *trig_htim, uint32_t channel)
{
    if (trig_htim == nullptr)
    {
        return;
    }

    Trig_HTIM = trig_htim;
    Trig_Channel = channel;

    /* 上电默认禁止触发: 通道输出使能但占空比为0, PA2稳定拉低, 不输出脉冲 */
    __HAL_TIM_SET_PRESCALER(trig_htim, CAM_TRIG_TIM_PRESCALER);
    __HAL_TIM_SET_AUTORELOAD(trig_htim, CAM_TRIG_TIM_PERIOD);
    __HAL_TIM_SET_COUNTER(trig_htim, 0U);
    __HAL_TIM_SET_COMPARE(trig_htim, channel, 0U);
    HAL_TIM_PWM_Start(trig_htim, channel);
    __HAL_TIM_DISABLE_IT(trig_htim, TIM_IT_UPDATE);

    Trigger_Enabled = 0U;
}

void Class_Sync::Set_Trigger_Enable(uint8_t Enable)
{
    /* 未绑定定时器, 或状态没有变化时不做处理 */
    if ((Trig_HTIM == nullptr) || ((Enable != 0U) == (Trigger_Enabled != 0U)))
    {
        return;
    }

    if (Enable != 0U)
    {
        Start(Trig_HTIM, Trig_Channel);
    }
    else
    {
        Stop(Trig_HTIM, Trig_Channel);
    }
}

void Class_Sync::Stop(TIM_HandleTypeDef *trig_htim, uint32_t channel)
{
    if (trig_htim == nullptr)
    {
        return;
    }

    /* 不关闭通道输出, 只把占空比设为0, 让PA2保持拉低, 避免引脚悬空被相机误判为触发 */
    __HAL_TIM_SET_COMPARE(trig_htim, channel, 0U);
    __HAL_TIM_DISABLE_IT(trig_htim, TIM_IT_UPDATE);
    __HAL_TIM_SET_COUNTER(trig_htim, 0U);

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    nCycles_trig_timer = 0U;
    Unfiltered_Timestamp_us = 0ULL;
    Unfiltered_Update_Flag = 0U;
    __set_PRIMASK(primask);

    Trigger_Enabled = 0U;
}

void Class_Sync::BackTrig_Callback(TIM_HandleTypeDef *trig_htim)
{
    if (trig_htim == nullptr)
    {
        return;
    }

    const uint32_t arr = trig_htim->Instance->ARR;
    const uint32_t psc = trig_htim->Instance->PSC;
    const uint32_t cnt = trig_htim->Instance->CNT;

    /* 计数总数 = 完整周期数 * (ARR+1) + 当前计数值; 换算us: ticks * (PSC+1) / 240MHz */
    const uint64_t ticks_total =
        (uint64_t)nCycles_trig_timer * (uint64_t)(arr + 1U) + (uint64_t)cnt;

    Unfiltered_Timestamp_us = ticks_total * (uint64_t)(psc + 1U) / TRIG_TIM_CLOCK_MHZ;
}

void Class_Sync::TrigTimer_Callback(void)
{
    nCycles_trig_timer++;
}

/**
 * @brief 使用BMI088原始陀螺仪积分更新未滤波四元数
 * @param dt 采样周期，单位s
 */
void Class_Sync::Unfiltered_Quaternion_Update(float dt)
{
    const float gx = INS.Gyro[0];
    const float gy = INS.Gyro[1];
    const float gz = INS.Gyro[2];
    const float half_dt = 0.5f * dt;

    const float q0 = Unfiltered_Quat[0];
    const float q1 = Unfiltered_Quat[1];
    const float q2 = Unfiltered_Quat[2];
    const float q3 = Unfiltered_Quat[3];

    Unfiltered_Quat[0] += half_dt * (-q1 * gx - q2 * gy - q3 * gz);
    Unfiltered_Quat[1] += half_dt * ( q0 * gx + q2 * gz - q3 * gy);
    Unfiltered_Quat[2] += half_dt * ( q0 * gy - q1 * gz + q3 * gx);
    Unfiltered_Quat[3] += half_dt * ( q0 * gz + q1 * gy - q2 * gx);

    const float norm = sqrtf(Unfiltered_Quat[0] * Unfiltered_Quat[0] +
                             Unfiltered_Quat[1] * Unfiltered_Quat[1] +
                             Unfiltered_Quat[2] * Unfiltered_Quat[2] +
                             Unfiltered_Quat[3] * Unfiltered_Quat[3]);

    if (norm > 1.0e-6f)
    {
        const float inv_norm = 1.0f / norm;
        Unfiltered_Quat[0] *= inv_norm;
        Unfiltered_Quat[1] *= inv_norm;
        Unfiltered_Quat[2] *= inv_norm;
        Unfiltered_Quat[3] *= inv_norm;
    }
    else
    {
        Unfiltered_Quat[0] = 1.0f;
        Unfiltered_Quat[1] = 0.0f;
        Unfiltered_Quat[2] = 0.0f;
        Unfiltered_Quat[3] = 0.0f;
    }
}

void Class_Sync::TIM_Calculate_PeriodElapsedCallback(void)
{
    Class_IMU::TIM_Calculate_PeriodElapsedCallback();

    // 首次启动或长时间暂停后的异常周期不作为姿态积分数据
    if ((INS_DWT_Dt <= 0.0f) || (INS_DWT_Dt > 0.1f))
    {
        return;
    }

    Unfiltered_Quaternion_Update(INS_DWT_Dt);
    Unfiltered_Frame_Cnt++;
    Unfiltered_Imu_Timestamp_us += (uint64_t)(INS_DWT_Dt * 1000000.0f + 0.5f);
    Unfiltered_Update_Flag = 1U;
}

Sync_IMU_Data_t Class_Sync::IMU_read(void)
{
    Sync_IMU_Data_t data = {};

    data.q[0] = 1.0f;
    data.q[1] = 0.0f;
    data.q[2] = 0.0f;
    data.q[3] = 0.0f;
    data.timestamp_us = 0ULL;

    /* 时间戳为64位, 中断里会改写, 这里短暂关中断取一致性副本 */
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (Unfiltered_Update_Flag != 0U)
    {
        memcpy(data.q, Unfiltered_Quat, sizeof(data.q));
        data.timestamp_us = Unfiltered_Timestamp_us;
        data.imu_sample_us = Unfiltered_Imu_Timestamp_us;
        data.frame_cnt = Unfiltered_Frame_Cnt;
    }
    __set_PRIMASK(primask);

    return data;
}

bool Class_Sync::IMU_read(float q[4], uint64_t *timestamp_us)
{
    if ((q == nullptr) || (timestamp_us == nullptr))
    {
        return false;
    }

    bool valid = false;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (Unfiltered_Update_Flag != 0U)
    {
        memcpy(q, Unfiltered_Quat, 4U * sizeof(float));
        *timestamp_us = Unfiltered_Timestamp_us;
        valid = true;
    }
    __set_PRIMASK(primask);

    return valid;
}

//=====================================================================================================
// END OF CODE
//=====================================================================================================
