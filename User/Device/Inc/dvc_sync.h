/**
 * @file dvc_sync.h
 * @brief BMI088 IMU数据同步与相机硬触发时基
 * @version 0.2
 * @date 2026-11-10
 *
 * @copyright ZLLC 2026
 *
 * @note 移植自硬触发方案:
 *       1. TIM2 周期PWM(200Hz)输出相机触发脉冲;
 *       2. TIM2 每个周期在更新中断里累加 nCycles;
 *       3. 相机 line2 回传信号触发 BackTrig_Callback(), 由 TIM2 的
 *          ARR/PSC/CNT 反算出该帧的微秒时间戳;
 *       4. IMU 仍由基类在 1kHz 任务里做 EKF 解算, 本类额外做陀螺仪积分,
 *          得到与相机触发同一时基下的未滤波四元数.
 *
 *       与原方案差异: 原方案用 TIM6 产生 1kHz 驱动 IMU 解算, 本工程 TIM6 已
 *       作为 HAL 时基(drv_tim.cpp), 且 IMU 解算已由 TaskIMU 以 1kHz 调度,
 *       因此不再配置/启动 TIM6.
 */

#ifndef DVC_SYNC_H
#define DVC_SYNC_H

#include <stdint.h>
#include "dvc_imu.h"
#include "stm32h723xx.h"

/**
 * @brief IMU输出数据
 * @note q按w,x,y,z排列；只做陀螺仪积分，不做EKF或加速度计修正
 */
typedef struct
{
    float q[4];
    uint64_t timestamp_us;
    uint64_t imu_sample_us; // IMU采样时刻, 上电起算us, 供上位机做时间对齐插值
    uint32_t frame_cnt;     // IMU帧号, 从1开始递增
} Sync_IMU_Data_t;

class Class_Sync : public Class_IMU
{
public:
    float Unfiltered_Quat[4];

    Class_Sync(void);

    /**
     * @brief 启动相机硬触发: 配置TIM2为200Hz周期PWM并打开更新中断
     * @param trig_htim 触发定时器句柄(TIM2)
     * @param channel   触发输出通道(TIM_CHANNEL_3, PA2)
     */
    void Start(TIM_HandleTypeDef *trig_htim, uint32_t channel);

    /**
     * @brief 绑定触发定时器句柄, 并把输出配成"不触发"状态(占空比0, 引脚拉低), 上电默认不触发
     * @param trig_htim 触发定时器句柄(TIM2)
     * @param channel   触发输出通道(TIM_CHANNEL_3, PA2)
     */
    void Set_Trigger_Timer(TIM_HandleTypeDef *trig_htim, uint32_t channel);

    /**
     * @brief 使能/禁止相机硬触发输出, 上电默认禁止
     * @param Enable 0:停止输出触发脉冲(相机不硬触发) 1:输出
     * @note 由上位机 Sentry_Cmd bit1(0x2) 控制
     */
    void Set_Trigger_Enable(uint8_t Enable);

    /**
     * @brief 停止相机硬触发: 关闭PWM输出与更新中断, 清零时基与时间戳
     * @param trig_htim 触发定时器句柄(TIM2)
     * @param channel   触发输出通道(TIM_CHANNEL_3, PA2)
     */
    void Stop(TIM_HandleTypeDef *trig_htim, uint32_t channel);

    /**
     * @brief 相机 line2 回传中断入口, 记录该帧的硬件时间戳
     * @note 需在相机 line2 对应的 EXTI 中断/回调中调用
     */
    void BackTrig_Callback(TIM_HandleTypeDef *trig_htim);

    /**
     * @brief TIM2 更新中断(200Hz)入口, 累加触发周期数
     */
    void TrigTimer_Callback(void);

    /**
     * @brief 读取最近一次BMI088未滤波四元数和时间戳
     * @retval 未收到有效IMU数据时，timestamp_us为0，q为单位四元数
     */
    Sync_IMU_Data_t IMU_read(void);

    /**
     * @brief 读取最近一次BMI088未滤波四元数和时间戳
     * @param[out] q w,x,y,z
     * @param[out] timestamp_us 硬件时间戳, 单位us
     * @retval true 数据有效；false 尚未收到有效IMU数据或参数为空
     */
    bool IMU_read(float q[4], uint64_t *timestamp_us);

    /**
     * @brief 周期计算入口，保持与原Class_IMU相同调用方式
     * @note 先执行原BMI088读取和EKF，再额外更新未滤波四元数
     */
    void TIM_Calculate_PeriodElapsedCallback(void);

protected:
    volatile uint64_t Unfiltered_Timestamp_us;
    volatile uint8_t Unfiltered_Update_Flag;
    volatile uint32_t nCycles_trig_timer;
    volatile uint64_t Unfiltered_Imu_Timestamp_us;
    volatile uint32_t Unfiltered_Frame_Cnt;

    // 触发定时器绑定与当前启停状态
    TIM_HandleTypeDef *Trig_HTIM = nullptr;
    uint32_t Trig_Channel = 0U;
    uint8_t Trigger_Enabled = 0U;

    void Unfiltered_Quaternion_Update(float dt);
};

#endif

//=====================================================================================================
// End of file
//=====================================================================================================
