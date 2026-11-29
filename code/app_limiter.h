/*!
    \file    app_limiter.h
    \brief   双路互补踏板限速业务逻辑

    \note    两路踏板信号互补且总和约为 5.00V：
               静止允许老化到约 2.60V/2.40V；
               前进时踏板1升高、踏板2降低；
               后退时踏板2升高、踏板1降低。

             限速控制方向由两路踏板差值判断：
               差值达到进入阈值并稳定后确认方向；
               差值回到退出阈值内后确认静止；
               前进与后退之间必须先经过静止状态。
             协议0x13上报兼容原ADC_CH_FRONT/ADC_CH_BACK采集方式：
               独立方向线有效时优先上报，否则上报踏板推导方向。

             限速参数按车型工况解释：
               二级0x0B/0x0C：上位机按前进方向下发P1/P2限速电压；
                 前进时DAC1/DAC2原样输出，后退时交换两路，保证P2为高电压。
               三级0x0D/0x0E：上位机下发车辆静止时的P1/P2电压；
                 前进和后退都原样输出，允许2.50/2.50、2.60/2.40等中位偏置。
             非0限速参数的电压和仍须在4.80~5.20V；三级两路差值还必须处于
             方向退出死区。踏板输入总和校验放宽为4.50~5.50V。当前所选等级的
             两路参数都为0时进入直接动作模式，收到限速指令即按0x05控制继电器，
             不依赖ADC、踏板总和或方向。

             协议0x05决定继电器参与方式：
               0 -> LS1/LS2（RELAY0/RELAY1）同步动作；
               1 -> LS1/RELAY0始终释放，仅LS2/RELAY1动作。
             方向或0x05变化时先释放继电器再重新判断。二级/三级切换时，
             若当前踏板同时满足新档位保持条件，则继电器持续吸合，只更新DAC；
             若不满足新档位条件，仍先释放后再等待重新吸合。
*/

#ifndef APP_LIMITER_H
#define APP_LIMITER_H

#include <stdint.h>

/* ---------------- 可调参数 ---------------- */

/* 踏板与限速电压比较的回差，单位 0.01V */
#define LIM_PEDAL_HYST_CV           10U     /* 0.10V */

/* 继电器两次状态变化之间的最小间隔，ms，防触点抖动 */
#define LIM_RELAY_MIN_DWELL_MS      200U

/* DAC 设定后到允许继电器吸合的建立时间，ms。
   保证 NO 点上的电压已经稳定，切过去不会有跳变 */
#define LIM_DAC_SETTLE_MS           30U

/* 双路踏板标称总电压及允许测量偏差，单位 0.01V */
#define LIM_PEDAL_SUM_CV            500U    /* 5.00V */
#define LIM_PEDAL_CENTER_CV         250U    /* 固定中点 2.50V */
#define LIM_PEDAL_SUM_TOL_CV         50U    /* 输入允许±0.50V，即4.50~5.50V */
#define LIM_LIMIT_SUM_TOL_CV         20U    /* 非0限速参数仍要求±0.20V */

/* 固定中点方向判断回差：
   进入方向用0.30V差值，返回静止用0.20V差值，
   因而2.60V/2.40V仍属于静止。 */
#define LIM_DIR_ENTER_DIFF_CV        30U
#define LIM_DIR_EXIT_DIFF_CV         20U
#define LIM_DIR_STABLE_MS            30U

/* 原车型独立前进/后退采集线的有效阈值，用于兼容协议0x13上报 */
#define LIM_LEGACY_DIR_ACTIVE_CV     500U    /* 5.00V */

/* DAC 输出与 ADC 反馈的允许偏差，百分比。超出报故障码 0x01 */
#define LIM_FB_TOLERANCE_PCT        10U

/* 偏差判定前的稳定等待时间，ms */
#define LIM_FB_CHECK_DELAY_MS       300U

/* 做偏差判定的最小限速电压，单位 0.01V。
   设定值太小时按百分比判定没有意义（分辨率不够） */
#define LIM_FB_CHECK_MIN_CV         100U    /* 1.00V */

/* 按键消抖时间，ms */
#define LIM_BUTTON_DEBOUNCE_MS      50U

/* 座椅/安全带数字输入的消抖时间，ms。
   车上抖动比按键厉害，取长一些 */
#define LIM_DIN_DEBOUNCE_MS         100U

/* 座椅、安全带走的是 12V 数字输入（GPIO_IN0/GPIO_IN1），不是模拟采集。
   但协议 0x06/0x07/0x09 要求返回"电压"，这里按有效时折算成标称 12.00V、
   无效时 0V 上报，让上位机拿到一个合理的数值。 */
#define LIM_DIN_NOMINAL_CV          1200U   /* 12.00V */

/* ---------------- 车辆状态（协议 0x13） ---------------- */
#define LIM_VEHICLE_BACKWARD        0U
#define LIM_VEHICLE_FORWARD         1U
#define LIM_VEHICLE_IDLE            2U

/* ---------------- 生命周期 ---------------- */

/*!
    \brief      初始化。必须在 bsp_adc_init / bsp_dac_init / param_load 之后调用
*/
void app_limiter_init(void);

/*!
    \brief      主任务，建议每 10ms 调用一次
*/
void app_limiter_poll(void);

/* ---------------- 上位机写入的量 ---------------- */

/*!
    \brief      设置限速状态
    \param[in]  state: 0 无效 / 1 二级限速 / 2 三级限速
    \retval     1 接受，0 参数非法
*/
uint8_t app_limiter_set_limit_state(uint16_t state);

/*!
    \brief      设置报警信号（协议 0x04）
    \note       限速动作时本模块也会自动拉高 ALARM 输出，
                这里是上位机的独立控制，两者是"或"的关系
*/
uint8_t app_limiter_set_alarm(uint16_t on);

/*!
    \brief      设置工作模式（协议0x02兼容值）
    \note       本车型不做零点学习，该值不参与踏板方向和限速判断
*/
uint8_t app_limiter_set_work_mode(uint16_t mode);

/* ---------------- 上位机读取的量 ---------------- */

uint16_t app_limiter_get_limit_state(void);
uint16_t app_limiter_get_alarm(void);
uint16_t app_limiter_get_work_mode(void);

/*!
    \brief      车辆状态（协议 0x13）：0 后退 / 1 前进 / 2 静止
    \note       原独立方向采集线有效时优先，否则使用双踏板差值推导状态
*/
uint16_t app_limiter_get_vehicle_state(void);

/*!
    \brief      解除限速输入状态（协议 0x12）：消抖后的输入，1 为有效
    \note       该状态仅供上位机查询，不会自行控制限速。
*/
uint16_t app_limiter_get_release_state(void);

/*!
    \brief      故障码（协议 0x22）
    \note       0x01 DAC偏差 / 0x02 ADC超范围 / 0x03踏板互补关系异常 /
                0x04限速高低电压配置非法
*/
uint16_t app_limiter_get_fault_code(void);

/*!
    \brief      座椅在位状态（协议 0x0A/0x15），消抖后的结果
    \retval     1 在位
*/
uint16_t app_limiter_get_seat_present(void);

/*!
    \brief      安全带状态（协议 0x14），消抖后的结果
    \retval     1 已扣合
*/
uint16_t app_limiter_get_belt_state(void);

/*!
    \brief      座椅采集"电压"（协议 0x07/0x09），单位 0.01V
    \note       实际是数字输入，按标称 12V 折算
*/
uint16_t app_limiter_get_seat_cv(void);

/*!
    \brief      安全带采集"电压"（协议 0x06），单位 0.01V
*/
uint16_t app_limiter_get_belt_cv(void);

/*!
    \brief      踏板信号开关当前值（协议 0x05）
    \retval     0 两路继电器同步动作 / 1 只有RELAY1动作
*/
uint16_t app_limiter_get_pedal_switch(void);

/*!
    \brief      两路继电器当前是否吸合，调试用
*/
uint8_t app_limiter_relay_engaged(uint8_t ch);

/*!
    \brief      当前生效的限速电压设定值，单位 0.01V，调试用
*/
uint16_t app_limiter_target_cv(uint8_t ch);

#endif /* APP_LIMITER_H */
