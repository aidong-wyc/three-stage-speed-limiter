/*!
    \file    app_limiter.c
    \brief   限速业务逻辑实现
*/

#include "app_limiter.h"
#include "bsp_board.h"
#include "bsp_adc.h"
#include "bsp_dac.h"
#include "param_store.h"
#include "systick.h"
#include "modbus_slave.h"

#define LIM_CH_COUNT            2U

/* 上位机下发的量 */
static uint16_t s_limit_state;       /* 0/1/2 */
static uint16_t s_alarm_cmd;         /* 0/1 */
static uint16_t s_work_mode;         /* 协议兼容：不参与固定中点踏板判断 */

/* 运行状态 */
static uint16_t s_target_cv[LIM_CH_COUNT];   /* 当前实际送给两路 DAC 的限速电压 */
static uint8_t  s_engaged[LIM_CH_COUNT];     /* 两路继电器是否吸合 */
static uint32_t s_dac_set_tick;              /* DAC 上次改变设定值的时刻 */
static uint16_t s_dac_last_cv[LIM_CH_COUNT]; /* 上次写入 DAC 的值 */

/* 双路互补踏板状态 */
static uint16_t s_vehicle_state;             /* 协议 0x13：后退/前进/静止 */
static uint16_t s_dir_candidate;             /* 正在等待稳定确认的方向 */
static uint32_t s_dir_tick;                  /* 方向候选开始保持的时刻 */
static uint8_t  s_pedal_valid;               /* 两路电压和是否符合 5V 互补关系 */
static uint8_t  s_limit_config_valid;         /* 当前限速等级的高/低电压是否合法 */

/* 两路继电器共用一个限速决策；0x05决定RELAY0是否参与 */
static uint8_t  s_group_engaged;
static uint32_t s_group_tick;                /* 组状态上次变化或目标重配时刻 */
static uint8_t  s_pedal_sw;                  /* 0两路动作 / 1只有RELAY1动作 */

/* 解除限速输入状态：仅供协议查询，不参与限速控制 */
static uint8_t  s_btn_stable;        /* 消抖后的按键电平 */
static uint8_t  s_btn_raw_last;
static uint32_t s_btn_tick;
static uint8_t  s_release_active;

/* 座椅 / 安全带数字输入消抖 */
static uint8_t  s_seat_stable;
static uint8_t  s_seat_raw_last;
static uint32_t s_seat_tick;
static uint8_t  s_belt_stable;
static uint8_t  s_belt_raw_last;
static uint32_t s_belt_tick;

/* 故障 */
static uint16_t s_fault_code;
static uint32_t s_engage_tick[LIM_CH_COUNT];  /* 本次吸合起始时刻，用于反馈判定延时 */

/*!
    \brief      取当前等级的两路设定值并校验配置
    \note       二级0x0B/0x0C保存前进方向的P1/P2限速值，后退时软件交换；
                三级0x0D/0x0E保存车辆静止时的P1/P2电压，两个方向都原样输出。
*/
static uint8_t limit_pair_for(uint16_t level, uint16_t *value1, uint16_t *value2)
{
    const param_t *p = param_get();
    uint16_t v1;
    uint16_t v2;
    uint32_t sum;
    uint32_t sum_err;
    uint32_t pair_diff;

    if(1U == level) {
        v1 = p->out1_l2_cv;
        v2 = p->out2_l2_cv;
    } else if(2U == level) {
        v1 = p->out1_l3_cv;
        v2 = p->out2_l3_cv;
    } else {
        return 0U;
    }

    /* 当前等级两路都为0是继电器测试/直接动作模式，不依赖踏板和方向。 */
    if((0U == v1) && (0U == v2)) {
        *value1 = 0U;
        *value2 = 0U;
        return 1U;
    }

    /* 只允许“两路都为0”或“两路都非0”，单路为0属于错误配置。 */
    if((0U == v1) || (0U == v2)) {
        return 0U;
    }

    if(1U == level) {
        /* 二级参数按前进方向保存：P1为高电压，P2为低电压。 */
        if((v1 <= v2) ||
           (v1 <= LIM_PEDAL_CENTER_CV) || (v2 >= LIM_PEDAL_CENTER_CV) ||
           (v1 > DAC_OUT_MAX_CV) || (v2 <= LIM_PEDAL_HYST_CV)) {
            return 0U;
        }
    } else {
        /* 三级参数是车辆静止电压，允许2.50/2.50、2.60/2.40等偏置，
           但两路差值必须仍落在方向退出死区内。 */
        if((v1 > DAC_OUT_MAX_CV) || (v2 > DAC_OUT_MAX_CV)) {
            return 0U;
        }
        pair_diff = (v1 > v2) ? ((uint32_t)v1 - v2) : ((uint32_t)v2 - v1);
        if(pair_diff > LIM_DIR_EXIT_DIFF_CV) {
            return 0U;
        }
    }

    sum = (uint32_t)v1 + (uint32_t)v2;
    sum_err = (sum > LIM_PEDAL_SUM_CV) ?
              (sum - LIM_PEDAL_SUM_CV) : (LIM_PEDAL_SUM_CV - sum);
    if(sum_err > LIM_LIMIT_SUM_TOL_CV) {
        return 0U;
    }

    *value1 = v1;
    *value2 = v2;
    return 1U;
}

/*!
    \brief      读该通道的加速踏板电压
*/
static uint16_t pedal_cv(uint8_t ch)
{
    return bsp_adc_get_cv((0U == ch) ? ADC_CH_PEDAL1 : ADC_CH_PEDAL2);
}

/*!
    \brief      读该通道的输出反馈电压
*/
static uint16_t feedback_cv(uint8_t ch)
{
    return bsp_adc_get_cv((0U == ch) ? ADC_CH_OUT1_FB : ADC_CH_OUT2_FB);
}

static void relay_apply(uint8_t ch, uint8_t on)
{
    if(0U == ch) {
        bsp_relay0_set(on);
    } else {
        bsp_relay1_set(on);
    }
}

/* 0x05=0时两路同步；0x05=1时RELAY0始终释放、只有RELAY1跟随组状态。 */
static void group_apply(uint8_t on)
{
    uint8_t i;
    uint8_t desired;
    uint32_t now = systick_get_ms();

    if(on != s_group_engaged) {
        s_group_engaged = on;
        s_group_tick    = now;
    }

    for(i = 0U; i < LIM_CH_COUNT; i++) {
        desired = on;
        if((0U == i) && (0U != s_pedal_sw)) {
            desired = 0U;
        }

        if(desired != s_engaged[i]) {
            s_engaged[i] = desired;
            relay_apply(i, desired);

            if(0U != desired) {
                s_engage_tick[i] = now;
            }
        }
    }
}

/*
 * 应用两路DAC目标。
 * keep_engaged=1表示当前继电器已吸合且踏板也满足新档位条件，
 * 此时直接更新DAC而不释放继电器；否则先释放再改目标。
 */
static void target_apply(uint16_t target0, uint16_t target1, uint8_t keep_engaged)
{
    uint16_t target[LIM_CH_COUNT];
    uint8_t i;
    uint8_t changed = 0U;
    uint32_t now;

    target[0] = target0;
    target[1] = target1;

    for(i = 0U; i < LIM_CH_COUNT; i++) {
        if(target[i] != s_dac_last_cv[i]) {
            changed = 1U;
        }
    }

    if(0U == changed) {
        s_target_cv[0] = target0;
        s_target_cv[1] = target1;
        return;
    }

    if((0U == keep_engaged) || (0U == s_group_engaged)) {
        group_apply(0U);
        /* 释放后从本次重配重新计算200ms保护时间。 */
        s_group_tick = systick_get_ms();
    }

    now = systick_get_ms();
    s_dac_set_tick = now;

    for(i = 0U; i < LIM_CH_COUNT; i++) {
        s_target_cv[i] = target[i];
        if(target[i] != s_dac_last_cv[i]) {
            s_dac_last_cv[i] = target[i];
            bsp_dac_set_cv((dac_ch_t)i, target[i]);
        }
    }

    if((0U != keep_engaged) && (0U != s_group_engaged)) {
        /* 档位无缝切换后，重新等待反馈稳定再做DAC偏差判定。 */
        for(i = 0U; i < LIM_CH_COUNT; i++) {
            if(0U != s_engaged[i]) {
                s_engage_tick[i] = now;
            }
        }
    }
}

static uint8_t pedal_pair_valid(uint16_t pedal1, uint16_t pedal2)
{
    uint32_t sum = (uint32_t)pedal1 + (uint32_t)pedal2;
    uint32_t err = (sum > LIM_PEDAL_SUM_CV) ?
                   (sum - LIM_PEDAL_SUM_CV) : (LIM_PEDAL_SUM_CV - sum);

    return (err <= LIM_PEDAL_SUM_TOL_CV) ? 1U : 0U;
}

/*
 * 固定中点、无学习模式的方向识别：
 *   进入方向要求差值超过 0.30V；回到静止只要求差值回到 0.20V 内。
 * 从前进到后退（或反向）必须先稳定进入静止态，不能直接翻转。
 */
static void direction_update(uint16_t pedal1, uint16_t pedal2)
{
    int32_t diff;
    uint16_t raw_dir;

    if(!bsp_adc_ready() || !pedal_pair_valid(pedal1, pedal2)) {
        s_pedal_valid  = 0U;
        s_vehicle_state = LIM_VEHICLE_IDLE;
        s_dir_candidate = LIM_VEHICLE_IDLE;
        s_dir_tick       = systick_get_ms();
        return;
    }

    s_pedal_valid = 1U;
    diff = (int32_t)pedal1 - (int32_t)pedal2;

    if(LIM_VEHICLE_FORWARD == s_vehicle_state) {
        raw_dir = (diff > (int32_t)LIM_DIR_EXIT_DIFF_CV) ?
                  LIM_VEHICLE_FORWARD : LIM_VEHICLE_IDLE;
    } else if(LIM_VEHICLE_BACKWARD == s_vehicle_state) {
        raw_dir = (diff < -(int32_t)LIM_DIR_EXIT_DIFF_CV) ?
                  LIM_VEHICLE_BACKWARD : LIM_VEHICLE_IDLE;
    } else if(diff >= (int32_t)LIM_DIR_ENTER_DIFF_CV) {
        raw_dir = LIM_VEHICLE_FORWARD;
    } else if(diff <= -(int32_t)LIM_DIR_ENTER_DIFF_CV) {
        raw_dir = LIM_VEHICLE_BACKWARD;
    } else {
        raw_dir = LIM_VEHICLE_IDLE;
    }

    if(raw_dir != s_dir_candidate) {
        s_dir_candidate = raw_dir;
        s_dir_tick      = systick_get_ms();
    } else if((raw_dir != s_vehicle_state) &&
              systick_elapsed(s_dir_tick, LIM_DIR_STABLE_MS)) {
        s_vehicle_state = raw_dir;
        s_dir_tick      = systick_get_ms();
    }
}

void app_limiter_init(void)
{
    uint8_t i;

    s_limit_state = 0U;
    s_alarm_cmd   = 0U;
    s_work_mode   = 0U;
    s_fault_code  = 0U;

    s_release_active = 0U;
    s_btn_stable     = 0U;
    s_btn_raw_last   = 0U;
    s_btn_tick       = systick_get_ms();
    s_dac_set_tick   = systick_get_ms();

    /* 双路互补踏板固定按 2.5V 中点识别，不做零点学习。 */
    s_group_engaged    = 0U;
    s_group_tick       = systick_get_ms();
    s_pedal_sw         = (0U != param_get()->limit_mode) ? 1U : 0U;
    s_vehicle_state    = LIM_VEHICLE_IDLE;
    s_dir_candidate    = LIM_VEHICLE_IDLE;
    s_dir_tick         = systick_get_ms();
    s_pedal_valid      = 0U;
    s_limit_config_valid = 1U;

    /* 座椅/安全带的消抖初值直接取当前电平，
       避免上电瞬间产生一次假跳变 */
    s_seat_stable   = bsp_seat_raw();
    s_seat_raw_last = s_seat_stable;
    s_seat_tick     = systick_get_ms();
    s_belt_stable   = bsp_belt_raw();
    s_belt_raw_last = s_belt_stable;
    s_belt_tick     = systick_get_ms();

    for(i = 0U; i < LIM_CH_COUNT; i++) {
        s_target_cv[i]   = 0U;
        s_engaged[i]     = 0U;
        s_engage_tick[i] = systick_get_ms();
        s_dac_last_cv[i] = 0U;

        relay_apply(i, 0U);
        bsp_dac_set_cv((dac_ch_t)i, 0U);
    }

    bsp_alarm_set(0U);
}

/*!
    \brief      解除限速输入处理：消抖后仅用于协议状态上报
    \note       该输入不改变继电器、DAC 或限速状态；上位机根据协议
                0x12 查询其状态，并通过 0x03 独立决定是否执行限速。
*/
static void button_task(void)
{
    uint8_t raw = bsp_button_get();

    /* 电平变化就重新计时，稳定超过消抖时间才认账。 */
    if(raw != s_btn_raw_last) {
        s_btn_raw_last = raw;
        s_btn_tick     = systick_get_ms();
    } else if(systick_elapsed(s_btn_tick, LIM_BUTTON_DEBOUNCE_MS)) {
        /* 0x12 始终反映消抖后的外部解除输入状态：高=1，低=0。 */
        s_btn_stable     = raw;
        s_release_active = raw;
    }
}

/*!
    \brief      座椅 / 安全带数字输入消抖
    \note       这两路是 12V 开关量，经 36.5K/10K 分压 + SN74LV1T34
                同相缓冲进 MCU，高电平代表外部有 12V。
                车上电平抖动比按键厉害，消抖时间取得比按键长。
*/
static void din_task(void)
{
    uint8_t raw;

    raw = bsp_seat_raw();
    if(raw != s_seat_raw_last) {
        s_seat_raw_last = raw;
        s_seat_tick     = systick_get_ms();
    } else if(systick_elapsed(s_seat_tick, LIM_DIN_DEBOUNCE_MS)) {
        s_seat_stable = raw;
    }

    raw = bsp_belt_raw();
    if(raw != s_belt_raw_last) {
        s_belt_raw_last = raw;
        s_belt_tick     = systick_get_ms();
    } else if(systick_elapsed(s_belt_tick, LIM_DIN_DEBOUNCE_MS)) {
        s_belt_stable = raw;
    }
}

/*!
    \brief      双路互补踏板的继电器与 DAC 控制
    \note       踏板1前进时升高、踏板2降低；后退时相反，两路和约为5V。
                二级0x0B/0x0C按前进方向保存P1/P2输出，后退时交换；
                三级0x0D/0x0E按车辆静止状态保存P1/P2输出，两个方向都原样输出。
                协议0x05决定继电器参与方式：
                  0 -> RELAY0、RELAY1同步动作
                  1 -> RELAY0保持释放，只有RELAY1动作
                方向识别始终使用P1、P2两路原始踏板信号。
*/
static void limit_task(void)
{
    uint8_t limiting;
    uint8_t pedal_sw;
    uint8_t direction_confirmed;
    uint8_t stop_limit;
    uint8_t zero_limit;
    uint8_t keep_engaged;
    uint8_t want = 0U;
    uint16_t pedal1;
    uint16_t pedal2;
    uint16_t value1 = 0U;
    uint16_t value2 = 0U;
    uint16_t target0 = 0U;
    uint16_t target1 = 0U;

    pedal1 = pedal_cv(0U);
    pedal2 = pedal_cv(1U);
    direction_update(pedal1, pedal2);

    pedal_sw = (0U != param_get()->limit_mode) ? 1U : 0U;
    if(pedal_sw != s_pedal_sw) {
        /* 参与关系变化前先释放所有继电器，再按新模式重新判断。 */
        group_apply(0U);
        s_group_tick = systick_get_ms();
        s_pedal_sw   = pedal_sw;
    }

    limiting = (0U != s_limit_state) ? 1U : 0U;
    direction_confirmed = ((s_dir_candidate == s_vehicle_state) &&
                           (LIM_VEHICLE_IDLE != s_vehicle_state)) ? 1U : 0U;

    s_limit_config_valid = 1U;
    if(limiting) {
        s_limit_config_valid = limit_pair_for(s_limit_state, &value1, &value2);
    }
    zero_limit = (limiting && s_limit_config_valid &&
                  (0U == value1) && (0U == value2)) ? 1U : 0U;
    stop_limit = (limiting && s_limit_config_valid && !zero_limit &&
                  (2U == s_limit_state)) ? 1U : 0U;

    /* 三级保存的是车辆静止P1/P2电压，与行驶方向无关，收到三级指令后
       两路DAC直接原样预置。二级保存前进设定，后退时交换两路。 */
    if(0U != stop_limit) {
        target0 = value1;
        target1 = value2;
    } else if(limiting && s_pedal_valid && s_limit_config_valid && direction_confirmed) {
        if(LIM_VEHICLE_FORWARD == s_vehicle_state) {
            target0 = value1;
            target1 = value2;
        } else {
            target0 = value2;
            target1 = value1;
        }
    }
    /* 档位切换时，若当前踏板同时满足新档位的保持条件，则保持继电器吸合，
       只更新DAC目标；不满足时仍先释放，避免输出把车辆推向相反方向。 */
    keep_engaged = 0U;
    if(0U != s_group_engaged) {
        if(0U != zero_limit) {
            keep_engaged = 1U;
        } else if(limiting && s_pedal_valid && s_limit_config_valid && direction_confirmed) {
            if(LIM_VEHICLE_FORWARD == s_vehicle_state) {
                if((pedal2 < target1) &&
                   ((0U != s_pedal_sw) || (pedal1 > target0))) {
                    keep_engaged = 1U;
                }
            } else {
                if((pedal2 > target1) &&
                   ((0U != s_pedal_sw) || (pedal1 < target0))) {
                    keep_engaged = 1U;
                }
            }
        }
    }
    target_apply(target0, target1, keep_engaged);

    /* 两路设定都为0时进入直接动作模式：收到当前档限速指令后，
       不依赖ADC、踏板总和或方向，按0x05选择继电器动作。 */
    if(0U != zero_limit) {
        want = 1U;
    } else if(limiting && s_pedal_valid && s_limit_config_valid && direction_confirmed) {
        if(0U != s_group_engaged) {
            /* 已吸合：所有参与切换的通道都越过实际DAC目标才继续保持。 */
            if(LIM_VEHICLE_FORWARD == s_vehicle_state) {
                if((pedal2 < target1) &&
                   ((0U != s_pedal_sw) || (pedal1 > target0))) {
                    want = 1U;
                }
            } else {
                if((pedal2 > target1) &&
                   ((0U != s_pedal_sw) || (pedal1 < target0))) {
                    want = 1U;
                }
            }
        } else {
            /* 未吸合：参与通道越过实际DAC目标和0.10V回差后才允许切入。 */
            if(LIM_VEHICLE_FORWARD == s_vehicle_state) {
                if((((uint32_t)pedal2 + LIM_PEDAL_HYST_CV) < (uint32_t)target1) &&
                   ((0U != s_pedal_sw) ||
                    ((uint32_t)pedal1 > ((uint32_t)target0 + LIM_PEDAL_HYST_CV)))) {
                    want = 1U;
                }
            } else {
                if(((uint32_t)pedal2 > ((uint32_t)target1 + LIM_PEDAL_HYST_CV)) &&
                   ((0U != s_pedal_sw) ||
                    (((uint32_t)pedal1 + LIM_PEDAL_HYST_CV) < (uint32_t)target0))) {
                    want = 1U;
                }
            }
        }
    }

    /* 所有吸合路径都保留DAC建立时间和继电器最小释放时间。 */
    if((0U == s_group_engaged) && (0U != want) &&
       (!systick_elapsed(s_dac_set_tick, LIM_DAC_SETTLE_MS) ||
        !systick_elapsed(s_group_tick, LIM_RELAY_MIN_DWELL_MS))) {
        want = 0U;
    }

    if(want != s_group_engaged) {
        /* 释放不受最小保持时间限制；吸合的等待已在上面完成。 */
        group_apply(want);
    }

    /* 报警输出沿用协议行为：收到非0限速指令即拉高。 */
    bsp_alarm_set((limiting || (0U != s_alarm_cmd)) ? 1U : 0U);
}

/*!
    \brief      故障判定
*/
static void fault_task(void)
{
    uint8_t  i;
    uint16_t fault = 0U;
    uint16_t cmd;
    uint16_t fb;
    uint32_t diff;
    uint32_t tol;

    if(!bsp_adc_ready()) {
        return;
    }

    /* 只检查本车型实际使用的双路踏板。未接的前进/后退输入不参与故障判定。 */
    if((bsp_adc_get_raw(ADC_CH_PEDAL1) > ADC_RAW_HIGH_LIMIT) ||
       (bsp_adc_get_raw(ADC_CH_PEDAL2) > ADC_RAW_HIGH_LIMIT)) {
        fault = MB_FAULT_ADC_OUT_OF_RANGE;
    } else if(!s_pedal_valid) {
        fault = MB_FAULT_PEDAL_CORRELATION;
    } else if((0U != s_limit_state) && !s_limit_config_valid) {
        fault = MB_FAULT_LIMIT_CONFIG;
    }

    /* 0x01：吸合且稳定之后，比较 DAC 设定值与 ADC 反馈值 */
    for(i = 0U; (i < LIM_CH_COUNT) && (0U == fault); i++) {
        if(!s_engaged[i]) {
            continue;
        }
        if(!systick_elapsed(s_engage_tick[i], LIM_FB_CHECK_DELAY_MS)) {
            continue;
        }

        cmd = s_target_cv[i];
        if(cmd < LIM_FB_CHECK_MIN_CV) {
            continue;   /* 设定值太小，按百分比判没意义 */
        }

        fb   = feedback_cv(i);
        diff = (fb > cmd) ? ((uint32_t)fb - cmd) : ((uint32_t)cmd - fb);
        tol  = ((uint32_t)cmd * LIM_FB_TOLERANCE_PCT) / 100UL;

        if(diff > tol) {
            fault = MB_FAULT_DAC_DEVIATION;
        }
    }

    s_fault_code = fault;
}

void app_limiter_poll(void)
{
    button_task();
    din_task();
    limit_task();
    fault_task();
}

uint8_t app_limiter_set_limit_state(uint16_t state)
{
    if(state > 2U) {
        return 0U;
    }

    s_limit_state = state;

    return 1U;
}

uint8_t app_limiter_set_alarm(uint16_t on)
{
    if(on > 1U) {
        return 0U;
    }

    s_alarm_cmd = on;

    return 1U;
}

uint8_t app_limiter_set_work_mode(uint16_t mode)
{
    if(mode > 1U) {
        return 0U;
    }

    s_work_mode = mode;

    return 1U;
}

uint16_t app_limiter_get_limit_state(void)
{
    return s_limit_state;
}

uint16_t app_limiter_get_alarm(void)
{
    return s_alarm_cmd;
}

uint16_t app_limiter_get_work_mode(void)
{
    return s_work_mode;
}

uint16_t app_limiter_get_vehicle_state(void)
{
    uint16_t front = bsp_adc_get_cv(ADC_CH_FRONT);
    uint16_t back  = bsp_adc_get_cv(ADC_CH_BACK);

    /* 兼容原车型的独立方向采集线：有有效电平时优先按原协议上报。 */
    if(front >= LIM_LEGACY_DIR_ACTIVE_CV) {
        return LIM_VEHICLE_FORWARD;
    }
    if(back >= LIM_LEGACY_DIR_ACTIVE_CV) {
        return LIM_VEHICLE_BACKWARD;
    }

    /* 独立方向线均无效时，回退到双路互补踏板推导出的方向。 */
    return s_vehicle_state;
}

uint16_t app_limiter_get_release_state(void)
{
    return s_release_active;
}

uint16_t app_limiter_get_seat_present(void)
{
    return (uint16_t)s_seat_stable;
}

uint16_t app_limiter_get_belt_state(void)
{
    return (uint16_t)s_belt_stable;
}

uint16_t app_limiter_get_seat_cv(void)
{
    return s_seat_stable ? LIM_DIN_NOMINAL_CV : 0U;
}

uint16_t app_limiter_get_belt_cv(void)
{
    return s_belt_stable ? LIM_DIN_NOMINAL_CV : 0U;
}

uint16_t app_limiter_get_fault_code(void)
{
    return s_fault_code;
}

uint16_t app_limiter_get_pedal_switch(void)
{
    return (0U != param_get()->limit_mode) ? 1U : 0U;
}

uint8_t app_limiter_relay_engaged(uint8_t ch)
{
    return (ch < LIM_CH_COUNT) ? s_engaged[ch] : 0U;
}

uint16_t app_limiter_target_cv(uint8_t ch)
{
    return (ch < LIM_CH_COUNT) ? s_target_cv[ch] : 0U;
}
