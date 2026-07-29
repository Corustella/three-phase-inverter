#include "board_runtime.h"

#include "adc.h"
#include "app_control.h"
#include "key_board.h"
#include "main.h"
#include "oled.h"
#include "tim.h"

#include <stdbool.h>
#include <stdint.h>

#define BOARD_PWM_PERIOD_COUNTS       4200U
#define BOARD_KEY_SCAN_PERIOD_MS      10U
#define BOARD_DISPLAY_PERIOD_MS       100U
#define BOARD_LONG_PRESS_MS           2000U
#define BOARD_KEY_DEBOUNCE_SAMPLES    3U

#define BOARD_INV_CCER_MASK \
    (TIM_CCER_CC1E | TIM_CCER_CC1NE | TIM_CCER_CC2E | \
     TIM_CCER_CC2NE | TIM_CCER_CC3E | TIM_CCER_CC3NE)
#define BOARD_RECT_CCER_MASK \
    (TIM_CCER_CC1E | TIM_CCER_CC1NE | TIM_CCER_CC2E | TIM_CCER_CC2NE)

static volatile uint32_t s_adc_dma[ADC_DMA_WORD_COUNT];
static uint32_t s_sample_sequence;
static volatile uint32_t s_max_fast_cycles;
static AppPwmCommand s_delayed_pwm;
static volatile bool s_delayed_pwm_valid;
static volatile bool s_trip_latched;

static uint8_t s_key_candidate;
static uint8_t s_key_stable;
static uint8_t s_key_count;
static bool s_key_long_handled;
static uint32_t s_key_pressed_at;
static uint32_t s_last_key_scan;
static uint32_t s_last_display;

static uint32_t BoardRuntime_DutyToCompare(float duty)
{
    if (duty <= 0.0f)
    {
        return 0U;
    }
    if (duty >= 1.0f)
    {
        return BOARD_PWM_PERIOD_COUNTS - 1U;
    }
    return (uint32_t)(duty * (float)(BOARD_PWM_PERIOD_COUNTS - 1U) + 0.5f);
}

static uint32_t BoardRuntime_EnterCritical(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    __DMB();
    return primask;
}

static void BoardRuntime_ExitCritical(uint32_t primask)
{
    __DMB();
    if ((primask & 1U) == 0U)
    {
        __enable_irq();
    }
}

static bool BoardRuntime_BreakInputActive(void)
{
    return (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_15) == GPIO_PIN_SET)
        || (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_6) == GPIO_PIN_SET);
}

static bool BoardRuntime_BreakFlagSet(void)
{
    return ((TIM1->SR & TIM_SR_BIF) != 0U)
        || ((TIM8->SR & TIM_SR_BIF) != 0U);
}

static bool BoardRuntime_TripPending(void)
{
    return s_trip_latched
        || BoardRuntime_BreakInputActive()
        || BoardRuntime_BreakFlagSet();
}

static void BoardRuntime_DisableInverter(void)
{
    __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1);
    TIM1->CCER &= ~BOARD_INV_CCER_MASK;
}

static void BoardRuntime_DisableRectifier(void)
{
    __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim8);
    TIM8->CCER &= ~BOARD_RECT_CCER_MASK;
}

static void BoardRuntime_DisableAllPwm(void)
{
    BoardRuntime_DisableInverter();
    BoardRuntime_DisableRectifier();
}

static void BoardRuntime_LatchTrip(fault_flags_t fault)
{
    s_trip_latched = true;
    __DMB();
    BoardRuntime_DisableAllPwm();
    s_delayed_pwm_valid = false;
    App_TripFromISR(fault);
}

static bool BoardRuntime_ApplyDelayedPwm(const AppPwmCommand *command)
{
    uint32_t primask;
    bool trip_detected;

    if (command == NULL)
    {
        BoardRuntime_LatchTrip(PROTECTION_FAULT_MEASUREMENT);
        return false;
    }

    /*
     * BKIN硬件在关中断期间仍可异步清MOE。这里把最终故障检查、CCR/CCER
     * 更新和MOE置位放进极短临界区，并在置位后再次检查BIF，避免Break
     * 回调返回后DMA ISR用旧命令重新开启功率输出。
     */
    primask = BoardRuntime_EnterCritical();
    trip_detected = BoardRuntime_TripPending();
    if (!trip_detected && command->inverter_enable_request)
    {
        TIM1->CCR1 = BoardRuntime_DutyToCompare(command->inverter_a);
        TIM1->CCR2 = BoardRuntime_DutyToCompare(command->inverter_b);
        TIM1->CCR3 = BoardRuntime_DutyToCompare(command->inverter_c);
        TIM1->CCER |= BOARD_INV_CCER_MASK;
        __HAL_TIM_MOE_ENABLE(&htim1);
    }
    else
    {
        BoardRuntime_DisableInverter();
    }

    if (!trip_detected && command->rectifier_enable_request)
    {
        /*
         * 功率板定义：PC7/PB0为第一桥臂，对应TIM8 CH2/CH2N；
         * PC6/PA7为第二桥臂，对应TIM8 CH1/CH1N。
         */
        TIM8->CCR2 = BoardRuntime_DutyToCompare(command->rectifier_a);
        TIM8->CCR1 = BoardRuntime_DutyToCompare(command->rectifier_b);
        TIM8->CCER |= BOARD_RECT_CCER_MASK;
        __HAL_TIM_MOE_ENABLE(&htim8);
    }
    else
    {
        BoardRuntime_DisableRectifier();
    }

    if (BoardRuntime_TripPending())
    {
        s_trip_latched = true;
        BoardRuntime_DisableAllPwm();
        trip_detected = true;
    }
    BoardRuntime_ExitCritical(primask);

    if (trip_detected)
    {
        App_TripFromISR(PROTECTION_FAULT_EXTERNAL);
    }
    return !trip_detected;
}

static void BoardRuntime_ProcessAdcFrame(const uint32_t pairs[ADC_DUAL_RANK_COUNT])
{
    const AppPwmCommand *command;
    const AppStatus *status;
    uint32_t started;
    uint32_t elapsed;

    started = DWT->CYCCNT;
    s_sample_sequence++;

    if (!App_ApplyAdcPairs(pairs, s_sample_sequence))
    {
        BoardRuntime_LatchTrip(PROTECTION_FAULT_MEASUREMENT);
        return;
    }

    App_FastStep20kHz();
    status = App_GetStatus();
    command = App_GetPwmCommand();

    if ((status == NULL) || (command == NULL)
        || !status->board_config_valid || !status->pwm_allowed)
    {
        BoardRuntime_DisableAllPwm();
        s_delayed_pwm_valid = false;
    }
    else
    {
        /*
         * 当前采样计算出的占空比留到下一帧装载，与仿真中的一周期
         * 计算延迟一致；第一次进入RUN仍保持两级MOE关闭。
         */
        if (s_delayed_pwm_valid)
        {
            if (!BoardRuntime_ApplyDelayedPwm(&s_delayed_pwm))
            {
                s_delayed_pwm_valid = false;
                return;
            }
        }
        else
        {
            BoardRuntime_DisableAllPwm();
        }
        if (!s_trip_latched)
        {
            s_delayed_pwm = *command;
            s_delayed_pwm_valid = true;
        }
    }

    elapsed = DWT->CYCCNT - started;
    if (elapsed > s_max_fast_cycles)
    {
        s_max_fast_cycles = elapsed;
    }
    if (elapsed > (SystemCoreClock / 50000U))
    {
        BoardRuntime_LatchTrip(PROTECTION_FAULT_LOOP_OVERRUN);
    }
}

static void BoardRuntime_CopyAndProcessAdcFrame(uint32_t offset)
{
    uint32_t pairs[ADC_DUAL_RANK_COUNT];
    uint32_t rank;

    for (rank = 0U; rank < ADC_DUAL_RANK_COUNT; rank++)
    {
        pairs[rank] = s_adc_dma[offset + rank];
    }
    BoardRuntime_ProcessAdcFrame(pairs);
}

static bool BoardRuntime_TryResetFault(void)
{
    const AppStatus *status = App_GetStatus();
    uint32_t primask;
    bool reset = false;

    if ((status == NULL) || (status->state != FAULT_LATCH))
    {
        return false;
    }

    primask = BoardRuntime_EnterCritical();
    BoardRuntime_DisableAllPwm();
    s_delayed_pwm_valid = false;

    /*
     * 仅在两路FAULT/BKIN均已释放时清除锁存。清BIF后再次检查输入和标志，
     * 若复位窗口内出现新故障，硬件仍会保持MOE关闭并在退出临界区后进ISR。
     */
    if (!BoardRuntime_BreakInputActive())
    {
        __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_BREAK);
        __HAL_TIM_CLEAR_FLAG(&htim8, TIM_FLAG_BREAK);
        HAL_NVIC_ClearPendingIRQ(TIM1_BRK_TIM9_IRQn);
        HAL_NVIC_ClearPendingIRQ(TIM8_BRK_TIM12_IRQn);
        __DMB();
        if (!BoardRuntime_BreakInputActive() && !BoardRuntime_BreakFlagSet())
        {
            s_trip_latched = false;
            App_ResetFault();
            reset = true;
        }
    }
    BoardRuntime_ExitCritical(primask);
    return reset;
}

static void BoardRuntime_HandleShortKey(uint8_t key)
{
    const AppStatus *status = App_GetStatus();

    switch (key)
    {
    case 14U: /* 0 */
        (void)App_RequestMode(MODE0_FULL);
        break;
    case 1U: /* 1 */
        (void)App_RequestMode(MODE1_RECTIFIER);
        break;
    case 2U: /* 2 */
        (void)App_RequestMode(MODE2_INVERTER);
        break;
    case 4U: /* A */
        if (status != NULL)
        {
            (void)App_SetOutputFrequency(
                (status->output_frequency_hz < 45.0f) ? 60U : 30U);
        }
        break;
    case 16U: /* D */
        App_RequestStop();
        BoardRuntime_DisableAllPwm();
        s_delayed_pwm_valid = false;
        break;
    default:
        break;
    }
}

static void BoardRuntime_ScanKeys(uint32_t now)
{
    uint8_t raw = (uint8_t)Read_Key();

    if (raw != s_key_candidate)
    {
        s_key_candidate = raw;
        s_key_count = 1U;
    }
    else if (s_key_count < BOARD_KEY_DEBOUNCE_SAMPLES)
    {
        s_key_count++;
    }

    if ((s_key_count >= BOARD_KEY_DEBOUNCE_SAMPLES)
        && (s_key_stable != s_key_candidate))
    {
        s_key_stable = s_key_candidate;
        s_key_pressed_at = now;
        s_key_long_handled = false;
        if (s_key_stable != 0U)
        {
            BoardRuntime_HandleShortKey(s_key_stable);
        }
    }

    if (!s_key_long_handled
        && ((s_key_stable == 15U) || (s_key_stable == 13U))
        && ((now - s_key_pressed_at) >= BOARD_LONG_PRESS_MS))
    {
        if (s_key_stable == 15U) /* # */
        {
            App_RequestStart();
        }
        else /* * */
        {
            (void)BoardRuntime_TryResetFault();
        }
        s_key_long_handled = true;
    }
}

static const char *BoardRuntime_ModeText(app_mode_t mode)
{
    static const char *const names[] =
    {
        "MODE0 FULL",
        "MODE1 RECT",
        "MODE2 INV"
    };

    return ((uint32_t)mode < 3U) ? names[(uint32_t)mode] : "MODE?";
}

static const char *BoardRuntime_StateText(app_state_t state)
{
    static const char *const names[] =
    {
        "OFF", "SELF_TEST", "PRECHARGE", "READY",
        "RUN", "FAULT", "DISCHARGE"
    };

    return ((uint32_t)state < 7U) ? names[(uint32_t)state] : "UNKNOWN";
}

static uint32_t BoardRuntime_FirstFault(uint32_t faults)
{
    uint32_t bit = 0U;

    if (faults == 0U)
    {
        return 0U;
    }
    while (((faults >> bit) & 1U) == 0U)
    {
        bit++;
    }
    return bit + 1U;
}

static void BoardRuntime_RefreshDisplay(void)
{
    AppStatus status;
    const AppStatus *shared = App_GetStatus();
    uint32_t primask;
    uint32_t vdc_tenths;

    if (shared == NULL)
    {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    status = *shared;
    if (primask == 0U)
    {
        __enable_irq();
    }

    vdc_tenths = (status.dc_voltage_v > 0.0f)
               ? (uint32_t)(status.dc_voltage_v * 10.0f + 0.5f) : 0U;
    if (vdc_tenths > 9999U)
    {
        vdc_tenths = 9999U;
    }

    OLED_Clear();
    OLED_ShowString(0, 0, (u8 *)BoardRuntime_ModeText(status.mode), 8, 1);
    OLED_ShowString(0, 8, (u8 *)"STATE:", 8, 1);
    OLED_ShowString(36, 8, (u8 *)BoardRuntime_StateText(status.state), 8, 1);
    OLED_ShowString(0, 16, (u8 *)"FREQ:", 8, 1);
    OLED_ShowNum(30, 16, (uint32_t)(status.output_frequency_hz + 0.5f),
                 2, 8, 1);
    OLED_ShowString(42, 16, (u8 *)"Hz", 8, 1);
    OLED_ShowString(0, 24, (u8 *)"VDC:", 8, 1);
    OLED_ShowNum(24, 24, vdc_tenths / 10U, 3, 8, 1);
    OLED_ShowChar(42, 24, '.', 8, 1);
    OLED_ShowNum(48, 24, vdc_tenths % 10U, 1, 8, 1);
    OLED_ShowChar(54, 24, 'V', 8, 1);
    OLED_ShowString(0, 32, (u8 *)"FAULT:", 8, 1);
    OLED_ShowNum(36, 32, BoardRuntime_FirstFault(status.faults), 2, 8, 1);
    OLED_ShowString(0, 40,
                    (u8 *)(status.board_config_valid ? "CFG:OK" : "CFG:LOCKED"),
                    8, 1);
    OLED_ShowString(0, 48, (u8 *)"MAXCYC:", 8, 1);
    OLED_ShowNum(42, 48,
                 (s_max_fast_cycles > 99999U) ? 99999U : s_max_fast_cycles,
                 5, 8, 1);
    OLED_Refresh();
}

void BoardRuntime_Init(void)
{
    const uint32_t neutral = BOARD_PWM_PERIOD_COUNTS / 2U;
    uint32_t primask;

    s_trip_latched = true;
    s_delayed_pwm_valid = false;
    BoardRuntime_DisableAllPwm();
    TIM1->CCR1 = neutral;
    TIM1->CCR2 = neutral;
    TIM1->CCR3 = neutral;
    TIM8->CCR1 = neutral;
    TIM8->CCR2 = neutral;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    App_Init();
    Key_init();
    OLED_Init();
    OLED_ColorTurn(0);
    OLED_DisplayTurn(0);
    OLED_Clear();
    OLED_Refresh();

    /*
     * TIM1初始化阶段不打开BIE，避免TIM8句柄尚未就绪时进入全局关断回调。
     * 到这里两路定时器和App均已初始化，再统一清标志并使能最高优先级Break。
     */
    primask = BoardRuntime_EnterCritical();
    __HAL_TIM_DISABLE_IT(&htim1, TIM_IT_BREAK);
    __HAL_TIM_DISABLE_IT(&htim8, TIM_IT_BREAK);
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_BREAK);
    __HAL_TIM_CLEAR_FLAG(&htim8, TIM_FLAG_BREAK);
    HAL_NVIC_ClearPendingIRQ(TIM1_BRK_TIM9_IRQn);
    HAL_NVIC_ClearPendingIRQ(TIM8_BRK_TIM12_IRQn);
    s_trip_latched = BoardRuntime_BreakInputActive()
                  || BoardRuntime_BreakFlagSet();
    __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_BREAK);
    __HAL_TIM_ENABLE_IT(&htim8, TIM_IT_BREAK);
    BoardRuntime_ExitCritical(primask);

    if (BoardRuntime_TripPending())
    {
        BoardRuntime_LatchTrip(PROTECTION_FAULT_EXTERNAL);
    }

    /*
     * 双ADC中先使能从ADC2，再启动ADC1多模式DMA；TIM8先运行，
     * 随后由TIM1更新事件同步复位。门极输出通道仍保持禁用。
     */
    if ((HAL_ADC_Start(&hadc2) != HAL_OK)
        || (HAL_ADCEx_MultiModeStart_DMA(&hadc1, (uint32_t *)s_adc_dma,
                                         ADC_DMA_WORD_COUNT) != HAL_OK))
    {
        BoardRuntime_LatchTrip(PROTECTION_FAULT_MEASUREMENT);
        return;
    }

    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
    __HAL_TIM_CLEAR_FLAG(&htim8, TIM_FLAG_UPDATE);
    __HAL_TIM_ENABLE(&htim8);
    __HAL_TIM_ENABLE(&htim1);
}

void BoardRuntime_BackgroundTask(void)
{
    uint32_t now = HAL_GetTick();

    App_BackgroundTask();
    if ((now - s_last_key_scan) >= BOARD_KEY_SCAN_PERIOD_MS)
    {
        s_last_key_scan = now;
        BoardRuntime_ScanKeys(now);
    }
    if ((now - s_last_display) >= BOARD_DISPLAY_PERIOD_MS)
    {
        s_last_display = now;
        BoardRuntime_RefreshDisplay();
    }
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        BoardRuntime_CopyAndProcessAdcFrame(0U);
    }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        BoardRuntime_CopyAndProcessAdcFrame(ADC_DUAL_RANK_COUNT);
    }
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
    if ((hadc->Instance == ADC1) || (hadc->Instance == ADC2))
    {
        BoardRuntime_LatchTrip(PROTECTION_FAULT_MEASUREMENT);
    }
}

void HAL_TIMEx_BreakCallback(TIM_HandleTypeDef *htim)
{
    if ((htim->Instance == TIM1) || (htim->Instance == TIM8))
    {
        /*
         * BKIN已由定时器硬件先清MOE；这里再全局封锁两级并锁存故障，
         * 禁止AOE或软件自动恢复。
         */
        BoardRuntime_LatchTrip(PROTECTION_FAULT_EXTERNAL);
    }
}
