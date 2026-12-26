#include "halport_swing.h"

#include "main.h"
#include "tim.h"
#include "swing_step_timing.h"

static void HalportSwing_StepPinToGpioLow(void)
{
    GPIO_InitTypeDef gpio = {0};

    HAL_TIM_PWM_Stop(&htim9, TIM_CHANNEL_1);
    HAL_GPIO_WritePin(SWING_STEP_GPIO_Port, SWING_STEP_Pin, GPIO_PIN_RESET);
    gpio.Pin = SWING_STEP_Pin;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(SWING_STEP_GPIO_Port, &gpio);
}

static void HalportSwing_StepPinToTimer(void)
{
    GPIO_InitTypeDef gpio = {0};

    gpio.Pin = SWING_STEP_Pin;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF3_TIM9;
    HAL_GPIO_Init(SWING_STEP_GPIO_Port, &gpio);
}

static bool step_started;
/* Last programmed tuple, which may still await a natural update event. */
static SwingStepTiming_t programmed_timing;

void HalportSwing_Init(void)
{
    /* D36A EN is active high.  The GPIO configuration also resets it low. */
    HAL_GPIO_WritePin(SWING_EN_GPIO_Port, SWING_EN_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(SWING_DIR_GPIO_Port, SWING_DIR_Pin, GPIO_PIN_RESET);
    HalportSwing_StepPinToGpioLow();
    step_started = false;

    /* DWT is used only to timestamp the optional encoder PWM diagnostic. */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void HalportSwing_SetEnabled(bool enabled)
{
    HAL_GPIO_WritePin(SWING_EN_GPIO_Port,
                      SWING_EN_Pin,
                      enabled ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void HalportSwing_SetDirection(bool positive)
{
    HAL_GPIO_WritePin(SWING_DIR_GPIO_Port,
                      SWING_DIR_Pin,
                      positive ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

bool HalportSwing_ReadDirectionOutput(void)
{
    return HAL_GPIO_ReadPin(SWING_DIR_GPIO_Port, SWING_DIR_Pin) == GPIO_PIN_SET;
}

bool HalportSwing_SetStepFrequencyHz(float frequency_hz)
{
    SwingStepTiming_t timing;

    if (!SwingStepTiming_Calculate(frequency_hz, &timing))
    {
        HalportSwing_StopStep();
        return false;
    }

    if (step_started &&
        timing.prescaler == programmed_timing.prescaler &&
        timing.autoreload == programmed_timing.autoreload &&
        timing.compare == programmed_timing.compare)
    {
        return true;
    }

    if (step_started)
    {
        /* PSC is always buffered; ARR and CCR1 preload were enabled at start.
         * Suppress updates while preparing all three shadows, so an overflow
         * between writes cannot apply a mixture of old/new timing.  The next
         * natural overflow loads them together: no UG, CNT reset, pin remux,
         * or restart can truncate an in-flight high pulse.  A change can wait
         * one old period (up to 1 s at 1 Hz; 5 ms at 200 Hz).
         */
        SET_BIT(htim9.Instance->CR1, TIM_CR1_UDIS);
        __HAL_TIM_SET_PRESCALER(&htim9, timing.prescaler);
        __HAL_TIM_SET_AUTORELOAD(&htim9, timing.autoreload);
        __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_1, timing.compare);
        CLEAR_BIT(htim9.Instance->CR1, TIM_CR1_UDIS);
    }
    else
    {
        /* STEP is still a GPIO low and the counter/channel are stopped.
         * Load PSC/ARR with UG while the ACTIVE compare is zero, so remuxing
         * STEP to TIM9 cannot expose a partial initial high pulse.  Stage the
         * real compare for the first natural overflow and begin halfway into
         * the all-low initial cycle.  The first rising edge is then followed
         * by one complete programmed high phase.
         */
        SET_BIT(htim9.Instance->CR1, TIM_CR1_ARPE | TIM_CR1_UDIS);
        __HAL_TIM_ENABLE_OCxPRELOAD(&htim9, TIM_CHANNEL_1);
        __HAL_TIM_SET_PRESCALER(&htim9, timing.prescaler);
        __HAL_TIM_SET_AUTORELOAD(&htim9, timing.autoreload);
        __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_1, 0U);
        CLEAR_BIT(htim9.Instance->CR1, TIM_CR1_UDIS);
        htim9.Instance->EGR = TIM_EGR_UG;
        __HAL_TIM_CLEAR_FLAG(&htim9, TIM_FLAG_UPDATE);
        __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_1, timing.compare);
        __HAL_TIM_SET_COUNTER(&htim9, timing.compare);
        HalportSwing_StepPinToTimer();
        if (HAL_TIM_PWM_Start(&htim9, TIM_CHANNEL_1) != HAL_OK)
        {
            HalportSwing_StopStep();
            return false;
        }
        step_started = true;
    }
    programmed_timing = timing;
    return true;
}

void HalportSwing_StopStep(void)
{
    HalportSwing_StepPinToGpioLow();
    step_started = false;
}

uint8_t HalportSwing_ReadEncoderAB(void)
{
    bool a = HAL_GPIO_ReadPin(SWING_ENC_A_GPIO_Port, SWING_ENC_A_Pin) == GPIO_PIN_SET;
    bool b = HAL_GPIO_ReadPin(SWING_ENC_B_GPIO_Port, SWING_ENC_B_Pin) == GPIO_PIN_SET;

    return (uint8_t)((a ? 2U : 0U) | (b ? 1U : 0U));
}

bool HalportSwing_ReadEncoderZ(void)
{
    return HAL_GPIO_ReadPin(SWING_ENC_Z_GPIO_Port, SWING_ENC_Z_Pin) == GPIO_PIN_SET;
}

bool HalportSwing_ReadEncoderPwm(void)
{
    return HAL_GPIO_ReadPin(SWING_ENC_PWM_GPIO_Port, SWING_ENC_PWM_Pin) == GPIO_PIN_SET;
}

uint32_t HalportSwing_CycleCount(void)
{
    return DWT->CYCCNT;
}

uint32_t HalportSwing_CyclesPerSecond(void)
{
    return HAL_RCC_GetHCLKFreq();
}
