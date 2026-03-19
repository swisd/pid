// Stem written for STM32F405RGTX


typedef struct {
    float kp;
    float ki;
    float kd;
    float integral;
    float last_error;
    float output_limit;
} PID_Controller;

float PID_Compute(PID_Controller *pid, float setpoint, float measured, float dt) {
    float error = setpoint - measured;

    // Proportional
    float p = pid->kp * error;

    // Integral
    pid->integral += error * dt;
    float i = pid->ki * pid->integral;

    // Derivative
    float d = pid->kd * (error - pid->last_error) / dt;

    pid->last_error = error;

    // Total Output
    float output = p + i + d;

    // Saturate Output
    if (output > pid->output_limit) output = pid->output_limit;
    if (output < -pid->output_limit) output = -pid->output_limit;

    return output;
}

TIM_HandleTypeDef htim3;

void MX_TIM3_Init(void) {
    TIM_OC_InitTypeDef sConfigOC = {0};

    htim3.Instance = TIM3;
    htim3.Init.Prescaler = 83; // 84MHz / (83+1) = 1MHz
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.Period = 19999; // 1MHz / 20000 = 50Hz
    htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    HAL_TIM_PWM_Init(&htim3);

    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 1000; // Start at 1ms (Minimum/Idle for ESC)
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;

    // Initialize all 4 channels on PC6, PC7, PC8, PC9
    HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1);
    HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2);
    HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3);
    HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4);
}

void HAL_TIM_MspPostInit(TIM_HandleTypeDef* htim) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    if(htim->Instance == TIM3) {
        __HAL_RCC_GPIOC_CLK_ENABLE();

        // PC6, PC7, PC8, PC9 to Alternate Function 2 (TIM3)
        GPIO_InitStruct.Pin = GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_8|GPIO_PIN_9;
        GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
        GPIO_InitStruct.Alternate = GPIO_AF2_TIM3;
        HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
    }
}

int main(void) {
    MX_TIM3_Init();

    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);

    // To update speed (1000 to 2000 range):
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 1125); // 12.5% Throttle
}