/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : CAN Controlled Motor Controller
  *
  * STM32F446FE
  *
  * Receives motor command from ESP32 through CAN:
  *
  * CAN ID: 0x200
  *
  * Byte 0 : Direction
  *          0 = STOP
  *          1 = FORWARD
  *          2 = BACKWARD
  *          3 = BRAKE
  *
  * Byte 1 : PWM Duty (0 - 255)
  *
  * Byte 2 : PWM Frequency High Byte
  * Byte 3 : PWM Frequency Low Byte
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "can.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include <stdint.h>

/* USER CODE END Includes */


/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

typedef struct
{
    uint8_t direction;
    uint8_t pwm;
    uint16_t frequency;

} MotorCommand_t;

/* USER CODE END PTD */


/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* CAN ID */

#define CAN_ID_MOTOR_COMMAND       0x200


/* Motor Direction */

#define MOTOR_STOP                 0
#define MOTOR_FORWARD              1
#define MOTOR_BACKWARD             2
#define MOTOR_BRAKE                3


/* PWM */

#define PWM_MAX_VALUE              255


/* CAN Timeout */

#define CAN_TIMEOUT_MS             1000


/* IMPORTANT:
 *
 * Change this value according to the actual
 * TIM3 input clock configured in CubeMX.
 *
 * Example for STM32F446:
 *
 * TIM3 Clock = 84 MHz
 */

#define TIM3_CLOCK_HZ              84000000UL


/* USER CODE END PD */


/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

CAN_RxHeaderTypeDef RxHeader;

uint8_t RxData[8];

MotorCommand_t motorCommand;

volatile uint32_t lastCANCommandTime = 0;


/* USER CODE END PV */


/* Private function prototypes -----------------------------------------------*/

void SystemClock_Config(void);


/* USER CODE BEGIN PFP */

void CAN_Filter_Config(void);

void CAN_Start(void);

void Process_Motor_Command(uint8_t *data);

void Execute_Motor_Command(void);

void PWM_Set_Frequency(uint32_t frequency);

void Motor_Set_PWM(uint8_t pwm);

void Motor_Forward(uint8_t pwm);

void Motor_Backward(uint8_t pwm);

void Motor_Brake(void);

void Motor_Stop(void);

void Check_CAN_Timeout(void);


/* USER CODE END PFP */


/* USER CODE BEGIN 0 */


/* ================================================================
 * CAN FILTER CONFIGURATION
 * ================================================================ */

void CAN_Filter_Config(void)
{
    CAN_FilterTypeDef filterConfig;


    filterConfig.FilterBank = 0;

    filterConfig.FilterMode = CAN_FILTERMODE_IDMASK;

    filterConfig.FilterScale = CAN_FILTERSCALE_32BIT;


    /*
     * Accept all CAN IDs.
     *
     * We check for ID 0x200 in software.
     */

    filterConfig.FilterIdHigh = 0x0000;

    filterConfig.FilterIdLow = 0x0000;

    filterConfig.FilterMaskIdHigh = 0x0000;

    filterConfig.FilterMaskIdLow = 0x0000;


    filterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;

    filterConfig.FilterActivation = ENABLE;

    filterConfig.SlaveStartFilterBank = 14;


    if (HAL_CAN_ConfigFilter(&hcan1, &filterConfig) != HAL_OK)
    {
        Error_Handler();
    }
}


/* ================================================================
 * START CAN
 * ================================================================ */

void CAN_Start(void)
{
    CAN_Filter_Config();


    if (HAL_CAN_Start(&hcan1) != HAL_OK)
    {
        Error_Handler();
    }


    /*
     * Enable CAN RX interrupt.
     */

    if (HAL_CAN_ActivateNotification(
            &hcan1,
            CAN_IT_RX_FIFO0_MSG_PENDING
        ) != HAL_OK)
    {
        Error_Handler();
    }
}


/* ================================================================
 * CAN RECEIVE CALLBACK
 * ================================================================ */

void HAL_CAN_RxFifo0MsgPendingCallback(
        CAN_HandleTypeDef *hcan
)
{
    if (hcan->Instance == CAN1)
    {
        if (HAL_CAN_GetRxMessage(
                hcan,
                CAN_RX_FIFO0,
                &RxHeader,
                RxData
            ) == HAL_OK)
        {

            /*
             * Check standard CAN frame.
             */

            if (RxHeader.IDE != CAN_ID_STD)
            {
                return;
            }


            /*
             * Process only motor command.
             */

            if (RxHeader.StdId ==
                CAN_ID_MOTOR_COMMAND)
            {
                Process_Motor_Command(
                    RxData
                );
            }
        }
    }
}


/* ================================================================
 * PROCESS MOTOR COMMAND
 *
 * CAN ID = 0x200
 *
 * Byte 0 = Direction
 * Byte 1 = PWM Duty
 * Byte 2 = Frequency High Byte
 * Byte 3 = Frequency Low Byte
 * ================================================================ */

void Process_Motor_Command(uint8_t *data)
{
    motorCommand.direction = data[0];

    motorCommand.pwm = data[1];


    /*
     * Combine frequency bytes.
     */

    motorCommand.frequency =
        ((uint16_t)data[2] << 8) |
        data[3];


    /*
     * Prevent zero frequency.
     */

    if (motorCommand.frequency == 0)
    {
        motorCommand.frequency = 1000;
    }


    /*
     * Update CAN timeout timer.
     */

    lastCANCommandTime = HAL_GetTick();


    /*
     * Execute received command.
     */

    Execute_Motor_Command();
}


/* ================================================================
 * EXECUTE MOTOR COMMAND
 * ================================================================ */

void Execute_Motor_Command(void)
{
    /*
     * Set PWM frequency.
     */

    PWM_Set_Frequency(
        motorCommand.frequency
    );


    /*
     * Execute direction command.
     */

    switch (motorCommand.direction)
    {
        case MOTOR_FORWARD:

            Motor_Forward(
                motorCommand.pwm
            );

            break;


        case MOTOR_BACKWARD:

            Motor_Backward(
                motorCommand.pwm
            );

            break;


        case MOTOR_BRAKE:

            Motor_Brake();

            break;


        case MOTOR_STOP:

        default:

            Motor_Stop();

            break;
    }
}


/* ================================================================
 * SET PWM FREQUENCY
 * ================================================================ */

void PWM_Set_Frequency(uint32_t frequency)
{
    uint32_t timerClock;

    uint32_t prescaler;

    uint32_t period;


    /*
     * Frequency safety limits.
     */

    if (frequency < 100)
    {
        frequency = 100;
    }


    if (frequency > 30000)
    {
        frequency = 30000;
    }


    timerClock = TIM3_CLOCK_HZ;


    /*
     * Start with prescaler = 0.
     */

    prescaler = 0;


    period =
        (timerClock / frequency) - 1;


    /*
     * Increase prescaler until ARR fits
     * inside 16-bit timer.
     */

    while (period > 65535)
    {
        prescaler++;


        period =
            (timerClock /
            ((prescaler + 1) *
             frequency)) - 1;


        if (prescaler > 65535)
        {
            return;
        }
    }


    /*
     * Stop PWM before changing timer.
     */

    HAL_TIM_PWM_Stop(
        &htim3,
        TIM_CHANNEL_1
    );


    HAL_TIM_PWM_Stop(
        &htim3,
        TIM_CHANNEL_2
    );


    /*
     * Set new prescaler.
     */

    __HAL_TIM_SET_PRESCALER(
        &htim3,
        prescaler
    );


    /*
     * Set new auto-reload value.
     */

    __HAL_TIM_SET_AUTORELOAD(
        &htim3,
        period
    );


    /*
     * Reset timer counter.
     */

    __HAL_TIM_SET_COUNTER(
        &htim3,
        0
    );


    /*
     * Force timer update.
     */

    htim3.Instance->EGR =
        TIM_EGR_UG;


    /*
     * Restart PWM.
     */

    HAL_TIM_PWM_Start(
        &htim3,
        TIM_CHANNEL_1
    );


    HAL_TIM_PWM_Start(
        &htim3,
        TIM_CHANNEL_2
    );


    /*
     * Reapply duty cycle.
     */

    Motor_Set_PWM(
        motorCommand.pwm
    );
}


/* ================================================================
 * SET PWM DUTY CYCLE
 *
 * Input:
 *
 * 0   = 0%
 * 128 = approximately 50%
 * 255 = approximately 100%
 * ================================================================ */

void Motor_Set_PWM(uint8_t pwm)
{
    uint32_t period;

    uint32_t compareValue;


    /*
     * Get current timer ARR value.
     */

    period =
        __HAL_TIM_GET_AUTORELOAD(
            &htim3
        );


    /*
     * Convert PWM value 0-255
     * to timer compare value.
     */

    compareValue =
        ((period + 1) *
         pwm) /
        PWM_MAX_VALUE;


    /*
     * Prevent compare value
     * exceeding timer period.
     */

    if (compareValue > period)
    {
        compareValue = period;
    }


    /*
     * Apply PWM to both channels.
     */

    __HAL_TIM_SET_COMPARE(
        &htim3,
        TIM_CHANNEL_1,
        compareValue
    );


    __HAL_TIM_SET_COMPARE(
        &htim3,
        TIM_CHANNEL_2,
        compareValue
    );
}


/* ================================================================
 * MOTOR FORWARD
 * ================================================================ */

void Motor_Forward(uint8_t pwm)
{
    /*
     * Motor A forward
     */

    HAL_GPIO_WritePin(
        AIN1_GPIO_Port,
        AIN1_Pin,
        GPIO_PIN_SET
    );

    HAL_GPIO_WritePin(
        AIN2_GPIO_Port,
        AIN2_Pin,
        GPIO_PIN_RESET
    );


    /*
     * Motor B forward
     */

    HAL_GPIO_WritePin(
        BIN1_GPIO_Port,
        BIN1_Pin,
        GPIO_PIN_SET
    );

    HAL_GPIO_WritePin(
        BIN2_GPIO_Port,
        BIN2_Pin,
        GPIO_PIN_RESET
    );


    /*
     * Enable motor driver.
     */

    HAL_GPIO_WritePin(
        STBY_GPIO_Port,
        STBY_Pin,
        GPIO_PIN_SET
    );


    Motor_Set_PWM(pwm);
}


/* ================================================================
 * MOTOR BACKWARD
 * ================================================================ */

void Motor_Backward(uint8_t pwm)
{
    /*
     * Motor A backward
     */

    HAL_GPIO_WritePin(
        AIN1_GPIO_Port,
        AIN1_Pin,
        GPIO_PIN_RESET
    );

    HAL_GPIO_WritePin(
        AIN2_GPIO_Port,
        AIN2_Pin,
        GPIO_PIN_SET
    );


    /*
     * Motor B backward
     */

    HAL_GPIO_WritePin(
        BIN1_GPIO_Port,
        BIN1_Pin,
        GPIO_PIN_RESET
    );

    HAL_GPIO_WritePin(
        BIN2_GPIO_Port,
        BIN2_Pin,
        GPIO_PIN_SET
    );


    /*
     * Enable motor driver.
     */

    HAL_GPIO_WritePin(
        STBY_GPIO_Port,
        STBY_Pin,
        GPIO_PIN_SET
    );


    Motor_Set_PWM(pwm);
}


/* ================================================================
 * MOTOR BRAKE
 * ================================================================ */

void Motor_Brake(void)
{
    /*
     * PWM full scale.
     */

    Motor_Set_PWM(
        PWM_MAX_VALUE
    );


    /*
     * TB6612FNG Short Brake Mode.
     */

    HAL_GPIO_WritePin(
        AIN1_GPIO_Port,
        AIN1_Pin,
        GPIO_PIN_SET
    );

    HAL_GPIO_WritePin(
        AIN2_GPIO_Port,
        AIN2_Pin,
        GPIO_PIN_SET
    );


    HAL_GPIO_WritePin(
        BIN1_GPIO_Port,
        BIN1_Pin,
        GPIO_PIN_SET
    );

    HAL_GPIO_WritePin(
        BIN2_GPIO_Port,
        BIN2_Pin,
        GPIO_PIN_SET
    );


    HAL_GPIO_WritePin(
        STBY_GPIO_Port,
        STBY_Pin,
        GPIO_PIN_SET
    );
}


/* ================================================================
 * MOTOR STOP
 * ================================================================ */

void Motor_Stop(void)
{
    /*
     * Remove PWM.
     */

    Motor_Set_PWM(0);


    /*
     * Set direction pins LOW.
     */

    HAL_GPIO_WritePin(
        AIN1_GPIO_Port,
        AIN1_Pin,
        GPIO_PIN_RESET
    );

    HAL_GPIO_WritePin(
        AIN2_GPIO_Port,
        AIN2_Pin,
        GPIO_PIN_RESET
    );


    HAL_GPIO_WritePin(
        BIN1_GPIO_Port,
        BIN1_Pin,
        GPIO_PIN_RESET
    );

    HAL_GPIO_WritePin(
        BIN2_GPIO_Port,
        BIN2_Pin,
        GPIO_PIN_RESET
    );


    /*
     * Disable motor driver.
     */

    HAL_GPIO_WritePin(
        STBY_GPIO_Port,
        STBY_Pin,
        GPIO_PIN_RESET
    );
}


/* ================================================================
 * CAN TIMEOUT CHECK
 * ================================================================ */

void Check_CAN_Timeout(void)
{
    if (
        (HAL_GetTick() -
         lastCANCommandTime)
        >
        CAN_TIMEOUT_MS
    )
    {
        Motor_Stop();
    }
}


/* USER CODE END 0 */


/**
  * @brief  The application entry point.
  * @retval int
  */

int main(void)
{

    /* USER CODE BEGIN 1 */

    /* USER CODE END 1 */


    /* MCU Configuration */

    HAL_Init();


    SystemClock_Config();


    /* Initialize all configured peripherals */

    MX_GPIO_Init();

    MX_CAN1_Init();

    MX_TIM3_Init();


    /* USER CODE BEGIN 2 */


    /*
     * Initial motor state.
     */

    motorCommand.direction =
        MOTOR_STOP;

    motorCommand.pwm =
        0;

    motorCommand.frequency =
        1000;


    /*
     * Start PWM channels.
     */

    HAL_TIM_PWM_Start(
        &htim3,
        TIM_CHANNEL_1
    );

    HAL_TIM_PWM_Start(
        &htim3,
        TIM_CHANNEL_2
    );


    /*
     * Stop motor during startup.
     */

    Motor_Stop();


    /*
     * Start CAN.
     */

    CAN_Start();


    /*
     * Start CAN timeout timer.
     */

    lastCANCommandTime =
        HAL_GetTick();


    /* USER CODE END 2 */


    /* Infinite loop */

    while (1)
    {

        /* USER CODE BEGIN WHILE */


        /*
         * Safety check:
         *
         * If ESP32 stops sending CAN
         * commands, stop the motor.
         */

        Check_CAN_Timeout();


        HAL_Delay(10);


        /* USER CODE END WHILE */


        /* USER CODE BEGIN 3 */

        /* USER CODE END 3 */

    }

}


/* USER CODE BEGIN 4 */

/* USER CODE END 4 */
