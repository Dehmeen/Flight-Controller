#include "motor.h"

uint32_t GET_CLOCK_FREQUENCY(TIM_HandleTypeDef *htim)
{
    uint32_t pclk;
    uint32_t timer_clock;

    if (htim->Instance == TIM1 ||
        htim->Instance == TIM9 ||
        htim->Instance == TIM10 ||
        htim->Instance == TIM11)
    {
        pclk = HAL_RCC_GetPCLK2Freq();

        if ((RCC->CFGR & RCC_CFGR_PPRE2) != RCC_HCLK_DIV1)
            timer_clock = 2 * pclk;
        else
            timer_clock = pclk;
    }
    else
    {
        pclk = HAL_RCC_GetPCLK1Freq();

        if ((RCC->CFGR & RCC_CFGR_PPRE1) != RCC_HCLK_DIV1)
            timer_clock = 2 * pclk;
        else
            timer_clock = pclk;
    }

    return timer_clock;
}


void Motor_Set_CCR(Motor_HandleTypeDef *Motor, float TimePulse_Width )
{
	// Computing the CCR
 	int32_t Ccr = Motor->F_PSC * TimePulse_Width;
 	if (Ccr < 0) Ccr = 0;
 	else if (Ccr > MAX_CCR) Ccr = MAX_CCR;

 	__HAL_TIM_SET_COMPARE(Motor->htim, Motor->Channel, Ccr);
	return;
}

/* Initialization of Motor Instance
* @Param Esc Pointer to Esc Instance
* @Param Tim Pointer to Timer Instace
* @Param Channel Used Channel of the Timer
* @Param T Max Maximum TimePulse Width such that The speed Reaches the Maximum Speed and Saturates in sec
* @Param T Start I n f e r i o r Bound of TimePulse Width working Interval in sec
* @Param T End Superior Bound of TimePulse Width working Interval in sec
*/
void Motor_Init( Motor_HandleTypeDef *Motor, TIM_HandleTypeDef *htim, uint32_t Channel)
{
	// Instance Initialisation
	Motor->htim = htim;
	Motor->Channel = Channel;
    Motor->F_PSC = GET_CLOCK_FREQUENCY(htim)/(htim->Init.Prescaler + 1)/(1000000U); // should always be 24MHz


    // Initialisation of PWM
    HAL_TIM_PWM_Start(htim, Channel);
	return;
}


/*
37 void ESC Set RPM( ESC HandleTypeDef *Esc, float Rpm) {
38Linear Mapping between angular speed and width of the pmw wave */
//39
//40 // Calculate and Bound Time Pulse Width
/*float T = Rpm*Esc−>RPM TO PULSE WIDTH;
44

42 i f (T < Esc−>TimePulse Start Width ) T = Esc−>TimePulse Start Width ;
43 else i f (T > Esc−>TimePulse End Width ) T = Esc−>TimePulse End Width ;
44
45 Esc−>TimePulse = T;
46 //Setting the CCR register to the mapped value of RPM
47 ESC Set CCR(Esc, T ) ;
48 return ;
49 }*/
