/* DriverLib Includes */
#include "driverlib.h"
/* Standard Includes */
#include <stdint.h>
#include "../inc/SysTick.h"
#include "../inc/Clock.h"
#include <math.h>

uint32_t Size;                  //Size of Samples
uint32_t I;                     //Sample Index
uint16_t c;
uint16_t cc;
float avgmax1;                  //Left audio
float avgmax1_old = 0;          //old data of avgmax1
float avgmax1_older = 0;        //old data of avgmax1_old
float avgmax2;                  //Right audio
float avgmax2_old = 0;          //old data of avgmax2
float avgmax2_older = 0;        //old data of avgmax2_old

int32_t INPUT_P6_0[2000];       //Digital input of left audio
int32_t INPUT_P6_1[2000];       //Digital input of right audio
float Real_INPUT_P6_0[2000];    //Analog input of left audio by conversion
float Real_INPUT_P6_1[2000];    //Analog input of right audio by coversion

float temp1[2000];              //Temporary array for digital filters
float temp2[2000];              //Temporary array for digital filters
float max1[20]= {0};            //Array of local maximum of left audio
float max2[20]= {0};            //Array of local maximum of right audio
float alpha;                    //Cutoff frequency for digital filters

#define FORWARD    1
#define BACKWARD   2
#define LEFT       3
#define RIGHT      4
#define STOP       5
#define ROTATE_180 6
uint8_t DIRECTION;
uint8_t OLD_DIRECTION = STOP;   //old data of DIRECTION

uint8_t MODE;
#define SAMPLING_MODE    1
#define RUNNING_MODE     2
#define PERIOD           100

/* Timer_A UpMode Configuration Parameter */
const Timer_A_UpModeConfig upConfig =
{
    TIMER_A_CLOCKSOURCE_SMCLK,              // SMCLK Clock Source 12MHz
    TIMER_A_CLOCKSOURCE_DIVIDER_12,         // SMCLK/12 = 1MHz Timer clock
    PERIOD,                                 // a period of 100 timer clocks => 10 KHz Frequency
    TIMER_A_TAIE_INTERRUPT_DISABLE,         // Disable Timer interrupt
    TIMER_A_CCIE_CCR0_INTERRUPT_ENABLE ,    // Enable CCR0 interrupt
    TIMER_A_DO_CLEAR                        // Clear value
};

/* Application Defines */
#define TIMER_PERIOD 15000  // 10 ms PWM Period
#define DUTY_CYCLE1 0
#define DUTY_CYCLE2 0

/* Timer_A UpDown Configuration Parameter */
Timer_A_UpDownModeConfig upDownConfig = {
    TIMER_A_CLOCKSOURCE_SMCLK,              // SMCLK Clock SOurce
    TIMER_A_CLOCKSOURCE_DIVIDER_4,          // SMCLK/1 = 1.5MHz
    TIMER_PERIOD,                           // 15000 period
    TIMER_A_TAIE_INTERRUPT_DISABLE,         // Disable Timer interrupt
    TIMER_A_CCIE_CCR0_INTERRUPT_DISABLE,    // Disable CCR0 interrupt
    TIMER_A_DO_CLEAR                        // Clear value
};

/* Timer_A Compare Configuration Parameter  (PWM3) */
Timer_A_CompareModeConfig compareConfig_PWM1 = {
    TIMER_A_CAPTURECOMPARE_REGISTER_1,          // Use CCR3
    TIMER_A_CAPTURECOMPARE_INTERRUPT_DISABLE,   // Disable CCR interrupt
    TIMER_A_OUTPUTMODE_TOGGLE_RESET,            // Toggle output but
    DUTY_CYCLE1
};

/* Timer_A Compare Configuration Parameter (PWM4) */
Timer_A_CompareModeConfig compareConfig_PWM2 = {
    TIMER_A_CAPTURECOMPARE_REGISTER_2,          // Use CCR4
    TIMER_A_CAPTURECOMPARE_INTERRUPT_DISABLE,   // Disable CCR interrupt
    TIMER_A_OUTPUTMODE_TOGGLE_RESET,            // Toggle output but
    DUTY_CYCLE2
};

void TimerA2_Init(void);
void PWM_Init12(void);
void PWM_duty1(uint16_t duty1, Timer_A_CompareModeConfig* data);
void PWM_duty2(uint16_t duty1, Timer_A_CompareModeConfig* data);
void MotorInit(void);
void motor_forward(uint16_t leftDuty, uint16_t rightDuty);
void motor_backward(uint16_t leftDuty, uint16_t rightDuty);
void motor_rotate180(uint16_t leftDuty, uint16_t rightDuty);
void motor_stop(void);
void ADC_Ch14Ch15_Init(void);

//////////////////////// MAIN FUNCTION /////////////////////////////////////

int main(void){
    Size=2000;          //2000 Samples
    I=Size-1;

    Clock_Init48MHz();  // Set Microcontroller Clock = 48 MHz
    PWM_Init12();
    SysTick_Init();     // Systick Configuration
    MotorInit();        // Motor Configuration

    GPIO_setAsOutputPin(GPIO_PORT_P6, GPIO_PIN4);   // Port 5 Configuration: make P6.4 out
    ADC_Ch14Ch15_Init();                            // Setup ADC for Channel A14 and A15
    TimerA2_Init();                                 // Timer A2 Configuration

    DIRECTION = FORWARD;
    MODE = SAMPLING_MODE;

    while(1){
    }
}

//////////////////////// FUNCTIONs /////////////////////////////////////

void TA2_0_IRQHandler(void){
    GPIO_toggleOutputOnPin(GPIO_PORT_P6, GPIO_PIN4);

    // IN SAMPLING MODE

    if(MODE == SAMPLING_MODE){
        ADC14_toggleConversionTrigger(); // ask ADC to get data
        while(ADC14_isBusy()){
        }

        INPUT_P6_1[I] = ADC14_getResult(ADC_MEM1);
        Real_INPUT_P6_1[I] = (INPUT_P6_1[I] * 3.3) / 16384;
        INPUT_P6_0[I] = ADC14_getResult(ADC_MEM0);
        Real_INPUT_P6_0[I] = (INPUT_P6_0[I] * 3.3) / 16384;

        if(I == 0){
            I = Size-1;
            MODE= RUNNING_MODE;


            //High pass filter
            alpha = 0.88836;        //200 Hz cutoff frequency
            temp1[0] = 0;           //make the DC offset to zero
            temp2[0] = 0;           //make the DC offset to zero
            for (c = 1; c < 2000; c++){
                temp1[c] = alpha * temp1[c-1] + alpha * (Real_INPUT_P6_0[c] - Real_INPUT_P6_0[c-1]);
                temp2[c] = alpha * temp2[c-1] + alpha * (Real_INPUT_P6_1[c] - Real_INPUT_P6_1[c-1]);
            }

            //Low pass filter
            alpha = 0.65337;        //3000 Hz cutoff frequency
            Real_INPUT_P6_0[0] = 0; //make the DC offset to zero
            Real_INPUT_P6_1[0] = 0; //make the DC offset to zero
            for (c = 1; c < 2000; c++){
                Real_INPUT_P6_0[c] = temp1[c];
                Real_INPUT_P6_1[c] = temp2[c];
            }
            for (c = 1; c < 2000; c++){
                Real_INPUT_P6_0[c] = Real_INPUT_P6_0[c-1] + alpha * (temp1[c] - Real_INPUT_P6_0[c-1]);
                Real_INPUT_P6_1[c] = Real_INPUT_P6_1[c-1] + alpha * (temp2[c] - Real_INPUT_P6_1[c-1]);
            }

            //Filtered Samples are stored back to Real_INPUT_P6_0[] and Real_INPUT_P6_1[].


            //Average Max for Real_INPUT_P6_0 and Real_INPUT_P6_1 (calculate by RMS)
            avgmax1 = 0;
            avgmax2 = 0;
            for (c = 0; c < 20; c++){
                max1[c]=0;
                max2[c]=0;
                //Find the local maximum every 100 samples
                for (cc = 100*c; cc < 100 + 100*c; cc++){
                    if (Real_INPUT_P6_0[cc] > max1[c]){
                        max1[c]  = Real_INPUT_P6_0[cc];
                    }
                    if (Real_INPUT_P6_1[cc] > max2[c]){
                        max2[c]  = Real_INPUT_P6_1[cc];
                    }
                }
                avgmax1 = avgmax1+max1[c]*max1[c]; //+ squared local maximum
                avgmax2 = avgmax2+max2[c]*max2[c]; //+ squared local maximum
            }
            avgmax1 = sqrt(avgmax1/20); //avgmax1 by RMS
            avgmax2 = sqrt(avgmax2/20); //avgmax2 by RMS

            if (avgmax1 > 0.15 || avgmax2 > 0.15){      //
                if (avgmax1 * 0.8 > avgmax2){           //Turn left if left audio has larger avgmax by 20%
                    DIRECTION = LEFT;
                } else if (avgmax2 * 0.8 > avgmax1){    //Turn right if right audio has larger avgmax by 20%
                    DIRECTION = RIGHT;
                } else {                                //Otherwise, go forward
                    DIRECTION = FORWARD;
                }
            }else{
                DIRECTION = STOP;
            }

            //After defining direction, compare the previous direction & avgmax's to do rotation.
            if ((DIRECTION == OLD_DIRECTION || DIRECTION == STOP) && OLD_DIRECTION != ROTATE_180){
                //Rotate if the previous data is larger than the current one by 30%
                if ((avgmax1_old * 0.8 > avgmax1 || avgmax2_old * 0.8 > avgmax2) && OLD_DIRECTION != STOP){
                    DIRECTION = ROTATE_180;
                //Rotate if the avgmax decreases by 3 times.
                } else if (DIRECTION != STOP && avgmax1_older * 0.9 > avgmax1_old && avgmax1_old * 0.9 > avgmax1){
                    DIRECTION = ROTATE_180;
                } else if (DIRECTION != STOP && avgmax2_older * 0.9 > avgmax2_old && avgmax2_old * 0.9 > avgmax2){
                    DIRECTION = ROTATE_180;
                }
            }

            //save data for comparing with the next one
            avgmax1_older = avgmax1_old;
            avgmax2_older = avgmax2_old;
            avgmax1_old = avgmax1;
            avgmax2_old = avgmax2;
            OLD_DIRECTION = DIRECTION;
        }

        else{
            I--;
        }
    }

    //IN RUNNING MODE

    if(MODE == RUNNING_MODE){
        uint16_t turn_speed = 9000;
        uint16_t turn_speed_slow = 4000;    //For Left & Right Directions
        int i;
        if(DIRECTION  == FORWARD){
            //Gradually increase the speed every 0.05 second
            for(i = 0; i < 10; i++){
                motor_forward(turn_speed*0.1*i ,turn_speed*0.1*i);
                SysTick_Wait10ms(5);
            }
            //Gradually decrease the speed every 0.05 second
            for(i = 10; i > 0; i--){
                motor_forward(turn_speed*0.1*i,turn_speed*0.1*i);
                SysTick_Wait10ms(5);
            }
        } else if (DIRECTION  == BACKWARD){
            //Gradually increase the speed every 0.05 second
            for(i = 0; i < 10; i++){
                motor_backward(turn_speed*0.1*i ,turn_speed*0.1*i);
                SysTick_Wait10ms(5);
            }
            //Gradually decrease the speed every 0.05 second
            for(i = 10; i > 0; i--){
                motor_backward(turn_speed*0.1*i,turn_speed*0.1*i);
                SysTick_Wait10ms(5);
            }
        } else if (DIRECTION  == LEFT){
            //Gradually increase the speed every 0.05 second
            for(i = 0; i < 10; i++){
                motor_forward(turn_speed_slow*0.1*i ,turn_speed*0.1*i); //Use turn_speed_slow on the left wheel
                SysTick_Wait10ms(5);
            }
            //Gradually decrease the speed every 0.05 second
            for(i = 10; i > 0; i--){
                motor_forward(turn_speed_slow*0.1*i,turn_speed*0.1*i);  //Use turn_speed_slow on the left wheel
                SysTick_Wait10ms(5);
            }
        } else if (DIRECTION  == RIGHT){
            //Gradually increase the speed every 0.05 second
            for(i = 0; i < 10; i++){
                motor_forward(turn_speed*0.1*i ,turn_speed_slow*0.1*i); //Use turn_speed_slow on the right wheel
                SysTick_Wait10ms(5);
            }
            //Gradually decrease the speed every 0.05 second
            for(i = 10; i > 0; i--){
                motor_forward(turn_speed*0.1*i,turn_speed_slow*0.1*i);  //Use turn_speed_slow on the right wheel
                SysTick_Wait10ms(5);
            }
        } else if (DIRECTION  == STOP){
            motor_stop();
            SysTick_Wait10ms(100);
        } else if (DIRECTION  == ROTATE_180){
            motor_rotate180(6500, 6500); //The exact speed for rotating 180 degree
            SysTick_Wait10ms(100);
        }
        MODE = SAMPLING_MODE;
        motor_stop();
        SysTick_Wait10ms(30);
    }
    Timer_A_clearCaptureCompareInterrupt(TIMER_A2_BASE,TIMER_A_CAPTURECOMPARE_REGISTER_0);
}

//////////////////////////////////////////////////////////////////////////////////////////

void TimerA2_Init(void){
    /* Configuring Timer_A1 for Up Mode */
    Timer_A_configureUpMode(TIMER_A2_BASE, &upConfig);
    /* Enabling interrupts and starting the timer */
    Interrupt_enableSleepOnIsrExit();
    Interrupt_enableInterrupt(INT_TA2_0);
    Timer_A_startCounter(TIMER_A2_BASE, TIMER_A_UP_MODE);
    /* Enabling MASTER interrupts */
    Interrupt_setPriority(INT_TA2_0, 0x20);
    Interrupt_enableMaster();
}

void PWM_Init12(void){
    /* Setting P2.4 and P2.5 and peripheral outputs for CCR */
    GPIO_setAsPeripheralModuleFunctionOutputPin(GPIO_PORT_P2,GPIO_PIN4 + GPIO_PIN5, GPIO_PRIMARY_MODULE_FUNCTION);

    /* Configuring Timer_A1 for UpDown Mode and starting */
    Timer_A_configureUpDownMode(TIMER_A0_BASE, &upDownConfig);
    Timer_A_startCounter(TIMER_A0_BASE, TIMER_A_UPDOWN_MODE);

    /* Initialize compare registers to generate PWM1 */
    Timer_A_initCompare(TIMER_A0_BASE, &compareConfig_PWM1);

    /* Initialize compare registers to generate PWM2 */
    Timer_A_initCompare(TIMER_A0_BASE, &compareConfig_PWM2);
}

void PWM_duty1(uint16_t duty1, Timer_A_CompareModeConfig* data){  // function definition{
    if(duty1 >= TIMER_PERIOD) return; // bad input
    data->compareValue = duty1; // access a struct member through a pointer using the -> operator
    /* Initialize compare registers to generate PWM1 */
    Timer_A_initCompare(TIMER_A0_BASE, &compareConfig_PWM1);
}

void PWM_duty2(uint16_t duty2, Timer_A_CompareModeConfig* data){  // function definition{
    if(duty2 >= TIMER_PERIOD) return; // bad input
    data->compareValue = duty2; // access a struct member through a pointer using the -> operator
    /* Initialize compare registers to generate PWM2 */
    Timer_A_initCompare(TIMER_A0_BASE, &compareConfig_PWM2);
}

void MotorInit(void){
    GPIO_setAsOutputPin(GPIO_PORT_P3, GPIO_PIN0|GPIO_PIN6);         // choose P3.0 and P3.6 as outputs
    GPIO_setAsOutputPin(GPIO_PORT_P3, GPIO_PIN5|GPIO_PIN7);         // choose P3.5 and P3.7 as outputs
}

void motor_forward(uint16_t leftDuty, uint16_t rightDuty){
    GPIO_setOutputLowOnPin( GPIO_PORT_P3, GPIO_PIN5|GPIO_PIN7);     // choose P3.5 and P3.7 Low
    GPIO_setOutputHighOnPin(GPIO_PORT_P3, GPIO_PIN0|GPIO_PIN6);     // choose P3.0 and P3.6 High
    PWM_duty1(rightDuty, &compareConfig_PWM1);
    PWM_duty2(leftDuty,  &compareConfig_PWM2);

}

void motor_backward(uint16_t leftDuty, uint16_t rightDuty){
    GPIO_setOutputHighOnPin( GPIO_PORT_P3, GPIO_PIN5|GPIO_PIN7);    // choose P3.5 and P3.7 High
    GPIO_setOutputHighOnPin(GPIO_PORT_P3, GPIO_PIN0|GPIO_PIN6);     // choose P3.0 and P3.6 High
    PWM_duty1(rightDuty, &compareConfig_PWM1);
    PWM_duty2(leftDuty,  &compareConfig_PWM2);
}

void motor_rotate180(uint16_t leftDuty, uint16_t rightDuty){
    GPIO_setOutputHighOnPin(GPIO_PORT_P3, GPIO_PIN7);               // choose P3.7 High
    GPIO_setOutputLowOnPin(GPIO_PORT_P3, GPIO_PIN5);                // choose P3.5 Low
    GPIO_setOutputHighOnPin(GPIO_PORT_P3, GPIO_PIN0|GPIO_PIN6);     // choose P3.0 and P3.6 High
    PWM_duty1(rightDuty, &compareConfig_PWM1);
    PWM_duty2(leftDuty,  &compareConfig_PWM2);
}

void motor_stop(void){
    PWM_duty1(0, &compareConfig_PWM1);
    PWM_duty2(0, &compareConfig_PWM2);
}

void ADC_Ch14Ch15_Init(void){
    /* Initializing ADC (MCLK/1/1) */
    ADC14_enableModule();
    ADC14_initModule(ADC_CLOCKSOURCE_MCLK, ADC_PREDIVIDER_1, ADC_DIVIDER_1,0);

    /* Configuring GPIOs for Analog In */
    GPIO_setAsPeripheralModuleFunctionInputPin(GPIO_PORT_P6,GPIO_PIN0 | GPIO_PIN1, GPIO_TERTIARY_MODULE_FUNCTION);

    /* Configuring ADC Memory (ADC_MEM0 - ADC_MEM1 (A14 - A15) */
    ADC14_configureMultiSequenceMode(ADC_MEM0, ADC_MEM1, false);
    ADC14_configureConversionMemory(ADC_MEM0, ADC_VREFPOS_AVCC_VREFNEG_VSS, ADC_INPUT_A14, false);
    ADC14_configureConversionMemory(ADC_MEM1, ADC_VREFPOS_AVCC_VREFNEG_VSS, ADC_INPUT_A15, false);

    /* Enabling the interrupt when a conversion on channel 1 (end of sequence)
    *  is complete and enabling conversions */
    ADC14_disableInterrupt(ADC_INT1);

    /* Enabling Interrupts */
    Interrupt_disableInterrupt(INT_ADC14);
    //  Interrupt_enableMaster();

    // Setting up the sample timer to automatically step through the sequence convert.
    ADC14_enableSampleTimer(ADC_AUTOMATIC_ITERATION);

    /* Triggering the start of the sample */
    ADC14_enableConversion();
}

///////////////////////////////////////END/////////////////////////////////////////////
