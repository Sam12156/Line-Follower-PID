#include "msp.h"
#include "inc/Clock.h"
#include "inc/CortexM.h"
#include "inc/GPIO.h"
#include "inc/EUSCI_A0_UART.h"
#include "inc/Motor.h"
#include "inc/Timer_A1_Interrupt.h"
#include "inc/SysTick_Interrupt.h"
#include "inc/Reflectance_Sensor.h"
#include "inc/Print_Binary.h"


#define DEBUG_PRINT 1

#define DEBUG_PRINT_PERIOD_MS 100

#if DEBUG_PRINT
#include <stdio.h>
#endif

// Initialize constant PWM duty cycle values for the motors
#define PWM_NOMINAL 2500


// Base forward speed 
#define PWM_BASE  4000

// Upper limit for either wheel's duty cycle while following the line.
// Each wheel's command can range from -PWM_MAX (full reverse) to +PWM_MAX (full forward),
// so a large correction makes the inner wheel spin backward and the robot pivots.
// Kept low on purpose: the robot is missing its front ball caster, so hard braking
// from a higher speed makes it tip forward and throws off the line sensors.
#define PWM_MAX 7000

// Controller gains, written as fractions (NUM / DEN) so only integer math is used.
// The error is line_position, about -334 to +334 in units of 0.1 mm.
// Tuning: set KD_NUM = 0, raise KP until the robot follows but wobbles,
// then raise KD until the wobble dies out. Leave KI at 0 unless the robot
// consistently tracks to one side on straights.
#define KP_NUM 45
#define KP_DEN 1
#define KI_NUM 0
#define KI_DEN 30
#define KD_NUM 75
#define KD_DEN 1

// Limit on the accumulated error so the integral term cannot wind up
#define INTEGRAL_LIMIT 5000

// Error smoothing. 
#define ERROR_FILTER_DIV 1

// Softer steering for the smallest step off center.
#define CENTER_ZONE 50
#define CENTER_GAIN_NUM 1
#define CENTER_GAIN_DEN 2

// Lost-line handling 
#define LOST_LINE_ERROR 280


// When the line is lost, the robot pivots toward the side where an outer sensor last saw the line
// if that happened within this many samples (5 ms each, so 60 = ~300 ms); otherwise it is a dead end
#define LOST_LINE_MEMORY_SAMPLES 60

// Number of consecutive straight-ahead dead-end samples 
#define DEAD_END_STOP_SAMPLES 10

// Wheel speed ramp
#define RAMP_STEP_PER_MS 300
#define RAMP_ENABLE 1

// How often (in ms) the reflectance sensor is read and the PID runs.
#define SAMPLE_PERIOD_MS 5

// Initialize a global variable for Timer A1 to keep track of elapsed time in milliseconds
static uint32_t Timer_A1_ms_elapsed = 0;




// Number of consecutive 1111_1111b samples required before the T-intersection is accepted
#define T_INTERSECTION_SAMPLES 2

// Minimum time (in ms) to spin at the T-intersection before searching for the line again
#define TURN_AROUND_MIN_MS 900

// Latest data read from the reflectance sensor and its calculated position
// Written by Timer_A1_Periodic_Task and read by SysTick_Handler
static volatile uint8_t reflectance_data = 0;
static volatile int32_t line_position = 0;

// Number of consecutive samples that detected the T-intersection
static volatile uint8_t t_intersection_count = 0;

// Flag that is set once the robot has reached the T-intersection and turned around
static uint8_t t_intersection_explored = 0;

// Keeps track of how long the robot has been turning around in milliseconds
static uint32_t turn_around_ms_elapsed = 0;

// Set by Timer_A1_Periodic_Task when a new sensor sample is ready (every SAMPLE_PERIOD_MS),
// cleared by the PID controller once it has used that sample
static volatile uint8_t new_sample = 0;

// PID controller memory.
static int32_t pid_prev_error = 0;
static uint8_t pid_prev_valid = 0;
static int32_t pid_integral = 0;

// Filtered error
static int32_t filtered_error_x16 = 0;

// Side where the two outermost sensors on one side last saw the line (-1 = left, +1 = right, 0 = none yet)
static int8_t last_edge_side = 0;
static uint8_t samples_since_edge = 255;

// Consecutive samples where the line was lost straight ahead (a dead end)
static uint8_t dead_end_count = 0;


static volatile int32_t target_left_pwm = 0;
static volatile int32_t target_right_pwm = 0;
static volatile int32_t applied_left_pwm = 0;
static volatile int32_t applied_right_pwm = 0;

// States of the Line Follower FSM
typedef enum
{
    LINE_FOLLOW,
    TURN_AROUND,
    STOP
} Robot_State;

// Current state of the Line Follower FSM
static volatile Robot_State current_state = LINE_FOLLOW;

// Latest PID values, saved for the debug print
static volatile int32_t debug_error = 0;
static volatile int32_t debug_correction = 0;
static volatile int32_t debug_left_pwm = 0;
static volatile int32_t debug_right_pwm = 0;

// Set by Timer_A1_Periodic_Task every DEBUG_PRINT_PERIOD_MS, cleared by the main loop
static volatile uint8_t debug_print_ready = 0;

typedef enum
{
    CENTER              = 0b00011000,
    SLIGHT_LEFT_CENTER  = 0b00011100,
    SLIGHT_RIGHT_CENTER = 0b00111000,
    FAR_LEFT            = 0b00000001,
    FAR_RIGHT           = 0b10000000,
    LEFT_TURN           = 0b11111000,
    RIGHT_TURN          = 0b00011111,
    T_INTERSECTION      = 0b11111111,
    DEAD_END            = 0b00000000
} Line_Position;


void Detect_Line_Position(uint8_t reflectance_sensor_data)
{
    switch(reflectance_sensor_data)
    {
        case CENTER:
        {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_GREEN);
        }
        break;

        case SLIGHT_LEFT_CENTER:
        {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_YELLOW);
        }
        break;

        case SLIGHT_RIGHT_CENTER:
        {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_PINK);
        }
        break;

        case FAR_LEFT:
        {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_WHITE);
        }
        break;

        case FAR_RIGHT:
        {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_SKY_BLUE);
        }
        break;

        case LEFT_TURN:
        {
            LED1_Output(RED_LED_ON);
            LED2_Output(RGB_LED_WHITE);
        }
        break;

        case RIGHT_TURN:
        {
            LED1_Output(RED_LED_ON);
            LED2_Output(RGB_LED_SKY_BLUE);
        }
        break;

        case T_INTERSECTION:
        {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_BLUE);
        }
        break;

        case DEAD_END:
        {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_RED);
        }
        break;

        default:
        {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_OFF);
        }
    }
}


void Timer_A1_Periodic_Task(void)
{
    // Increment Timer_A1_ms_elapsed by 1 every time the Timer A1 periodic interrupt occurs
    Timer_A1_ms_elapsed++;

    // Tell the main loop it is time to print a debug line
    if ((Timer_A1_ms_elapsed % DEBUG_PRINT_PERIOD_MS) == 0)
    {
        debug_print_ready = 1;
    }

    // Start the process of reading the reflectance sensor array every SAMPLE_PERIOD_MS (i.e. 5, 10, 15, ...)
    if ((Timer_A1_ms_elapsed % SAMPLE_PERIOD_MS) == 0)
    {
        Reflectance_Sensor_Start();
    }

    // Finish reading the reflectance sensor sensor array after 1 ms (i.e. 6, 11, 16, ...)
    if ((Timer_A1_ms_elapsed % SAMPLE_PERIOD_MS) == 1)
    {
        uint8_t Reflectance_Sensor_Data = Reflectance_Sensor_End();
        Detect_Line_Position(Reflectance_Sensor_Data);

        reflectance_data = Reflectance_Sensor_Data;
        line_position = Reflectance_Sensor_Position(Reflectance_Sensor_Data);
        new_sample = 1;

        if (Reflectance_Sensor_Data == T_INTERSECTION)
        {
            if (t_intersection_count < T_INTERSECTION_SAMPLES)
            {
                t_intersection_count++;
            }
        }
        else
        {
            t_intersection_count = 0;
        }
    }
}


Robot_State Get_Next_Line_State(Robot_State state)
{
    if ((t_intersection_explored == 0) && (t_intersection_count >= T_INTERSECTION_SAMPLES))
    {
        t_intersection_explored = 1;
        turn_around_ms_elapsed = 0;
        return TURN_AROUND;
    }

    // Stop at the end of the track
    if ((t_intersection_explored == 1) && (dead_end_count >= DEAD_END_STOP_SAMPLES))
    {
        return STOP;
    }

    return state;
}


// Clamp a signed wheel command to the range [-PWM_MAX, PWM_MAX]
static int32_t Clamp_PWM(int32_t pwm)
{
    if (pwm < -PWM_MAX)
    {
        return -PWM_MAX;
    }
    if (pwm > PWM_MAX)
    {
        return PWM_MAX;
    }
    return pwm;
}


static void Motor_Drive_Signed(int32_t left_pwm, int32_t right_pwm)
{
    if ((left_pwm >= 0) && (right_pwm >= 0))
    {
        Motor_Forward((uint16_t)left_pwm, (uint16_t)right_pwm);
    }
    else if ((left_pwm < 0) && (right_pwm >= 0))
    {
        // Left wheel backward, right wheel forward
        Motor_Left((uint16_t)(-left_pwm), (uint16_t)right_pwm);
    }
    else if ((left_pwm >= 0) && (right_pwm < 0))
    {
        // Left wheel forward, right wheel backward
        Motor_Right((uint16_t)left_pwm, (uint16_t)(-right_pwm));
    }
    else
    {
        Motor_Backward((uint16_t)(-left_pwm), (uint16_t)(-right_pwm));
    }
}


// Set the wheel speeds to ramp toward 
static void Motor_Set_Target(int32_t left_pwm, int32_t right_pwm)
{
    target_left_pwm = left_pwm;
    target_right_pwm = right_pwm;
}


// Move a value toward a target by at most RAMP_STEP_PER_MS
static int32_t Ramp_Toward(int32_t current, int32_t target)
{
#if !RAMP_ENABLE
    (void)current;
    return target;
#else
    if (target > current + RAMP_STEP_PER_MS)
    {
        return current + RAMP_STEP_PER_MS;
    }
    if (target < current - RAMP_STEP_PER_MS)
    {
        return current - RAMP_STEP_PER_MS;
    }
    return target;
#endif
}


static void Motor_Ramp_Update(void)
{
    applied_left_pwm = Ramp_Toward(applied_left_pwm, target_left_pwm);
    applied_right_pwm = Ramp_Toward(applied_right_pwm, target_right_pwm);

    if ((applied_left_pwm == 0) && (applied_right_pwm == 0) &&
        (target_left_pwm == 0) && (target_right_pwm == 0))
    {
        Motor_Stop();
    }
    else
    {
        Motor_Drive_Signed(applied_left_pwm, applied_right_pwm);
    }
}


// Clear the PID controller's memory
static void PID_Reset(void)
{
    pid_prev_error = 0;
    pid_prev_valid = 0;
    pid_integral = 0;
    filtered_error_x16 = 0;
    last_edge_side = 0;
    samples_since_edge = 255;
    dead_end_count = 0;
}


static void Line_Follow_PID(void)
{
    if (!new_sample)
    {
        return;
    }
    new_sample = 0;

    int32_t error;

    // 1 when error comes from a real sensor reading
    uint8_t error_valid = (reflectance_data != DEAD_END);

    if (error_valid)
    {
        // Line visible: normal PID on the measured position
        error = line_position;
        dead_end_count = 0;

        // Remember when the line reaches the outer sensors on only one side
        uint8_t left_edge = (reflectance_data & 0xC0) && !(reflectance_data & 0x03);
        uint8_t right_edge = (reflectance_data & 0x03) && !(reflectance_data & 0xC0);

        if (left_edge)
        {
            last_edge_side = -1;
            samples_since_edge = 0;
        }
        else if (right_edge)
        {
            last_edge_side = 1;
            samples_since_edge = 0;
        }
        else if (samples_since_edge < 255)
        {
            samples_since_edge++;
        }
    }
    else if ((last_edge_side < 0) && (samples_since_edge <= LOST_LINE_MEMORY_SAMPLES))
    {
        // Line slid off the left side: pivot hard left
        error = -LOST_LINE_ERROR;
        dead_end_count = 0;
    }
    else if ((last_edge_side > 0) && (samples_since_edge <= LOST_LINE_MEMORY_SAMPLES))
    {
        // Line slid off the right side: pivot hard right
        error = LOST_LINE_ERROR;
        dead_end_count = 0;
    }
    else
    {
        // Line ended straight ahead 
        error = 0;
        if (dead_end_count < DEAD_END_STOP_SAMPLES)
        {
            dead_end_count++;
        }
    }


    int32_t derivative = 0;

    if (error_valid)
    {
        if (pid_prev_valid)
        {
            filtered_error_x16 += (error * 16 - filtered_error_x16) / ERROR_FILTER_DIV;
        }
        else
        {
            filtered_error_x16 = error * 16;
        }
        error = filtered_error_x16 / 16;

        pid_integral += error;
        if (pid_integral > INTEGRAL_LIMIT)
        {
            pid_integral = INTEGRAL_LIMIT;
        }
        else if (pid_integral < -INTEGRAL_LIMIT)
        {
            pid_integral = -INTEGRAL_LIMIT;
        }

        if (pid_prev_valid)
        {
            derivative = error - pid_prev_error;
        }
        pid_prev_error = error;
    }
    pid_prev_valid = error_valid;

    int32_t p_term = (KP_NUM * error) / KP_DEN;

    // Softer P on the first step off center 
    if ((error >= -CENTER_ZONE) && (error <= CENTER_ZONE))
    {
        p_term = (p_term * CENTER_GAIN_NUM) / CENTER_GAIN_DEN;
    }

    int32_t correction = p_term
                       + (KI_NUM * pid_integral) / KI_DEN
                       + (KD_NUM * derivative) / KD_DEN;

    int32_t left_pwm = Clamp_PWM(PWM_BASE + correction);
    int32_t right_pwm = Clamp_PWM(PWM_BASE - correction);

    debug_error = error;
    debug_correction = correction;
    debug_left_pwm = left_pwm;
    debug_right_pwm = right_pwm;

    // The ramp in SysTick_Handler moves the wheels toward these speeds
    Motor_Set_Target(left_pwm, right_pwm);
}


#if DEBUG_PRINT
// Print one line: sensor bits (leftmost sensor first), position, PID values, wheel PWM, and FSM state
static void Debug_Print_Status(void)
{
    // Take a snapshot so all values on the line come from the same moment
    DisableInterrupts();
    uint8_t data = reflectance_data;
    int32_t position = line_position;
    int32_t error = debug_error;
    int32_t correction = debug_correction;
    int32_t left_pwm = debug_left_pwm;
    int32_t right_pwm = debug_right_pwm;
    int32_t out_left = applied_left_pwm;
    int32_t out_right = applied_right_pwm;
    Robot_State state = current_state;
    EnableInterrupts();

    static const char *state_names[] = {"LINE_FOLLOW", "TURN_AROUND", "STOP"};
    const char *state_name = (state <= STOP) ? state_names[state] : "UNKNOWN";

    char bits[9];
    for (int i = 0; i < 8; i++)
    {
        bits[i] = (data & (0x80 >> i)) ? '1' : '0';
    }
    bits[8] = '\0';

    // L/R = what the PID asked for, outL/outR = what the motors are getting after the ramp
    printf("data=%s pos=%4ld err=%4ld corr=%6ld L=%5ld R=%5ld outL=%5ld outR=%5ld state=%s\r\n",
           bits, (long)position, (long)error, (long)correction,
           (long)left_pwm, (long)right_pwm, (long)out_left, (long)out_right, state_name);
}
#endif


void SysTick_Handler(void)
{
    switch(current_state)
    {
        case LINE_FOLLOW:
        {
            Line_Follow_PID();
            current_state = Get_Next_Line_State(current_state);
        }
        break;

        case TURN_AROUND:
        {
            // Spin right in place: left wheel forward, right wheel backward
            Motor_Set_Target(4000, -4000);//Motor_Set_Target(PWM_NOMINAL, -PWM_NOMINAL);
            turn_around_ms_elapsed++;

            if ((turn_around_ms_elapsed >= TURN_AROUND_MIN_MS) &&
                (line_position > -47) && (line_position < 47))
            {
                // Start the controller fresh so the first derivative term doesn't spike
                PID_Reset();
                current_state = LINE_FOLLOW;
            }
        }
        break;

        case STOP:
        {
            // Ramp down to 0; Motor_Ramp_Update disables the motors once stopped
            Motor_Set_Target(0, 0);
        }
        break;

        default:
        {
            Motor_Set_Target(0, 0);
            current_state = STOP;
        }
    }

    // Apply the ramp every 1 ms
    Motor_Ramp_Update();
}

int main(void)
{
    // Ensure that interrupts are disabled during initialization
    DisableInterrupts();

    // Initialize the 48 MHz Clock
    Clock_Init48MHz();

    // Initialize the built-in red LED and the RGB LED on the MSP432 microcontroller
    LED1_Init();
    LED2_Init();

    // Initialize the EUSCI_A0_UART module
    EUSCI_A0_UART_Init_Printf();

    // Initialize the 8-Channel QTRX Reflectance Sensor Array module
    Reflectance_Sensor_Init();

    // Initialize the DC motors
    Motor_Init();

    // Initialize the SysTick timer to generate periodic interrupts every 1 ms
    SysTick_Interrupt_Init(SYSTICK_INT_NUM_CLK_CYCLES, SYSTICK_INT_PRIORITY);

    // Initialize Timer A1 periodic interrupts every 1 ms
    Timer_A1_Interrupt_Init(&Timer_A1_Periodic_Task, TIMER_A1_INT_CCR0_VALUE);

    // Enable the interrupts used by the modules
    EnableInterrupts();


    while(1)
    {
#if DEBUG_PRINT
        if (debug_print_ready)
        {
            debug_print_ready = 0;
            Debug_Print_Status();
        }
#endif
    }
}
