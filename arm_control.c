#include <xc.h>
#include <pic16f15224.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>

#include "arm_control.h"
#include "pwm_funcs.h"
#include "uart.h"

void arm_setup()
{
    arm_state = ARM_RETRACTED;
    check = 0;
    arm_comm_state = IDLE_STATE;
    new_state = 0;

    arm1_current_value = 50;
    arm2_current_value = 50;
    arm1_desired_value = 50;
    arm2_desired_value = 50;

    RC1 = 0;
    RC2 = 0;
    RC1PPS = 0x00;  // C1 source is Latch C1
    RC2PPS = 0x00;  // C2 source is Latch C2
    TRISC1 = 0;     // C1 is set to output
    TRISC2 = 0;     // C2 is set to output

    setup_timer();
    setup_pwm(1);
    setup_pwm(2);
    
    set_pwm_duty_cycle(1, arm1_current_value);
    set_pwm_duty_cycle(2, arm2_current_value);
}

void arm_send_error(uint8_t error_no)
{
    uint8_t return_data[4];
    return_data[0] = uart_get_address();
    return_data[1] = error_no;

    uart_send_frame(PI_ADDRESS, return_data, 2);
    arm_reset_status();
}

void arm_send_status(void)
{
    uint8_t return_data[4];

    return_data[0] = uart_get_address();
    return_data[1] = arm1_desired_value;
    return_data[2] = arm2_desired_value;
    return_data[3] = check;

    uart_send_frame(PI_ADDRESS, return_data, 4);
    arm_reset_status();
}

void arm_reset_status(void)
{
    check = 0;
    uart_reset();
}

/*
    Arm frame:
    Byte    |   Name
    1       |   Arm 1 value
    2       |   Arm 2 value
    3       |   Check

    Values can be 1-99
    Value of 110 says to ignore that and leave the current

*/

void arm_receive_uart_frame()
{
    if (frame_index == FRAME_ARM)
    {
        uint8_t arm_message = frame[0];

        uint8_t arm1_request = frame[0],
                arm2_request = frame[1],
                values_validated = 0;
        
                
        check        = frame[2];

        if ((arm1_request ^ arm2_request) == check)
        {
            // Data is valid from the RPi

            if ((arm1_request > 0) & (arm1_request < 100))
            {
                // Arm1 data is in valid range
                values_validated += 1;
            }
            else if (arm1_request == 110)
            {
                // Not requesting to change the arm1 value
                values_validated += 4;
            }

            if ((arm2_request > 0) & (arm2_request < 100))
            {
                // Arm2 data is in valid range
                values_validated += 2;
            }
            else if (arm2_request == 111)
            {
                // Not requesting to change the arm2 value
                values_validated += 8;
            }

            switch (values_validated)
            {
                case 3:
                    // Update both arm values
                    arm1_desired_value = arm1_request;
                    arm2_desired_value = arm2_request;
                    arm_send_status();
                    break;

                case 9:
                    // Update only arm1
                    arm1_desired_value = arm1_request;
                    arm_send_status();
                    break;

                case 6:
                    // Update only arm2
                    arm2_desired_value = arm2_request;
                    arm_send_status();
                    break;

                case 12:
                    // Update nothing, just send status
                    arm_send_status();
                    break;


                default:
                    // Bad values were sent
                    arm_send_error(BAD_DATA);
                    break;
            }
        }
        else
        {
            // Bad check value
            arm_send_error(BAD_DATA);
        }

        
    }
    else
    {
        // Not neough data bytes
        arm_send_error(MISSING_DATA);
    }
}


/*
 
 Gripper open: 45%
 Gripper close: 80%
 
 main arm idle
 * ch1 65
 * ch2 20
 * 
 main arm extended
 * ch1 tbd  poss: 25
 * ch2 tbd poss: 50
 
 * ch2 to 30 then change ch1
 * upper arm            lower arm
 
 * 
 * limitations
 * extended
 * ch1 25
  ch2 50
 * 
 * retracted
 * ch1 
 * ch2 
 */