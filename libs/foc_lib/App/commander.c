/*
 * commander.c
 *
 *  Created on: Nov 11, 2025
 *      Author: Milosz Adamek
 */

#include "commander.h"
#include "controller_config.h"
#include "motor_control.h"
#include "motor_control_faults.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>

static UART_HandleTypeDef* cmd_huart;

#define UART_RX_BUFFER_SIZE 64
static uint8_t g_uart_rx_buffer[UART_RX_BUFFER_SIZE];
static uint8_t g_uart_rx_char;
static volatile uint8_t g_uart_rx_index = 0;
static volatile bool g_new_command_flag = false;

static void process_command(char* cmd);

void Commander_Init(BoardHandleTypeDef* board) {
    if (board == NULL) {
        Error_Handler();
    }
    cmd_huart = board->huart_com;

    HAL_UART_Receive_IT(cmd_huart, &g_uart_rx_char, 1);

    printf("\r\n--- Commander ---\r\n");
    printf("Commands:\r\n");
    printf(" X               		(Start Motor / Closed Loop)\r\n");
    printf(" B               		(Stop Motor / Idle)\r\n");
    printf(" A               		(Align / Calibrate Sensor)\r\n");
    printf(" V <velocity>    		(RPM)\r\n");
    printf(" T <torque>      		(Amps)\r\n");
    printf(" P <position>    		(Radians)\r\n");
    printf(" F      		        (Faults)\r\n");
    printf(" R               		(Reboot Slave)\r\n");
	printf(" C               		(Clear Faults)\r\n");
	printf(" L <speed> <torque>		(Set Limits (rpm, A))\r\n");
    printf(" I               		(Print Active Config)\r\n");
    printf(" S               		(Save Full Config to Flash)\r\n");
    printf(" D               		(Load Default Config & Erase Flash)\r\n");
    printf("> ");
}

void Commander_Process(void) {
    if (g_new_command_flag) {
        g_new_command_flag = false;

        g_uart_rx_buffer[g_uart_rx_index] = '\0';
        process_command((char*)g_uart_rx_buffer);

        g_uart_rx_index = 0;
        memset(g_uart_rx_buffer, 0, UART_RX_BUFFER_SIZE);

        printf("> ");
    }
}

static void process_command(char* cmd) {
    char* command_token = strtok(cmd, " ");

    if (command_token == NULL) {
        return;
    }

    char command_char = command_token[0];
	char* args = strtok(NULL, ""); // Pobierz resztę stringa jako argumenty
	switch(command_char){
		case 'P':
		case 'p': {
			float position = atof(args);
			printf("CMD: Set Position -> %.2f rad\r\n", position);
			MotorControl_SetPosition(position);
			break;
		}
		case 'V':
		case 'v': {
			float velocity = atof(args);
			printf("CMD: Set Velocity -> %.2f RPM\r\n", velocity);
			MotorControl_SetSpeed(velocity);
			break;
		}
		case 'T':
		case 't': {
			float torque = atof(args);
			printf("CMD: Set Torque -> %.2f A\r\n", torque);
			MotorControl_SetTorque_Iq(torque);
			break;
		}
		case 'R':
		case 'r': {
			printf("CMD: Reboot\r\n");
			MotorControl_Reboot();
			break;
		}
		case 'X': // Start Motor
		case 'x': {
			printf("CMD: Start\r\n");
			MotorControl_Start();
			break;
		}
		case 'B': // Stop Motor
		case 'b': {
			printf("CMD: Stop\r\n");
			MotorControl_Stop();
			break;
		}
		case 'A': // Align / Calibrate sensor
		case 'a': {
			printf("CMD: Calibration / Alignment\r\n");
			MotorControl_RequestCalibration();
			break;
		}
        case 'F': // Print faults
		case 'f': {
			printf("CMD: Faults\r\n");
			MotorControl_CheckFaults();
			break;
		}
		case 'L': // Set limits
		case 'l': {
			float speed_limit = atof(strtok(args, " "));
			float torque_limit = atof(strtok(NULL, " "));
			printf("CMD: Set limits\r\n");
			MotorControl_SetSpeedLimit(speed_limit);
			MotorControl_SetTorqueLimit_A(torque_limit);
			break;
		}
        case 'C': // Clear faults
		case 'c': {
			printf("CMD: Clear faults\r\n");
			MotorControl_ClearFaults();
			break;
		}
        case 'I': // Print active config
		case 'i': {
			ControllerConfig_Print();
			break;
		}
        case 'S': // Save full config to Flash
		case 's': {
			uint8_t st = MotorControl_SaveConfig();
			printf("CMD: SaveConfig -> status=%u\r\n", (unsigned int)st);
			break;
		}
        case 'D': // Load default config & erase Flash
		case 'd': {
			uint8_t st = MotorControl_LoadDefaultConfig();
			printf("CMD: LoadDefaultConfig -> status=%u\r\n", (unsigned int)st);
			break;
		}
		default:
			printf("Error: Unknown command '%c'\r\n", command_char);
			break;
	 }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == cmd_huart->Instance) {
        if (g_uart_rx_char == '\r' || g_uart_rx_char == '\n') {
            printf("\r\n");
            if (g_uart_rx_index > 0) {
                g_new_command_flag = true;
            } else {
                printf("> ");
            }
        }
        else if (g_uart_rx_char == '\b' || g_uart_rx_char == 127) {
            if (g_uart_rx_index > 0) {
                g_uart_rx_index--;
                printf("\b \b");
            }
        }
        else if (g_uart_rx_index < UART_RX_BUFFER_SIZE - 1) {
            g_uart_rx_buffer[g_uart_rx_index++] = g_uart_rx_char;
            printf("%c", g_uart_rx_char);
        }

        // Ponownie włącz nasłuchiwanie
        HAL_UART_Receive_IT(cmd_huart, &g_uart_rx_char, 1);
    }
}
