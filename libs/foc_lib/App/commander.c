/*
 * commander.c
 *
 *  Created on: Nov 11, 2025
 *      Author: Milosz Adamek
 */

#include "commander.h"
#include "controller_config.h"
#include "node_profiles.h"
#include "motor_control.h"
#include "motor_control_faults.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>
#include <ctype.h>

static UART_HandleTypeDef* cmd_huart;

#define UART_RX_BUFFER_SIZE 64
static uint8_t g_uart_rx_buffer[UART_RX_BUFFER_SIZE];
static uint8_t g_uart_rx_char;
static volatile uint8_t g_uart_rx_index = 0;
static volatile bool g_new_command_flag = false;

static void process_command(char* cmd);

typedef struct {
    uint16_t        id;
    CAN_ParamType_t type;
    const char     *cli_name;
} SlaveCliParam_t;

static const SlaveCliParam_t s_cli_params[] = {
#define X(name, id, field, vtype, dflag, minv, maxv, cli) { (uint16_t)(id), (vtype), (cli) },
    FOC_PARAM_LIST(X)
#undef X
};

static bool prv_streq_nocase(const char *a, const char *b)
{
    if (a == NULL || b == NULL) return false;
    while (*a && *b) {
        if (tolower((unsigned char)*a) != tolower((unsigned char)*b)) return false;
        a++;
        b++;
    }
    return (*a == '\0' && *b == '\0');
}

static const SlaveCliParam_t *prv_find_cli_param(const char *token)
{
    if (token == NULL) return NULL;

    if (isdigit((unsigned char)token[0])) {
        uint16_t id = (uint16_t)strtoul(token, NULL, 0);
        for (size_t i = 0; i < sizeof(s_cli_params) / sizeof(s_cli_params[0]); i++) {
            if (s_cli_params[i].id == id) {
                return &s_cli_params[i];
            }
        }
        return NULL;
    }

    for (size_t i = 0; i < sizeof(s_cli_params) / sizeof(s_cli_params[0]); i++) {
        if (prv_streq_nocase(s_cli_params[i].cli_name, token)) {
            return &s_cli_params[i];
        }
    }
    return NULL;
}

static void prv_print_all_params(void)
{
    printf("Parameters (use name or hex ID):\r\n");
    for (size_t i = 0; i < sizeof(s_cli_params) / sizeof(s_cli_params[0]); i++) {
        const char *tstr = (s_cli_params[i].type == CAN_PARAM_FLOAT) ? "float" :
                           (s_cli_params[i].type == CAN_PARAM_BOOL)  ? "bool"  : "u32";
        printf("  0x%04X  %-20s (%s)\r\n",
               (unsigned int)s_cli_params[i].id,
               s_cli_params[i].cli_name,
               tstr);
    }
}

static void prv_print_all_profiles(void)
{
    size_t count = 0;
    const NodeProfileEntry_t *profiles = NodeProfiles_GetAll(&count);
    printf("Available profiles:\r\n");
    for (size_t i = 0; i < count; i++) {
        const ControllerConfig_t *cfg = profiles[i].config;
        printf("  %-10s (poles: %u, I_lim: %.1f A) [%s]\r\n",
               profiles[i].cli_name,
               (unsigned int)cfg->motor.pole_pairs,
               cfg->limits.current_limit_A,
               cfg->name ? cfg->name : "");
    }
}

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
    printf(" G <name|hex|list>		(Get Param, e.g., G kp_iq or G 0x0202)\r\n");
    printf(" M <name|hex> <val>		(Set Param + Apply, e.g., M kp_iq 0.35)\r\n");
    printf(" U <profile|list>		(Load Profile to RAM + Apply)\r\n");
    printf(" S               		(Save Full Config to Flash)\r\n");
    printf(" D               		(Load Default Config & Erase Flash)\r\n");
    printf(" step <d|q> <A> [ms] [csv] (10kHz Current Step Response; 'step csv' dumps last)\r\n");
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

    char* args = strtok(NULL, ""); // Pobierz resztę stringa jako argumenty

    if (prv_streq_nocase(command_token, "step")) {
        char *tok1 = strtok(args, " ");
        if (tok1 == NULL) {
            printf("Usage:\r\n");
            printf("  step d <A> [ms] [csv]  (Id step - rotor stays still, safest for PI tuning)\r\n");
            printf("  step q <A> [ms] [csv]  (Iq step - produces torque!)\r\n");
            printf("  step csv               (Dump last captured 10kHz buffer as CSV)\r\n");
            return;
        }
        if (prv_streq_nocase(tok1, "csv")) {
            MotorStepTest_PrintCSV();
            return;
        }

        StepAxis_t axis;
        if (prv_streq_nocase(tok1, "d") || prv_streq_nocase(tok1, "id")) {
            axis = STEP_AXIS_ID;
        } else if (prv_streq_nocase(tok1, "q") || prv_streq_nocase(tok1, "iq")) {
            axis = STEP_AXIS_IQ;
        } else {
            printf("Error: Unknown axis '%s' (use 'd', 'q', or 'csv')\r\n", tok1);
            return;
        }

        char *tok_amp = strtok(NULL, " ");
        if (tok_amp == NULL) {
            printf("Error: Missing current amplitude (e.g., 'step d 5' or 'step d 5 15 csv')\r\n");
            return;
        }
        float amp = (float)atof(tok_amp);
        uint16_t duration_ms = 15U;
        bool dump_csv = false;

        char *opt = strtok(NULL, " ");
        while (opt != NULL) {
            if (prv_streq_nocase(opt, "csv")) {
                dump_csv = true;
            } else {
                int ms = atoi(opt);
                if (ms > 0) {
                    duration_ms = (uint16_t)ms;
                }
            }
            opt = strtok(NULL, " ");
        }

        MotorControl_RunStepTest(axis, amp, duration_ms, dump_csv);
        return;
    }

    char command_char = command_token[0];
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
        case 'G': // Get parameter
		case 'g': {
			char *param_tok = strtok(args, " ");
			if (param_tok == NULL || prv_streq_nocase(param_tok, "list")) {
				prv_print_all_params();
				break;
			}
			const SlaveCliParam_t *p = prv_find_cli_param(param_tok);
			if (p == NULL) {
				printf("Error: Unknown param '%s' (type 'G list')\r\n", param_tok);
				break;
			}
			uint8_t out_type = 0;
			uint8_t raw[4] = {0};
			uint8_t st = ControllerConfig_GetParam(p->id, &out_type, raw);
			if (st != (uint8_t)CAN_PARAM_OK) {
				printf("CMD: Get %s (0x%04X) -> %s\r\n", p->cli_name, (unsigned int)p->id, CAN_ParamStatusToStr(st));
				break;
			}
			if (out_type == (uint8_t)CAN_PARAM_FLOAT) {
				float fval = 0.0f;
				memcpy(&fval, raw, sizeof(float));
				printf("%s (0x%04X) = %.5f\r\n", p->cli_name, (unsigned int)p->id, fval);
			} else if (out_type == (uint8_t)CAN_PARAM_BOOL) {
				printf("%s (0x%04X) = %u\r\n", p->cli_name, (unsigned int)p->id, (unsigned int)(raw[0] != 0));
			} else {
				uint32_t uval = 0;
				memcpy(&uval, raw, sizeof(uint32_t));
				printf("%s (0x%04X) = %lu\r\n", p->cli_name, (unsigned int)p->id, (unsigned long)uval);
			}
			break;
		}
        case 'M': // Modify parameter + Apply
		case 'm': {
			char *param_tok = strtok(args, " ");
			char *val_tok   = strtok(NULL, " ");
			if (param_tok == NULL || val_tok == NULL) {
				printf("Error: Usage: M <name|hex> <val> (type 'G list' for names)\r\n");
				break;
			}
			const SlaveCliParam_t *p = prv_find_cli_param(param_tok);
			if (p == NULL) {
				printf("Error: Unknown param '%s' (type 'G list')\r\n", param_tok);
				break;
			}
			uint8_t raw[4] = {0};
			if (p->type == CAN_PARAM_FLOAT) {
				float fval = (float)atof(val_tok);
				memcpy(raw, &fval, sizeof(float));
				uint8_t st = MotorControl_SetParamAndApply(p->id, (uint8_t)CAN_PARAM_FLOAT, raw);
				printf("CMD: Set %s (0x%04X) = %.5f -> %s\r\n", p->cli_name, (unsigned int)p->id, fval, CAN_ParamStatusToStr(st));
			} else if (p->type == CAN_PARAM_BOOL) {
				bool bval = (atoi(val_tok) != 0);
				raw[0] = bval ? 1U : 0U;
				uint8_t st = MotorControl_SetParamAndApply(p->id, (uint8_t)CAN_PARAM_BOOL, raw);
				printf("CMD: Set %s (0x%04X) = %u -> %s\r\n", p->cli_name, (unsigned int)p->id, bval ? 1U : 0U, CAN_ParamStatusToStr(st));
			} else {
				uint32_t uval = (uint32_t)strtoul(val_tok, NULL, 0);
				memcpy(raw, &uval, sizeof(uint32_t));
				uint8_t st = MotorControl_SetParamAndApply(p->id, (uint8_t)CAN_PARAM_UINT32, raw);
				printf("CMD: Set %s (0x%04X) = %lu -> %s\r\n", p->cli_name, (unsigned int)p->id, (unsigned long)uval, CAN_ParamStatusToStr(st));
			}
			break;
		}
        case 'U': // Load profile into RAM + Apply
		case 'u': {
			char *prof_tok = strtok(args, " ");
			if (prof_tok == NULL || prv_streq_nocase(prof_tok, "list")) {
				prv_print_all_profiles();
				printf("Usage: U <profile_name> (loads to RAM; use 'S' to save to Flash)\r\n");
				break;
			}
			const ControllerConfig_t *profile = NodeProfiles_FindByName(prof_tok);
			if (profile == NULL) {
				printf("Error: Unknown profile '%s'\r\n", prof_tok);
				prv_print_all_profiles();
				break;
			}
			uint8_t st = MotorControl_LoadProfileRAM(profile);
			printf("CMD: LoadProfile '%s' -> %s\r\n", prof_tok, CAN_ParamStatusToStr(st));
			if (st == (uint8_t)CAN_PARAM_OK) {
				ControllerConfig_Print();
			}
			break;
		}
        case 'S': // Save full config to Flash
		case 's': {
			uint8_t st = MotorControl_SaveConfig();
			printf("CMD: SaveConfig -> %s\r\n", CAN_ParamStatusToStr(st));
			break;
		}
        case 'D': // Load default config & erase Flash
		case 'd': {
			uint8_t st = MotorControl_LoadDefaultConfig();
			printf("CMD: LoadDefaultConfig -> %s\r\n", CAN_ParamStatusToStr(st));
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
