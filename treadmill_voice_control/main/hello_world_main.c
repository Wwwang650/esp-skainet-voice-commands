#include <stdio.h>
#include <string.h>
#include <ctype.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

typedef enum {
    CMD_START, 
    CMD_STOP,
    CMD_SPEED_UP,
    CMD_SPEED_DOWN,
    CMD_INCLINE_UP,
    CMD_INCLINE_DOWN,
    CMD_INVALID
} treadmill_command_t;

treadmill_command_t recognize_command(const char *input) {
    if (strcmp(input, "start") == 0) {
        return CMD_START;
    } else if (strcmp(input, "stop") == 0) {
        return CMD_STOP;
    } else if (strcmp(input, "speed up") == 0) {
        return CMD_SPEED_UP;
    } else if (strcmp(input, "speed down") == 0) {
        return CMD_SPEED_DOWN;
    } else if (strcmp(input, "incline up") == 0) {
        return CMD_INCLINE_UP;
    } else if (strcmp(input, "incline down") == 0) {
        return CMD_INCLINE_DOWN;
    } else {
        return CMD_INVALID;
    }
}

void execute_command(treadmill_command_t command) {
    switch (command) {
        case CMD_START:
            printf("Treadmill started.\n");
            break;
        case CMD_STOP:
            printf("Treadmill stopped.\n");
            break;
        case CMD_SPEED_UP:
            printf("Speed increased.\n");
            break;
        case CMD_SPEED_DOWN:
            printf("Speed decreased.\n");
            break;
        case CMD_INCLINE_UP:
            printf("Incline increased.\n");
            break;
        case CMD_INCLINE_DOWN:
            printf("Incline decreased.\n");
            break;
        default:
            printf("Invalid command.\n");
            break;
    }
}






void app_main(void)
{
    char input[64];
    int index = 0;
    int c;

    printf("\nTREADMILL CONTROL PROTOTYPE\n");
    printf("Available commands:\n");
    printf("start, stop, speed up, speed down, incline up, incline down\n\n");

    printf("Enter command: ");
    fflush(stdout);

    while (1) {
        c = getchar();

        if (c == EOF) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        // Process the command when Enter is pressed
        if (c == '\n' || c == '\r') {

            if (index > 0) {
                input[index] = '\0';

                treadmill_command_t command =
                    recognize_command(input);

                printf("\n");
                execute_command(command);

                index = 0;

                printf("\nEnter command: ");
                fflush(stdout);
            }

        } else if (c == '\b' || c == 127) {
            // Handle Backspace
            if (index > 0) {
                index--;
            }

      } else if (index < sizeof(input) - 1) {
    input[index++] = (char)tolower((unsigned char)c);

    // Display each character as it is received
    putchar(c);
    fflush(stdout);
}
    }
}
