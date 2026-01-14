#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>

#ifndef SERIAL_READ_H
#define SERIAL_READ_H

extern uint8_t UserBuffer[32];

//Function takes input string and compares it to the userbuffer
//NOTE: INPUT STRING CAN BE NO LONGER THAN 32 CHARACTERS
bool commsRecieveCmp(const char* message);

#endif
