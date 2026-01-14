#include "serial_read.h"

uint8_t UserBuffer[32];
//For reading messages
bool commsRecieveCmp(const char* message) {
	return strcmp((char*) UserBuffer, message) == 0;
}
