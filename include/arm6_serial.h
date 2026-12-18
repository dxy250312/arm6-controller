#ifndef ARM6_SERIAL_H
#define ARM6_SERIAL_H
#include "arm6.h"
typedef struct {
 int fd;
 char rx[256];
 size_t rx_used;
 long long deadline_ms;
 int deadline_active;
} arm6_serial_t;
/* Linux termios 8N1, no hardware/software flow control, bounded nonblocking IO. */
int arm6_serial_open(arm6_serial_t *serial, const char *device, unsigned baud);
void arm6_serial_close(arm6_serial_t *serial);
arm6_bus_t arm6_serial_bus(arm6_serial_t *serial, unsigned timeout_ms);
#endif
