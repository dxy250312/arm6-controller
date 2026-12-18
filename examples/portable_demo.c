/* Build on a host: cc -std=c11 -Iinclude src/arm6.c examples/portable_demo.c -lm -o portable_demo
 * MCU port: replace print_write with a complete UART write with timeout.
 * Implement read_line/flush_input when using commands that return replies.
 */
#include "arm6.h"
#include <stdio.h>
static int print_write(void *context,const char *data,size_t n,unsigned timeout_ms) {
    (void)context; (void)timeout_ms;
    return fwrite(data,1,n,stdout)==n ? ARM6_OK : ARM6_EIO;
}
int main(void) {
    arm6_bus_t bus={0};
    /* Illustration only. Use verified limits for an actual mechanism. */
    arm6_axis_t axis={1,-90.0,90.0,500,2500,0};
    bus.write_all=print_write; bus.timeout_ms=250;
    return arm6_move_axis(&bus,&axis,0.0,1000)==ARM6_OK ? 0 : 1;
}
