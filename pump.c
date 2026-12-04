// pump.c - vacuum gripper in real C (no shell commands), thread safe
// Remember: 0 = ON / OPEN,  1 = OFF / CLOSED
// Functions: pump_on, pick_object, drop_object, pump_off
// The pump runs from pump_on() to pump_off(). Pick and drop only use valves.
// Test alone:   gcc -Wall -o pump pump.c -lgpiod -lpthread
// Use from another program: #include "pump.h", build with
//   gcc -Wall -DNO_MAIN -o prog prog.c pump.c -lgpiod -lpthread
#include <stdio.h>
#include <unistd.h>
#include <pthread.h>
#include <gpiod.h>
#include "pump.h"

// "static" = only used inside this file, so the names cannot clash
// with names in your teammate's code

// the 4 pins, by name
static const char *name[4] = {"PUMP", "BLOCKING_VALVE", "BLOWOFF_VALVE", "FREERUN_VALVE"};
#define PUMP     0
#define BLOCKING 1
#define BLOWOFF  2
#define FREERUN  3

static unsigned int pin[4];                      // pin numbers on the chip
static struct gpiod_line_request *pins = NULL;   // our hold on the 4 pins
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;   // thread safety

// switch one pin to 0 or 1
static void set(int p, int value)
{
    gpiod_line_request_set_value(pins, pin[p],
        value ? GPIOD_LINE_VALUE_ACTIVE : GPIOD_LINE_VALUE_INACTIVE);
}

// find the 4 pins and take hold of them, everything OFF
// (done automatically by pump_on the first time)
static int pump_init(void)
{
    struct gpiod_chip *chip = NULL;
    char path[30];

    // find the gpiochip that has a pin called PUMP
    for (int c = 0; c < 10; c++) {
        sprintf(path, "/dev/gpiochip%d", c);
        chip = gpiod_chip_open(path);
        if (chip && gpiod_chip_get_line_offset_from_name(chip, "PUMP") >= 0)
            break;
        if (chip) gpiod_chip_close(chip);
        chip = NULL;
    }
    if (!chip) { printf("PUMP pin not found\n"); return -1; }

    // pin number of each name
    for (int p = 0; p < 4; p++)
        pin[p] = gpiod_chip_get_line_offset_from_name(chip, name[p]);

    // all 4 pins = outputs, start at 1 (OFF)
    struct gpiod_line_settings *s = gpiod_line_settings_new();
    struct gpiod_line_config *cfg = gpiod_line_config_new();
    gpiod_line_settings_set_direction(s, GPIOD_LINE_DIRECTION_OUTPUT);
    gpiod_line_settings_set_output_value(s, GPIOD_LINE_VALUE_ACTIVE);
    gpiod_line_config_add_line_settings(cfg, pin, 4, s);
    pins = gpiod_chip_request_lines(chip, NULL, cfg);
    gpiod_line_settings_free(s);
    gpiod_line_config_free(cfg);
    gpiod_chip_close(chip);

    if (!pins) { printf("cannot take the pins\n"); return -1; }
    return 0;
}

// PUMP ON - call once at the start. The pump keeps running until pump_off.
int pump_on(void)
{
    if (pins == NULL && pump_init() != 0)  // first time: find the pins
        return -1;
    pthread_mutex_lock(&lock);
    set(BLOCKING, 1);                     // cup closed off
    set(BLOWOFF, 1);                      // air hole closed
    set(FREERUN, 0);                      // pump breathes outside air
    set(PUMP, 0);                         // pump ON
    pthread_mutex_unlock(&lock);
    return 0;
}

// PUMP OFF and all valves closed - call once at the end
void pump_off(void)
{
    if (pins == NULL) return;
    pthread_mutex_lock(&lock);
    set(PUMP, 1);
    set(BLOCKING, 1);
    set(BLOWOFF, 1);
    set(FREERUN, 1);
    pthread_mutex_unlock(&lock);
}

// pick the chocolate up: only valves, the pump keeps running
void pick_object(void)
{
    pthread_mutex_lock(&lock);
    set(BLOWOFF, 1);                      // air hole closed
    set(FREERUN, 1);                      // outside air closed
    set(BLOCKING, 0);                     // cup open to the pump: suck
    pthread_mutex_unlock(&lock);
}

// let the chocolate go: only valves, the pump keeps running
void drop_object(void)
{
    pthread_mutex_lock(&lock);
    set(BLOCKING, 1);                     // cup closed off from the pump
    set(BLOWOFF, 0);                      // air into the cup: chocolate falls
    set(FREERUN, 0);                      // pump breathes outside air
    pthread_mutex_unlock(&lock);
}

#ifndef NO_MAIN   // test program; left out when another file has the main
int main(void)
{
    printf("PUMP ON\n");
    if (pump_on() != 0) return 1;
    sleep(2);

    printf("PICK OBJECT\n");
    pick_object();
    sleep(5);

    printf("DROP OBJECT\n");
    drop_object();
    sleep(2);

    printf("PUMP OFF\n");
    pump_off();
    gpiod_line_request_release(pins);
    return 0;
}
#endif
