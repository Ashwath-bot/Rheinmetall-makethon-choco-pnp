#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <errno.h>
#include <time.h>

#define DEVICE_PATH_1 "/sys/bus/platform/devices/40001000.stepper_cntrl/"
#define DEVICE_PATH_2 "/sys/bus/platform/devices/40000000.stepper_cntrl/"
#define DEVICE_PATH_3 "/sys/bus/platform/devices/40002000.stepper_cntrl/"

typedef enum {
    MOTOR_1 = 0,
    MOTOR_2 = 1,
    MOTOR_3 = 2
} Motor;

static const char *const device_paths[3] = {
    [MOTOR_1] = DEVICE_PATH_1,
    [MOTOR_2] = DEVICE_PATH_2,
    [MOTOR_3] = DEVICE_PATH_3
};
static const size_t device_count = sizeof(device_paths) / sizeof(device_paths[0]);

static int write_attribute(size_t device_index, const char *attribute,
                           const char *value)
{
    if (device_index >= device_count) {
        fprintf(stderr, "Invalid motor index %zu (expected 0 to %zu).\n",
                device_index, device_count - 1);
        return -1;
    }

    char path[256];
    int length = snprintf(path, sizeof(path), "%s%s",
                          device_paths[device_index], attribute);

    if (length < 0 || (size_t)length >= sizeof(path)) {
        fprintf(stderr, "Device attribute path is too long.\n");
        return -1;
    }

    FILE *f = fopen(path, "w");

    if (f == NULL) {
        perror(path);
        return -1;
    }

    if (fprintf(f, "%s", value) < 0) {
        perror(path);
        fclose(f);
        return -1;
    }

    /* fclose also flushes buffered data, so check for write errors here. */
    if (fclose(f) == EOF) {
        perror(path);
        return -1;
    }

    return 0;
}

typedef struct {
    unsigned int invert;
    unsigned int slave;
    unsigned int mode;
    unsigned int micro_step_num;
    unsigned int fifo_mode;
    unsigned int clear_stop_left;
    unsigned int speed;
    unsigned int direction;
    unsigned int stop_left_enable;
    unsigned int stop_right_enable;
    unsigned int enable;
} StepperSettings;

typedef struct {
    unsigned int direction;
    unsigned int steps;
} MotorMovement;

static int write_unsigned_attribute(size_t device_index,
                                    const char *attribute, unsigned int value)
{
    char text[32];
    snprintf(text, sizeof(text), "%u", value);
    return write_attribute(device_index, attribute, text);
}

static int set_invert(size_t device_index, unsigned int value)
{
    return write_unsigned_attribute(device_index, "invert", value);
}

static int set_slave(size_t device_index, unsigned int value)
{
    return write_unsigned_attribute(device_index, "slave", value);
}

static int set_mode(size_t device_index, unsigned int value)
{
    return write_unsigned_attribute(device_index, "mode", value);
}

static int set_micro_step_num(size_t device_index, unsigned int value)
{
    return write_unsigned_attribute(device_index, "micro_step_num", value);
}

static int set_fifo_mode(size_t device_index, unsigned int value)
{
    return write_unsigned_attribute(device_index, "fifo_mode", value);
}

static int set_clear_stop_left(size_t device_index, unsigned int value)
{
    return write_unsigned_attribute(device_index, "clear_stop_left", value);
}

static int set_speed(size_t device_index, unsigned int value)
{
    return write_unsigned_attribute(device_index, "speed", value);
}

/* May also be called after initialization: 1 = up, 0 = down. */
#define DIRECTION_UP 1
#define DIRECTION_DOWN 0    
static int set_direction(size_t device_index, unsigned int value)
{
    return write_unsigned_attribute(device_index, "direction", value);
}

/* Provide device_count entries; directions[i] applies to device_paths[i]. */
static int set_direction_all(const unsigned int *directions)
{
    for (size_t i = 0; i < device_count; ++i) {
        if (set_direction(i, directions[i]) != 0)
            return -1;
    }
    return 0;
}

static int set_stop_left_enable(size_t device_index, unsigned int value)
{
    return write_unsigned_attribute(device_index, "stop_left_enable", value);
}

static int set_stop_right_enable(size_t device_index, unsigned int value)
{
    return write_unsigned_attribute(device_index, "stop_right_enable", value);
}

static int set_enable(size_t device_index, unsigned int value)
{
    return write_unsigned_attribute(device_index, "enable", value);
}

/* Attempt every motor; return -1 if any disable write fails, otherwise 0. */
int disable_all_motors(void)
{
    int result = 0;

    for (size_t i = 0; i < device_count; ++i) {
        if (set_enable(i, 0) != 0)
            result = -1;
    }

    return result;
}

/* Provide device_count entries; step_counts[i] applies to device_paths[i].
 * Call again before a start whenever new step counts are needed. */
static int set_step_count(const unsigned int *step_counts)
{
    for (size_t i = 0; i < device_count; ++i) {
        if (write_unsigned_attribute(i, "step_count", step_counts[i]) != 0)
            return -1;
    }
    return 0;
}

static int start_steppers(void)
{
    for (size_t i = 0; i < device_count; ++i) {
        if (write_attribute(i, "start", "1") != 0)
            return -1;
    }
    return 0;
}

static int move_motors(const MotorMovement *motor_1,
                       const MotorMovement *motor_2,
                       const MotorMovement *motor_3)
{
    const unsigned int directions[3] = {
        [MOTOR_1] = motor_1->direction,
        [MOTOR_2] = motor_2->direction,
        [MOTOR_3] = motor_3->direction
    };
    const unsigned int step_counts[3] = {
        [MOTOR_1] = motor_1->steps,
        [MOTOR_2] = motor_2->steps,
        [MOTOR_3] = motor_3->steps
    };

    for (size_t i = 0; i < device_count; ++i)
        fprintf(stderr, "Motor %zu: direction=%u, steps=%u\n",
                i + 1, directions[i], step_counts[i]);

    if (set_direction_all(directions) != 0)
        return -1;
    if (set_step_count(step_counts) != 0)
        return -1;
    usleep(1000000);
    if (start_steppers() != 0)
        return -1;
    unsigned int max_steps = 0;
    for (size_t i = 0; i < device_count; ++i) {
        if (step_counts[i] > max_steps)
            max_steps = step_counts[i];
    }

    /* Wait 10 ms per step: 100 steps per second. Split before multiplying
     * to avoid overflowing when calculating the total delay. */
    struct timespec remaining = {
        .tv_sec = max_steps / 100U,
        .tv_nsec = (long)(max_steps % 100U) * 10000000L
    };
    fprintf(stderr, "Start commands written; waiting %.3f seconds.\n",
            max_steps * 0.01);
    while (nanosleep(&remaining, &remaining) != 0) {
        if (errno != EINTR) {
            perror("Motor movement wait");
            return -1;
        }
    }
    fprintf(stderr, "Movement wait finished (hardware completion not checked).\n");
    return 0;
}

static int initialize_steppers(const StepperSettings *settings)
{
    for (size_t i = 0; i < device_count; ++i) {
        if (set_invert(i, settings->invert) != 0 ||
            set_slave(i, settings->slave) != 0 ||
            set_mode(i, settings->mode) != 0 ||
            set_micro_step_num(i, settings->micro_step_num) != 0 ||
            set_fifo_mode(i, settings->fifo_mode) != 0 ||
            set_clear_stop_left(i, settings->clear_stop_left) != 0 ||
            set_speed(i, settings->speed) != 0 ||
            set_direction(i, settings->direction) != 0 ||
            set_stop_left_enable(i, settings->stop_left_enable) != 0 ||
            set_stop_right_enable(i, settings->stop_right_enable) != 0 ||
            set_enable(i, settings->enable) != 0)
            return -1;
    }

    /* Match the working demo's delay between enabling and starting. */
    usleep(1000000);
    return 0;
}

int main(void)
{
    const StepperSettings settings = {
        .invert = 1,
        .slave = 0,
        .mode = 2,
        .micro_step_num = 32,
        .fifo_mode = 0,
        .clear_stop_left = 1,
        .speed = 500000,
        .direction = 1,
        .stop_left_enable = 1,
        .stop_right_enable = 0,
        .enable = 1,
    };


    // 1 ========================= Initialize the stepper controllers with the specified settings.
    if (initialize_steppers(&settings) != 0)
        return EXIT_FAILURE;

    /* Motors 1 and 3 use slave mode; motor 2 uses master mode. */
    if (set_slave(MOTOR_1, 1) != 0 ||
        set_slave(MOTOR_2, 0) != 0 ||
        set_slave(MOTOR_3, 1) != 0)
        return EXIT_FAILURE;

    fprintf(stderr, "Movement 1: up.\n");
    if (move_motors(
        &(MotorMovement){DIRECTION_UP, 60*32},
        &(MotorMovement){DIRECTION_UP, 60*32},
        &(MotorMovement){DIRECTION_UP, 60*32}
    ) != 0)
        return EXIT_FAILURE;

    set_stop_left_enable(MOTOR_1,0);
    set_stop_left_enable(MOTOR_2,0);
    set_stop_left_enable(MOTOR_3,0);

    if (move_motors(
        &(MotorMovement){DIRECTION_DOWN, 34*32},
        &(MotorMovement){DIRECTION_DOWN, 34*32},
        &(MotorMovement){DIRECTION_DOWN, 34*32}
    ) != 0)
        return EXIT_FAILURE;

        if (move_motors(
        &(MotorMovement){DIRECTION_DOWN, 43*32},
        &(MotorMovement){DIRECTION_DOWN, 43*32},
        &(MotorMovement){DIRECTION_DOWN, 27*32}
    ) != 0)
        return EXIT_FAILURE;

    fprintf(stderr, "Both movement calls returned successfully; disabling motors.\n");
    if (disable_all_motors() != 0)
        return EXIT_FAILURE;
    
    puts("All three stepper controllers configured and start commands written.");
    return EXIT_SUCCESS;
}
