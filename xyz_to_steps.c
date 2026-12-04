/* Stage 2: XYZ to signed step counts. This program never drives hardware. */
#include <errno.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "delta.h"

static const double DEGREES_PER_FULL_STEP = 1.8;  /* Direct-drive arm. */

static int number(const char *text, double *value)
{
    char *end;
    errno = 0;
    *value = strtod(text, &end);
    return end != text && *end == '\0' && errno == 0 && isfinite(*value);
}

static int target_steps(char **coordinates, long long steps[3])
{
    double xyz[3];
    float target[3];
    for (int i = 0; i < 3; ++i) {
        if (!number(coordinates[i], &xyz[i]) || fabs(xyz[i]) > 10000.0) {
            fprintf(stderr, "Invalid coordinate (calculation input bound: +/-10000 mm).\n");
            return EXIT_FAILURE;
        }
    }
    int status = angles_from_home_xyz((float)xyz[0], (float)xyz[1], (float)xyz[2],
                                     &target[0], &target[1], &target[2]);
    if (status != 0) {
        fprintf(stderr, "Unreachable target.\n");
        return EXIT_FAILURE;
    }
    for (int i = 0; i < 3; ++i) {
        double raw = ((double)target[i] - HOME_DEG) / DEGREES_PER_FULL_STEP;
        /* Strict bound avoids an out-of-range llround conversion. */
        if (!isfinite(raw) || fabs(raw) >= (double)LLONG_MAX) {
            fprintf(stderr, "Invalid angle or step count overflow.\n");
            return EXIT_FAILURE;
        }
        steps[i] = llround(raw);
    }
    return EXIT_SUCCESS;
}

static const char *arm_direction(long long steps)
{
    if (steps < 0) return "UP";
    if (steps > 0) return "DOWN";
    return "HOLD";
}

int main(int argc, char **argv)
{
    int steps_only = argc > 1 && strcmp(argv[1], "--steps-only") == 0;
    int explicit_directions = argc > 1 && strcmp(argv[1], "--directions") == 0;
    int first_coordinate = (steps_only || explicit_directions) ? 2 : 1;
    int coordinates = argc - first_coordinate;
    if (coordinates < 3 || coordinates % 3 != 0) {
        fprintf(stderr, "Usage: %s [--directions | --steps-only] X1 Y1 Z1 [X2 Y2 Z2 ...]\n"
                "Each XYZ is measured from home in mm, positive Z down.\n"
                "Each row shows signed full steps and direction per motor. Use --steps-only for numbers alone.\n", argv[0]);
        return EXIT_FAILURE;
    }
    int count = coordinates / 3;
    long long (*targets)[3] = calloc(count, sizeof *targets);
    if (!targets) {
        perror("Allocating destination list");
        return EXIT_FAILURE;
    }
    /* Validate every destination before printing any moves. */
    for (int n = 0; n < count; ++n) {
        if (target_steps(&argv[first_coordinate + 3*n], targets[n]) != EXIT_SUCCESS) {
            fprintf(stderr, "Invalid destination %d.\n", n + 1);
            free(targets);
            return EXIT_FAILURE;
        }
    }

    long long previous[3] = {0, 0, 0};  /* Full-step positions at home. */
    for (int n = 0; n < count; ++n) {
        long long move[3];
        for (int arm = 0; arm < 3; ++arm) {
            move[arm] = targets[n][arm] - previous[arm];
            previous[arm] = targets[n][arm];
        }
        if (!steps_only) {
            printf("Move %d", n + 1);
            for (int arm = 0; arm < 3; ++arm)
                printf(" | M%d: %lld %s", arm + 1, move[arm], arm_direction(move[arm]));
            putchar('\n');
        } else {
            printf("%lld %lld %lld\n", move[0], move[1], move[2]);
        }
    }
    free(targets);
    return EXIT_SUCCESS;
}
