#ifndef TEST_H
#define TEST_H
#include <stdio.h>

static int checks, failures;

#define CHECK(cond)                                                \
    do {                                                           \
        checks++;                                                  \
        if (!(cond)) {                                             \
            failures++;                                            \
            printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); \
        }                                                          \
    } while (0)

#define REPORT() (printf("%d checks, %d failed\n", checks, failures), failures != 0)
#endif
