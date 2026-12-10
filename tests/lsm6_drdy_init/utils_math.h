#ifndef UTILS_MATH_H_
#define UTILS_MATH_H_

#include <stdint.h>

#define MIN(a, b) (((a) < (b)) ? (a) : (b))
#define MAX(a, b) (((a) > (b)) ? (a) : (b))

void utils_byte_to_binary(uint8_t x, char *b);

#endif // UTILS_MATH_H_
