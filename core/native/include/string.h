/* Freestanding strcmp for the WebAssembly build. */
#ifndef SLAM_PHONE_STRING_H
#define SLAM_PHONE_STRING_H
static inline int strcmp(const char *a, const char *b) {
    while (*a && *a == *b) { ++a; ++b; }
    return (unsigned char)*a - (unsigned char)*b;
}
#endif
