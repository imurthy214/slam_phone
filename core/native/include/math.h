/* Freestanding math for the WebAssembly build: sqrt and isnan are wasm
 * instructions; the transcendental functions are imported from the host's
 * Math object (module "env"). */
#ifndef SLAM_PHONE_MATH_H
#define SLAM_PHONE_MATH_H
double sin(double);
double cos(double);
double exp(double);
double atan2(double, double);
#define sqrt(x) __builtin_sqrt(x)
#define isnan(x) __builtin_isnan(x)
#endif
