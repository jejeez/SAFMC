#pragma once
// ROS 2 port: lkh_interface is compiled as C (lkh_interface.c) together with the LKH sources, and
// C++ code sees only the solver entry point. LKH.h defines its globals in the header, which only
// links as C with -fcommon (upstream got away with it through separate shared libraries).
#ifdef __cplusplus
extern "C" int solveTSPLKH(const char *input_file);
#else
#include "LKH.h"
#include "Genetic.h"
int solveTSPLKH(const char *input_file);
#endif
