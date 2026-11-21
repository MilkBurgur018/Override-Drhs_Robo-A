#include "auton.hpp"

// Slot order = button order on the Auton tab (left->right, top->bottom).
const AutonEntry autons[AUTON_SLOTS] = {
    {"kP/kD Calib", kP_kD_Calibration},
    {"Index 1",     index_1},
    {"Index 2",     index_2},
    {"Empty",       nullptr},
    {"Empty",       nullptr},
    {"Empty",       nullptr},
};
