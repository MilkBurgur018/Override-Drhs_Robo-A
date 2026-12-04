#pragma once
#include "main.h"
#include "lemlib/api.hpp"

// ---------------------------------------------------------------------------
// Auton functions (one per file in src/Autons/)
// ---------------------------------------------------------------------------
void kP_kD_Calibration();
void index_1();
void index_2();
void index_3();
void index_4();
void index_5();

// ---------------------------------------------------------------------------
// Auton registry
// The touchscreen selector (UI.cpp) and autonomous() (main.cpp) both read this
// table, so adding an auton = write the function, declare it above, and add a
// line to the table in src/Autons/registry.cpp.
// A slot with run == nullptr shows up as a disabled "Empty" button.
// ---------------------------------------------------------------------------
constexpr int AUTON_SLOTS = 6;   // matches the 3x2 button grid

struct AutonEntry {
    const char* name;   // shown on the button + dialogue
    void (*run)();      // nullptr = empty slot
};

extern const AutonEntry autons[AUTON_SLOTS];
