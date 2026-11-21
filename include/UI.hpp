#pragma once

// Builds the whole touchscreen dashboard. Call once from initialize().
void UI_Init();

// printf-style line for the Events tab. Safe to call from any task
// (autons, opcontrol, ...) - it only queues the line; the UI task draws it.
void UI_Log(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
