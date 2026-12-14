// Hang watchdog: a separate high-priority task checks that the main loop and the lwIP network task
// (tiT) keep running. If either goes silent for a minute, it writes every task's state and backtrace
// into the log ring and aborts, so the crash recorder keeps the evidence and the board restarts.
#pragma once

namespace hangwatch {
void start();                   // call once, just before the main loop
void beat(const char *phase);   // main loop: "I am alive and about to do <phase>"
void test_hang(bool network);   // testing: block the main loop (false) or tiT (true) forever
}
