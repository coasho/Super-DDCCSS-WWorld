#pragma once

// Test population policy only. The ordinary suite retains every family
// (including all 28 rotorcraft cases). The historical 2026-11-01 SIM-M02
// non-rotor closure scope (`sim-m02-nonrotor-v1`) is opt-in via environment
// variable and retains unchanged fixed-wing assertions when enabled.
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <stdexcept>

namespace fsim::testscope {
inline bool nonRotorClosure() {
    const char* scope = std::getenv("FSIM_TEST_FUNCTIONAL_SCOPE");
    if (!scope || !*scope) return false;
    if (std::strcmp(scope, "sim-m02-nonrotor-v1") != 0)
        throw std::runtime_error("Unknown test functional population scope");
    return true;
}
inline bool deferRotor(bool rotor = true, const char* population = "rotorcraft") {
    if (!rotor || !nonRotorClosure()) return false;
    std::cout << "FSIM_SCOPE_DEFERRED_ROTOR: " << population << '\n';
    return true;
}
} // namespace fsim::testscope
