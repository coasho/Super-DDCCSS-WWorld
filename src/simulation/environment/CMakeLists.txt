# effects: abstract vehicle simulation effects (design 9.5) and sea-surface carrier dynamics (fsim.ship).
add_library(fsim_effects STATIC
    Effect.h
    Effect.cpp
    Builtin.h
    Builtin.cpp
    Carrier.h
    Carrier.cpp)
add_library(fsim::effects ALIAS fsim_effects)
fsim_include_view(fsim_effects)
target_link_libraries(fsim_effects PUBLIC fsim::sim fsim::core)
fsim_set_warnings(fsim_effects)
