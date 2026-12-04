# Optional native training-image provider (VIS-F; docs/architecture/modules/visualization/plan.md §6).
# Consumes only the public SDK (fsim::sdk) and offscreen Vision adapter (fsim::vision), keeping core
# simulation and training domains strictly headless and graphics-free.
add_library(fsim_training_vision STATIC
    TrainingVisionProvider.h
    TrainingVisionProvider.cpp)
add_library(fsim::training_vision ALIAS fsim_training_vision)
fsim_include_view(fsim_training_vision)
target_link_libraries(fsim_training_vision PUBLIC fsim::sdk fsim::vision)
fsim_set_warnings(fsim_training_vision)
