# sim: flight models, the vehicle pool and the ground provider. The only
# module that includes JSBSim headers (design rule 5.2), and only in .cpp files
# plus JsbsimModel.h.
add_library(fsim_sim STATIC
    AirframeIcing.h
    AirframeIcing.cpp
    Attitude.h
    ControlInputs.h
    EnvironmentState.h
    FlightModel.h
    FlightModel.cpp
    GroundProvider.h
    JsbsimLog.h
    JsbsimLog.cpp
    JsbsimModel.h
    JsbsimModel.cpp
    NegativeGFuelFeed.h
    NegativeGFuelFeed.cpp
    PassiveRolleronV1.cpp
    NativeStepObservationV1.h
    NativeThermalSourceV1.h
    PilotPhysiology.h
    PilotPhysiology.cpp
    PowerBusModel.h
    PowerBusModel.cpp
    SimRunner.h
    SimRunner.cpp
    SnapshotBuffer.h
    SurfaceUnitModel.h
    SurfaceUnitModel.cpp
    TurbineStallModel.h
    TurbineStallModel.cpp
    VehiclePool.h
    VehiclePool.cpp
    VehicleState.h)
add_library(fsim::sim ALIAS fsim_sim)

fsim_include_view(fsim_sim)
target_link_libraries(fsim_sim
    PUBLIC  fsim::contracts fsim::core fsim::io
    PRIVATE fsim::jsbsim)
fsim_set_warnings(fsim_sim)

if(MSVC)
    # JSBSim headers trigger DLL-interface warnings for std members; not ours to fix.
    target_compile_options(fsim_sim PRIVATE /wd4251 /wd4275)
endif()
