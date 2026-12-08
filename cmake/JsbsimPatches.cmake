# Fixes to JSBSim that flightsim carries.
#
# The vendored source stays unchanged. Each fixed file is
# generated into the build tree - the upstream source with the edits below,
# each marked "flightsim patch" in the code - and compiled in place of the
# original (JSBSim is LGPL-2.1; see THIRD_PARTY_NOTICES.md). Every edit names
# the exact text it replaces: if upstream JSBSim no longer has it, configuring
# stops, so the fix is reviewed rather than silently lost.

set(_fsim_jsbsim_patched ${CMAKE_BINARY_DIR}/third_party/jsbsim-patched)

# Replace the one occurrence of the text in variable `old_var` with the text in
# `new_var`, inside variable `text_var`.
function(_fsim_jsbsim_edit text_var old_var new_var file what)
    string(FIND "${${text_var}}" "${${old_var}}" _at)
    if(_at EQUAL -1)
        message(FATAL_ERROR "JSBSim fix '${what}' no longer applies to ${file}: upstream changed it. "
                            "Review cmake/JsbsimPatches.cmake.")
    endif()
    string(FIND "${${text_var}}" "${${old_var}}" _last REVERSE)
    if(NOT _last EQUAL _at)
        message(FATAL_ERROR "JSBSim fix '${what}' names text that ${file} has more than once: "
                            "widen it in cmake/JsbsimPatches.cmake until it is unique.")
    endif()
    string(REPLACE "${${old_var}}" "${${new_var}}" _text "${${text_var}}")
    set(${text_var} "${_text}" PARENT_SCOPE)
endfunction()

# ---------------------------------------------------------------------------
# models/FGLGear.cpp: a wheel on its side.
#
# A wheel's (BOGEY) strut is projected on the ground normal three times: its
# compression and compression speed are divided by the cosine of the strut's
# angle to the normal, and so is the ground force. As the strut turns towards
# the ground plane - a wheel meeting the ground sideways, as in a cartwheel -
# the force grows as 1/cos^2 without bound (0/0, NaN, with the strut parallel
# to the ground), and the aircraft is thrown back into the air or blows up:
# the stock c172x reached 9600 m/s. The projection is bounded at 45 degrees,
# so nothing changes while a strut is within 45 degrees of the ground normal.
# ---------------------------------------------------------------------------
set(_src ${FSIM_JSBSIM_SOURCE_DIR}/src/models/FGLGear.cpp)
file(READ ${_src} _text)
string(REPLACE "\r\n" "\n" _text "${_text}")

set(_old [=[namespace JSBSim {
]=])
set(_new [=[namespace JSBSim {

// flightsim patch (cmake/JsbsimPatches.cmake): the smallest projection of a
// wheel's strut on the ground normal used to turn its compression and force
// into the ground's frame - cos(45 deg). Below it, dividing by the projection
// made the ground force grow without bound as a wheel met the ground sideways.
static const double kMinStrutProjection = 0.70710678118654752;
]=])
_fsim_jsbsim_edit(_text _old _new ${_src} "the bound")

set(_old [=[  vFn.InitMatrix();

  // Compute AGL
]=])
set(_new [=[  vFn.InitMatrix();

  // flightsim patch: when cleanly airborne well above any terrain/structure reach
  // (DistanceAGL > 500 ft > max contact-point offset), every contact point is
  // guaranteed above ground (height > 0, WOW = false, zero force/moment). Skipping
  // per-contact GetContactPoint() eliminates 9-10 redundant terrain queries per
  // substep while preserving bit-exact airborne dynamics and contact reporting.
  if (!fdmex->GetTrimStatus() && in.DistanceAGL > 500.0 &&
      !WOW && !lastWOW && compressLength == 0.0 && compressSpeed == 0.0 &&
      StrutForce == 0.0 && vWhlVelVec(eX) == 0.0 && SteerAngle == 0.0 &&
      !StartedGroundRun && !FirstContact && (debug_lvl == 0 || TakeoffReported)) {
    AGL = in.DistanceAGL;
    return FGForce::GetBodyForces();
  }

  // Compute AGL
]=])
_fsim_jsbsim_edit(_text _old _new ${_src} "clean airborne fast path")

set(_old [=[      LGearProj = -(mTGear.Transposed() * vGroundNormal)(eZ);
]=])
set(_new [=[      LGearProj = -(mTGear.Transposed() * vGroundNormal)(eZ);
      // flightsim patch: bounded, see kMinStrutProjection
      if (LGearProj > 0.0) LGearProj = max(LGearProj, kMinStrutProjection);
]=])
_fsim_jsbsim_edit(_text _old _new ${_src} "compression")

set(_old [=[        if (eContactType == ctBOGEY)
          compressSpeed /= LGearProj;
]=])
set(_new [=[        if (eContactType == ctBOGEY) // flightsim patch: no 0/0 with the strut along the ground
          compressSpeed = LGearProj > 0.0 ? compressSpeed / LGearProj : 0.0;
]=])
_fsim_jsbsim_edit(_text _old _new ${_src} "compression speed")

set(_old [=[    vFn(eZ) = StrutForce / (mTGear.Transposed()*vGroundNormal)(eZ);
]=])
set(_new [=[    // flightsim patch: the projection bounded as for the compression; a
    // strut pointing away from the ground pushes on nothing
    {
      const double proj = (mTGear.Transposed()*vGroundNormal)(eZ);
      vFn(eZ) = proj < 0.0 ? StrutForce / min(proj, -kMinStrutProjection) : 0.0;
    }
]=])
_fsim_jsbsim_edit(_text _old _new ${_src} "ground force")

set(_dst ${_fsim_jsbsim_patched}/models/FGLGear.cpp)
file(WRITE ${_dst}.new "// Generated by flightsim from JSBSim's src/models/FGLGear.cpp with the fixes\n"
                       "// in cmake/JsbsimPatches.cmake (marked \"flightsim patch\"). Do not edit.\n${_text}")
configure_file(${_dst}.new ${_dst} COPYONLY) # rewritten only when it changes: no needless rebuilds
file(REMOVE ${_dst}.new)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${_src})

get_target_property(_srcs Models SOURCES)
list(TRANSFORM _srcs REPLACE "(^|.*/)FGLGear\\.cpp$" "${_dst}")
set_property(TARGET Models PROPERTY SOURCES ${_srcs})
target_include_directories(Models PRIVATE ${FSIM_JSBSIM_SOURCE_DIR}/src/models) # its #include "FGLGear.h"

# Write the text of variable `text_var`, JSBSim's src/<rel> with fixes, into
# the build tree; with a target, compile it in place of the original.
function(_fsim_jsbsim_write rel text_var target)
    set(_dst ${_fsim_jsbsim_patched}/${rel})
    file(WRITE ${_dst}.new "// Generated by flightsim from JSBSim's src/${rel} with the fixes\n"
                           "// in cmake/JsbsimPatches.cmake (marked \"flightsim patch\"). Do not edit.\n${${text_var}}")
    configure_file(${_dst}.new ${_dst} COPYONLY)
    file(REMOVE ${_dst}.new)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${FSIM_JSBSIM_SOURCE_DIR}/src/${rel})
    if(target)
        get_filename_component(_name ${rel} NAME)
        string(REPLACE "." "\\." _name_re ${_name})
        get_target_property(_srcs ${target} SOURCES)
        list(TRANSFORM _srcs REPLACE "(^|.*/)${_name_re}$" "${_dst}")
        set_property(TARGET ${target} PROPERTY SOURCES ${_srcs})
    endif()
endfunction()

function(_fsim_jsbsim_read rel text_var)
    file(READ ${FSIM_JSBSIM_SOURCE_DIR}/src/${rel} _t)
    string(REPLACE "\r\n" "\n" _t "${_t}")
    set(${text_var} "${_t}" PARENT_SCOPE)
endfunction()

# ---------------------------------------------------------------------------
# models/propulsion/FGRotor.h and FGRotor.cpp: a rotor after a reset, and the
# classical rotor forces.
#
# 1. A reset started a rotor from what the previous run left: FGRotor has no
#    ResetToIC, so its inflow, its ground-height filter and a transmission's
#    rpm carried over, and what a reset did depended on what ran before it.
#    And a start began the inflow at lambda = -0.001, whose first update
#    divides the thrust by 2|lambda|: a UH-1H's tail rotor reached C_T = -0.17
#    in it. Now a reset restarts a rotor as a load does (at rest if a
#    transmission drives it), and the first calculation after either converges
#    the inflow, and the ground-height filter, at the state it starts from.
# 2. <model> classical </model> in a rotor's file (default: heffley, upstream's
#    forms) computes the in-plane forces and the torque from the classical
#    blade-element force expressions NASA TM-73254 flies (Talbot and Corliss
#    1977, eq. 1-3). Upstream's minimum-complexity forms (thrust times a flapping
#    angle) leave a UH-1H unstable in angle of attack at 60 kt where the
#    classical ones, and its flight records, are stable (docs/rotorcraft.md).
#    In that model the ground effect scales the inflow's steady state
#    (TM-73254 eq. 10a); upstream's scales the inflow state every step, which
#    compounds with the step and the inflow lag.
# Upstream's own rotorcraft (the AH-1S) keep upstream's forces: only the reset
# changes for them. FGEngine.cpp and FGTurboProp.cpp include FGRotor.h, so they
# are compiled from the build tree too, unchanged, against the changed header.
# ---------------------------------------------------------------------------
_fsim_jsbsim_read(models/propulsion/FGRotor.h _text)
set(_old [=[  double Calculate(double EnginePower);
]=])
set(_new [=[  double Calculate(double EnginePower);

  /// flightsim patch (cmake/JsbsimPatches.cmake): restarts the rotor as a
  /// load does; the next calculation converges its inflow.
  void ResetToIC(void) override;
]=])
_fsim_jsbsim_edit(_text _old _new FGRotor.h "reset")
set(_old [=[  double v_induced;  // induced velocity, usually positive [ft/s]
]=])
set(_new [=[  double v_induced;  // induced velocity, usually positive [ft/s]

  // flightsim patch: the classical force model (<model> classical </model>),
  // the rates in the wind-control axes its forces use, and a start to converge
  bool ClassicalModel;
  bool FreshStart;
  double p_w, q_w;
]=])
_fsim_jsbsim_edit(_text _old _new FGRotor.h "members")
set(_old [=[  void calc_torque(double theta_0);]=])
set(_new [=[  void calc_torque(double theta_0, double hubInPlaneVelocity);]=])
_fsim_jsbsim_edit(_text _old _new FGRotor.h "actual rotor mechanical power velocity")
_fsim_jsbsim_write(models/propulsion/FGRotor.h _text "")

_fsim_jsbsim_read(models/propulsion/FGRotor.cpp _text)
set(_old [=[  Type = ttRotor;
]=])
set(_new [=[  Type = ttRotor;
  ClassicalModel = false; // flightsim patch
  FreshStart = true;
  p_w = q_w = 0.0;
]=])
_fsim_jsbsim_edit(_text _old _new FGRotor.cpp "initial state")
set(_old [=[FGRotor::~FGRotor(){
  if (Transmission) delete Transmission;
  Debug(1);
}
]=])
set(_new [=[FGRotor::~FGRotor(){
  if (Transmission) delete Transmission;
  Debug(1);
}

// flightsim patch (cmake/JsbsimPatches.cmake): a reset restarts the rotor as
// a load does - at rest if a transmission drives it - and the next
// calculation converges its inflow and ground-height filter.
void FGRotor::ResetToIC(void)
{
  FGThruster::ResetToIC();
  FreshStart = true;
  beta_orient = 0.0;
  a0 = a_1 = b_1 = a_dw = 0.0;
  a1s = b1s = 0.0;
  H_drag = J_side = Torque = C_T = 0.0;
  lambda = -0.001;
  mu = 0.0;
  nu = 0.001;
  v_induced = 0.0;
  theta_downwash = phi_downwash = 0.0;
  GroundEffectScaleNorm = 1.0;
  CollectiveCtrl = LateralCtrl = LongitudinalCtrl = 0.0;
  p_w = q_w = 0.0;
  if (!ExternalRPM) {
    RPM = 0.0;
    Omega = 0.0;
    EngineRPM = 0.0;
    Transmission->SetEngineRPM(0.0);
    Transmission->SetThrusterRPM(0.0);
    Transmission->ResetFreeWheel(dt);
  }
}
]=])
_fsim_jsbsim_edit(_text _old _new FGRotor.cpp "reset")
set(_old [=[  GroundEffectShift = ConfigValueConv(rotor_element, "groundeffectshift", 0.0, "FT");
]=])
set(_new [=[  GroundEffectShift = ConfigValueConv(rotor_element, "groundeffectshift", 0.0, "FT");

  // flightsim patch: the force model - heffley (upstream's) or classical
  if (Element* model_el = rotor_element->FindElement("model")) {
    string model = rotor_element->FindElementValue("model");
    model = to_upper(model);
    if (model == "CLASSICAL") {
      ClassicalModel = true;
    } else if (model != "HEFFLEY") {
      FGXMLLogging log(model_el, LogLevel::ERROR);
      log << "# unknown rotor model: '" << model << "' using heffley.\n";
    }
  }
]=])
_fsim_jsbsim_edit(_text _old _new FGRotor.cpp "model")
set(_old [=[  ct_t1 = (1.0/4.0*B[4] + 1.0/4.0 * B[2]*mu2) * BladeTwist;
]=])
set(_new [=[  ct_t1 = (1.0/4.0*B[4] + 1.0/4.0 * B[2]*mu2) * BladeTwist;
  if (ClassicalModel) ct_t1 += 0.25*mu*p_w/Omega; // flightsim patch: roll rate's thrust, TM-73254 eq. 1
]=])
_fsim_jsbsim_edit(_text _old _new FGRotor.cpp "thrust")
set(_old [=[  nu  = flow_scale * ((nu - c0) * exp(-dt/InflowLag) + c0);
]=])
set(_new [=[  if (ClassicalModel) // flightsim patch: the ground effect scales the steady state
    nu = (nu - flow_scale*c0) * exp(-dt/InflowLag) + flow_scale*c0;
  else
    nu  = flow_scale * ((nu - c0) * exp(-dt/InflowLag) + c0);
]=])
_fsim_jsbsim_edit(_text _old _new FGRotor.cpp "ground effect")
set(_old [=[  J_side = BladeNum * BladeChord * Radius * rho * sqr(Omega*Radius) * cy_over_sigma;
]=])
set(_new [=[  J_side = BladeNum * BladeChord * Radius * rho * sqr(Omega*Radius) * cy_over_sigma;

  // flightsim patch: the classical H and Y forces in the control axes,
  // TM-73254 eq. 2 and 3 (its untwisted blade pitch is the 3/4-radius pitch)
  if (ClassicalModel) {
    const double r1 = BladeNum*BladeChord*Radius*rho*sqr(Omega*Radius) * LiftCurveSlope/2.0;
    const double mu2 = sqr(mu), pw = p_w/Omega, qw = q_w/Omega;
    const double delta = 0.009 + 0.3*sqr(6.0*C_T/(LiftCurveSlope*Solidity));
    H_drag = r1 * ( delta*mu/(2.0*LiftCurveSlope)
                    + a_1*(t075/3.0 + 0.75*lambda*(1.0 - 0.375*mu2) + 0.25*mu*a_1)
                    - 0.5*mu*lambda*t075*(1.0 - 2.0*mu/(3.0*M_PI)) - 0.25*sqr(lambda)*mu
                    - 0.375*lambda*mu2*(1.0 + 3.33*mu) - a0*(b_1/6.0 - 0.25*a0*mu)
                    - qw*(a0/6.0 + mu*b_1/16.0) - pw*(t075/6.0 + 0.5*lambda + mu*a_1/16.0) );
    J_side = r1 * ( a0*(a_1*(1.0/6.0 - mu2) - 1.5*mu*(lambda + 0.5*t075))
                    + b_1*(t075/3.0*(1.0 + 1.5*mu2) + 0.75*lambda + 0.25*mu*a_1)
                    + qw*(t075/6.0 + 0.5*lambda + 7.0/16.0*mu*a_1) - pw*(a0/6.0 - 5.0/16.0*mu*b_1) );
  }
]=])
_fsim_jsbsim_edit(_text _old _new FGRotor.cpp "in-plane forces")
set(_old [=[void FGRotor::calc_torque(double theta_0)]=])
set(_new [=[void FGRotor::calc_torque(double theta_0, double hubInPlaneVelocity)]=])
_fsim_jsbsim_edit(_text _old _new FGRotor.cpp "actual rotor torque input")
set(_old [=[                     - (Thrust*lambda + H_drag*mu)*Radius;]=])
set(_new [=[                     // flightsim patch: coefficient mu is bounded at 0.7,
                     // but the applied H force does work at the actual hub
                     // speed. Never use a clipped speed for mechanical power.
                     - (Thrust*lambda + H_drag*hubInPlaneVelocity/(Omega*Radius))*Radius;]=])
_fsim_jsbsim_edit(_text _old _new FGRotor.cpp "rotor mechanical work projection")
set(_old [=[  calc_torque(theta_col);]=])
set(_new [=[  calc_torque(theta_col, vHub_ca(eU));]=])
_fsim_jsbsim_edit(_text _old _new FGRotor.cpp "rotor actual hub power port")
# Keep upstream's work balance Q = Q_profile - R*(T*lambda + H*mu)
# for both force models. The deleted TM-73254 eq. 4 override independently
# approximated torque using an untwisted 3/4-radius pitch, while thrust here
# integrates twist and reverse flow and H retains higher advance-ratio terms.
# Those different truncations do not conserve the work of the forces actually
# applied. At the original UH-1H 61 m/s trim the override charged over twice
# that work, with a larger excess at the lighter weight. This is a power
# accounting correction, not a fitted efficiency or a change of force model.
set(_old [=[    filtered_hagl = damp_hagl.execute(h_agl_ft) + GroundEffectShift;
]=])
set(_new [=[    if (FreshStart) { // flightsim patch: the filter starts at the height
      damp_hagl = Filter(1.0, dt);
      for (int i = 0; i < 4000; ++i) damp_hagl.execute(h_agl_ft);
    }
    filtered_hagl = damp_hagl.execute(h_agl_ft) + GroundEffectShift;
]=])
_fsim_jsbsim_edit(_text _old _new FGRotor.cpp "height filter")
set(_old [=[  avFus_ca = fus_angvel_body2ca(in.AeroPQR);

  calc_flow_and_thrust(theta_col, vHub_ca(eU), vHub_ca(eW), ge_factor);
]=])
set(_new [=[  avFus_ca = fus_angvel_body2ca(in.AeroPQR);
  p_w = avFus_ca(eP); // flightsim patch
  q_w = avFus_ca(eQ);

  // flightsim patch: a start converges the inflow from a typical rotor's; each
  // update is the lagged one, so its steady state is the one running reaches
  if (FreshStart) {
    FreshStart = false;
    nu = 0.05;
    lambda = vHub_ca(eW)/(Omega*Radius) - nu;
    for (int i = 0; i < 400; ++i)
      calc_flow_and_thrust(theta_col, vHub_ca(eU), vHub_ca(eW), ge_factor);
  }

  calc_flow_and_thrust(theta_col, vHub_ca(eU), vHub_ca(eW), ge_factor);
]=])
_fsim_jsbsim_edit(_text _old _new FGRotor.cpp "start")
_fsim_jsbsim_write(models/propulsion/FGRotor.cpp _text Propulsion)

# Export the existing nonvirtual engine feed-index getter from the Windows DLL.
# FGEngine itself stays unexported: no class layout, vtable or method body changes.
# Generate the header beside the already patched FGEngine.cpp so its quoted
# include selects this declaration instead of the vendored header.
_fsim_jsbsim_read(models/propulsion/FGEngine.h _text)
set(_old [=[#include "math/FGModelFunctions.h"
]=])
set(_new [=[#include "JSBSim_API.h" // flightsim patch: getter visibility below
#include "math/FGModelFunctions.h"
]=])
_fsim_jsbsim_edit(_text _old _new FGEngine.h "engine getter API include")
set(_old [=[  unsigned int GetSourceTank(unsigned int i) const;
]=])
set(_new [=[  // flightsim patch: export the existing native feed-index getter only.
  JSBSIM_API unsigned int GetSourceTank(unsigned int i) const;
]=])
_fsim_jsbsim_edit(_text _old _new FGEngine.h "engine source tank getter export")
_fsim_jsbsim_write(models/propulsion/FGEngine.h _text "")

# On an existing Ninja build the previous depfile names the vendored header.
# This explicit edge also rebuilds FGEngine.cpp on the first shadow-header
# introduction, before its newly scanned include dependency is available.
set_property(SOURCE "${_fsim_jsbsim_patched}/models/propulsion/FGEngine.cpp"
    TARGET_DIRECTORY Propulsion APPEND PROPERTY OBJECT_DEPENDS
    "${_fsim_jsbsim_patched}/models/propulsion/FGEngine.h")

foreach(_includer FGEngine.cpp FGTurboProp.cpp)
    _fsim_jsbsim_read(models/propulsion/${_includer} _text)
    if(_includer STREQUAL "FGEngine.cpp")
        set(_old [=[  : in(input), EngineNumber(engine_number)
]=])
        set(_new [=[  : in(input), EngineNumber(engine_number), Thruster(nullptr)
]=])
        _fsim_jsbsim_edit(_text _old _new FGEngine.cpp "exception-safe thruster initialization")
    endif()
    _fsim_jsbsim_write(models/propulsion/${_includer} _text Propulsion)
endforeach()

# The rotor's transmission (FGTransmission.h): its free-wheel unit keeps a lag
# on its coupling, which the rotor's reset left as the last run did. The stock
# AH-1S in a reused slot then started with its engine 2 % faster than on a new
# model (35,042 rpm against 34,243), though its rotor did not. Its header gains
# the reset, inline, which the rotor's calls; FGTransmission.cpp is compiled
# from the build tree against it, unchanged. The class keeps its members, and
# only these two files include it.
_fsim_jsbsim_read(models/propulsion/FGTransmission.h _text)
set(_old [=[  double GetEngineRPM() {return EngineRPM;}
]=])
set(_new [=[  double GetEngineRPM() {return EngineRPM;}
  // flightsim patch (cmake/JsbsimPatches.cmake): the free-wheel unit as a load
  // leaves it (locked, its lag at rest)
  void ResetFreeWheel(double dt) { FreeWheelTransmission = 1.0; FreeWheelLag = Filter(200.0, dt); }
]=])
_fsim_jsbsim_edit(_text _old _new FGTransmission.h "reset")
_fsim_jsbsim_write(models/propulsion/FGTransmission.h _text "")
_fsim_jsbsim_read(models/propulsion/FGTransmission.cpp _text)
_fsim_jsbsim_write(models/propulsion/FGTransmission.cpp _text Propulsion)
target_include_directories(Propulsion PRIVATE ${FSIM_JSBSIM_SOURCE_DIR}/src/models/propulsion) # their other headers

# ---------------------------------------------------------------------------
# models/propulsion/FGRocket: reset the engine's run history with its tanks.
#
# The base engine reset clears generic engine state, but a rocket also keeps
# burn time, propellant consumption and impulse accumulators. Keeping those
# across reset made a refilled solid motor continue its previous burn, even
# with the new initial conditions unpowered. Configuration and calculations
# stay unchanged; only per-run state returns to the constructor defaults.
# ---------------------------------------------------------------------------
_fsim_jsbsim_read(models/propulsion/FGRocket.h _text)
set(_old [=[  /** Determines the thrust.*/
  void Calculate(void);
]=])
set(_new [=[  // flightsim patch (cmake/JsbsimPatches.cmake): restore per-run rocket state.
  void ResetToIC(void) override;

  // Additive nonvirtual functions only: no layout/vtable changes.
  bool UsesFiniteFuelV2(void) const;
  double RequestFiniteFuelV2(void) const;
  void ReserveFiniteFuelV2(double pounds);
  bool UsesFiniteRocketFeedV1(void) const;
  void ApplyFiniteRocketFeedV1(void);

  /** Determines the thrust.*/
  void Calculate(void);
]=])
_fsim_jsbsim_edit(_text _old _new FGRocket.h "rocket reset declaration")
set(_old [=[#include "FGEngine.h"
]=])
set(_new [=[#include "models/propulsion/FGEngine.h"
]=])
_fsim_jsbsim_edit(_text _old _new FGRocket.h "rocket relocated header include")
_fsim_jsbsim_write(models/propulsion/FGRocket.h _text "")

_fsim_jsbsim_read(models/propulsion/FGRocket.cpp _text)
set(_old [=[#include "FGThruster.h"
]=])
set(_new [=[#include "FGThruster.h"
#include "models/FGPropulsion.h"
#include "models/propulsion/FGTank.h"
#include <algorithm>
#include <limits>
]=])
_fsim_jsbsim_edit(_text _old _new FGRocket.cpp "commanded pulse native feed eligibility")
set(_old [=[  : FGEngine(engine_number, input), isp_function(nullptr), FDMExec(exec)
]=])
set(_new [=[  : FGEngine(engine_number, input), Isp(0.0), ThrustTable(nullptr), isp_function(nullptr), FDMExec(exec)
]=])
# FGEngine::Load calls virtual ResetToIC before the derived constructor body
# initializes its thrust table. The reset override must see a defined pointer.
_fsim_jsbsim_edit(_text _old _new FGRocket.cpp "constructor-safe rocket reset")
set(_old [=[{
  Load(exec, el);
]=])
set(_new [=[{
  try {
  Load(exec, el);
]=])
_fsim_jsbsim_edit(_text _old _new FGRocket.cpp "rocket construction cleanup boundary")
set(_old [=[  Debug(0);
}

//%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

FGRocket::~FGRocket(void)
]=])
set(_new [=[  Debug(0);
  } catch (...) {
    // Constructor failure does not invoke the derived destructor. Remove
    // callback bindings while their owners are still alive; Unbind snapshots
    // getter values and must precede base/Thruster teardown.
    auto manager = exec->GetPropertyManager();
    manager->Unbind(this);
    if (Thruster) manager->Unbind(Thruster);
    delete ThrustTable;
    ThrustTable = nullptr;
    delete isp_function;
    isp_function = nullptr;
    throw;
  }
}

//%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

FGRocket::~FGRocket(void)
]=])
_fsim_jsbsim_edit(_text _old _new FGRocket.cpp "failed rocket owner binding cleanup")
set(_old [=[void FGRocket::Calculate(void)
]=])
set(_new [=[// flightsim patch (cmake/JsbsimPatches.cmake): do not carry a previous
// run's burn or consumption into tanks that the propulsion reset refilled.
void FGRocket::ResetToIC(void)
{
  FGEngine::ResetToIC();
  BurnTime = 0.0;
  previousFuelNeedPerTank = previousOxiNeedPerTank = 0.0;
  TotalPropellantExpended = 0.0;
  PropellantFlowRate = 0.0;
  OxidizerFlowRate = OxidizerExpended = 0.0;
  It = ItVac = 0.0;
  VacThrust = 0.0;
  Flameout = false;
  {
    const auto prefix = "fsim/ducted-inlet-v2/engine[" + std::to_string(EngineNumber) + "]/";
    for (const auto* leaf : {"requested-fuel-lbs", "reserved-fuel-lbs"})
      if (const auto node = FDMExec->GetPropertyManager()->GetNode(prefix + leaf, false)) node->setDoubleValue(0.0);
  }
  {
    const auto prefix = "fsim/rocket-feed-v1/engine[" + std::to_string(EngineNumber) + "]/";
    for (const auto* leaf : {"valid", "requested-fuel-lbs", "supplied-fuel-lbs", "eligible-fuel-lbs",
                            "group-count", "group-priority", "requested-vacuum-thrust-lbs"})
      if (const auto node = FDMExec->GetPropertyManager()->GetNode(prefix + leaf, false)) node->setDoubleValue(0.0);
  }
  if (ThrustTable && ThrustTable->GetName() == "fsim/commanded-dual-pulse-v1") {
    auto pm = FDMExec->GetPropertyManager();
    for (const auto* leaf : {"second-command", "native-age-s", "virtual-age-s"})
      pm->GetNode(string("fsim/motor-pulse/") + leaf, true)->setDoubleValue(0.0);
    pm->GetNode("fsim/motor-pulse/second-ignition-age-s", true)->setDoubleValue(-1.0);
  }
}

void FGRocket::Calculate(void)
]=])
_fsim_jsbsim_edit(_text _old _new FGRocket.cpp "rocket reset state")
set(_old [=[  if (FDMExec->IntegrationSuspended()) return;
]=])
set(_new [=[  if (FDMExec->IntegrationSuspended()) {
    // flightsim patch: refresh a function's observable value at the new IC
    // without burning fuel or advancing any run-history accumulator.
    RunPreFunctions();
    if (isp_function) Isp = isp_function->GetValue();
    return;
  }
]=])
_fsim_jsbsim_edit(_text _old _new FGRocket.cpp "rocket initial function value")
set(_old [=[      VacThrust = ThrustTable->GetValue(TotalPropellantExpended)
]=])
set(_new [=[      // flightsim patch (SIM-M02): a versioned opt-in ignition-time
      // table preserves a pulse motor's low/zero-thrust coast. A consumed-mass
      // step can leap over that interval. Other tables keep upstream semantics;
      // the existing BurnTime latch, buildup and reset own the time coordinate.
      const bool commandedPulse = ThrustTable->GetName() == "fsim/commanded-dual-pulse-v1";
      double thrustCoordinate = ThrustTable->GetName() == "fsim/ignition-time-thrust-v1"
                                    ? BurnTime : TotalPropellantExpended;
      bool pulseHold = false;
      bool pulseInputsValid = true;
      double pulseFuelLbs = 0.0;
      if (commandedPulse) {
        auto pm = FDMExec->GetPropertyManager();
        const auto value = [&](const char* leaf) {
          auto node = pm->GetNode(string("fsim/motor-pulse/") + leaf, false);
          return node ? node->getDoubleValue() : HUGE_VAL;
        };
        const double start = value("second-start-s"), firstEnd = value("first-end-s");
        const double limit = value("hold-limit-s");
        double ignition = value("second-ignition-age-s");
        const auto propulsion = FDMExec->GetPropulsion();
        unsigned priority = std::numeric_limits<unsigned>::max(), feeds = 0;
        double minimumShare = std::numeric_limits<double>::infinity();
        std::vector<unsigned> seen;
        bool duplicateFeed = false;
        for (const auto id : SourceTanks) {
          if (id >= propulsion->GetNumTanks()) continue;
          if (std::find(seen.begin(), seen.end(), id) != seen.end()) {duplicateFeed = true; break;}
          seen.push_back(id);
          const auto tank = propulsion->GetTank(id);
          const auto rank = tank->GetPriority();
          if (tank->GetType() != FGTank::ttFUEL || !tank->GetSelected() || rank == 0 ||
              rank > propulsion->GetNumTanks() || !std::isfinite(tank->GetContents()) ||
              !std::isfinite(tank->GetUnusable()) || tank->GetContents() <= tank->GetUnusable()) continue;
          if (rank < priority) {priority = rank; feeds = 0; minimumShare = std::numeric_limits<double>::infinity();}
          if (rank == priority) {++feeds; minimumShare = std::min(minimumShare, tank->GetContents() - tank->GetUnusable());}
        }
        // ConsumeFuel divides the requested mass equally across the current
        // native priority group. Bound its request by that group's smallest
        // usable share so every pound behind this step's impulse is consumed;
        // a deselected, unusable or lower-priority tank cannot supply it.
        if (!duplicateFeed && feeds && std::isfinite(minimumShare)) pulseFuelLbs = minimumShare * feeds;
        const bool valid = value("version") == 1.0 && std::isfinite(firstEnd) && firstEnd > 0.0 &&
          std::isfinite(start) && start > firstEnd && std::isfinite(limit) && limit > 0.0 &&
          std::isfinite(ignition) && std::isfinite(Isp) && Isp > 0.0 &&
          std::isfinite(TotalIspVariation) && TotalIspVariation > -1.0 &&
          std::isfinite(ThrustVariation) && ThrustVariation >= -1.0 &&
          std::isfinite(pulseFuelLbs) && pulseFuelLbs > 0.0;
        pulseInputsValid = valid;
        thrustCoordinate = BurnTime;
        pulseHold = !valid;
        if (valid && BurnTime >= start) {
          const double command = value("second-command");
          if (ignition < 0.0 && std::isfinite(command) && command == 1.0 && BurnTime <= start + limit) {
            ignition = BurnTime;
            pm->GetNode("fsim/motor-pulse/second-ignition-age-s", true)->setDoubleValue(ignition);
          }
          pulseHold = ignition < 0.0;
          thrustCoordinate = pulseHold ? start : start + BurnTime - ignition;
        }
        pm->GetNode("fsim/motor-pulse/virtual-age-s", true)->setDoubleValue(thrustCoordinate);
      }
      VacThrust = (pulseHold ? 0.0 : ThrustTable->GetValue(thrustCoordinate))
]=])
_fsim_jsbsim_edit(_text _old _new FGRocket.cpp "versioned pulse time coordinate")
# The commanded mode alone cannot advance an unignited empty engine, and
# bounds each step's vacuum impulse by the actual remaining fed propellant.
set(_old [=[      BurnTime += in.TotalDeltaT; // Increment burn time
]=])
set(_new [=[      if (commandedPulse && (pulseHold || !std::isfinite(VacThrust) || VacThrust < 0.0))
        VacThrust = 0.0;
      if (commandedPulse && pulseInputsValid && pulseFuelLbs > 0.0 && in.TotalDeltaT > 0.0)
        VacThrust = std::min(VacThrust, pulseFuelLbs * Isp * (1.0 + TotalIspVariation) / in.TotalDeltaT);
      if (!commandedPulse || (pulseInputsValid && (pulseFuelLbs > 0.0 || BurnTime > 0.0)))
        BurnTime += in.TotalDeltaT; // Legacy order unchanged.
      if (commandedPulse)
        FDMExec->GetPropertyManager()->GetNode("fsim/motor-pulse/native-age-s", true)->setDoubleValue(BurnTime);
]=])
_fsim_jsbsim_edit(_text _old _new FGRocket.cpp "commanded pulse age and energy bound")
set(_old [=[double FGRocket::CalcFuelNeed(void)
{
]=])
set(_new [=[double FGRocket::CalcFuelNeed(void)
{
  if (UsesFiniteFuelV2() || UsesFiniteRocketFeedV1()) return FuelExpended; // Already reserved actual native fuel.
  if (ThrustTable && ThrustTable->GetName() == "fsim/commanded-dual-pulse-v1" &&
      (!std::isfinite(VacThrust) || VacThrust < 0.0 || !std::isfinite(Isp) || Isp <= 0.0 ||
       !std::isfinite(TotalIspVariation) || TotalIspVariation <= -1.0 ||
       !std::isfinite(ThrustVariation) || ThrustVariation < -1.0)) {
    FuelFlowRate = FuelExpended = 0.0;
    return 0.0;
  }
]=])
_fsim_jsbsim_edit(_text _old _new FGRocket.cpp "commanded pulse malformed variation fuel guard")
# V2 alone reserves the actual selected native fuel batch before Calculate.
# State is kept in existing fuel fields and explicit per-engine properties;
# no class member, virtual method or retained V1 execution order changes.
set(_old [=[void FGRocket::Calculate(void)
]=])
set(_new [=[bool FGRocket::UsesFiniteRocketFeedV1(void) const
{
  const auto version = FDMExec->GetPropertyManager()->GetNode(
    "fsim/rocket-feed-v1/engine[" + std::to_string(EngineNumber) + "]/version", false);
  // Absent/zero is exactly the legacy path. An unsupported explicit version
  // still selects the refusal path, never an implicit legacy fallback.
  return version && version->getDoubleValue() != 0.0;
}

void FGRocket::ApplyFiniteRocketFeedV1(void)
{
  if (!UsesFiniteRocketFeedV1()) return;
  const auto manager = FDMExec->GetPropertyManager();
  const auto prefix = "fsim/rocket-feed-v1/engine[" + std::to_string(EngineNumber) + "]/";
  const auto propulsion = FDMExec->GetPropulsion();
  const auto set = [&](const char* leaf, double value) {
    manager->GetNode(prefix + leaf, true)->setDoubleValue(value);
  };
  const double version = manager->GetNode(prefix + "version", false)->getDoubleValue();
  const double requestedThrust = VacThrust;
  const double effectiveIsp = Isp * (1.0 + TotalIspVariation);
  bool valid = version == 1.0 && ThrustTable && Thruster && Thruster->GetType() == FGThruster::ttNozzle &&
    std::isfinite(in.TotalDeltaT) && in.TotalDeltaT > 0.0 && std::isfinite(Isp) && Isp > 0.0 &&
    std::isfinite(TotalIspVariation) && TotalIspVariation > -1.0 &&
    std::isfinite(effectiveIsp) && effectiveIsp > 0.0 &&
    std::isfinite(ThrustVariation) && ThrustVariation >= -1.0 &&
    std::isfinite(requestedThrust) && requestedThrust >= 0.0 && !SourceTanks.empty();
  std::vector<unsigned> seen, feeds;
  int priority = std::numeric_limits<int>::max();
  double available = 0.0, requested = 0.0;
  for (const int raw : SourceTanks) {
    if (raw < 0 || static_cast<std::size_t>(raw) >= propulsion->GetNumTanks()) {valid = false; break;}
    const auto id = static_cast<unsigned>(raw);
    if (std::find(seen.begin(), seen.end(), id) != seen.end()) {valid = false; break;}
    seen.push_back(id);
    const auto tank = propulsion->GetTank(id);
    if (tank->GetType() != FGTank::ttFUEL || !std::isfinite(tank->GetContents()) || tank->GetContents() < 0.0 ||
        !std::isfinite(tank->GetUnusable()) || tank->GetUnusable() < 0.0) {valid = false; break;}
    const int rank = tank->GetPriority();
    if (!tank->GetSelected() || rank <= 0 || static_cast<std::size_t>(rank) > propulsion->GetNumTanks() ||
        tank->GetContents() <= tank->GetUnusable()) continue;
    if (rank < priority) {priority = rank; feeds.clear();}
    if (rank == priority) feeds.push_back(id);
  }
  if (valid) {
    requested = requestedThrust / Isp / (1.0 + TotalIspVariation) * in.TotalDeltaT;
    for (const auto id : feeds) {
      const auto tank = propulsion->GetTank(id);
      available += tank->GetContents() - tank->GetUnusable();
    }
    valid = std::isfinite(requested) && requested >= 0.0 &&
      std::isfinite(requested / in.TotalDeltaT) && std::isfinite(available);
  }
  double supplied = 0.0;
  bool fullSupply = valid && !feeds.empty();
  if (valid && !propulsion->GetFuelFreeze() && !FDMExec->GetTrimStatus() && !feeds.empty()) {
    // Preserve native priority and equal-share debit exactly, including a
    // short tank. Do not invent redistribution or borrow a lower priority.
    const double share = requested / static_cast<double>(feeds.size());
    for (const auto id : feeds) {
      const auto tank = propulsion->GetTank(id);const double before = tank->GetContents();
      // Account the physical requested/available batch before subtraction.
      // Rounded tank subtraction remains a separate mass-ledger check.
      const double usable = before - tank->GetUnusable();
      fullSupply = fullSupply && usable >= share;
      supplied += std::min(share, usable);
      tank->Drain(share);
    }
  }
  if (propulsion->GetFuelFreeze() || FDMExec->GetTrimStatus()) fullSupply = false;
  if (fullSupply) supplied = requested;
  SetStarved(!valid || feeds.empty());
  FuelExpended = supplied;
  FuelFlowRate = valid ? supplied / in.TotalDeltaT : 0.0;
  OxidizerExpended = OxidizerFlowRate = 0.0;
  PropellantFlowRate = FuelFlowRate;
  VacThrust = fullSupply ? requestedThrust : (valid ? FuelFlowRate * effectiveIsp : 0.0);
  set("valid", valid ? 1.0 : 0.0);
  set("requested-vacuum-thrust-lbs", std::isfinite(requestedThrust) ? requestedThrust : 0.0);
  set("requested-fuel-lbs", valid ? requested : 0.0);
  set("supplied-fuel-lbs", supplied);
  set("eligible-fuel-lbs", valid ? available : 0.0);
  set("group-count", valid ? static_cast<double>(feeds.size()) : 0.0);
  set("group-priority", valid && !feeds.empty() ? static_cast<double>(priority) : 0.0);
}

bool FGRocket::UsesFiniteFuelV2(void) const
{
  if (UsesFiniteRocketFeedV1()) return false; // mixed explicit policies cannot reserve twice
  const auto manager = FDMExec->GetPropertyManager();
  const auto version = manager->GetNode("fsim/ducted-inlet-v2/version", false);
  const auto enabled = manager->GetNode("fsim/ducted-inlet-v2/engine[" + std::to_string(EngineNumber) + "]/finite-fuel-v2", false);
  return version && version->getDoubleValue() == 2.0 && enabled && enabled->getDoubleValue() == 1.0;
}

double FGRocket::RequestFiniteFuelV2(void) const
{
  const double throttle = in.ThrottlePos[EngineNumber];
  if (ThrustTable || MxR != 0.0 || !std::isfinite(in.TotalDeltaT) || in.TotalDeltaT <= 0.0 ||
      !std::isfinite(PropFlowMax) || PropFlowMax <= 0.0 || !std::isfinite(MinThrottle) ||
      !std::isfinite(throttle) || throttle < MinThrottle || throttle > 1.0) return 0.0;
  const double requested = PropFlowMax * throttle * in.TotalDeltaT;
  return std::isfinite(requested) && requested > 0.0 ? requested : 0.0;
}

void FGRocket::ReserveFiniteFuelV2(double pounds)
{
  const double request = RequestFiniteFuelV2();
  FuelExpended = std::isfinite(pounds) ? std::max(0.0, std::min(pounds, request)) : 0.0;
  FuelFlowRate = in.TotalDeltaT > 0.0 ? FuelExpended / in.TotalDeltaT : 0.0;
  FuelUsedLbs += FuelExpended;
  OxidizerExpended = OxidizerFlowRate = 0.0;
  SetStarved(FuelExpended <= 0.0);
  const auto prefix = "fsim/ducted-inlet-v2/engine[" + std::to_string(EngineNumber) + "]/";
  auto manager = FDMExec->GetPropertyManager();
  manager->GetNode(prefix + "requested-fuel-lbs", true)->setDoubleValue(request);
  manager->GetNode(prefix + "reserved-fuel-lbs", true)->setDoubleValue(FuelExpended);
}

void FGRocket::Calculate(void)
]=])
_fsim_jsbsim_edit(_text _old _new FGRocket.cpp "V2 actual finite fuel reservation helpers")
set(_old [=[  LoadThrusterInputs();
  It += Thruster->Calculate(VacThrust) * in.TotalDeltaT;
]=])
set(_new [=[  // Explicit V1 reserves the actual selected native feed batch before
  // force/nozzle/impulse evaluation; absent policy leaves legacy behavior.
  ApplyFiniteRocketFeedV1();
  LoadThrusterInputs();
  It += Thruster->Calculate(VacThrust) * in.TotalDeltaT;
]=])
_fsim_jsbsim_edit(_text _old _new FGRocket.cpp "V1 supply-backed solid rocket force")
_fsim_jsbsim_write(models/propulsion/FGRocket.cpp _text Propulsion)
# FGPropulsion constructs the engine and must see the same virtual override.
target_include_directories(Models BEFORE PRIVATE ${_fsim_jsbsim_patched})

# A rocket skips Calculate during RunIC's integration suspension. The base
# thruster reset must clear its cached force too: otherwise the initial-state
# pass sums the previous burn's force despite the scalar Thrust being zero.
_fsim_jsbsim_read(models/propulsion/FGThruster.cpp _text)
set(_old [=[  Thrust = 0.0;
  SetActingLocation(vXYZn);
]=])
set(_new [=[  Thrust = 0.0;
  // flightsim patch (cmake/JsbsimPatches.cmake): no force from the previous run.
  vFn.InitMatrix();
  vMn.InitMatrix();
  SetActingLocation(vXYZn);
]=])
_fsim_jsbsim_edit(_text _old _new FGThruster.cpp "thruster reset force")
_fsim_jsbsim_write(models/propulsion/FGThruster.cpp _text Propulsion)

# Warming up an aircraft engine to steady state must not burn a finite motor
# while simulation time is still zero. InitRunning still selects the requested
# throttle/mixture; rocket calculations begin on the first real model step.
_fsim_jsbsim_read(models/FGPropulsion.cpp _text)
set(_old [=[    for (auto& engine: Engines) {
      steady=false;
]=])
set(_new [=[    for (auto& engine: Engines) {
      // flightsim patch (cmake/JsbsimPatches.cmake): no rocket burn during warm-up.
      if (engine->GetType() == FGEngine::etRocket) continue;
      steady=false;
]=])
_fsim_jsbsim_edit(_text _old _new FGPropulsion.cpp "rocket initial burn")
# Keep the legacy Calculate/ConsumeFuel order byte-for-byte in its branch.
# V2 explicitly reserves finite selected native tank contents before the
# engine's heat/Isp/force evaluation, including a fractional final batch.
set(_old [=[    engine->Calculate();
    ConsumeFuel(engine.get());
    vForces  += engine->GetBodyForces();]=])
set(_new [=[    auto* finiteRocket = engine->GetType() == FGEngine::etRocket ? dynamic_cast<FGRocket*>(engine.get()) : nullptr;
    if (finiteRocket && finiteRocket->UsesFiniteFuelV2()) {
      double reserved = 0.0;
      double remaining = finiteRocket->RequestFiniteFuelV2();
      if (!FuelFreeze && !FDMExec->GetTrimStatus() && !FDMExec->IntegrationSuspended()) {
        std::vector<unsigned> feeds;
        int priority = std::numeric_limits<int>::max();
        for (unsigned i = 0; i < engine->GetNumSourceTanks(); ++i) {
          const unsigned id = engine->GetSourceTank(i);
          if (id >= Tanks.size()) continue;
          const auto& tank = Tanks[id];
          if (tank->GetType() != FGTank::ttFUEL || !tank->GetSelected() || tank->GetPriority() <= 0 ||
              !std::isfinite(tank->GetContents()) || !std::isfinite(tank->GetUnusable()) ||
              tank->GetContents() <= tank->GetUnusable()) continue;
          if (tank->GetPriority() < priority) {priority = tank->GetPriority(); feeds.clear();}
          if (tank->GetPriority() == priority && std::find(feeds.begin(), feeds.end(), id) == feeds.end()) feeds.push_back(id);
        }
        // Equal share at native priority, with bounded redistribution of a
        // short tank's unused share. Never drain unusable or unselected fuel.
        const auto passes = feeds.size() + 1;
        for (std::size_t pass = 0; pass < passes && remaining > 0.0 && !feeds.empty(); ++pass) {
          const double share = remaining / static_cast<double>(feeds.size());
          double consumed = 0.0;
          for (const auto id : feeds) {
            const auto& tank = Tanks[id];const double before = tank->GetContents();
            const double amount = std::max(0.0, std::min(share, before - tank->GetUnusable()));
            tank->Drain(amount);
            consumed += std::max(0.0, before - tank->GetContents());
          }
          if (consumed <= 0.0) break;
          reserved += consumed;remaining = std::max(0.0, remaining - consumed);
          feeds.erase(std::remove_if(feeds.begin(), feeds.end(), [&](unsigned id) {
            return Tanks[id]->GetContents() <= Tanks[id]->GetUnusable();
          }), feeds.end());
        }
      }
      finiteRocket->ReserveFiniteFuelV2(reserved);
      engine->Calculate();
    } else {
      engine->Calculate();
      if (!finiteRocket || !finiteRocket->UsesFiniteRocketFeedV1()) ConsumeFuel(engine.get());
    }
    vForces  += engine->GetBodyForces();]=])
_fsim_jsbsim_edit(_text _old _new FGPropulsion.cpp "V2 native actual fuel before thrust")
set(_old [=[#include <array>
]=])
set(_new [=[#include <array>
#include <algorithm>
#include <limits>
#include <cmath>
]=])
_fsim_jsbsim_edit(_text _old _new FGPropulsion.cpp "finite fuel standard headers")
_fsim_jsbsim_write(models/FGPropulsion.cpp _text Models)

# ---------------------------------------------------------------------------
# models/propulsion/FGPropeller.cpp: a constant-speed propeller after a reset.
#
# A propeller's reset cleared its induced velocity, but not a constant-speed
# propeller's pitch, which its governor moves as it flies and a load sets to
# the least. A reset started from the pitch the last run left: the stock PC-7
# reset after a flight at 5,000 m started with other accelerations than the
# same start on a new model, and ended 12.8 m from it (docs/FlightSim_System_
# Architecture_and_Design.md, 7.2). Now the reset, which a load calls too,
# sets the pitch to the least. The PC-7's turboprop (FGTurboProp) has no reset
# of its own either, but its start rewrites what of it reaches the forces
# (N1 from idle, its torque limiter's memory each pass): reset after 20 s with
# that limiter at work, a PC-7 flew as a new one, to the bit, with this alone.
# ---------------------------------------------------------------------------
_fsim_jsbsim_read(models/propulsion/FGPropeller.cpp _text)
set(_old [=[  FGThruster::ResetToIC();
  Vinduced = 0.0;
]=])
set(_new [=[  FGThruster::ResetToIC();
  Vinduced = 0.0;
  // flightsim patch (cmake/JsbsimPatches.cmake): a constant-speed propeller's
  // pitch as a load leaves it
  Pitch = MinPitch;
]=])
_fsim_jsbsim_edit(_text _old _new FGPropeller.cpp "reset")
_fsim_jsbsim_write(models/propulsion/FGPropeller.cpp _text Propulsion)

# ---------------------------------------------------------------------------
# models/propulsion/FGElectric.cpp: a power source that burns fuel.
#
# hangar's helicopters fly their turboshafts as one governed power source: an
# electric engine whose power the flight control system meters (docs/
# rotorcraft.md). Upstream's electric engine burns nothing, so they flew on
# no fuel at all. An engine file may now give <bsfc unit="LBS/HP*HR"> (as a
# piston engine's does): the engine then burns bsfc times its power from the
# tanks that feed it - JSBSim's fuel freeze and trim honoured, its fuel flow
# reported as any engine's - and gives no power once they are empty. Without
# one nothing changes: it burns nothing, and a tankless engine (a
# multirotor's motor, which JSBSim counts as starved) keeps its power. The
# consumption is kept in the base's SLFuelFlowMax, which an electric engine
# never used, so FGElectric.h - and every file including it - stays upstream's.
# ---------------------------------------------------------------------------
_fsim_jsbsim_read(models/propulsion/FGElectric.cpp _text)
set(_old [=[  if (el->FindElement("power"))
    PowerWatts = el->FindElementValueAsNumberConvertTo("power","WATTS");
]=])
set(_new [=[  if (el->FindElement("power"))
    PowerWatts = el->FindElementValueAsNumberConvertTo("power","WATTS");
  // flightsim patch: its specific fuel consumption, lb per hp per second (none: 0)
  if (el->FindElement("bsfc"))
    SLFuelFlowMax = el->FindElementValueAsNumberConvertTo("bsfc", "LBS/HP*HR") / 3600.0;
]=])
_fsim_jsbsim_edit(_text _old _new FGElectric.cpp "consumption")
set(_old [=[  HP = PowerWatts * in.ThrottlePos[EngineNumber] / hptowatts;
]=])
set(_new [=[  HP = PowerWatts * in.ThrottlePos[EngineNumber] / hptowatts;
  // flightsim patch: an engine that burns fuel gives no power once its tanks are empty
  if (SLFuelFlowMax > 0.0 && Starved) {
    HP = 0.0;
    FuelFlowRate = 0.0;
  }
]=])
_fsim_jsbsim_edit(_text _old _new FGElectric.cpp "starved")
set(_old [=[double FGElectric::CalcFuelNeed(void)
{
  return 0;
}
]=])
set(_new [=[double FGElectric::CalcFuelNeed(void)
{
  // flightsim patch: bsfc times the power (none: nothing, as upstream)
  FuelFlowRate = SLFuelFlowMax * HP;
  FuelExpended = FuelFlowRate * in.TotalDeltaT;
  if (!Starved) FuelUsedLbs += FuelExpended;
  return FuelExpended;
}
]=])
_fsim_jsbsim_edit(_text _old _new FGElectric.cpp "fuel need")
_fsim_jsbsim_write(models/propulsion/FGElectric.cpp _text Propulsion)

# ---------------------------------------------------------------------------
# models/FGAccelerations.cpp: an impact the step cannot resolve.
#
# A contact's normal force is a spring and a damper, evaluated as a step
# begins and applied for the whole step - one and a half times over, as the
# translational rate is integrated by Adams-Bashforth 2. An aircraft that
# strikes the ground faster than its contacts can take in a step is deep in
# it before they see it (a Crazyflie at 35 m/s moves 0.29 m a step, sixteen
# times its 18 mm legs), and the force they then apply sends its contact
# points back out several times faster than they came in: the ground adds
# energy. The Crazyflie was thrown back up at 80 m/s, tumbling, and its state
# overflowed a second later. Now, when the ground's forces would send a
# contact point back out faster than it came in, by more than 5 m/s, the step
# applies instead the forces that stop the contact points' approach - each no
# more than its gear's, none leaving the ground faster than 0.5 m/s - solved
# as JSBSim solves its friction (projected Gauss-Seidel), and bounds the
# friction by them: an inelastic impact. Otherwise nothing changes, bit for
# bit: the check only reads the step's forces.
# ---------------------------------------------------------------------------
_fsim_jsbsim_read(models/FGAccelerations.cpp _text)
set(_old [=[#include "input_output/FGLog.h"
]=])
set(_new [=[#include "input_output/FGLog.h"
#include "FGGroundReactions.h" // flightsim patch: the impact limit's
#include "FGPropagate.h" // flightsim patch: actual rate coefficients/history
#include "simulation/flight/RateIntegrationV1.h"
#include <algorithm>
]=])
_fsim_jsbsim_edit(_text _old _new FGAccelerations.cpp "include")
set(_old [=[namespace JSBSim {
]=])
set(_new [=[namespace JSBSim {

// flightsim patch (cmake/JsbsimPatches.cmake): an impact the step cannot
// resolve. The ground's forces - each contact's spring and damper - are
// applied for the whole step from the state it begins with; when they would
// send a contact point back out of the ground faster than it came in, they
// add energy. The step then applies instead the forces that stop the contact
// points' approach (an inelastic impact), and bounds the friction by them.
namespace {

// How much faster than it came in the ground's forces may send a contact
// point back out in a step before they are taken to add energy. The contacts
// a step integrates stay well within it: a Crazyflie parked on its legs (whose
// springs and dampers are stiff for the step: it hops) reaches 0.4 m/s, one
// dropped on its back from 0.3 m 4 m/s; its strikes of 10 m/s and more, tens.
const double kImpactMargin = 5.0 / 0.3048; // ft/s
// How fast a contact point so limited may leave the ground: an airframe
// driven into it comes back up at a walk.
const double kImpactRecovery = 0.5 / 0.3048; // ft/s
// Legacy assets keep JSBSim's default rate integrators: the translational
// rate's Adams-Bashforth 2 applies 1.5 times the step's acceleration (less
// half the last step's), the rotational rate's Euler the step's.
const double kTranslationalGain = 1.5;

// Version2 generated models opt into a contact map consistent with their
// actual rate integrators. Older assets retain the literal legacy branch.
bool RateConsistentContact(FGFDMExec* fdm)
{
  const auto node = fdm->GetPropertyManager()->GetNode("fsim/integration-v1/version", false);
  return node && node->getIntValue() == 2;
}

struct ContactRateMap {
  double translation = 1.0, rotation = 1.0;
  FGColumnVector3 translationHistory, rotationHistory;

  FGColumnVector3 Linear(const FGAccelerations::Inputs& in,
      const FGColumnVector3& relative, const FGColumnVector3& inertial) const
  {
    // ECI derivative history is summed before transforming to current body
    // axes. Frame/planet kinematics enter once, not once per AB coefficient.
    return in.Ti2b * (translation * inertial + translationHistory)
      + (relative - in.Ti2b * inertial);
  }
  FGColumnVector3 Angular(const FGColumnVector3& relative,
      const FGColumnVector3& inertial) const
  {
    return rotation * inertial + rotationHistory + (relative - inertial);
  }
};

ContactRateMap ContactRates(FGFDMExec* fdm)
{
  using fsim::sim::detail::rateIntegrationV1;
  static_assert(FGPropagate::eAdamsBashforth3 == 4 && FGPropagate::eAdamsBashforth5 == 9,
    "Review the native rate integration enum/weights");
  const auto propagate = fdm->GetPropagate();
  const auto translation = rateIntegrationV1(static_cast<int>(fdm->GetPropertyValue("simulation/integrator/rate/translational")));
  const auto rotation = rateIntegrationV1(static_cast<int>(fdm->GetPropertyValue("simulation/integrator/rate/rotational")));
  const auto& state = propagate->GetVState();
  if (!translation.valid || !rotation.valid || state.dqUVWidot.size() < 4 || state.dqPQRidot.size() < 4
      || propagate->GetRate() != fdm->GetAccelerations()->GetRate()) {
    LogException error;
    error << "Unsupported native contact rate method, history or update cadence";
    throw error;
  }
  ContactRateMap result;
  result.translation = translation.current();
  result.rotation = rotation.current();
  for (unsigned component = 1; component <= 3; ++component) {
    std::array<double, 4> v{}, w{};
    for (unsigned j = 0; j < 4; ++j) {
      v[j] = state.dqUVWidot[j](component);
      w[j] = state.dqPQRidot[j](component);
    }
    result.translationHistory(component) = translation.history(v);
    result.rotationHistory(component) = rotation.history(w);
  }
  return result;
}

// a contact point the ground pushes
struct ImpactPoint {
  FGColumnVector3 n;   // the ground's normal, body axes, out of the ground
  FGColumnVector3 r;   // where its gear's force acts, body axes from the CG (ft)
  double force;        // its gear's force along n (lbf)
  double lambda;       // the force the step applies (lbf)
  double free;         // its speed along n after the step, the ground's forces left out (ft/s)
  size_t first, count; // its friction's multipliers
};

void LimitImpact(FGFDMExec* fdm, FGAccelerations::Inputs& in, double dt, const FGColumnVector3& lastUVWidot,
                 FGColumnVector3& uvwdot, FGColumnVector3& uvwidot, FGColumnVector3& pqrdot,
                 FGColumnVector3& pqridot, FGColumnVector3& bodyAccel)
{
  vector<LagrangeMultiplier*>& multipliers = *in.MultipliersList;
  if (multipliers.empty() || dt <= 0.0 || fdm->GetTrimStatus()) return;

  const bool consistent = RateConsistentContact(fdm);
  const ContactRateMap rates = consistent ? ContactRates(fdm) : ContactRateMap{};
  const double translationGain = consistent ? rates.translation : kTranslationalGain;
  const double rotationGain = consistent ? rates.rotation : 1.0;

  // What the ground's forces do to the step's speed and rate. When no contact
  // point can gain the margin from them, whatever its approach, nothing more
  // is done: the usual case.
  const FGColumnVector3 dv = (translationGain * dt / in.Mass) * in.GroundForce;
  const FGColumnVector3 dw = (rotationGain * dt) * (in.Jinv * in.GroundMoment);
  double reach = 0.0;
  for (const LagrangeMultiplier* m : multipliers) reach = max(reach, DotProduct(m->LeverArm, m->LeverArm));
  if (dv.Magnitude() + dw.Magnitude() * sqrt(reach) <= kImpactMargin) return;

  // Each contact point the ground pushes: does it leave faster than it came
  // in? Each gear in contact registered its friction's multipliers in turn -
  // its roll and side friction (LMultiplier[ftRoll] and [ftSide], adjacent) or
  // its sliding friction alone - the first's lever arm the point its force
  // acts at.
  const FGColumnVector3 v = in.vUVW - in.Tec2b * in.TerrainVelocity;
  const FGColumnVector3 w = in.vPQR - in.Tec2b * in.TerrainAngularVel;
  const auto ground = fdm->GetGroundReactions();
  vector<ImpactPoint> points;
  bool over = false;
  size_t k = 0;
  for (int g = 0; g < ground->GetNumGearUnits(); ++g) {
    const auto gear = ground->GetGearUnit(g);
    if (!gear->GetWOW()) continue;
    if (k >= multipliers.size()) return; // not as registered: the step is left as it is
    const size_t count = k + 1 < multipliers.size() && multipliers[k + 1] == multipliers[k] + 1 ? 2 : 1;
    const FGForce& f = *gear;
    const FGColumnVector3 fb(f.GetBodyXForce(), f.GetBodyYForce(), f.GetBodyZForce());
    const double force = fb.Magnitude();
    if (force > 0.0) {
      ImpactPoint p;
      p.n = fb / force;
      p.r = multipliers[k]->LeverArm;
      p.force = p.lambda = force;
      p.free = 0.0;
      p.first = k;
      p.count = count;
      const double approach = -DotProduct(p.n, v + w * p.r);
      if (DotProduct(p.n, dv + dw * p.r) > 2.0 * max(approach, 0.0) + kImpactMargin) over = true;
      points.push_back(p);
    }
    k += count;
  }
  if (!over || k != multipliers.size()) return;

  // A deliberately frozen degree of freedom may leave a normal constraint
  // uncontrollable. Its zero mobility also has zero cross-response (PSD mass
  // metric); leave that authored force alone, without disabling other points.
  if (consistent) {
    points.erase(std::remove_if(points.begin(), points.end(), [&](const ImpactPoint& p) {
      const auto linear = (translationGain / in.Mass) * p.n;
      const auto angular = rotationGain * (in.Jinv * (p.r * p.n));
      const double mobility = DotProduct(p.n, linear + angular * p.r);
      if (!(mobility >= 0.0)) {
        LogException error;
        error << "Invalid normal contact rate response";
        throw error;
      }
      return mobility == 0.0;
    }), points.end());
    if (points.empty()) return;
  }

  // The forces that stop the points' approach in the step, none leaving
  // faster than kImpactRecovery, each no more than its gear's: a[i*n+j] is
  // the speed along n_i a unit force at j gives in the step.
  const size_t n = points.size();
  vector<double> a(n * n);
  for (size_t j = 0; j < n; ++j) {
    const FGColumnVector3 dvj = (translationGain * dt / in.Mass) * points[j].n;
    const FGColumnVector3 dwj = (rotationGain * dt) * (in.Jinv * (points[j].r * points[j].n));
    for (size_t i = 0; i < n; ++i) a[i * n + j] = DotProduct(points[i].n, dvj + dwj * points[i].r);
  }
  // the body's speed and rate after the step, as the integrators will make
  // them, and each point's speed along its normal without the ground's forces
  const FGColumnVector3 vNext = consistent ? v + dt * rates.Linear(in, uvwdot, uvwidot)
    : v + dt * (in.Ti2b * (kTranslationalGain * uvwidot - (kTranslationalGain - 1.0) * lastUVWidot));
  const FGColumnVector3 wNext = consistent ? w + dt * rates.Angular(pqrdot, pqridot) : w + dt * pqridot;
  for (size_t i = 0; i < n; ++i) {
    double theirs = 0.0;
    for (size_t j = 0; j < n; ++j) theirs += a[i * n + j] * points[j].force;
    points[i].free = DotProduct(points[i].n, vNext + wNext * points[i].r) - theirs;
  }
  // projected Gauss-Seidel, from the gears' own forces down
  for (int iter = 0; iter < 100; ++iter) {
    double change = 0.0;
    for (size_t i = 0; i < n; ++i) {
      double speed = points[i].free;
      for (size_t j = 0; j < n; ++j) speed += a[i * n + j] * points[j].lambda;
      const double lambda = min(max(points[i].lambda + (kImpactRecovery - speed) / a[i * n + i], 0.0), points[i].force);
      change += fabs(lambda - points[i].lambda) * a[i * n + i];
      points[i].lambda = lambda;
    }
    if (change < 1e-6) break;
  }
  // what the step applies instead, and each gear's friction bounded by it
  FGColumnVector3 dF, dM;
  for (const ImpactPoint& p : points) {
    const FGColumnVector3 d = (p.lambda - p.force) * p.n;
    dF += d;
    dM += p.r * d;
    const double scale = p.lambda / p.force;
    for (size_t m = p.first; m < p.first + p.count; ++m) {
      multipliers[m]->Max *= scale;
      multipliers[m]->Min *= scale;
      multipliers[m]->value = min(max(multipliers[m]->value, multipliers[m]->Min), multipliers[m]->Max);
    }
  }
  const FGColumnVector3 accel = dF / in.Mass;
  const FGColumnVector3 alpha = in.Jinv * dM;
  bodyAccel += accel;
  uvwdot += accel;
  uvwidot += in.Tb2i * accel;
  pqrdot += alpha;
  pqridot += alpha;
  in.Force += dF;
  in.Moment += dM;
  in.GroundForce += dF;
  in.GroundMoment += dM;
}

} // namespace
]=])
_fsim_jsbsim_edit(_text _old _new FGAccelerations.cpp "the limit")
set(_old [=[  CalculatePQRdot();   // Angular rate derivative
  CalculateUVWdot();   // Translational rate derivative

  if (!FDMExec->GetHoldDown())
    CalculateFrictionForces(in.DeltaT * rate);  // Update rate derivatives with friction forces
]=])
set(_new [=[  const FGColumnVector3 lastUVWidot = vUVWidot; // flightsim patch: the integrator's last, for LimitImpact
  CalculatePQRdot();   // Angular rate derivative
  CalculateUVWdot();   // Translational rate derivative

  if (!FDMExec->GetHoldDown()) {
    // flightsim patch: an impact the step cannot resolve
    LimitImpact(FDMExec, in, in.DeltaT * rate, lastUVWidot, vUVWdot, vUVWidot, vPQRdot, vPQRidot, vBodyAccel);
    CalculateFrictionForces(in.DeltaT * rate);  // Update rate derivatives with friction forces
  }
]=])
_fsim_jsbsim_edit(_text _old _new FGAccelerations.cpp "the call")

# The same declared rate map drives tangential contact. Force bounds, PGS
# iteration/convergence limits and authored ground coefficients stay unchanged.
set(_old [=[  // If no gears are in contact with the ground then return
  if (!n) return;
]=])
set(_new [=[  // If no gears are in contact with the ground then return
  if (!n) return;
  // flightsim patch: dt0/trim and older assets retain the legacy solve.
  const bool consistent = dt > 0.0 && !FDMExec->GetTrimStatus() && RateConsistentContact(FDMExec);
  const ContactRateMap rates = consistent ? ContactRates(FDMExec) : ContactRateMap{};
]=])
_fsim_jsbsim_edit(_text _old _new FGAccelerations.cpp "friction rate map")
set(_old [=[    FGColumnVector3 v1 = U / in.Mass;
    FGColumnVector3 v2 = in.Jinv * (r*U); // Should be J^-T but J is symmetric and so is J^-1
]=])
set(_new [=[    FGColumnVector3 v1 = U / in.Mass;
    FGColumnVector3 v2 = in.Jinv * (r*U); // Should be J^-T but J is symmetric and so is J^-1
    if (consistent) { v1 *= rates.translation; v2 *= rates.rotation; }
]=])
_fsim_jsbsim_edit(_text _old _new FGAccelerations.cpp "friction response coefficients")
set(_old [=[  // Translation
  FGColumnVector3 vdot = vUVWdot;
  if (dt > 0.) // Zeroes out the relative movement between the aircraft and the ground
    vdot += (in.vUVW - in.Tec2b * in.TerrainVelocity) / dt;

  // Rotation
  FGColumnVector3 wdot = vPQRdot;
  if (dt > 0.) // Zeroes out the relative movement between the aircraft and the ground
    wdot += (in.vPQR - in.Tec2b * in.TerrainAngularVel) / dt;
]=])
set(_new [=[  // Translation
  FGColumnVector3 vdot = vUVWdot;
  if (dt > 0.) // Zeroes out the relative movement between the aircraft and the ground
    vdot += (in.vUVW - in.Tec2b * in.TerrainVelocity) / dt;

  // Rotation
  FGColumnVector3 wdot = vPQRdot;
  if (dt > 0.) // Zeroes out the relative movement between the aircraft and the ground
    wdot += (in.vPQR - in.Tec2b * in.TerrainAngularVel) / dt;
  if (consistent) {
    // flightsim patch: upcoming AB history contains total prior derivatives,
    // including prior constraint reactions. Never push/pop the native deque.
    vdot = rates.Linear(in, vUVWdot, vUVWidot)
      + (in.vUVW - in.Tec2b * in.TerrainVelocity) / dt;
    wdot = rates.Angular(vPQRdot, vPQRidot)
      + (in.vPQR - in.Tec2b * in.TerrainAngularVel) / dt;
  }
]=])
_fsim_jsbsim_edit(_text _old _new FGAccelerations.cpp "friction history predictor")
set(_old [=[    rhs[i] = -DotProduct(U, vdot + wdot*r)/d;
]=])
set(_new [=[    if (consistent && !(d > 0.0)) {
      if (d != 0.0) {
        LogException error;
        error << "Invalid contact rate response diagonal";
        throw error;
      }
      // A frozen rate cannot be stopped by a force along this constraint.
      rhs[i] = 0.0;
      for (unsigned int j=0; j<n; ++j) a[i*n+j] = 0.0;
      a[i*n+i] = 1.0;
      multipliers[i]->value = 0.0;
      continue;
    }
    rhs[i] = -DotProduct(U, vdot + wdot*r)/d;
]=])
_fsim_jsbsim_edit(_text _old _new FGAccelerations.cpp "frozen contact rate")
_fsim_jsbsim_write(models/FGAccelerations.cpp _text Models)
target_include_directories(Models PRIVATE ${CMAKE_SOURCE_DIR}/src)

# ---------------------------------------------------------------------------
# models/flight_control/FGActuator.cpp: an actuator after a reset.
#
# A new actuator's first run passes its input straight through - no lag, no
# rate limit - and the runs after it move from there. A reset (the flight
# control system's InitModel, through ResetPastStates) zeroed the actuator's
# output and its lag and rate-limit memory, but not the flag that tells the
# first run apart: after a reset the actuator crawled from zero at its rate
# limit where a new one starts at its input. A vehicle started on a reset
# model began from other surface positions than the same start on a new one
# (the F-16C's elevator 1 degree against 10 after the start's two passes,
# docs/FlightSim_System_Architecture_and_Design.md 7.2). Now a reset actuator
# starts as a new one does.
# ---------------------------------------------------------------------------
_fsim_jsbsim_read(models/flight_control/FGActuator.cpp _text)
set(_old [=[  PreviousOutput = PreviousHystOutput = PreviousRateLimOutput
    = PreviousLagInput = PreviousLagOutput = Output = 0.0;
}
]=])
set(_new [=[  PreviousOutput = PreviousHystOutput = PreviousRateLimOutput
    = PreviousLagInput = PreviousLagOutput = Output = 0.0;
  // flightsim patch (cmake/JsbsimPatches.cmake): its first run after a reset
  // passes the input through, as a new actuator's does
  initialized = 0;
}
]=])
_fsim_jsbsim_edit(_text _old _new FGActuator.cpp "reset")
_fsim_jsbsim_write(models/flight_control/FGActuator.cpp _text FlightControl)
target_include_directories(FlightControl PRIVATE ${FSIM_JSBSIM_SOURCE_DIR}/src/models/flight_control) # its #include "FGActuator.h"

# ---------------------------------------------------------------------------
# models/FGAerodynamics.cpp: the aerodynamics after a reset.
#
# 1. A run takes aero/cl-squared (the induced drag's) from the lift of the run
#    before it, before it computes its forces. A new model has no lift yet; a
#    reset kept the last run's (InitModel cleared the forces in body axes, not
#    in wind axes). So the first pass of the next start - whose accelerations
#    seed the integrators - drew the last vehicle's induced drag, and a vehicle
#    started on a reset model flew apart from the same start on a new one
#    within seconds (the F-16C, C-130J and B-52H by 0.26 to 1.9 mm in 6.7 s,
#    and by more with time). Now a reset has no lift, as a new model has none.
# 2. InitModel also cleared two things the aircraft's file sets, for good: the
#    stall hysteresis's limits (<hysteresis_limits>: the stock C172x's and
#    C172P's - after a reset their stall hysteresis never engaged), and the
#    aerodynamic reference point's shift (<aero_ref_pt_shift_x>: the stock
#    Concorde's and F-22's, which it also leaked - after a reset the Concorde
#    flew 114 m from the same start on a new model within 6.7 s). A reset now
#    keeps what the aircraft loaded, as it keeps the lift coefficient's limits.
# ---------------------------------------------------------------------------
_fsim_jsbsim_read(models/FGAerodynamics.cpp _text)
set(_old [=[  alphaclmax = alphaclmax0;
  alphahystmin = alphahystmax = 0.0;
  clsq = lod = 0.0;
  alphaw = 0.0;
  bi2vel = ci2vel = 0.0;
  AeroRPShift = 0;
  vDeltaRP.InitMatrix();
]=])
set(_new [=[  alphaclmax = alphaclmax0;
  clsq = lod = 0.0;
  alphaw = 0.0;
  bi2vel = ci2vel = 0.0;
  // flightsim patch (cmake/JsbsimPatches.cmake): no lift yet, as a new model
  // has none (the next run takes aero/cl-squared from it before computing its
  // forces); the stall hysteresis's limits and the reference point's shift as
  // loaded (a reset cleared them)
  vFw.InitMatrix();
  vDeltaRP.InitMatrix();
]=])
_fsim_jsbsim_edit(_text _old _new FGAerodynamics.cpp "reset")
set(_old [=[namespace JSBSim {

/*%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
CLASS IMPLEMENTATION
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%*/]=])
set(_new [=[namespace JSBSim {

// flightsim patch (cmake/JsbsimPatches.cmake): allow internal numerical substeps
// to evaluate side-effect-free aerodynamics PreFunctions lazily on first demand.
JSBSIM_API void FsimSetLazyFunctionCacheMode(bool lazy) noexcept;
static thread_local bool gFsimLazyAeroPreFunctions = false;
JSBSIM_API void FsimSetLazyAeroPreFunctions(bool lazy) noexcept { gFsimLazyAeroPreFunctions = lazy; }

/*%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
CLASS IMPLEMENTATION
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%*/]=])
_fsim_jsbsim_edit(_text _old _new FGAerodynamics.cpp "lazy prefunction toggle")
set(_old [=[  RunPreFunctions();
]=])
set(_new [=[  // flightsim patch (cmake/JsbsimPatches.cmake): lazy PreFunction evaluation
  // during internal substeps when no step observer inspects unused tables.
  if (gFsimLazyAeroPreFunctions) {
    FsimSetLazyFunctionCacheMode(true);
    RunPreFunctions();
    FsimSetLazyFunctionCacheMode(false);
  } else {
    RunPreFunctions();
  }
]=])
_fsim_jsbsim_edit(_text _old _new FGAerodynamics.cpp "lazy prefunction run")
_fsim_jsbsim_write(models/FGAerodynamics.cpp _text Models)

# ---------------------------------------------------------------------------
# models/FGMassBalance.cpp: the centre of gravity after a reset.
#
# A pass takes the tanks' inertia about the CG the mass balance last computed,
# before the mass balance runs in it. A new model's CG is at the origin until
# its first run; a reset kept the last vehicle's. So the first pass of the next
# start took the tanks' inertia about another point (the F-16C's pitch inertia
# 57,790 slug ft2 against a new model's 212,422), and where it reaches the
# start - the stock F-16 by 0.13 mm in 6.7 s - a vehicle started on a reset
# model flew apart from the same start on a new one, by an amount that depended
# on where the last vehicle's fuel had left its CG. Now a reset starts the CG
# where a new model has it.
# ---------------------------------------------------------------------------
_fsim_jsbsim_read(models/FGMassBalance.cpp _text)
set(_old [=[  if (!FGModel::InitModel()) return false;

  vLastXYZcg.InitMatrix();
  vDeltaXYZcg.InitMatrix();
]=])
set(_new [=[  if (!FGModel::InitModel()) return false;

  vLastXYZcg.InitMatrix();
  vDeltaXYZcg.InitMatrix();
  // flightsim patch (cmake/JsbsimPatches.cmake): the CG where a new model has
  // it until its first run (a reset kept the last run's)
  vXYZcg.InitMatrix();
]=])
_fsim_jsbsim_edit(_text _old _new FGMassBalance.cpp "reset")
set(_old [=[bool FGMassBalance::Run(bool Holding)
{
]=])
set(_new [=[bool FGMassBalance::Run(bool Holding)
{
  // flightsim patch: null refresh retains the original native operation order.
  return RunWithInputRefreshV1(Holding, nullptr, nullptr);
}

bool FGMassBalance::RunWithInputRefreshV1(bool Holding,
    void (*refresh)(FGMassBalance&, const void*), const void* context)
{
]=])
_fsim_jsbsim_edit(_text _old _new FGMassBalance.cpp "synchronous single-run input refresh")
set(_old [=[  // Track frame-by-frame delta CG, and move the EOM-tracked location
]=])
set(_new [=[  // flightsim patch (cmake/JsbsimPatches.cmake): a synchronous caller may
  // rebase its frozen inertia inputs to the CG just computed above. This is
  // one run: no extra pre/post functions, scheduling, CG update or ground nudge.
  if (refresh) refresh(*this, context);

  // Track frame-by-frame delta CG, and move the EOM-tracked location
]=])
_fsim_jsbsim_edit(_text _old _new FGMassBalance.cpp "refresh inertia inputs at computed CG")
_fsim_jsbsim_write(models/FGMassBalance.cpp _text Models)

# Add a nonvirtual method only: existing instance layout and virtual slots
# remain unchanged. Qualify FGModel.h so the shadow header works for consumers.
_fsim_jsbsim_read(models/FGMassBalance.h _text)
set(_old [=[  bool Run(bool Holding) override;
]=])
set(_new [=[  bool Run(bool Holding) override;

  /// flightsim patch: one ordinary run with an optional synchronous input
  /// refresh after CG calculation and before inertia composition. Null keeps
  /// ordinary Run arithmetic. The callback must not advance/re-enter the model,
  /// change mass/CG inputs, or retain its borrowed context; it may only refresh
  /// inertia inputs about GetXYZcg(). No new virtual or instance member.
  bool RunWithInputRefreshV1(bool Holding,
      void (*refresh)(FGMassBalance&, const void*), const void* context);
]=])
_fsim_jsbsim_edit(_text _old _new FGMassBalance.h "synchronous nonvirtual mass-input refresh")
set(_old [=[#include "FGModel.h"
]=])
set(_new [=[#include "models/FGModel.h"
]=])
_fsim_jsbsim_edit(_text _old _new FGMassBalance.h "root-qualified shadow header include")
_fsim_jsbsim_write(models/FGMassBalance.h _text "")

# FGFDMExec.cpp's quoted models/FGMassBalance.h otherwise searches its vendor
# source directory before any include path. Relocate that unchanged source so
# every newly compiled JSBSim/adapter consumer sees the same additive header.
_fsim_jsbsim_read(FGFDMExec.cpp _text)
_fsim_jsbsim_write(FGFDMExec.cpp _text libJSBSim)
foreach(_target libJSBSim Atmosphere FlightControl GeographicLib Init InputOutput
                IOStreams Magvar Math Misc Models Properties Propulsion Xml)
    if(TARGET ${_target})
        target_include_directories(${_target} BEFORE PRIVATE ${_fsim_jsbsim_patched})
    endif()
endforeach()
target_include_directories(libJSBSim BEFORE INTERFACE
    $<BUILD_INTERFACE:${_fsim_jsbsim_patched}>)

# ---------------------------------------------------------------------------
# models/FGAuxiliary.cpp: the angle of attack's rate in a flow from the side.
#
# The angle of attack's rate is (u w' - w u') / (u^2 + w^2): the turn of the
# flow in the aircraft's plane of symmetry, divided by its speed in that plane
# squared. As the flow turns to come from the side - an aircraft stopped on a
# runway in a crosswind, its flow 90 degrees of sideslip - u and w fall towards
# zero while the flow is still felt, and the rate grows without bound: the
# E-7A, stopped in a 10 m/s wind from its side, read 38 rad/s, its lift and
# pitching moment's rate terms gave 33,000 lbf and 1.8 million lbf ft, and it
# was thrown 15 m off the runway (docs/flight-autonomy.md, 4.54). Beyond 60
# degrees of sideslip the rate is now faded with the share of the flow in that
# plane, to nothing in a flow from the side; within 60 degrees nothing changes.
# ---------------------------------------------------------------------------
_fsim_jsbsim_read(models/FGAuxiliary.cpp _text)
set(_old [=[      adot = (vAeroUVW(eU)*in.vUVWdot(eW) - vAeroUVW(eW)*in.vUVWdot(eU))/mUW;
]=])
set(_new [=[      adot = (vAeroUVW(eU)*in.vUVWdot(eW) - vAeroUVW(eW)*in.vUVWdot(eU))/mUW;
      // flightsim patch (cmake/JsbsimPatches.cmake): beyond 60 deg of sideslip
      // faded with the share of the flow in the plane of symmetry (it grew
      // without bound as the flow turned to come from the side)
      if (mUW < 0.25*Vt2) adot *= mUW/(0.25*Vt2);
]=])
_fsim_jsbsim_edit(_text _old _new FGAuxiliary.cpp "sideslip")
_fsim_jsbsim_write(models/FGAuxiliary.cpp _text Models)

# ---------------------------------------------------------------------------
# models/propulsion/FGTurbine.cpp: a staged afterburner (augmethod 2) lights as
# its fuel arrives.
#
# Upstream adds the reheat's thrust the step the lever passes military power,
# whatever the core is doing: an F-16 slammed from idle had its full 91 kN at
# 63 % core speed, the turbine still spooling, while the engine's own fuel flow
# rose toward the reheat's at the augmented rate it has (Seek at 5,000 lb/h
# a second). Now the reheat lights only with the core at military speed (the
# 97 % augmethod 1 gates on), and it is lit as far as that fuel has risen: its
# share of the way from the dry engine's flow to full reheat's, from the
# engine's own TSFC, ATSFC and thrust tables - so a larger reheat takes longer
# to light, and it goes out at the rate the fuel falls. The thrust adds that
# share of the reheat's, and the nozzle is opened by it (its area scheduled
# with the reheat's fuel), which flightsim reads as the reheat lit. Nothing
# changes for an engine whose lever stays at or below military power.
# ---------------------------------------------------------------------------
_fsim_jsbsim_read(models/propulsion/FGTurbine.cpp _text)
set(_old [=[  if (!Augmentation) {
    correctedTSFC = TSFC->GetValue();]=])
set(_new [=[  // flightsim patch: a staged afterburner's dry running is below, with it
  if (!Augmentation && AugMethod != 2) {
    correctedTSFC = TSFC->GetValue();]=])
_fsim_jsbsim_edit(_text _old _new FGTurbine.cpp "dry")
set(_old [=[  if (AugMethod == 2) {
    if (AugmentCmd > 0.0) {
      Augmentation = true;
      double tdiff = (MaxThrust * MaxThrustLookup->GetValue()) - thrust;
      thrust += (tdiff * std::min(AugmentCmd, 1.0));
      FuelFlow_pph = Seek(&FuelFlow_pph, thrust * ATSFC->GetValue(), 5000.0, 10000.0);
      NozzlePosition = Seek(&NozzlePosition, 1.0, 0.8, 0.8);
    } else {
      Augmentation = false;
    }
  }]=])
set(_new [=[  if (AugMethod == 2) {
    // flightsim patch (cmake/JsbsimPatches.cmake): the reheat asked for with
    // the core at military speed; lit as far as its fuel has risen from the
    // dry engine's flow toward full reheat's, at the engine's augmented rates
    // (an engine with no reheat - no ATSFC or reheat thrust table - runs dry)
    correctedTSFC = TSFC->GetValue();
    const double asked = N2 > 97.0 ? std::min(std::max(AugmentCmd, 0.0), 1.0) : 0.0;
    double lit = 0.0, maxThrust = thrust;
    if (Augmented == 1 && ATSFC && MaxThrustLookup && (asked > 0.0 || Augmentation)) {
      maxThrust = MaxThrust * MaxThrustLookup->GetValue();
      const double dryFuel = std::max(thrust * correctedTSFC, IdleFF);
      const double fullFuel = std::max(maxThrust * ATSFC->GetValue(), dryFuel + 1.0);
      FuelFlow_pph = Seek(&FuelFlow_pph, dryFuel + asked * (fullFuel - dryFuel), 5000.0, 10000.0);
      lit = std::min(std::max((FuelFlow_pph - dryFuel) / (fullFuel - dryFuel), 0.0), 1.0);
    }
    Augmentation = lit > 0.0;
    if (Augmentation) {
      thrust += (maxThrust - thrust) * lit;
      NozzlePosition = lit;
    } else {
      FuelFlow_pph = Seek(&FuelFlow_pph, thrust * correctedTSFC, 1000.0, 10000.0);
      if (FuelFlow_pph < IdleFF) FuelFlow_pph = IdleFF;
      NozzlePosition = Seek(&NozzlePosition, 1.0 - N2norm, 0.8, 0.8);
      thrust = thrust * (1.0 - BleedDemand);
      EPR = 1.0 + thrust/MilThrust;
    }
  }]=])
_fsim_jsbsim_edit(_text _old _new FGTurbine.cpp "reheat")
_fsim_jsbsim_write(models/propulsion/FGTurbine.cpp _text Propulsion)

# ---------------------------------------------------------------------------
# math/FGFunction.cpp: lazy on-demand per-frame caching for internal substeps.
#
# During high-rate internal integration substeps (e.g. 28..104 substeps per
# 1/120 s tick on guided missiles), FGAerodynamics::RunPreFunctions() eagerly
# evaluates hundreds of authored control/operating-point lookup tables that are
# only queried once at the end of the outer tick. Marking side-effect-free
# PreFunctions with a quiet-NaN sentinel while cached == false defers their
# evaluation to first GetValue() demand within the substep without altering
# FGFunction's ABI/layout or any computed bit.
# ---------------------------------------------------------------------------
_fsim_jsbsim_read(math/FGFunction.cpp _text)
set(_old [=[#include <iomanip>
]=])
set(_new [=[#include <cstdint>
#include <cstring>
#include <iomanip>
]=])
_fsim_jsbsim_edit(_text _old _new FGFunction.cpp "includes")
set(_old [=[namespace JSBSim {
]=])
set(_new [=[namespace JSBSim {

// flightsim patch (cmake/JsbsimPatches.cmake): zero-layout-change lazy per-frame
// caching for side-effect-free aerodynamics PreFunctions during internal substeps.
static thread_local bool gFsimLazyFunctionCacheMode = false;
static constexpr std::uint64_t kFsimLazyCacheSentinel = 0x7ff800000000F51Bull;
JSBSIM_API void FsimSetLazyFunctionCacheMode(bool lazy) noexcept { gFsimLazyFunctionCacheMode = lazy; }
]=])
_fsim_jsbsim_edit(_text _old _new FGFunction.cpp "lazy mode state")
set(_old [=[  double GetValue(void) const override {
    return cached ? cachedValue : f(Parameters);
  }
]=])
set(_new [=[  double GetValue(void) const override {
    if (cached) return cachedValue;
    const double val = f(Parameters);
    std::uint64_t bits = 0;
    std::memcpy(&bits, &cachedValue, sizeof(double));
    if (bits == kFsimLazyCacheSentinel) {
      auto* self = const_cast<aFunc<func_t, Nmin>*>(this);
      self->cachedValue = val;
      self->cached = true;
    }
    return val;
  }
]=])
_fsim_jsbsim_edit(_text _old _new FGFunction.cpp "aFunc lazy get")
set(_old [=[void FGFunction::cacheValue(bool cache)
{
  cached = false; // Must set cached to false prior to calling GetValue(), else
                  // it will _never_ calculate the value;
  if (cache) {
    cachedValue = GetValue();
    cached = true;
  }
}

//%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

double FGFunction::GetValue(void) const
{
  if (cached) return cachedValue;

  double val = Parameters[0]->GetValue();

  if (pCopyTo) pCopyTo->setDoubleValue(val);

  return val;
}
]=])
set(_new [=[void FGFunction::cacheValue(bool cache)
{
  cached = false; // Must set cached to false prior to calling GetValue(), else
                  // it will _never_ calculate the value;
  if (cache) {
    // flightsim patch: defer side-effect-free PreFunctions during internal substeps
    if (gFsimLazyFunctionCacheMode && !pCopyTo && !Parameters.empty()) {
      std::memcpy(&cachedValue, &kFsimLazyCacheSentinel, sizeof(double));
    } else {
      cachedValue = GetValue();
      cached = true;
    }
  } else {
    cachedValue = -HUGE_VAL;
  }
}

//%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

double FGFunction::GetValue(void) const
{
  if (cached) return cachedValue;

  double val = Parameters[0]->GetValue();

  if (pCopyTo) pCopyTo->setDoubleValue(val);

  std::uint64_t bits = 0;
  std::memcpy(&bits, &cachedValue, sizeof(double));
  if (bits == kFsimLazyCacheSentinel) {
    auto* self = const_cast<FGFunction*>(this);
    self->cachedValue = val;
    self->cached = true;
  }

  return val;
}
]=])
_fsim_jsbsim_edit(_text _old _new FGFunction.cpp "FGFunction lazy cache")
_fsim_jsbsim_write(math/FGFunction.cpp _text Math)

# ---------------------------------------------------------------------------
# math/FGTable.cpp: fast strtod XML table loading + O(1) hinted/binary search.
#
# 1. Replace per-number std::stringstream >> extraction during table load with
#    direct std::strtod scanning and pre-reserved storage (exact IEEE doubles
#    and identical illegal-character diagnostics).
# 2. Replace O(n) linear breakpoint scans with a thread-local direct-mapped
#    last-index hint + +/-1 neighbor check + binary search fallback (0-ULP
#    identical interval selection with zero FGTable ABI/layout change).
# ---------------------------------------------------------------------------
_fsim_jsbsim_read(math/FGTable.cpp _text)
set(_old [=[#include <assert.h>
#include <limits>
#include <optional>
]=])
set(_new [=[#include <assert.h>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <optional>
]=])
_fsim_jsbsim_edit(_text _old _new FGTable.cpp "includes")
set(_old [=[void AppendNumericData(Element* tableData, stringstream& buf)
{
  for (unsigned int i=0; i<tableData->GetNumDataLines(); ++i) {
    const string line = tableData->GetDataLine(i);
    if (line.find_first_not_of("0123456789.-+eE \t\n") != string::npos) {
      XMLLogException err(tableData);
      err << "   Illegal character found in line "
          << tableData->GetLineNumber() + i + 1 << ": \n" << line << "\n";
      throw err;
    }
    buf << line << " ";
  }
}
]=])
set(_new [=[struct TableHintSlot {
  const void* table = nullptr;
  unsigned int lastRow = 2u;
  unsigned int lastCol = 2u;
};

static TableHintSlot& HintSlotFor(const void* table) noexcept
{
  static thread_local TableHintSlot cache[2048];
  const std::uintptr_t h = (reinterpret_cast<std::uintptr_t>(table) >> 6u) ^
                           (reinterpret_cast<std::uintptr_t>(table) >> 17u);
  TableHintSlot& slot = cache[h & 2047u];
  if (slot.table != table) {
    slot.table = table;
    slot.lastRow = 2u;
    slot.lastCol = 2u;
  }
  return slot;
}

void ParseNumericData(Element* tableData, std::vector<double>& out, size_t expectedTotal)
{
  if (expectedTotal > out.size()) out.reserve(expectedTotal);
  const unsigned int numLines = tableData->GetNumDataLines();
  for (unsigned int i = 0; i < numLines; ++i) {
    const string& line = tableData->GetDataLine(i);
    if (line.find_first_not_of("0123456789.-+eE \t\n") != string::npos) {
      XMLLogException err(tableData);
      err << "   Illegal character found in line "
          << tableData->GetLineNumber() + i + 1 << ": \n" << line << "\n";
      throw err;
    }
    const char* p = line.c_str();
    const char* end = p + line.size();
    while (p < end) {
      while (p < end && (*p == ' ' || *p == '\t' || *p == '\n')) ++p;
      if (p >= end) break;
      char* next = nullptr;
      const double v = std::strtod(p, &next);
      if (next == p) break;
      out.push_back(v);
      p = next;
    }
  }
}
]=])
_fsim_jsbsim_edit(_text _old _new FGTable.cpp "fast numeric parser and hint cache")
set(_old [=[  if (leafData) {
    stringstream buf;
    AppendNumericData(leafData, buf);

    nDims = InferLeafDimension(leafData);

    switch (nDims) {
    case 1u:
      nRows = leafData->GetNumDataLines();
      nCols = 1u;
      Type = tt1D;
      // Fill unused elements with NaNs to detect illegal access.
      Data.push_back(std::numeric_limits<double>::quiet_NaN());
      Data.push_back(std::numeric_limits<double>::quiet_NaN());
      *this << buf;
      break;
    case 2u:
      nRows = leafData->GetNumDataLines()-1u;
      nCols = FindNumColumns(leafData->GetDataLine(0));
      Type = tt2D;
      // Fill unused elements with NaNs to detect illegal access.
      Data.push_back(std::numeric_limits<double>::quiet_NaN());
      *this << buf;
      break;
    default:
      assert(false); // Should never be called
      break;
    }
  }
]=])
set(_new [=[  if (leafData) {
    nDims = InferLeafDimension(leafData);

    switch (nDims) {
    case 1u:
      nRows = leafData->GetNumDataLines();
      nCols = 1u;
      Type = tt1D;
      Data.reserve(static_cast<size_t>(2u * nRows + 2u));
      // Fill unused elements with NaNs to detect illegal access.
      Data.push_back(std::numeric_limits<double>::quiet_NaN());
      Data.push_back(std::numeric_limits<double>::quiet_NaN());
      ParseNumericData(leafData, Data, static_cast<size_t>(2u * nRows + 2u));
      break;
    case 2u:
      nRows = leafData->GetNumDataLines()-1u;
      nCols = FindNumColumns(leafData->GetDataLine(0));
      Type = tt2D;
      Data.reserve(static_cast<size_t>(nRows + 1u) * (nCols + 1u));
      // Fill unused elements with NaNs to detect illegal access.
      Data.push_back(std::numeric_limits<double>::quiet_NaN());
      ParseNumericData(leafData, Data, static_cast<size_t>(nRows + 1u) * (nCols + 1u));
      break;
    default:
      assert(false); // Should never be called
      break;
    }
  }
]=])
_fsim_jsbsim_edit(_text _old _new FGTable.cpp "leaf direct parse")
set(_old [=[  // Search for the right breakpoint.
  // This is a linear search, the algorithm is O(n).
  unsigned int r = 2u;
  while (Data[r] < outerKey) r++;
]=])
set(_new [=[  // flightsim patch: O(1) cached-index hint + binary search (0-ULP identical)
  unsigned int r = 2u;
  if (nRows > 2u && outerKey > Data[2]) {
    TableHintSlot& slot = HintSlotFor(this);
    const unsigned int hint = slot.lastRow;
    if (hint >= 3u && hint <= nRows && Data[hint - 1u] < outerKey && outerKey <= Data[hint]) {
      r = hint;
    } else if (hint >= 2u && hint < nRows && Data[hint] < outerKey && outerKey <= Data[hint + 1u]) {
      r = hint + 1u;
      slot.lastRow = r;
    } else if (hint > 3u && hint <= nRows && Data[hint - 2u] < outerKey && outerKey <= Data[hint - 1u]) {
      r = hint - 1u;
      slot.lastRow = r;
    } else {
      unsigned int lo = 3u, hi = nRows;
      while (lo < hi) {
        const unsigned int mid = lo + ((hi - lo) >> 1u);
        if (Data[mid] < outerKey) lo = mid + 1u;
        else hi = mid;
      }
      r = lo;
      slot.lastRow = r;
    }
  }
]=])
_fsim_jsbsim_edit(_text _old _new FGTable.cpp "ND lookup search")
set(_old [=[  // Search for the right breakpoint.
  // This is a linear search, the algorithm is O(n).
  unsigned int r = 2;
  while (Data[2*r] < key) r++;
]=])
set(_new [=[  // flightsim patch: O(1) cached-index hint + binary search (0-ULP identical)
  unsigned int r = 2u;
  if (nRows > 2u && key > Data[4]) {
    TableHintSlot& slot = HintSlotFor(this);
    const unsigned int hint = slot.lastRow;
    if (hint >= 3u && hint <= nRows && Data[2u * hint - 2u] < key && key <= Data[2u * hint]) {
      r = hint;
    } else if (hint >= 2u && hint < nRows && Data[2u * hint] < key && key <= Data[2u * hint + 2u]) {
      r = hint + 1u;
      slot.lastRow = r;
    } else if (hint > 3u && hint <= nRows && Data[2u * hint - 4u] < key && key <= Data[2u * hint - 2u]) {
      r = hint - 1u;
      slot.lastRow = r;
    } else {
      unsigned int lo = 3u, hi = nRows;
      while (lo < hi) {
        const unsigned int mid = lo + ((hi - lo) >> 1u);
        if (Data[2u * mid] < key) lo = mid + 1u;
        else hi = mid;
      }
      r = lo;
      slot.lastRow = r;
    }
  }
]=])
_fsim_jsbsim_edit(_text _old _new FGTable.cpp "1D lookup search")
set(_old [=[  unsigned int c = 2;
  while(Data[c] < colKey && c < nCols) c++;
  double x0 = Data[c-1];
  double Span = Data[c] - x0;
  assert(Span > 0.0);
  double cFactor = Constrain(0.0, (colKey - x0) / Span, 1.0);

  if (nRows == 1) {
    double y0 = Data[(nCols+1)+c-1];
    return cFactor*(Data[(nCols+1)+c] - y0) + y0;
  }

  size_t r = 2;
  while(Data[r*(nCols+1)] < rowKey && r < nRows) r++;
  x0 = Data[(r-1)*(nCols+1)];
  Span = Data[r*(nCols+1)] - x0;
  assert(Span > 0.0);
  double rFactor = Constrain(0.0, (rowKey - x0) / Span, 1.0);
  double col1temp = rFactor*Data[r*(nCols+1)+c-1]+(1.0-rFactor)*Data[(r-1)*(nCols+1)+c-1];
  double col2temp = rFactor*Data[r*(nCols+1)+c]+(1.0-rFactor)*Data[(r-1)*(nCols+1)+c];

  return cFactor*(col2temp-col1temp)+col1temp;
]=])
set(_new [=[  // flightsim patch: O(1) cached-index hint + binary search (0-ULP identical)
  TableHintSlot& slot = HintSlotFor(this);
  unsigned int c = 2u;
  if (nCols > 2u && colKey > Data[2]) {
    if (colKey >= Data[nCols]) {
      c = nCols;
    } else {
      const unsigned int hint = slot.lastCol;
      if (hint >= 3u && hint <= nCols && Data[hint - 1u] < colKey && colKey <= Data[hint]) {
        c = hint;
      } else if (hint >= 2u && hint < nCols && Data[hint] < colKey && colKey <= Data[hint + 1u]) {
        c = hint + 1u;
        slot.lastCol = c;
      } else if (hint > 3u && hint <= nCols && Data[hint - 2u] < colKey && colKey <= Data[hint - 1u]) {
        c = hint - 1u;
        slot.lastCol = c;
      } else {
        unsigned int lo = 3u, hi = nCols;
        while (lo < hi) {
          const unsigned int mid = lo + ((hi - lo) >> 1u);
          if (Data[mid] < colKey) lo = mid + 1u;
          else hi = mid;
        }
        c = lo;
        slot.lastCol = c;
      }
    }
  }
  double x0 = Data[c-1];
  double Span = Data[c] - x0;
  assert(Span > 0.0);
  double cFactor = Constrain(0.0, (colKey - x0) / Span, 1.0);

  if (nRows == 1) {
    double y0 = Data[(nCols+1)+c-1];
    return cFactor*(Data[(nCols+1)+c] - y0) + y0;
  }

  const size_t stride = static_cast<size_t>(nCols) + 1u;
  size_t r = 2u;
  if (nRows > 2u && rowKey > Data[2u * stride]) {
    if (rowKey >= Data[static_cast<size_t>(nRows) * stride]) {
      r = nRows;
    } else {
      const unsigned int hint = slot.lastRow;
      if (hint >= 3u && hint <= nRows &&
          Data[static_cast<size_t>(hint - 1u) * stride] < rowKey &&
          rowKey <= Data[static_cast<size_t>(hint) * stride]) {
        r = hint;
      } else if (hint >= 2u && hint < nRows &&
                 Data[static_cast<size_t>(hint) * stride] < rowKey &&
                 rowKey <= Data[static_cast<size_t>(hint + 1u) * stride]) {
        r = hint + 1u;
        slot.lastRow = static_cast<unsigned int>(r);
      } else if (hint > 3u && hint <= nRows &&
                 Data[static_cast<size_t>(hint - 2u) * stride] < rowKey &&
                 rowKey <= Data[static_cast<size_t>(hint - 1u) * stride]) {
        r = hint - 1u;
        slot.lastRow = static_cast<unsigned int>(r);
      } else {
        unsigned int lo = 3u, hi = nRows;
        while (lo < hi) {
          const unsigned int mid = lo + ((hi - lo) >> 1u);
          if (Data[static_cast<size_t>(mid) * stride] < rowKey) lo = mid + 1u;
          else hi = mid;
        }
        r = lo;
        slot.lastRow = static_cast<unsigned int>(r);
      }
    }
  }
  x0 = Data[(r-1)*stride];
  Span = Data[r*stride] - x0;
  assert(Span > 0.0);
  double rFactor = Constrain(0.0, (rowKey - x0) / Span, 1.0);
  double col1temp = rFactor*Data[r*stride+c-1]+(1.0-rFactor)*Data[(r-1)*stride+c-1];
  double col2temp = rFactor*Data[r*stride+c]+(1.0-rFactor)*Data[(r-1)*stride+c];

  return cFactor*(col2temp-col1temp)+col1temp;
]=])
_fsim_jsbsim_edit(_text _old _new FGTable.cpp "2D lookup search")
_fsim_jsbsim_write(math/FGTable.cpp _text Math)
target_include_directories(Math PRIVATE ${FSIM_JSBSIM_SOURCE_DIR}/src/math)
