#pragma once

// Private helpers shared between fsim_control_c.cpp and fsim_control_plans_reports_c.cpp.
// Internal to fsim.dll (hidden visibility); never installed or exported.

#include "fsim/fsim_c.h"
#include "Handles.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#ifndef FSIM_HAS
/// Whether the caller's struct (its struct_size) reaches past `member`.
#define FSIM_HAS(o, type, member) ((o)->struct_size >= offsetof(type, member) + sizeof((o)->member))
#endif

namespace fsim::sdk::control_c {

int absent(int code, const std::string& message) noexcept;
void toC(fsim_world* w, uint32_t vehicle, const fsim::control::CommandResult& r, fsim_command_result* out) noexcept;
std::uint32_t ownerOf(const fsim_world* world) noexcept;
fsim::control::CommandOptions optionsFor(const fsim_world* world, const fsim_command_options* o) noexcept;
const fsim::control::CapabilityDescriptor* capabilityAt(fsim_world* w, uint32_t id, uint32_t index);
bool toMode(int mode, const double* fields, uint32_t count, fsim::control::Command& out,
            fsim::control::PatternShape* shape = nullptr, fsim::control::CurveShape* curveShape = nullptr) noexcept;
bool toSource(int source, fsim::control::Source& out) noexcept;
bool zoneFromC(const fsim_op_zone& c, fsim::control::OpZone& z);
bool lineFromC(const fsim_op_line& c, fsim::control::OpLine& l);
bool volumeFromC(const fsim_op_volume& c, fsim::control::OpVolume& v);
bool fromBatch(fsim_world* world, const fsim_batch_command& b, fsim::control::BatchCommand& item,
               std::vector<fsim::control::Waypoint>& route, std::vector<fsim::control::BezierSegment>& curve,
               std::vector<fsim::control::NurbsSegment>& nurbs, fsim::control::PatternShape& shape,
               fsim::control::CurveShape& curveShape, std::vector<fsim::control::RouteLoiter>& loiters,
               std::vector<fsim::control::RouteState>& states, std::vector<fsim::control::RoutePath>& paths,
               std::vector<fsim::control::RouteBranch>& branches,
               std::vector<fsim::control::RouteTerminator>& terminators, fsim::control::OpZone& zone,
               fsim::control::OpLine& line, fsim::control::OpVolume& volume, fsim::control::MarshallCommand& marshall,
               fsim::control::InterceptCommand& intercept);
fsim_batch_command setpointOut(fsim_world* world);

} // namespace fsim::sdk::control_c
