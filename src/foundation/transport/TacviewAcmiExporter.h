#pragma once

// Standard Tacview ACMI 2.2 exporter (FileType=text/acmi/tacview, FileVersion=2.2).
// Converts any native Recording (.fsrec raw or FSZ1 compressed) into a UTF-8 Tacview
// telemetry file with WGS-84 geodetic coordinates (Lon|Lat|Alt|Roll|Pitch|Yaw),
// delta-compressed updates, accurate Air/Weapon/Ground types, faction colors,
// lifecycle removals, and engagement event markers.

#include "foundation/transport/Recording.h"

#include <cstdint>
#include <filesystem>
#include <string>

namespace fsim::ipc {

struct TacviewAcmiExportOptions {
    /// ISO-8601 UTC timestamp for frame 0 (empty = auto-derive from recording's epochUtcSeconds, else "2026-01-01T00:00:00Z").
    std::string referenceTimeUtc;
    /// Optional override for 0,Title=... (defaults to RecordingHeader::name).
    std::string title;
    /// Optional author / tool metadata.
    std::string dataSource = "Super-DDCCSS-WWorld";
    /// Minimum delta thresholds to suppress redundant unchanged coordinates.
    double minAngleDeltaDeg = 1e-7;
    double minAltitudeDeltaM = 0.05;
    double minAttitudeDeltaDeg = 0.05;
};

struct TacviewAcmiExportStats {
    std::size_t framesExported = 0;
    std::size_t uniqueObjects = 0;
    std::size_t eventsExported = 0;
    std::uint64_t bytesWritten = 0;
};

/// Export an already-loaded Recording to a Tacview ACMI 2.2 `.txt.acmi` / `.acmi` file.
bool exportRecordingToTacviewAcmi(const Recording& recording,
                                  const std::filesystem::path& outputPath,
                                  const TacviewAcmiExportOptions& options = {},
                                  TacviewAcmiExportStats* statsOut = nullptr,
                                  std::string* error = nullptr);

/// Convenience overload: load `fsrecPath` (raw FSREC or compressed FSZ1) and export to Tacview ACMI 2.2.
bool exportRecordingFileToTacviewAcmi(const std::filesystem::path& fsrecPath,
                                      const std::filesystem::path& outputPath,
                                      const TacviewAcmiExportOptions& options = {},
                                      TacviewAcmiExportStats* statsOut = nullptr,
                                      std::string* error = nullptr);

} // namespace fsim::ipc
