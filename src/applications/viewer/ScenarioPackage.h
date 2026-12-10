#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace fsim::app {

/// Metadata stored inside `fsim_scenario_package.json` at the root of a `.fsimscene` archive.
struct ScenarioPackageManifest {
    int schemaVersion = 1;
    std::string format = "fsim.scenario.package.v1";
    std::string scenarioId;
    std::string title;
    std::string entryFile = "main.py";
    std::string exportedAtUtc;
    std::string appVersion;
};

/// Result of exporting a scenario project into a portable `.fsimscene` / `.zip` archive.
struct ScenarioExportResult {
    std::filesystem::path packagePath;
    std::string scenarioId;
    std::string title;
    std::size_t fileCount = 0;
    std::uint64_t packageBytes = 0;
};

/// Result of importing a `.fsimscene` / `.zip` archive, scenario directory, or standalone `.py` file.
struct ScenarioImportResult {
    std::string scenarioId;          ///< Final unique scenario directory ID under scenariosDir
    std::string originalScenarioId;  ///< Preferred ID read from manifest / folder / filename
    std::string title;               ///< Display title from manifest or SCENARIO_META
    std::string entryFile;           ///< "main.py" or "scenario.py"
    std::filesystem::path installedDir;
    std::size_t fileCount = 0;
    bool renamedForCollision = false;
};

/// Convert an arbitrary UTF-8 string into a safe lowercase ASCII scenario ID slug
/// matching `ViewerControlServer::isValidScenarioId` (<= 48 chars so numeric suffixes fit cleanly).
std::string sanitizeScenarioIdSlug(const std::string& raw,
                                   const std::string& fallback = "imported_scenario");

/// Allocate a non-colliding scenario ID under `scenariosDir` (e.g. `id`, `id_2`, `id_3`, ...).
/// Never overwrites an existing directory under `scenariosDir`.
std::string allocateUniqueScenarioId(const std::filesystem::path& scenariosDir,
                                     const std::string& preferredId,
                                     bool* renamedOut = nullptr);

/// True if `path` looks like an importable scenario package (`.fsimscene`, `.zip`),
/// standalone `.py` script, or existing directory.
bool isSupportedScenarioImportPath(const std::filesystem::path& path) noexcept;

/// Export `scenariosDir/<scenarioId>` (safe project files only; excludes `runs/`, `__pycache__/`, dotfiles)
/// into a portable `.fsimscene` (standard ZIP) archive at `outputPackagePath`.
bool exportScenarioPackage(const std::filesystem::path& scenariosDir,
                           const std::string& scenarioId,
                           const std::filesystem::path& outputPackagePath,
                           const std::filesystem::path& pythonExe,
                           const std::string& appVersion,
                           ScenarioExportResult& outResult,
                           std::string& outError);

/// Safely import a scenario from:
///   1. A `.fsimscene` package (manifest + `files/`),
///   2. A `.zip` archive containing a scenario root or single top-level scenario directory,
///   3. A scenario directory containing `main.py` or `scenario.py`, or
///   4. A standalone `.py` scenario script.
/// Enforces Zip-Slip blocking, `ViewerControlServer::isSafeProjectRelativePath`, size/count caps,
/// required entry script verification, and automatic unique ID de-duplication.
bool importScenarioPackage(const std::filesystem::path& sourcePath,
                           const std::filesystem::path& scenariosDir,
                           const std::filesystem::path& pythonExe,
                           ScenarioImportResult& outResult,
                           std::string& outError);

/// Open a native OS Save File dialog for exporting a scenario package (`.fsimscene` / `.zip`).
bool browseExportScenarioPackagePath(void* ownerHwnd,
                                     const std::string& suggestedFileName,
                                     std::filesystem::path& outPath);

/// Open a native OS Open File dialog (supports multi-select) for importing scenario packages or `.py` scripts.
bool browseImportScenarioPackagePaths(void* ownerHwnd,
                                      std::vector<std::filesystem::path>& outPaths);

/// Pure-C++ uncompressed (STORE) ZIP writer & strict Zip-Slip-checked reader (also used as zero-dependency fallback).
bool writeUncompressedZipFromDir(const std::filesystem::path& sourceDir,
                                 const std::filesystem::path& outZipPath,
                                 std::string& outError);

bool extractUncompressedZipSafely(const std::filesystem::path& zipPath,
                                  const std::filesystem::path& destDir,
                                  std::string& outError);

} // namespace fsim::app
