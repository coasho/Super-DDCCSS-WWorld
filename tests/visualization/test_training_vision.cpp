// VIS-F native training-image provider verification (docs/architecture/modules/visualization/plan.md §6).
// Verifies permitted-view separation, zero segmentation/truth leakage on actor mounts, owned snapshot
// buffers, generation-checked reset/close lifetime, drop-policy semantics, and read-only rendering
// (World is never stepped by capture()).

#include "applications/training_visualization/TrainingVisionProvider.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#define CHECK(cond)                                                                           \
    do {                                                                                      \
        if (!(cond)) {                                                                        \
            std::fprintf(stderr, "%s:%d: check failed: %s\n", __FILE__, __LINE__, #cond);     \
            return 1;                                                                         \
        }                                                                                     \
    } while (0)

int main(int argc, char** argv) {
    using namespace fsim;
    using namespace fsim::training_vision;

    auto makeWorld = [&](const char* name) {
        WorldOptions wo;
        wo.name = name;
        wo.publish = false;
        wo.workers = 1;
        wo.pinWorkers = false;
        if (argc > 1) wo.jsbsimRoot = argv[1];
        auto w = std::make_unique<World>(wo);
        w->environment().setTime(Utc{2026, 6, 21, 20, 0, 0.0});
        return w;
    };

    auto world1 = makeWorld("training-vision-ep1");
    VehicleSpec ownSpec;
    ownSpec.name = "blue-1";
    ownSpec.type = "jsbsim:c172x";
    ownSpec.initial.altitudeMslM = 2000.0;
    ownSpec.initial.headingDeg = 90.0;
    ownSpec.initial.airspeedTrueMs = 60.0;
    Vehicle own = world1->createVehicle(ownSpec);

    VehicleSpec tgtSpec = ownSpec;
    tgtSpec.name = "red-1";
    tgtSpec.initial.longitudeDeg += 0.0006; // ~50 m ahead
    Vehicle target = world1->createVehicle(tgtSpec);
    (void)target;

    world1->step();

    // Default ProviderOptions enforce strict actor isolation (publish=false, segmentation=false).
    ProviderOptions defaultOpts;
    CHECK(!defaultOpts.vision.publish);
    CHECK(!defaultOpts.vision.segmentation);

    // Enable segmentation on the provider so we can test both actor refusal and referee access.
    ProviderOptions opts;
    opts.vision.earth = false;
    opts.vision.segmentation = true;
    opts.vision.publish = false;

    std::unique_ptr<TrainingVisionProvider> provider;
    try {
        provider = std::make_unique<TrainingVisionProvider>(*world1, opts);
    } catch (const Error& e) {
        std::fprintf(stderr, "skipping: %s\n", e.what());
        return 77; // No Vulkan device available (e.g. headless CI runner)
    }

    CHECK(provider->generation() == 1);
    CHECK(!provider->closed());

    // 1. ActorPermitted mount requesting segmentation truth MUST be refused.
    {
        MountSpec illegal;
        illegal.serviceId = 1001;
        illegal.mountName = "illegal-actor-seg";
        illegal.permission = ViewPermission::ActorPermitted;
        illegal.camera.width = 64;
        illegal.camera.height = 64;
        illegal.camera.segmentation = true;
        bool threw = false;
        try {
            (void)provider->addMount(own, illegal);
        } catch (const Error&) {
            threw = true;
        }
        CHECK(threw);
    }

    // 2. Mount ActorPermitted (strict cadence), ActorPermitted (presentation-only drop), and RefereeDiagnostic.
    MountSpec actorStrictSpec;
    actorStrictSpec.serviceId = 1001;
    actorStrictSpec.mountName = "nose-eots";
    actorStrictSpec.permission = ViewPermission::ActorPermitted;
    actorStrictSpec.dropPolicy = DropPolicy::StrictObservationCadence;
    actorStrictSpec.camera.width = 96;
    actorStrictSpec.camera.height = 64;
    actorStrictSpec.camera.fovDeg = 60.0;
    actorStrictSpec.camera.offsetBodyM[0] = 2.0;
    actorStrictSpec.camera.depth = true;
    actorStrictSpec.camera.segmentation = false;
    MountHandle actorStrict = provider->addMount(own, actorStrictSpec);

    MountSpec actorPresSpec = actorStrictSpec;
    actorPresSpec.serviceId = 1002;
    actorPresSpec.mountName = "nose-preview";
    actorPresSpec.dropPolicy = DropPolicy::PresentationOnly;
    actorPresSpec.camera.depth = false;
    MountHandle actorPres = provider->addMount(own, actorPresSpec);

    MountSpec refSpec = actorStrictSpec;
    refSpec.serviceId = 9001;
    refSpec.mountName = "referee-seg";
    refSpec.permission = ViewPermission::RefereeDiagnostic;
    refSpec.camera.segmentation = true;
    MountHandle refHandle = provider->addMount(own, refSpec);

    CHECK(provider->activeMountCount() == 3);
    CHECK(actorStrict.valid());
    CHECK(actorStrict.generation() == 1);
    CHECK(actorStrict.vehicleId() == own.id());
    CHECK(refHandle.permission() == ViewPermission::RefereeDiagnostic);

    // 3. Before first capture: Empty.
    PermittedImageSnapshot snap;
    CHECK(actorStrict.readPermitted(snap) == CaptureStatus::Empty);

    // 4. Read-only capture: World time and step count MUST NOT advance.
    const double simTimeBefore = world1->time();
    const std::uint64_t worldStepsBefore = world1->worldSteps();
    CHECK(provider->capture(/*decisionTick=*/0) == CaptureStatus::Ok);
    CHECK(world1->time() == simTimeBefore);
    CHECK(world1->worldSteps() == worldStepsBefore);
    CHECK(provider->captureCount() == 1);

    // 5. Actor permitted snapshot check + non-consuming repeat read + zero diagnostic leakage.
    CHECK(actorStrict.readPermitted(snap) == CaptureStatus::Ok);
    CHECK(snap.meta.valid);
    CHECK(!snap.meta.diagnosticOnly);
    CHECK(!snap.meta.frameDropped);
    CHECK(snap.meta.serviceId == 1001);
    CHECK(snap.meta.vehicleId == own.id());
    CHECK(snap.meta.mountName == "nose-eots");
    CHECK(snap.meta.generation == 1);
    CHECK(snap.meta.tick == 0);
    CHECK(std::abs(snap.meta.simTimeS - simTimeBefore) < 1e-12);
    CHECK(snap.meta.width == 96 && snap.meta.height == 64);
    CHECK(snap.meta.renderLatencyMs >= 0.0);
    CHECK(snap.rgb.size() == 96u * 64u * 3u);
    CHECK(snap.depthM.size() == 96u * 64u);

    // Target aircraft ~50 m ahead should appear in the depth image.
    float nearestM = 1e30f;
    for (float d : snap.depthM) nearestM = std::min(nearestM, d);
    CHECK(nearestM > 5.0f && nearestM < 200.0f);

    // Non-consuming repeat read produces identical owned bytes.
    PermittedImageSnapshot snapRepeat;
    CHECK(actorStrict.readPermitted(snapRepeat) == CaptureStatus::Ok);
    CHECK(snapRepeat.rgb == snap.rgb);
    CHECK(snapRepeat.depthM == snap.depthM);

    // Actor handle MUST NEVER read diagnostic/segmentation snapshots.
    DiagnosticImageSnapshot actorDiag;
    CHECK(actorStrict.readDiagnostic(actorDiag) == CaptureStatus::PermissionDenied);
    CHECK(actorDiag.segmentationIds.empty());

    // Referee handle CAN read diagnostic snapshot with segmentation IDs.
    DiagnosticImageSnapshot refDiag;
    CHECK(refHandle.readDiagnostic(refDiag) == CaptureStatus::Ok);
    CHECK(refDiag.meta.valid);
    CHECK(refDiag.meta.diagnosticOnly);
    CHECK(refDiag.meta.format == ImageFormat::SegmentationU16);
    CHECK(refDiag.segmentationIds.size() == 96u * 64u);
    std::size_t nonZeroSeg = 0;
    for (std::uint16_t id : refDiag.segmentationIds) {
        if (id != 0) ++nonZeroSeg;
    }
    CHECK(nonZeroSeg > 0);

    // 6. Drop policy semantics: StrictObservationCadence invalidates, PresentationOnly preserves last frame.
    CHECK(provider->capture(/*decisionTick=*/1, /*dropThisFrame=*/true) == CaptureStatus::CadenceFrameDropped);
    CHECK(world1->time() == simTimeBefore);
    PermittedImageSnapshot strictDropped;
    CHECK(actorStrict.readPermitted(strictDropped) == CaptureStatus::CadenceFrameDropped);
    CHECK(!strictDropped.meta.valid);
    CHECK(strictDropped.meta.frameDropped);
    CHECK(strictDropped.rgb.empty());

    PermittedImageSnapshot presDropped;
    CHECK(actorPres.readPermitted(presDropped) == CaptureStatus::Ok);
    CHECK(presDropped.meta.valid);
    CHECK(presDropped.meta.frameDropped);
    CHECK(presDropped.rgb.size() == 96u * 64u * 3u);

    // 7. Move provider: existing MountHandle remains valid and bound to the moved provider.
    TrainingVisionProvider movedProvider = std::move(*provider);
    CHECK(movedProvider.capture(/*decisionTick=*/2) == CaptureStatus::Ok);
    PermittedImageSnapshot postMoveSnap;
    CHECK(actorStrict.readPermitted(postMoveSnap) == CaptureStatus::Ok);
    CHECK(postMoveSnap.meta.tick == 2);
    const std::vector<std::uint8_t> ownedBytesBeforeReset = postMoveSnap.rgb;

    // 8. Episode reset on a fresh World: generation increments and prior handles fail StaleGeneration.
    auto world2 = makeWorld("training-vision-ep2");
    Vehicle own2 = world2->createVehicle(ownSpec);
    world2->step();

    const std::uint64_t gen2 = movedProvider.notifyReset(*world2);
    CHECK(gen2 == 2);
    CHECK(movedProvider.generation() == 2);
    CHECK(!actorStrict.valid());
    CHECK(!refHandle.valid());
    PermittedImageSnapshot staleSnap;
    CHECK(actorStrict.readPermitted(staleSnap) == CaptureStatus::StaleGeneration);
    DiagnosticImageSnapshot staleDiag;
    CHECK(refHandle.readDiagnostic(staleDiag) == CaptureStatus::StaleGeneration);
    CHECK(!movedProvider.removeMount(actorStrict));

    // Re-mount on new generation succeeds cleanly.
    MountHandle gen2Handle = movedProvider.addMount(own2, actorStrictSpec);
    CHECK(gen2Handle.valid());
    CHECK(gen2Handle.generation() == 2);
    CHECK(movedProvider.capture(/*decisionTick=*/0) == CaptureStatus::Ok);
    PermittedImageSnapshot gen2Snap;
    CHECK(gen2Handle.readPermitted(gen2Snap) == CaptureStatus::Ok);
    CHECK(gen2Snap.meta.generation == 2);

    // 9. Close safety and owned buffer survival.
    movedProvider.close();
    CHECK(movedProvider.closed());
    CHECK(!gen2Handle.valid());
    CHECK(gen2Handle.readPermitted(gen2Snap) == CaptureStatus::Closed);
    CHECK(movedProvider.capture(/*decisionTick=*/1) == CaptureStatus::Closed);
    CHECK(postMoveSnap.rgb == ownedBytesBeforeReset);

    bool addAfterCloseThrew = false;
    try {
        (void)movedProvider.addMount(own2, actorStrictSpec);
    } catch (const Error&) {
        addAfterCloseThrew = true;
    }
    CHECK(addAfterCloseThrew);

    std::printf("training_vision: all VIS-F permitted-view, metadata, lifetime, and read-only checks passed\n");
    return 0;
}
