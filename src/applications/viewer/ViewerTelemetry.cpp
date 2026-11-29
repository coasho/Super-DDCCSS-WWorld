#include "applications/viewer/ViewerTelemetry.h"

#include "foundation/core/Log.h"
#include "foundation/core/Units.h"
#include "foundation/platform/Clock.h"
#include "foundation/platform/Threads.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <tuple>

namespace fsim::app {

ViewerTelemetry::ViewerTelemetry(ViewerTelemetryConfig config) : config_(std::move(config)) {
    stats_.cpu0 = platform::processCpuSeconds();

    if (!config_.poseTracePath.empty()) {
        poseTraceFile_ = std::fopen(config_.poseTracePath.c_str(), "wb");
        if (poseTraceFile_) {
            poseTraceBuf_.resize(256u * 1024u);
            std::setvbuf(poseTraceFile_, poseTraceBuf_.data(), _IOFBF, poseTraceBuf_.size());
            poseTraceStartNs_ = platform::Clock::nanoseconds();
            std::fprintf(poseTraceFile_,
                         "frame,wall_s,frame_dt_ms,batch_seq,batch_sim_t,render_sim_t,oldest_sim_t,newest_sim_t,"
                         "since_pub_ms,pace,ring_n,slot,entity_id,vis,sel,name,type,"
                         "mx,my,mz,fx,fy,fz,rx,ry,rz,dx,dy,dz,"
                         "raw_px,raw_py,raw_pz,raw_qw,raw_qx,raw_qy,raw_qz,"
                         "vx_b,vy_b,vz_b,wx_b,wy_b,wz_b,roll_deg,pitch_deg,yaw_deg,"
                         "cam_ex,cam_ey,cam_ez,cam_cx,cam_cy,cam_cz\n");
            LOG_INFO("app") << "viewer pose trace enabled: " << config_.poseTracePath;
        } else {
            LOG_WARN("app") << "could not open FSIM_VIEWER_POSE_TRACE: " << config_.poseTracePath;
        }
    }

    if (!config_.perfTracePath.empty()) {
        perfTraceFile_ = std::fopen(config_.perfTracePath.c_str(), "wb");
        if (perfTraceFile_) {
            perfTraceBuf_.resize(256u * 1024u);
            std::setvbuf(perfTraceFile_, perfTraceBuf_.data(), _IOFBF, perfTraceBuf_.size());
            perfTraceStartNs_ = platform::Clock::nanoseconds();
            std::fprintf(perfTraceFile_,
                         "frame,wall_s,sim_s,dt_ms,fps_inst,fps_smooth,"
                         "target,is_weapon,alt_m,mach,alpha_deg,beta_deg,load_g,afterburner,alive,debris,"
                         "cam_mode,align_nose,cam_dist_m,cam_az_body_deg,cam_el_body_deg,"
                         "cam_az_enu_deg,cam_el_enu_deg,cam_view_pitch_deg,cam_alt_m,cam_vs_exhaust_deg,cam_vs_sun_deg,"
                         "vapour_shown,flame_count,vapour_covered,vapour_scale,vapour_dispatch_tx,gas_laid_frac,vapour_edge,"
                         "cpu_app_ms,cpu_record_ms,cpu_present_ms,"
                         "gpu_valid,gpu_total_ms,gpu_clouds_march_ms,gpu_vapour_march_ms,gpu_vehicles_ms,"
                         "gpu_clouds_over_ms,gpu_clouds_under_ms,gpu_contrails_ms,gpu_flow_march_ms,gpu_gas_ms,"
                         "gpu_debris_back_ms,gpu_debris_front_ms,gpu_flow_comp_ms,gpu_combat_ms,"
                         "gpu_sky_earth_ms,gpu_prepass_ms,gpu_scene_copy_ms,gpu_gap_ms\n");
            LOG_INFO("app") << "viewer perf trace enabled: " << config_.perfTracePath;
        } else {
            LOG_WARN("app") << "could not open perf trace file: " << config_.perfTracePath;
        }
    }
}

ViewerTelemetry::~ViewerTelemetry() {
    close();
}

void ViewerTelemetry::close() noexcept {
    if (poseTraceFile_) {
        std::fflush(poseTraceFile_);
        std::fclose(poseTraceFile_);
        poseTraceFile_ = nullptr;
    }
    if (perfTraceFile_) {
        std::fflush(perfTraceFile_);
        std::fclose(perfTraceFile_);
        perfTraceFile_ = nullptr;
    }
}

void ViewerTelemetry::accumulateFlowCost(const world::FlowVolumes::Cost& c) noexcept {
    if (!(config_.statsDurationS > 0.0)) return;
    stats_.flowGpu += c.solverGpuMs;
    stats_.flowCpu += c.cpuMs;
    stats_.flowPack += c.packMs;
    stats_.flowGpuMax = std::max(stats_.flowGpuMax, c.solverGpuMs);
    stats_.flowCpuMax = std::max(stats_.flowCpuMax, c.cpuMs);
    stats_.flowWorker += c.workerMs;
    stats_.flowWorkerMax = std::max(stats_.flowWorkerMax, c.workerMs);
    stats_.flowWaiting = std::max<std::uint64_t>(stats_.flowWaiting, c.waiting);
    stats_.flowLeaves = std::max<std::uint64_t>(stats_.flowLeaves, c.leaves);
    stats_.flowPages = std::max<std::uint64_t>(stats_.flowPages, c.pages);
    ++stats_.flowFrames;
}

void ViewerTelemetry::maybePrintVehicleTrace(const SessionFrame& frame) {
    if (config_.traceSlot < 0 || !frame.rawBatch) return;
    const std::size_t idx = static_cast<std::size_t>(config_.traceSlot);
    if (idx >= frame.rawBatch->states.size()) return;
    if (frame.rawBatch->simTime - lastVehicleTraceTime_ < 1.0) return;
    lastVehicleTraceTime_ = frame.rawBatch->simTime;
    const auto& st = frame.rawBatch->states[idx];
    std::printf("trace t=%6.2f v%d lat %.5f lon %.5f alt %8.2f agl %8.2f tas %7.2f vz %7.2f roll %6.1f pitch %6.1f ground %d%s\n",
                frame.rawBatch->simTime, config_.traceSlot,
                units::radiansToDegrees(st.latitudeRad), units::radiansToDegrees(st.longitudeRad),
                st.altitudeMslM, st.altitudeAglM, st.airspeedTrueMs, -st.velocityNedMs[2],
                units::radiansToDegrees(st.eulerRad[0]), units::radiansToDegrees(st.eulerRad[1]),
                st.onGround ? 1 : 0, st.diverged ? " DIVERGED" : "");
    std::fflush(stdout);
}

void ViewerTelemetry::recordPreFrame(const SessionFrame& frame,
                                     int selectedSlot,
                                     const sim::VehicleState* target,
                                     const world::VehicleVisuals& visuals,
                                     const world::WingVapour& vapour,
                                     const world::CameraController& camera,
                                     const render::Viewer& viewer,
                                     const vsg::EllipsoidModel& ellipsoid,
                                     const vsg::dvec3& sunDir,
                                     std::size_t perfWritePool) {
    static const std::vector<unsigned char> kEmptyAlive;
    static const std::vector<VehicleSlotDescriptor> kEmptySlots;
    static const std::vector<ui::MonitorGui::VehicleMeta> kEmptyMeta;
    const auto& alive = frame.alive ? *frame.alive : kEmptyAlive;
    const auto& slotDescs = frame.slots ? *frame.slots : kEmptySlots;
    const auto& meta = frame.vehicleMeta ? *frame.vehicleMeta : kEmptyMeta;

    if (poseTraceFile_ && frame.rawBatch) {
        ++poseTraceFrame_;
        const std::int64_t nowNs = platform::Clock::nanoseconds();
        const double wallS = static_cast<double>(nowNs - poseTraceStartNs_) * 1e-9;
        const double frameDtMs = viewer.frameSeconds() * 1e3;
        const std::int64_t newestNs = frame.interpMetrics.newestWallNs;
        const double sincePubMs = newestNs != 0 ? static_cast<double>(nowNs - newestNs) * 1e-6 : -1.0;
        const auto& drawnStates = frame.drawnStates;
        const vsg::dvec3 camE = viewer.lookAt()->eye;
        const vsg::dvec3 camC = viewer.lookAt()->center;
        const std::size_t n = std::min({alive.size(), drawnStates.size(), frame.rawBatch->states.size()});
        for (std::size_t i = 0; i < n; ++i) {
            if (!alive[i]) continue;
            const vsg::dmat4 m = visuals.modelTransform(i);
            const auto& ds = drawnStates[i];
            const auto& rs = frame.rawBatch->states[i];
            const char* nm = (i < meta.size() && !meta[i].name.empty()) ? meta[i].name.c_str() : "";
            const char* tp = (i < meta.size() && !meta[i].type.empty()) ? meta[i].type.c_str() : "";
            const std::uint32_t entityId = i < slotDescs.size() ? slotDescs[i].id : 0u;
            std::fprintf(poseTraceFile_,
                         "%llu,%.6f,%.4f,%llu,%.6f,%.6f,%.6f,%.6f,%.3f,%.5f,%zu,%zu,%u,%d,%d,%s,%s,"
                         "%.4f,%.4f,%.4f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,"
                         "%.4f,%.4f,%.4f,%.8f,%.8f,%.8f,%.8f,"
                         "%.4f,%.4f,%.4f,%.6f,%.6f,%.6f,%.4f,%.4f,%.4f,"
                         "%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n",
                         static_cast<unsigned long long>(poseTraceFrame_), wallS, frameDtMs,
                         static_cast<unsigned long long>(frame.rawBatch->sequence), frame.rawBatch->simTime,
                         frame.interpMetrics.renderSimTime, frame.interpMetrics.oldestSimTime,
                         frame.interpMetrics.newestSimTime, sincePubMs, frame.interpMetrics.pace,
                         frame.interpMetrics.ringSize, i, entityId, visuals.visible(i) ? 1 : 0,
                         (selectedSlot == static_cast<int>(i)) ? 1 : 0, nm, tp,
                         m(3, 0), m(3, 1), m(3, 2),
                         m(0, 0), m(0, 1), m(0, 2),
                         m(1, 0), m(1, 1), m(1, 2),
                         m(2, 0), m(2, 1), m(2, 2),
                         rs.positionEcef[0], rs.positionEcef[1], rs.positionEcef[2],
                         rs.attitudeEcefToBody[0], rs.attitudeEcefToBody[1], rs.attitudeEcefToBody[2], rs.attitudeEcefToBody[3],
                         ds.velocityBodyMs[0], ds.velocityBodyMs[1], ds.velocityBodyMs[2],
                         ds.angularRateBodyRadS[0], ds.angularRateBodyRadS[1], ds.angularRateBodyRadS[2],
                         units::radiansToDegrees(ds.eulerRad[0]), units::radiansToDegrees(ds.eulerRad[1]),
                         units::radiansToDegrees(ds.eulerRad[2]),
                         camE.x, camE.y, camE.z, camC.x, camC.y, camC.z);
        }
        if (poseTraceFrame_ % 60 == 0) std::fflush(poseTraceFile_);
    }

    if (perfTraceFile_) {
        ++perfTraceFrame_;
        PerfTraceRow row;
        row.populated = true;
        row.frame = perfTraceFrame_;
        row.wallS = static_cast<double>(platform::Clock::nanoseconds() - perfTraceStartNs_) * 1e-9;
        row.simS = frame.hasBatch ? frame.simTime : 0.0;
        row.aliveCount = static_cast<int>(std::count(alive.begin(), alive.end(), static_cast<unsigned char>(1)));
        row.debrisCount = frame.debrisFrame ? static_cast<int>(frame.debrisFrame->bodies.size()) : 0;
        row.camMode = static_cast<int>(camera.mode());
        row.alignNose = camera.alignWithNose() ? 1 : 0;
        row.vap = vapour.telemetry();
        const vsg::dvec3 camEye = viewer.lookAt()->eye;
        const vsg::dvec3 camCenter = viewer.lookAt()->center;
        const vsg::dvec3 camLook = vsg::length2(camCenter - camEye) > 1e-12
            ? vsg::normalize(camCenter - camEye)
            : vsg::dvec3(1.0, 0.0, 0.0);
        const vsg::dvec3 camUp = vsg::length2(camEye) > 1e-12 ? vsg::normalize(camEye) : vsg::dvec3(0.0, 0.0, 1.0);
        row.camViewPitchDeg = units::radiansToDegrees(std::asin(std::clamp(vsg::dot(camLook, camUp), -1.0, 1.0)));
        row.camAltM = ellipsoid.convertECEFToLatLongAltitude(camEye).z;
        if (vsg::length2(sunDir) > 1e-12) {
            row.camVsSunDeg = units::radiansToDegrees(std::acos(std::clamp(vsg::dot(camLook, vsg::normalize(sunDir)), -1.0, 1.0)));
        }
        const std::size_t selIdx = static_cast<std::size_t>(std::max(selectedSlot, 0));
        if (target && selIdx < alive.size() && alive[selIdx]) {
            row.targetName = (selIdx < meta.size() && !meta[selIdx].name.empty())
                ? meta[selIdx].name
                : ("slot_" + std::to_string(selIdx));
            row.isWeapon = !visuals.shape(selIdx).rockets.empty() ? 1 : 0;
            row.altM = std::isfinite(target->altitudeMslM) ? target->altitudeMslM : 0.0;
            row.mach = std::isfinite(target->mach) ? target->mach : 0.0;
            row.alphaDeg = std::isfinite(target->alphaRad) ? units::radiansToDegrees(target->alphaRad) : 0.0;
            row.betaDeg = std::isfinite(target->betaRad) ? units::radiansToDegrees(target->betaRad) : 0.0;
            row.loadG = std::isfinite(target->loadFactor) ? target->loadFactor : 0.0;
            double maxAb = 0.0;
            for (int e = 0; e < target->engineCount && e < sim::VehicleState::kMaxEngines; ++e) {
                if (std::isfinite(target->afterburner[e])) maxAb = std::max(maxAb, target->afterburner[e]);
            }
            row.afterburner = maxAb;
            const vsg::dvec3 tPos(target->positionEcef[0], target->positionEcef[1], target->positionEcef[2]);
            const vsg::dvec3 rel = camEye - tPos;
            const double dist = vsg::length(rel);
            row.camDistM = dist;
            if (dist > 1e-6) {
                const vsg::dvec3 relHat = rel / dist;
                const vsg::dvec3 bFwd(target->rotationBodyToEcef[0], target->rotationBodyToEcef[3], target->rotationBodyToEcef[6]);
                const vsg::dvec3 bRight(target->rotationBodyToEcef[1], target->rotationBodyToEcef[4], target->rotationBodyToEcef[7]);
                const vsg::dvec3 bDown(target->rotationBodyToEcef[2], target->rotationBodyToEcef[5], target->rotationBodyToEcef[8]);
                if (vsg::length2(bFwd) > 0.25 && vsg::length2(bRight) > 0.25 && vsg::length2(bDown) > 0.25) {
                    const vsg::dvec3 fn = vsg::normalize(bFwd), rn = vsg::normalize(bRight), un = -vsg::normalize(bDown);
                    const double rx = vsg::dot(relHat, fn), ry = vsg::dot(relHat, rn), rz = vsg::dot(relHat, un);
                    row.camAzBodyDeg = units::radiansToDegrees(std::atan2(ry, rx));
                    row.camElBodyDeg = units::radiansToDegrees(std::asin(std::clamp(rz, -1.0, 1.0)));
                    row.camVsExhaustDeg = units::radiansToDegrees(std::acos(std::clamp(vsg::dot(camLook, fn), -1.0, 1.0)));
                }
                const vsg::dvec3 tUp = vsg::normalize(tPos);
                vsg::dvec3 tEast = vsg::cross(vsg::dvec3(0.0, 0.0, 1.0), tUp);
                if (vsg::length2(tEast) < 1e-12) tEast = vsg::dvec3(0.0, 1.0, 0.0);
                tEast = vsg::normalize(tEast);
                const vsg::dvec3 tNorth = vsg::normalize(vsg::cross(tUp, tEast));
                row.camAzEnuDeg = units::radiansToDegrees(std::atan2(vsg::dot(relHat, tEast), vsg::dot(relHat, tNorth)));
                row.camElEnuDeg = units::radiansToDegrees(std::asin(std::clamp(vsg::dot(relHat, tUp), -1.0, 1.0)));
            }
        } else {
            row.targetName = "detached";
            row.camDistM = vsg::length(camEye - camCenter);
        }
        perfTraceRing_[perfWritePool] = std::move(row);
    }
}

bool ViewerTelemetry::recordPostFrame(const SessionFrame& frame,
                                      int selectedSlot,
                                      double wallSeconds,
                                      render::Viewer& viewer,
                                      render::GpuTimer& gpuTimer,
                                      std::size_t perfWritePool,
                                      bool isDemo) {
    if (perfTraceFile_) {
        auto& wr = perfTraceRing_[perfWritePool];
        const auto& ft = viewer.timing();
        wr.dtMs = viewer.frameSeconds() * 1e3;
        wr.fpsInst = viewer.frameSeconds() > 1e-6 ? 1.0 / viewer.frameSeconds() : 0.0;
        wr.fpsSmooth = viewer.fps();
        wr.cpuAppMs = ft.app * 1e3;
        wr.cpuRecordMs = ft.record * 1e3;
        wr.cpuPresentMs = ft.present * 1e3;
    }

    const bool gpuActive = wantsGpuTimer();
    const std::size_t perfReadPool = gpuActive ? ((gpuTimer.currentPool() + 1) % render::GpuTimer::kRing) : 0;
    if (gpuActive && viewer.window()) {
        gpuTimer.frameDone(*viewer.window()->getOrCreateDevice(),
                           viewer.window()->getOrCreatePhysicalDevice()->getProperties().limits.timestampPeriod);
    }

    if (perfTraceFile_ && perfTraceRing_[perfReadPool].populated) {
        const auto& r = perfTraceRing_[perfReadPool];
        const auto& g = gpuTimer.lastFrame();
        const auto gp = [&](const char* k) -> double {
            if (!g.valid) return 0.0;
            const auto it = g.passMs.find(k);
            return it != g.passMs.end() ? it->second : 0.0;
        };
        std::fprintf(perfTraceFile_,
                     "%llu,%.4f,%.3f,%.3f,%.1f,%.1f,"
                     "%s,%d,%.1f,%.3f,%.2f,%.2f,%.2f,%.3f,%d,%d,"
                     "%d,%d,%.2f,%.2f,%.2f,"
                     "%.2f,%.2f,%.2f,%.1f,%.2f,%.2f,"
                     "%u,%u,%.4f,%.3f,%u,%.4f,%d,"
                     "%.3f,%.3f,%.3f,"
                     "%d,%.3f,%.3f,%.3f,%.3f,"
                     "%.3f,%.3f,%.3f,%.3f,%.3f,"
                     "%.3f,%.3f,%.3f,%.3f,"
                     "%.3f,%.3f,%.3f,%.3f\n",
                     static_cast<unsigned long long>(r.frame), r.wallS, r.simS, r.dtMs, r.fpsInst, r.fpsSmooth,
                     r.targetName.c_str(), r.isWeapon, r.altM, r.mach, r.alphaDeg, r.betaDeg, r.loadG, r.afterburner,
                     r.aliveCount, r.debrisCount,
                     r.camMode, r.alignNose, r.camDistM, r.camAzBodyDeg, r.camElBodyDeg,
                     r.camAzEnuDeg, r.camElEnuDeg, r.camViewPitchDeg, r.camAltM, r.camVsExhaustDeg, r.camVsSunDeg,
                     r.vap.vapourShown, r.vap.flameCount, r.vap.coveredSum, r.vap.scale, r.vap.dispatchTx,
                     r.vap.laidFrac, r.vap.edgePass ? 1 : 0,
                     r.cpuAppMs, r.cpuRecordMs, r.cpuPresentMs,
                     g.valid ? 1 : 0, g.valid ? g.totalMs : 0.0,
                     gp("clouds march"), gp("vapour march"), gp("vehicles+exhaust"),
                     gp("clouds over"), gp("clouds under"), gp("contrails"), gp("flow march"), gp("gas"),
                     gp("debris trails back"), gp("debris trails front"), gp("flow composite"), gp("combat vfx"),
                     gp("sky, earth, rest"), gp("prepass, pass begin"), gp("pass end, scene copy"),
                     g.valid ? g.gapMs : -1.0);
        if (r.frame % 60 == 0) std::fflush(perfTraceFile_);
    }

    if (config_.statsDurationS > 0.0) {
        const auto& t = viewer.timing();
        stats_.window += viewer.frameSeconds();
        if (viewer.frameSeconds() > stats_.maxFrame) {
            stats_.maxFrame = viewer.frameSeconds();
            stats_.worst = t;
        }
        if (stats_.lastMean > 0.0 && viewer.frameSeconds() > 1.5 * stats_.lastMean) ++stats_.late;
        ++stats_.frames;
        stats_.each.push_back(static_cast<float>(viewer.frameSeconds() * 1e3));
        stats_.sum.app += t.app;
        stats_.sum.advance += t.advance;
        stats_.sum.events += t.events;
        stats_.sum.update += t.update;
        stats_.sum.record += t.record;
        stats_.sum.present += t.present;
        stats_.sum.sleep += t.sleep;

        if (stats_.window >= 1.0) {
            const double cpu = platform::processCpuSeconds();
            const double n = static_cast<double>(stats_.frames);
            const std::size_t aliveN = frame.alive
                ? static_cast<std::size_t>(std::count(frame.alive->begin(), frame.alive->end(), static_cast<unsigned char>(1)))
                : 0u;
            std::printf("stats t=%5.1f  %5.1f fps  frame avg %5.2f max %5.2f ms | app %4.2f advance %5.2f events %4.2f update %4.2f record %4.2f present %5.2f sleep %5.2f ms | cpu %5.1f%% | vehicles %zu | tact %.3f ms\n",
                        wallSeconds, n / stats_.window, stats_.window / n * 1e3, stats_.maxFrame * 1e3,
                        stats_.sum.app / n * 1e3, stats_.sum.advance / n * 1e3, stats_.sum.events / n * 1e3,
                        stats_.sum.update / n * 1e3, stats_.sum.record / n * 1e3, stats_.sum.present / n * 1e3,
                        stats_.sum.sleep / n * 1e3, (cpu - stats_.cpu0) / stats_.window * 100.0,
                        aliveN, stats_.tactMs / n);
            const auto& w = stats_.worst;
            std::printf("worst | app %.2f advance %.2f events %.2f update %.2f record %.2f present %.2f sleep %.2f ms | %d late\n",
                        w.app * 1e3, w.advance * 1e3, w.events * 1e3, w.update * 1e3, w.record * 1e3,
                        w.present * 1e3, w.sleep * 1e3, stats_.late);
            {
                std::sort(stats_.each.begin(), stats_.each.end());
                const std::size_t at = std::min(stats_.each.size() - 1,
                                                static_cast<std::size_t>(0.99 * static_cast<double>(stats_.each.size())));
                const auto slow = stats_.each.end() -
                    std::upper_bound(stats_.each.begin(), stats_.each.end(), static_cast<float>(config_.statsBudgetMs));
                std::printf("frames | p50 %.2f p99 %.2f ms | %d of %d over %.2f ms\n",
                            static_cast<double>(stats_.each[stats_.each.size() / 2]),
                            static_cast<double>(stats_.each[at]), static_cast<int>(slow),
                            stats_.frames, config_.statsBudgetMs);
            }
            if (!gpuTimer.empty()) std::printf("%s\n", gpuTimer.report().c_str());
            if (stats_.flowFrames > 0) {
                const double m = static_cast<double>(stats_.flowFrames);
                std::printf("flow | solver gpu avg %.2f max %.2f ms | frame thread avg %.3f max %.2f ms | solver thread avg %.2f max %.2f ms (packing %.2f), %llu waiting | leaves %llu, pages %llu\n",
                            stats_.flowGpu / m, stats_.flowGpuMax, stats_.flowCpu / m, stats_.flowCpuMax,
                            stats_.flowWorker / m, stats_.flowWorkerMax, stats_.flowPack / m,
                            static_cast<unsigned long long>(stats_.flowWaiting),
                            static_cast<unsigned long long>(stats_.flowLeaves),
                            static_cast<unsigned long long>(stats_.flowPages));
            }
            std::fflush(stdout);
            const double mean = stats_.window / n;
            stats_ = Stats{};
            stats_.cpu0 = cpu;
            stats_.lastMean = mean;
        }
        if (wallSeconds >= config_.statsDurationS) return true;
    }

    if (config_.probe && frame.hasBatch && isDemo && selectedSlot >= 0 &&
        static_cast<std::size_t>(selectedSlot) < frame.drawnStates.size()) {
        if (probeWarmup_ > 0) {
            --probeWarmup_;
            probeHavePos_ = false;
        }
        const auto& st = frame.drawnStates[static_cast<std::size_t>(selectedSlot)];
        const vsg::dvec3 pos(st.positionEcef[0], st.positionEcef[1], st.positionEcef[2]);
        if (probeHavePos_ && viewer.frameSeconds() > 0.0) {
            probeSpeeds_.push_back(vsg::length(pos - probeLastPos_) * viewer.fps());
            probeDistances_.push_back(vsg::length(viewer.lookAt()->eye - pos));
            if (std::getenv("FSIM_PROBE_TRACE") && probeSpeeds_.size() <= 60) {
                std::printf("frame %3zu dt %6.3f ms  speed %6.2f  renderTime %.4f  simTime %.4f\n",
                            probeSpeeds_.size(), viewer.frameSeconds() * 1e3, probeSpeeds_.back(),
                            frame.interpMetrics.renderSimTime, frame.simTime);
            }
        }
        probeLastPos_ = pos;
        probeHavePos_ = true;
        if (probeSpeeds_.size() >= 600) {
            auto summarise = [](const std::vector<double>& v) {
                double mean = 0.0, m2 = 0.0, lo = 1e300, hi = -1e300;
                for (double x : v) {
                    mean += x;
                    lo = std::min(lo, x);
                    hi = std::max(hi, x);
                }
                mean /= static_cast<double>(v.size());
                for (double x : v) m2 += (x - mean) * (x - mean);
                return std::tuple{mean, std::sqrt(m2 / static_cast<double>(v.size())), lo, hi};
            };
            const auto [sm, ss, slo, shi] = summarise(probeSpeeds_);
            const auto [dm, ds, dlo, dhi] = summarise(probeDistances_);
            std::printf("probe (%s, %zu frames): apparent speed mean %.2f m/s sd %.2f min %.2f max %.2f | "
                        "eye-target mean %.2f m sd %.4f min %.2f max %.2f | sim %.0f veh-steps/s simTime %.2f tas %.1f fps %.0f\n",
                        config_.interpolate ? "interpolated" : "sample-and-hold", probeSpeeds_.size(),
                        sm, ss, slo, shi, dm, ds, dlo, dhi,
                        frame.throughput, frame.simTime, st.airspeedTrueMs, viewer.fps());
            return true;
        }
    }

    return false;
}

} // namespace fsim::app
