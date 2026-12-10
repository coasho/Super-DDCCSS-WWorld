#include "visualization/ui/DebriefTimeline.h"
#include "visualization/ui/Colour.h"
#include "visualization/ui/MonitorGui.h"

#include <vsgImGui/imgui.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <unordered_map>

namespace fsim::ui {

const char* debriefKindName(DebriefEventKind kind) noexcept {
    switch (kind) {
    case DebriefEventKind::Detect:         return "探测";
    case DebriefEventKind::Lock:           return "锁定";
    case DebriefEventKind::Jam:            return "干扰";
    case DebriefEventKind::C2Consent:      return "授权";
    case DebriefEventKind::Launch:         return "发射";
    case DebriefEventKind::Countermeasure: return "诱饵";
    case DebriefEventKind::GunBurst:       return "机炮";
    case DebriefEventKind::Detonation:     return "起爆";
    case DebriefEventKind::ComponentKill:  return "毁伤";
    case DebriefEventKind::BreakupImpact:  return "解体";
    case DebriefEventKind::CpaMiss:        return "脱靶";
    case DebriefEventKind::UserBookmark:   return "书签";
    }
    return "事件";
}

std::uint32_t debriefKindColor(DebriefEventKind kind) noexcept {
    switch (kind) {
    case DebriefEventKind::Detect:         return colour(76, 214, 248, 255);
    case DebriefEventKind::Lock:           return colour(255, 212, 62, 255);
    case DebriefEventKind::Jam:            return colour(224, 92, 248, 255);
    case DebriefEventKind::C2Consent:      return colour(252, 184, 54, 255);
    case DebriefEventKind::Launch:         return colour(255, 146, 48, 255);
    case DebriefEventKind::Countermeasure: return colour(224, 232, 242, 255);
    case DebriefEventKind::GunBurst:       return colour(255, 238, 108, 255);
    case DebriefEventKind::Detonation:     return colour(255, 76, 56, 255);
    case DebriefEventKind::ComponentKill:  return colour(242, 60, 88, 255);
    case DebriefEventKind::BreakupImpact:  return colour(216, 42, 52, 255);
    case DebriefEventKind::CpaMiss:        return colour(96, 232, 192, 255);
    case DebriefEventKind::UserBookmark:   return colour(252, 212, 74, 255);
    }
    return colour(180, 198, 218, 255);
}

float clampReplaySpeed(float speed) noexcept {
    if (!std::isfinite(speed)) return 1.0f;
    return std::clamp(speed, 0.05f, 2.0f);
}

std::vector<DebriefEvent> extractDebriefEvents(
    const ipc::Recording& recording,
    const ipc::TacticalOverlayReplayV1* tactical,
    const ipc::CombatVfxReplayV1* combatVfx,
    const ipc::AvionicsShowcaseReplayV1* avionics) {
    std::vector<DebriefEvent> out;
    const auto& frames = recording.frames();
    if (frames.empty()) return out;

    const double startT = frames.front().simTime;
    const double endT = frames.back().simTime;
    std::unordered_map<std::uint32_t, std::string> slotNames;
    std::unordered_map<std::uint64_t, double> lastEmit;

    auto nameOf = [&](std::uint32_t slot) -> std::string {
        const auto it = slotNames.find(slot);
        return (it != slotNames.end() && !it->second.empty()) ? it->second : ("v" + std::to_string(slot));
    };

    auto pushUnique = [&](double t, std::uint32_t slot, DebriefEventKind kind, std::string label, double cooldownS) {
        if (!std::isfinite(t) || t < startT - 0.1 || t > endT + 0.1) return;
        const std::uint64_t key = (static_cast<std::uint64_t>(slot) << 8u) | static_cast<std::uint64_t>(kind);
        const auto it = lastEmit.find(key);
        if (it != lastEmit.end() && std::abs(t - it->second) < cooldownS) return;
        lastEmit[key] = t;
        out.push_back(DebriefEvent{std::clamp(t, startT, endT), slot, kind, std::move(label)});
    };

    // 1. Primary .fsrec recording: weapon launches + native EngagementEvents (Detonation, Fire, CrewLost, Separated)
    std::unordered_map<std::uint32_t, std::uint32_t> seenId;
    std::unordered_map<std::uint32_t, std::uint32_t> idToSlot;
    for (const auto& f : frames) {
        for (const auto& [slot, row] : f.tableChanges) {
            const std::string nm(row.name, ::strnlen(row.name, ipc::kNameLength));
            const std::string tp(row.type, ::strnlen(row.type, ipc::kTypeLength));
            if (!nm.empty()) slotNames[slot] = nm;
            if (row.id != 0u) idToSlot[row.id] = slot;
            if (row.alive && seenId[slot] != row.id) {
                seenId[slot] = row.id;
                const auto glyph = MonitorGui::classifyVehicleGlyph(tp, nm);
                if (glyph == MonitorGui::LabelGlyph::Missile || glyph == MonitorGui::LabelGlyph::BombStore) {
                    pushUnique(f.simTime, slot, DebriefEventKind::Launch, nm + " 发射", 0.5);
                }
            }
        }
        for (const auto& e : f.events) {
            const auto kind = static_cast<ipc::EngagementKind>(e.kind);
            const std::string detail(e.name, ::strnlen(e.name, sizeof e.name));
            const std::string who = nameOf(e.slot);
            if (kind == ipc::EngagementKind::Detonation) {
                char buf[96];
                std::snprintf(buf, sizeof buf, "%s 起爆 (%.1f kg TNT)", who.c_str(), e.amountKg);
                pushUnique(e.simTime, e.slot, DebriefEventKind::Detonation, buf, 0.4);
            } else if (kind == ipc::EngagementKind::Fire) {
                pushUnique(e.simTime, e.slot, DebriefEventKind::ComponentKill,
                           who + " 起火" + (detail.empty() ? "" : (" [" + detail + "]")), 1.5);
            } else if (kind == ipc::EngagementKind::CrewLost) {
                pushUnique(e.simTime, e.slot, DebriefEventKind::ComponentKill, who + " 乘员失能", 2.0);
            } else if (kind == ipc::EngagementKind::Separated) {
                pushUnique(e.simTime, e.slot, DebriefEventKind::BreakupImpact,
                           who + " 结构解体" + (detail.empty() ? "" : (" [" + detail + "]")), 0.6);
            }
        }
    }

    // 1b. Compute physical weapon Closest Point of Approach (CPA / near-miss < 450 m) from real recording trajectories.
    // Exclude each weapon's own carrier aircraft during launch separation so release never logs a fake self-CPA.
    {
        constexpr std::uint32_t kNoLauncher = ~0u;
        struct TrackedWpn {
            bool active = false;
            double birthTimeS = 0.0;
            std::uint32_t launcherSlot = kNoLauncher;
            double minDistM = 1e9;
            double minTimeS = 0.0;
            std::uint32_t targetSlot = 0;
            std::string wpnName;
        };
        std::unordered_map<std::uint32_t, bool> isWeaponSlot;
        std::unordered_map<std::uint32_t, bool> slotAlive;
        std::unordered_map<std::uint32_t, TrackedWpn> wpns;
        for (const auto& f : frames) {
            for (const auto& [slot, row] : f.tableChanges) {
                const std::string nm(row.name, ::strnlen(row.name, ipc::kNameLength));
                const std::string tp(row.type, ::strnlen(row.type, ipc::kTypeLength));
                const auto glyph = MonitorGui::classifyVehicleGlyph(tp, nm);
                const bool wpn = (glyph == MonitorGui::LabelGlyph::Missile || glyph == MonitorGui::LabelGlyph::BombStore);
                isWeaponSlot[slot] = wpn;
                slotAlive[slot] = (row.alive != 0u);
                if (wpn && row.alive) {
                    auto& tw = wpns[slot];
                    if (!tw.active) {
                        tw = TrackedWpn{true, f.simTime, kNoLauncher, 1e9, f.simTime, 0u, nm.empty() ? nameOf(slot) : nm};
                    }
                } else if (wpn && !row.alive) {
                    auto it = wpns.find(slot);
                    if (it != wpns.end() && it->second.active) {
                        if (it->second.minDistM < 450.0) {
                            char buf[120];
                            std::snprintf(buf, sizeof buf, "%s 近距掠过 %s (CPA %.1fm)",
                                          it->second.wpnName.c_str(), nameOf(it->second.targetSlot).c_str(),
                                          it->second.minDistM);
                            pushUnique(it->second.minTimeS, it->second.targetSlot, DebriefEventKind::CpaMiss, buf, 1.0);
                        }
                        it->second.active = false;
                    }
                }
            }
            std::unordered_map<std::uint32_t, std::array<double, 3>> framePos;
            framePos.reserve(f.samples.size());
            for (const auto& [sSlot, smp] : f.samples) {
                framePos[sSlot] = std::array<double, 3>{
                    smp.state.positionEcef[0], smp.state.positionEcef[1], smp.state.positionEcef[2]};
            }
            for (auto& [wSlot, tw] : wpns) {
                if (!tw.active) continue;
                const auto wIt = framePos.find(wSlot);
                if (wIt == framePos.end()) continue;
                const auto& wp = wIt->second;
                const double ageS = f.simTime - tw.birthTimeS;
                // Identify the launching carrier on the weapon's earliest sampled frame (< 80 m separation).
                if (tw.launcherSlot == kNoLauncher && ageS <= 0.5) {
                    double bestLaunchD = 80.0;
                    for (const auto& [tSlot, tp] : framePos) {
                        if (tSlot == wSlot || isWeaponSlot[tSlot] || !slotAlive[tSlot]) continue;
                        const double dx = wp[0] - tp[0];
                        const double dy = wp[1] - tp[1];
                        const double dz = wp[2] - tp[2];
                        const double d = std::sqrt(dx * dx + dy * dy + dz * dz);
                        if (d < bestLaunchD) {
                            bestLaunchD = d;
                            tw.launcherSlot = tSlot;
                        }
                    }
                }
                for (const auto& [tSlot, tp] : framePos) {
                    if (tSlot == wSlot || isWeaponSlot[tSlot] || !slotAlive[tSlot]) continue;
                    if (tSlot == tw.launcherSlot && ageS < 4.0) continue;
                    const double dx = wp[0] - tp[0];
                    const double dy = wp[1] - tp[1];
                    const double dz = wp[2] - tp[2];
                    const double d = std::sqrt(dx * dx + dy * dy + dz * dz);
                    if (d > 2.0 && d < tw.minDistM) {
                        tw.minDistM = d;
                        tw.minTimeS = f.simTime;
                        tw.targetSlot = tSlot;
                    }
                }
            }
        }
        for (const auto& [wSlot, tw] : wpns) {
            (void)wSlot;
            if (tw.active && tw.minDistM < 300.0) {
                char buf[120];
                std::snprintf(buf, sizeof buf, "%s 最小交会 %s (CPA %.1fm)",
                              tw.wpnName.c_str(), nameOf(tw.targetSlot).c_str(), tw.minDistM);
                pushUnique(tw.minTimeS, tw.targetSlot, DebriefEventKind::CpaMiss, buf, 1.0);
            }
        }
    }

    // 2. Tactical overlay replay (.tact): radar detect, STT lock, jamming, C2 consent
    if (tactical && !tactical->empty()) {
        const double step = std::max(0.25, (endT - startT) / 160.0);
        ipc::TacticalOverlayFrameV1 tf;
        for (double t = startT; t <= endT + 1e-6; t += step) {
            if (!tactical->atTime(t, tf)) continue;
            for (const auto& r : tf.radars) {
                if ((r.flags & ipc::kTactRadarSeeker) != 0u) continue;
                if ((r.flags & (ipc::kTactRadarSttLock | ipc::kTactRadarIlluminating)) != 0u) {
                    pushUnique(tf.simTime, r.slot, DebriefEventKind::Lock, nameOf(r.slot) + " 雷达锁定/照射", 6.0);
                }
                if ((r.flags & ipc::kTactRadarJammed) != 0u) {
                    pushUnique(tf.simTime, r.slot, DebriefEventKind::Jam, nameOf(r.slot) + " 遭受电子压制", 6.0);
                }
            }
            for (const auto& j : tf.jammers) {
                pushUnique(tf.simTime, j.slot, DebriefEventKind::Jam, nameOf(j.slot) + " 开启电子干扰", 8.0);
            }
            for (const auto& tr : tf.radarTracks) {
                if ((tr.flags & ipc::kTactTrackConfirmed) != 0u) {
                    pushUnique(tf.simTime, tr.slot, DebriefEventKind::Detect, nameOf(tr.slot) + " 雷达建立航迹", 8.0);
                }
            }
            for (const auto& lk : tf.links) {
                if (static_cast<ipc::TacticalLinkKindV1>(lk.kind) == ipc::TacticalLinkKindV1::C2Consent) {
                    pushUnique(tf.simTime, lk.fromSlot, DebriefEventKind::C2Consent, nameOf(lk.fromSlot) + " C2 授权链路", 6.0);
                }
            }
        }
    }

    // 3. Combat VFX replay (.vfx): gun muzzle bursts & chaff/flare countermeasure bursts
    if (combatVfx && !combatVfx->empty()) {
        const auto slotOfId = [&](std::uint32_t vehId) -> std::uint32_t {
            const auto it = idToSlot.find(vehId);
            return it != idToSlot.end() ? it->second : 0u;
        };
        const double step = std::max(0.25, (endT - startT) / 160.0);
        ipc::CombatVfxFrameV1 vf;
        for (double t = startT; t <= endT + 1e-6; t += step) {
            if (!combatVfx->atTime(t, vf)) continue;
            for (const auto& ev : vf.events) {
                const auto ek = static_cast<ipc::CombatVfxEventKindV1>(ev.kind);
                const std::uint32_t slot = slotOfId(ev.sourceVehicleId);
                if (ek == ipc::CombatVfxEventKindV1::MuzzleFlash) {
                    pushUnique(vf.simTime, slot, DebriefEventKind::GunBurst, nameOf(slot) + " 机炮射击", 3.0);
                } else if (ek == ipc::CombatVfxEventKindV1::CountermeasureEject) {
                    const bool isFlare = (ev.flags == static_cast<std::uint8_t>(ipc::DecoyKindV1::Flare));
                    pushUnique(vf.simTime, slot, DebriefEventKind::Countermeasure,
                               nameOf(slot) + (isFlare ? " 投放红外诱饵弹" : " 投放箔条干扰弹"), 3.5);
                }
            }
            for (const auto& d : vf.decoys) {
                const std::uint32_t slot = slotOfId(d.ownerVehicleId);
                const bool isFlare = (d.kind == static_cast<std::uint8_t>(ipc::DecoyKindV1::Flare));
                pushUnique(vf.simTime, slot, DebriefEventKind::Countermeasure,
                           nameOf(slot) + (isFlare ? " 投放红外诱饵弹" : " 投放箔条干扰弹"), 3.5);
            }
        }
    }

    // 4. VIS-M15 Avionics showcase replay (.m15): Terminal Kill-Cam, C2 ROLE_QB consent queue & G-LOC onset rising edge
    if (avionics && !avionics->empty()) {
        const double step = std::max(0.25, (endT - startT) / 160.0);
        ipc::AvionicsShowcaseFrameV1 af;
        std::unordered_map<std::uint32_t, bool> prevGloc;
        for (double t = startT; t <= endT + 1e-6; t += step) {
            if (!avionics->atTime(t, af)) continue;
            for (const auto& k : af.terminalKills) {
                char buf[112];
                std::snprintf(buf, sizeof buf, "末段杀伤 · %s (脱靶 %.1fm · 破片命中 %.0f)",
                              k.weaponName[0] ? k.weaponName : "弹药",
                              static_cast<double>(k.missDistanceM),
                              static_cast<double>(k.fragmentsStriking));
                pushUnique(k.burstSimTimeS > 0.0 ? k.burstSimTimeS : af.simTime,
                           k.victimSlot, DebriefEventKind::Detonation, buf, 0.3);
            }
            for (const auto& s : af.smsCg) {
                if ((s.flags & ipc::kAvSmsC2Pending) != 0u && s.c2PendingCount > 0u) {
                    pushUnique(af.simTime, s.slot, DebriefEventKind::C2Consent,
                               nameOf(s.slot) + " C2 待授权: " + (s.c2Banner[0] ? std::string(s.c2Banner) : std::string("ROLE_QB")),
                               5.0);
                }
            }
            for (const auto& c : af.components) {
                if ((c.flags & ipc::kAvCompCrew) != 0u) {
                    const bool isGloc = (c.flags & ipc::kAvCompPilotGloc) != 0u;
                    const bool wasGloc = prevGloc[c.slot];
                    prevGloc[c.slot] = isGloc;
                    if (isGloc && !wasGloc) {
                        pushUnique(af.simTime, c.slot, DebriefEventKind::ComponentKill,
                                   nameOf(c.slot) + " 飞行员 G-LOC 过载失能",
                                   2.0);
                    }
                }
            }
        }
    }

    std::sort(out.begin(), out.end(), [](const DebriefEvent& a, const DebriefEvent& b) {
        if (std::abs(a.simTime - b.simTime) > 1e-6) return a.simTime < b.simTime;
        return static_cast<int>(a.kind) < static_cast<int>(b.kind);
    });
    return out;
}

void DebriefTimeline::setChapters(std::vector<DebriefChapter> chapters) {
    chapters_ = std::move(chapters);
    std::stable_sort(chapters_.begin(), chapters_.end(), [](const DebriefChapter& a, const DebriefChapter& b) {
        return a.simTimeS < b.simTimeS;
    });
}

void DebriefTimeline::requestSeek(const DebriefChapter& chapter) const {
    pendingSeek_ = DebriefSeekRequest{};
    pendingSeek_.simTimeS = chapter.simTimeS;
    pendingSeek_.followSlot = chapter.followSlot;
    pendingSeek_.cameraDistM = chapter.cameraDistM;
    pendingSeek_.cameraAzDeg = chapter.cameraAzDeg;
    pendingSeek_.cameraElDeg = chapter.cameraElDeg;
    pendingSeek_.chapterLabel = chapter.label;
    hasPendingSeek_ = true;
}

bool DebriefTimeline::takeSeekRequest(DebriefSeekRequest& out) const {
    if (!hasPendingSeek_) return false;
    out = pendingSeek_;
    hasPendingSeek_ = false;
    return true;
}

bool DebriefTimeline::drawChapterBar(double currentSimTimeS, float availWidth, float scale,
                                     DebriefChapter* clickedOut) const {
    if (chapters_.empty()) return false;
    const float s = std::max(0.75f, scale);
    const float chipH = std::round(22.0f * s);
    const float padX = 8.5f * s;
    const float triW = 6.0f * s;
    const float triGap = 5.0f * s;
    const float gap = 5.0f * s;
    const float textH = ImGui::GetTextLineHeight();

    // Determine which chapter is active (latest chapter with simTimeS <= currentSimTimeS + 0.35s).
    int activeIdx = -1;
    for (int i = 0; i < static_cast<int>(chapters_.size()); ++i) {
        if (chapters_[static_cast<std::size_t>(i)].simTimeS <= currentSimTimeS + 0.35) {
            activeIdx = i;
        }
    }

    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 startPos = ImGui::GetCursorScreenPos();
    const float maxX = startPos.x + std::max(120.0f * s, availWidth);
    float curX = startPos.x;
    bool clickedAny = false;

    for (int i = 0; i < static_cast<int>(chapters_.size()); ++i) {
        const auto& ch = chapters_[static_cast<std::size_t>(i)];
        const ImVec2 lblSz = ImGui::CalcTextSize(ch.label.c_str());
        const float chipW = std::round(padX * 2.0f + triW + triGap + lblSz.x);
        if (i > 0 && curX + chipW > maxX) break;

        ImGui::SetCursorScreenPos(ImVec2(curX, startPos.y));
        char idBuf[32];
        std::snprintf(idBuf, sizeof idBuf, "##ch_chip_%d", i);
        const bool clicked = ImGui::InvisibleButton(idBuf, ImVec2(chipW, chipH));
        const bool hov = ImGui::IsItemHovered();
        const bool held = ImGui::IsItemActive();
        const bool isAct = (i == activeIdx);

        const ImVec2 lo(curX, startPos.y);
        const ImVec2 hi(curX + chipW, startPos.y + chipH);
        const float rad = chipH * 0.5f;

        const ImU32 bgCol = held  ? colour(104, 68, 18, 236)
                          : isAct ? colour(78, 52, 16, 228)
                          : hov   ? colour(46, 36, 22, 224)
                                  : colour(22, 24, 34, 210);
        const ImU32 bdrCol = isAct ? palette::accentAmber(235)
                           : hov   ? palette::accentAmber(165)
                                   : palette::hairlineBright(155);
        const ImU32 triCol = isAct ? palette::accentAmber(255)
                           : hov   ? palette::accentGold(255)
                                   : palette::accentAmber(205);
        const ImU32 txtCol = isAct ? palette::textPrimary(255)
                           : hov   ? palette::textPrimary(245)
                                   : colour(216, 218, 230, 240);

        dl->AddRectFilled(lo, hi, bgCol, rad);
        dl->AddRect(lo, hi, bdrCol, rad, 0, (isAct ? 1.25f : 1.0f));

        // Crisp vector play triangle on left side of chip
        const float tx = lo.x + padX;
        const float tcy = lo.y + chipH * 0.5f;
        const float th = 3.6f * s;
        dl->AddTriangleFilled(ImVec2(tx, tcy - th), ImVec2(tx + triW, tcy), ImVec2(tx, tcy + th), triCol);

        dl->AddText(ImVec2(tx + triW + triGap, lo.y + (chipH - textH) * 0.5f), txtCol, ch.label.c_str());

        if (hov) {
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(9.0f * s, 6.0f * s));
            ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 5.0f * s);
            ImGui::PushStyleColor(ImGuiCol_PopupBg, tint(0.048f, 0.072f, 0.118f, 0.96f));
            ImGui::PushStyleColor(ImGuiCol_Border, tint(0.24f, 0.54f, 0.78f, 0.58f));
            ImGui::BeginTooltip();
            ImGui::TextColored(tint(0.45f, 0.85f, 1.0f), "%.1fs · %s", ch.simTimeS, ch.label.c_str());
            if (!ch.detail.empty()) ImGui::TextUnformatted(ch.detail.c_str());
            ImGui::TextDisabled("点击立即跳转时刻并聚焦目标机位");
            ImGui::EndTooltip();
            ImGui::PopStyleColor(2);
            ImGui::PopStyleVar(2);
        }

        if (clicked) {
            requestSeek(ch);
            if (clickedOut) *clickedOut = ch;
            clickedAny = true;
        }
        curX += chipW + gap;
    }

    ImGui::SetCursorScreenPos(ImVec2(startPos.x, startPos.y + chipH + 4.0f * s));
    return clickedAny;
}

std::vector<DebriefChapter> DebriefTimeline::defaultChaptersForReplay(const std::filesystem::path& fsrecPath) {
    std::string stem = fsrecPath.stem().string();
    std::transform(stem.begin(), stem.end(), stem.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });

    if (stem.find("plan_carriers") != std::string::npos || stem.find("cv16") != std::string::npos) {
        return {
            {"福建舰电弹", "003型 福建舰 (CV-18) 电磁弹射起飞", 1.8, 3, 95.0, 148.0, 14.0},
            {"辽宁舰滑跃", "001型 辽宁舰 (CV-16) 14°滑跃满加力起飞", 4.1, 0, 85.0, 145.0, 12.0},
            {"山东舰滑跃", "002型 山东舰 (CV-17) 重载位12°滑跃起飞", 6.7, 2, 90.0, 145.0, 12.0},
            {"福建舰岛检视", "003型 福建舰 (CV-18) 隐身舰岛与相控阵检视", 9.2, 6, 135.0, 42.0, 20.0},
            {"山东舰桥检视", "002型 山东舰 (CV-17) 双层舰桥与甲板检视", 12.0, 5, 115.0, 38.0, 19.0},
            {"阻拦着舰", "辽宁舰四道阻拦索舰载机着舰回收", 24.0, 1, 88.0, 156.0, 13.0},
        };
    }
    if (stem.find("carrier_case1") != std::string::npos || stem.find("cvn") != std::string::npos) {
        return {
            {"福特号电弹", "CVN-78 福特号电磁弹射起飞", 1.6, 1, 90.0, 148.0, 14.0},
            {"尼米兹蒸弹", "CVN-68 尼米兹号蒸汽弹射起飞", 1.6, 2, 90.0, 148.0, 14.0},
            {"咆哮者检视", "EA-18G 咆哮者甲板驻留近景检视", 15.0, 4, 125.0, 215.0, 20.0},
            {"福特号阻拦", "CVN-78 三道AAG阻拦索着舰与轮胎擦烟", 26.0, 0, 62.0, 136.0, 12.0},
            {"尼米兹阻拦", "CVN-68 四道Mk7阻拦索着舰回收", 26.0, 3, 62.0, 136.0, 12.0},
        };
    }
    if (stem.find("tanker") != std::string::npos || stem.find("refuel") != std::string::npos) {
        return {
            {"编队会合", "Link-16 远距编队会合进近", 15.0, 2, 95.0, 148.0, 14.0},
            {"硬管翼根对接", "KC-135R 硬管插入 F-15C 左翼根受油口", 72.0, 2, 28.0, 138.0, 15.0},
            {"硬管安全脱离", "硬管受油完成后向后下方安全脱离", 81.0, 2, 34.0, 142.0, 14.0},
            {"软管锥套咬合", "KC-46A 软管锥套咬合 F/A-18C 机鼻探头", 86.0, 4, 24.0, 226.0, 11.0},
        };
    }
    if (stem.find("touchdown") != std::string::npos || stem.find("collision") != std::string::npos) {
        return {
            {"空中碰撞解体", "双机高速空中物理碰撞与残骸解体", 7.6, 1, 78.0, 145.0, 18.0},
            {"跑道接地擦烟", "KSFO 28R 混凝土跑道接地擦烟", 7.8, 0, 45.0, 140.0, 10.0},
        };
    }
    return {};
}

void LiveDebriefTracker::reset() noexcept {
    events_.clear();
    prevAlive_.clear();
    prevIsWeapon_.clear();
    prevCrashed_.clear();
    prevGloc_.clear();
    prevNames_.clear();
    weaponCpa_.clear();
    cooldowns_.clear();
    lastSimTime_ = -1.0;
    bookmarkSeq_ = 0;
    ++revision_;
}

void LiveDebriefTracker::pushEvent(double simTime, std::uint32_t slot, DebriefEventKind kind,
                                   std::string label, double cooldownS) {
    if (!std::isfinite(simTime)) return;
    if (cooldownS > 0.0) {
        const std::uint64_t key = (static_cast<std::uint64_t>(slot) << 8u) | static_cast<std::uint64_t>(kind);
        bool found = false;
        for (auto& kv : cooldowns_) {
            if (kv.first == key) {
                if (std::abs(simTime - kv.second) < cooldownS) return;
                kv.second = simTime;
                found = true;
                break;
            }
        }
        if (!found) {
            if (cooldowns_.size() >= 512u) cooldowns_.erase(cooldowns_.begin());
            cooldowns_.emplace_back(key, simTime);
        }
    }
    if (events_.size() >= kMaxEvents) {
        events_.erase(events_.begin());
    }
    events_.push_back(DebriefEvent{simTime, slot, kind, std::move(label)});
    ++revision_;
}

void LiveDebriefTracker::addUserBookmark(double simTime, std::uint32_t slot, const std::string& entityName) {
    ++bookmarkSeq_;
    char buf[128];
    std::snprintf(buf, sizeof buf, "分析书签 #%d (%s)",
                  bookmarkSeq_, entityName.empty() ? ("v" + std::to_string(slot)).c_str() : entityName.c_str());
    pushEvent(simTime, slot, DebriefEventKind::UserBookmark, buf, 0.0);
}

void LiveDebriefTracker::observeLiveFrame(double simTime,
                                          const std::vector<sim::VehicleState>& states,
                                          const std::vector<unsigned char>& alive,
                                          const std::vector<std::string>& names,
                                          const std::vector<std::string>& types,
                                          const ipc::TacticalOverlayFrameV1* tactical,
                                          const ipc::CombatVfxFrameV1* combatVfx,
                                          const ipc::AvionicsShowcaseFrameV1* avionics) {
    if (!std::isfinite(simTime)) return;
    // Reset cleanly if time jumped backward significantly (e.g. scenario restart)
    if (lastSimTime_ >= 0.0 && simTime + 1.0 < lastSimTime_) {
        reset();
    }
    lastSimTime_ = simTime;

    const std::size_t n = std::min(states.size(), alive.size());
    if (prevAlive_.size() < n) {
        prevAlive_.resize(n, 0u);
        prevIsWeapon_.resize(n, 0u);
        prevCrashed_.resize(n, 0u);
        prevGloc_.resize(n, 0u);
        prevNames_.resize(n);
        weaponCpa_.resize(n);
    }

    auto nameAt = [&](std::size_t idx) -> std::string {
        if (idx < names.size() && !names[idx].empty()) return names[idx];
        if (idx < prevNames_.size() && !prevNames_[idx].empty()) return prevNames_[idx];
        return "v" + std::to_string(idx);
    };
    auto isWeaponSlot = [&](std::size_t idx) -> bool {
        const std::string_view tp = (idx < types.size()) ? std::string_view(types[idx]) : std::string_view{};
        const std::string_view nm = (idx < names.size()) ? std::string_view(names[idx]) : std::string_view{};
        const auto g = MonitorGui::classifyVehicleGlyph(tp, nm);
        return g == MonitorGui::LabelGlyph::Missile || g == MonitorGui::LabelGlyph::BombStore;
    };

    for (std::size_t i = 0; i < n; ++i) {
        const bool isAlive = (alive[i] != 0u);
        const bool wasAlive = (prevAlive_[i] != 0u);
        const bool isWpn = isAlive ? isWeaponSlot(i) : (prevIsWeapon_[i] != 0u);
        const std::string nm = nameAt(i);
        if (isAlive && i < names.size() && !names[i].empty()) prevNames_[i] = names[i];

        if (isAlive && !wasAlive && isWpn) {
            weaponCpa_[i] = WeaponCpa{};
            weaponCpa_[i].birthTimeS = simTime;
            // Identify launching carrier (< 80 m separation at launch) so release never triggers a fake self-CPA.
            const auto& ws = states[i];
            double bestLaunchD = 80.0;
            for (std::size_t j = 0; j < n; ++j) {
                if (j == i || !alive[j] || isWeaponSlot(j)) continue;
                const auto& ts = states[j];
                const double dx = ws.positionEcef[0] - ts.positionEcef[0];
                const double dy = ws.positionEcef[1] - ts.positionEcef[1];
                const double dz = ws.positionEcef[2] - ts.positionEcef[2];
                const double d = std::sqrt(dx * dx + dy * dy + dz * dz);
                if (d < bestLaunchD) {
                    bestLaunchD = d;
                    weaponCpa_[i].launcherSlot = static_cast<std::uint32_t>(j);
                }
            }
            pushEvent(simTime, static_cast<std::uint32_t>(i), DebriefEventKind::Launch, nm + " 发射", 0.5);
        }
        if (isAlive && isWpn) {
            // Track physical closest pass against non-weapon entities (excluding own carrier during launch separation)
            const auto& ws = states[i];
            const double ageS = simTime - weaponCpa_[i].birthTimeS;
            for (std::size_t j = 0; j < n; ++j) {
                if (j == i || !alive[j] || isWeaponSlot(j)) continue;
                if (static_cast<std::uint32_t>(j) == weaponCpa_[i].launcherSlot && ageS < 4.0) continue;
                const auto& ts = states[j];
                const double dx = ws.positionEcef[0] - ts.positionEcef[0];
                const double dy = ws.positionEcef[1] - ts.positionEcef[1];
                const double dz = ws.positionEcef[2] - ts.positionEcef[2];
                const double d = std::sqrt(dx * dx + dy * dy + dz * dz);
                if (d > 2.0 && d < weaponCpa_[i].minDistM) {
                    weaponCpa_[i].minDistM = d;
                    weaponCpa_[i].minTimeS = simTime;
                    weaponCpa_[i].targetSlot = static_cast<std::uint32_t>(j);
                    weaponCpa_[i].hasPass = true;
                }
            }
        }
        if (!isAlive && wasAlive && isWpn && weaponCpa_[i].hasPass && weaponCpa_[i].minDistM < 450.0) {
            char buf[120];
            std::snprintf(buf, sizeof buf, "%s 交会 %s (CPA %.1fm)",
                          nm.c_str(), nameAt(weaponCpa_[i].targetSlot).c_str(), weaponCpa_[i].minDistM);
            pushEvent(weaponCpa_[i].minTimeS, weaponCpa_[i].targetSlot, DebriefEventKind::CpaMiss, buf, 0.8);
            weaponCpa_[i] = WeaponCpa{};
        }

        const bool crashed = isAlive && (states[i].crashed != 0);
        if (crashed && !prevCrashed_[i] && !isWpn) {
            pushEvent(simTime, static_cast<std::uint32_t>(i), DebriefEventKind::BreakupImpact, nm + " 战损/坠毁", 2.0);
        }
        prevAlive_[i] = alive[i];
        prevIsWeapon_[i] = (isAlive && isWpn) ? 1u : 0u;
        prevCrashed_[i] = crashed ? 1u : 0u;
    }

    if (tactical) {
        for (const auto& r : tactical->radars) {
            if ((r.flags & ipc::kTactRadarSeeker) != 0u) continue;
            if ((r.flags & (ipc::kTactRadarSttLock | ipc::kTactRadarIlluminating)) != 0u) {
                pushEvent(simTime, r.slot, DebriefEventKind::Lock, nameAt(r.slot) + " 雷达锁定/照射", 8.0);
            }
        }
    }
    if (combatVfx) {
        for (const auto& ev : combatVfx->events) {
            const auto ek = static_cast<ipc::CombatVfxEventKindV1>(ev.kind);
            if (ek == ipc::CombatVfxEventKindV1::DetonationShockwave) {
                char buf[96];
                std::snprintf(buf, sizeof buf, "弹头起爆 (%.1f kg TNT)", static_cast<double>(ev.magnitude));
                pushEvent(simTime, 0u, DebriefEventKind::Detonation, buf, 0.5);
            }
        }
    }
    if (avionics) {
        for (const auto& k : avionics->terminalKills) {
            char buf[120];
            std::snprintf(buf, sizeof buf, "末段杀伤 · %s (脱靶 %.1fm · 破片 %.0f)",
                          k.weaponName[0] ? k.weaponName : "弹药",
                          static_cast<double>(k.missDistanceM),
                          static_cast<double>(k.fragmentsStriking));
            pushEvent(k.burstSimTimeS > 0.0 ? k.burstSimTimeS : simTime,
                      k.victimSlot, DebriefEventKind::Detonation, buf, 0.5);
        }
        for (const auto& c : avionics->components) {
            if ((c.flags & ipc::kAvCompCrew) != 0u) {
                if (c.slot >= prevGloc_.size()) prevGloc_.resize(c.slot + 1u, 0u);
                const bool isGloc = (c.flags & ipc::kAvCompPilotGloc) != 0u;
                const bool wasGloc = (prevGloc_[c.slot] != 0u);
                prevGloc_[c.slot] = isGloc ? 1u : 0u;
                if (isGloc && !wasGloc) {
                    const std::string nm = (c.slot < names.size() && !names[c.slot].empty())
                                               ? names[c.slot]
                                               : ("v" + std::to_string(c.slot));
                    pushEvent(simTime, c.slot, DebriefEventKind::ComponentKill,
                              nm + " 飞行员 G-LOC 过载失能", 2.0);
                }
            }
        }
    }
}

} // namespace fsim::ui
