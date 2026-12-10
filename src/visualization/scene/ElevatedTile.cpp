#include "visualization/scene/ElevatedTile.h"

#include "foundation/core/Log.h"
#include "foundation/core/RunwayCatalog.h"
#include "visualization/scene/OfflineTiles.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <string>

namespace fsim::world {

namespace {

/// Finds the elevation texture (binding 7) under a tile subgraph and reports
/// its value range in metres (VSG displaces by the raw float with scale 1).
class ElevationRange : public vsg::ConstVisitor {
public:
    float minM = std::numeric_limits<float>::max(), maxM = std::numeric_limits<float>::lowest();
    bool found = false;

    void apply(const vsg::Object& object) override { object.traverse(*this); }
    void apply(const vsg::StateGroup& sg) override {
        for (const auto& sc : sg.stateCommands) sc->accept(*this);
        sg.traverse(*this);
    }
    void apply(const vsg::BindDescriptorSet& bds) override {
        if (!bds.descriptorSet) return;
        for (const auto& d : bds.descriptorSet->descriptors) {
            if (d->dstBinding != 7) continue;
            if (auto* image = d->cast<vsg::DescriptorImage>()) {
                for (const auto& info : image->imageInfoList) {
                    if (!info || !info->imageView || !info->imageView->image) continue;
                    if (auto elevation = info->imageView->image->data.cast<vsg::floatArray2D>()) {
                        for (const float v : *elevation) {
                            minM = std::min(minM, v);
                            maxM = std::max(maxM, v);
                        }
                        found = elevation->size() > 0;
                    }
                }
            }
        }
    }
    // PagedLOD external children are not loaded yet; only the inline tile matters.
    void apply(const vsg::PagedLOD& plod) override {
        for (const auto& child : plod.children)
            if (child.node) child.node->accept(*this);
    }
};

void lift(vsg::dsphere& bound, float minM, float maxM) {
    if (bound.radius <= 0.0 || !(maxM >= minM)) return;
    const vsg::dvec3 up = vsg::normalize(bound.center);
    const double mid = 0.5 * (static_cast<double>(minM) + static_cast<double>(maxM));
    const double half = 0.5 * (static_cast<double>(maxM) - static_cast<double>(minM));
    bound.center += up * mid;
    bound.radius += half + 50.0; // plus the mesh-vs-texel sampling slack
}

/// Visits PagedLOD and CullGroup nodes and corrects their bounds.
class FixBounds : public vsg::Visitor {
public:
    void apply(vsg::Object& object) override { object.traverse(*this); }
    void apply(vsg::PagedLOD& plod) override {
        ElevationRange range;
        for (auto& child : plod.children)
            if (child.node) child.node->accept(range);
        if (range.found) lift(plod.bound, range.minM, range.maxM);
        for (auto& child : plod.children)
            if (child.node) child.node->accept(*this);
    }
    void apply(vsg::CullGroup& group) override {
        ElevationRange range;
        group.traverse(range);
        if (range.found) lift(group.bound, range.minM, range.maxM);
        group.traverse(*this);
    }
};

bool parseTileKey(const vsg::Path& filename, unsigned& x, unsigned& y, unsigned& lod) {
    const std::string ext = vsg::lowerCaseFileExtension(filename).string();
    if (ext != ".tile") return false;
    const std::string s = filename.string();
    if (s.size() <= 5) return false;
    const std::string stem = s.substr(0, s.size() - 5);
    if (stem == "root") return false;
    std::istringstream is(stem);
    if (is >> x >> y >> lod) return true;
    return false;
}

class PruneOfflineLeaves : public vsg::Visitor {
public:
    explicit PruneOfflineLeaves(const OfflineTiles& offline) : offline_(offline) {}
    std::size_t pruned = 0;

    void apply(vsg::Object& object) override { object.traverse(*this); }

    void apply(vsg::Group& group) override {
        for (auto& child : group.children) {
            if (auto plod = child.cast<vsg::PagedLOD>()) {
                unsigned x = 0, y = 0, lod = 0;
                if (parseTileKey(plod->filename, x, y, lod) && !offline_.hasAnyChild(lod, x, y)) {
                    if (plod->children[1].node) {
                        auto cull = vsg::CullGroup::create();
                        cull->bound = plod->bound;
                        cull->addChild(plod->children[1].node);
                        child = cull;
                        ++pruned;
                        continue;
                    }
                }
            }
            if (child) child->accept(*this);
        }
    }

private:
    const OfflineTiles& offline_;
};

constexpr double kPi = 3.14159265358979323846;

class FlattenElevationTexture : public vsg::Visitor {
public:
    FlattenElevationTexture(unsigned tx, unsigned ty, unsigned lod) : tx_(tx), ty_(ty), lod_(lod) {}
    bool modified = false;

    void apply(vsg::Object& object) override { object.traverse(*this); }
    void apply(vsg::StateGroup& sg) override {
        for (auto& sc : sg.stateCommands) sc->accept(*this);
        sg.traverse(*this);
    }
    void apply(vsg::BindDescriptorSet& bds) override {
        if (!bds.descriptorSet) return;
        for (auto& d : bds.descriptorSet->descriptors) {
            if (d->dstBinding != 7) continue;
            auto* image = d->cast<vsg::DescriptorImage>();
            if (!image) continue;
            for (auto& info : image->imageInfoList) {
                if (!info || !info->imageView || !info->imageView->image) continue;
                auto elevation = info->imageView->image->data.cast<vsg::floatArray2D>();
                if (!elevation || elevation->width() < 2 || elevation->height() < 2) continue;

                const std::uint32_t W = elevation->width();
                const std::uint32_t H = elevation->height();
                const bool topLeft = (elevation->properties.origin == vsg::TOP_LEFT);
                const double tiles = static_cast<double>(1u << lod_);
                const double invW = 1.0 / static_cast<double>(W - 1u);
                const double invH = 1.0 / static_cast<double>(H - 1u);
                const auto& catalog = core::RunwayCatalog::global();

                for (std::uint32_t j = 0; j < H; ++j) {
                    const double fy = static_cast<double>(topLeft ? j : (H - 1u - j)) * invH;
                    const double ty = static_cast<double>(ty_) + fy;
                    const double latRad = std::atan(std::sinh(kPi * (1.0 - 2.0 * ty / tiles)));
                    for (std::uint32_t i = 0; i < W; ++i) {
                        const double tx = static_cast<double>(tx_) + static_cast<double>(i) * invW;
                        const double lonRad = (tx / tiles * 2.0 - 1.0) * kPi;
                        const float rawH = elevation->at(i, j);
                        const float flatH = static_cast<float>(catalog.flattenHeightM(latRad, lonRad, rawH, /*renderRecess=*/true));
                        if (flatH != rawH) {
                            elevation->set(i, j, flatH);
                            modified = true;
                        }
                    }
                }
            }
        }
    }
    void apply(vsg::PagedLOD& plod) override {
        for (auto& child : plod.children)
            if (child.node) child.node->accept(*this);
    }

private:
    unsigned tx_, ty_, lod_;
};

} // namespace

bool ElevatedTile::flattenTileRunways(vsg::Object* tileNode, unsigned x, unsigned y, unsigned lod) {
    if (!tileNode || lod < 9) return false;
    const auto& catalog = core::RunwayCatalog::global();
    if (catalog.empty() || !catalog.tileIntersects(lod, x, y)) return false;
    FlattenElevationTexture flattener(x, y, lod);
    tileNode->accept(flattener);
    return flattener.modified;
}

vsg::ref_ptr<vsg::Object> ElevatedTile::read(const vsg::Path& filename, vsg::ref_ptr<const vsg::Options> options) const {
    unsigned x = 0, y = 0, lod = 0;
    const bool isSubtile = parseTileKey(filename, x, y, lod);
    if (offline_ && isSubtile && !offline_->hasAnyChild(lod, x, y)) {
        return {};
    }
    auto result = vsg::tile::read(filename, options);
    if (result) {
        if (settings && settings->elevationLayer) {
            if (isSubtile && lod + 1u >= 9u) {
                // vsg::tile::read_subtile builds up to 4 children sorted by (local_x, local_y):
                // (2x, 2y), (2x, 2y+1), (2x+1, 2y), (2x+1, 2y+1) at local_lod = lod + 1.
                if (auto* group = result->cast<vsg::Group>(); group && group->children.size() == 4) {
                    const unsigned clod = lod + 1u;
                    const unsigned coords[4][2] = {
                        {x * 2u, y * 2u},
                        {x * 2u, y * 2u + 1u},
                        {x * 2u + 1u, y * 2u},
                        {x * 2u + 1u, y * 2u + 1u},
                    };
                    for (std::size_t k = 0; k < 4; ++k) {
                        auto& ch = group->children[k];
                        if (!ch) continue;
                        unsigned cx = coords[k][0], cy = coords[k][1], cz = clod;
                        if (auto* plod = ch->cast<vsg::PagedLOD>()) {
                            unsigned px = 0, py = 0, pz = 0;
                            if (parseTileKey(plod->filename, px, py, pz)) {
                                cx = px;
                                cy = py;
                                cz = pz;
                            }
                        }
                        flattenTileRunways(ch.get(), cx, cy, cz);
                    }
                }
            }
            fixBounds(result.get());
        }
        if (offline_) pruneOfflineLeaves(result.get(), *offline_);
    }
    return result;
}

void ElevatedTile::fixBounds(vsg::Object* node) {
    if (!node) return;
    FixBounds fix;
    node->accept(fix);
}

std::size_t ElevatedTile::pruneOfflineLeaves(vsg::Object* node, const OfflineTiles& offline) {
    if (!node) return 0;
    PruneOfflineLeaves pruner(offline);
    node->accept(pruner);
    return pruner.pruned;
}

bool readElevatedDatabase(vsg::TileDatabase& database, vsg::ref_ptr<const vsg::Options> options,
                          const std::vector<vsg::ref_ptr<vsg::ReaderWriter>>& extraReaders) {
    if (!database.settings || database.child) return false;
    if (database.settings->ellipsoidModel) database.setObject("EllipsoidModel", database.settings->ellipsoidModel);

    // The tile reader needs options that carry the extra readers too: the
    // subtiles it loads go through vsg::read(paths, options) with the options
    // it was created with. Disable SharedObjects for Earth tile reads: every
    // (z,x,y) imagery/elevation tile is unique, and tile callbacks immediately
    // convert raw RGB8 JPEG/PNG into new RGBA8/R32F arrays, so caching raw
    // tile files in global SharedObjects doubles tile RAM and pins evicted
    // leaf tiles across multi-hour flights without any sharing benefit.
    auto local = options ? vsg::clone(options) : vsg::Options::create();
    local->sharedObjects = {};
    vsg::ref_ptr<const OfflineTiles> offline;
    for (auto it = extraReaders.rbegin(); it != extraReaders.rend(); ++it) {
        local->readerWriters.insert(local->readerWriters.begin(), *it);
        if (!offline) offline = (*it).cast<OfflineTiles>();
    }
    auto reader = ElevatedTile::create(database.settings, local, offline);
    local->readerWriters.insert(local->readerWriters.begin(), reader);

    auto result = vsg::read("root.tile", local);
    database.child = result.cast<vsg::Node>();
    if (!database.child) {
        if (auto error = result.cast<vsg::ReadError>()) LOG_ERROR("world") << "tile database root failed: " << error->message;
        return false;
    }
    return true;
}

} // namespace fsim::world
