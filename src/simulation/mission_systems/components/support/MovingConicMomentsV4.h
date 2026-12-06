#pragma once

#include <array>
#include <cfenv>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>
#include <memory>

// Private V4 numerical operator. Forward/static V1 paths do not use it.
namespace fsim::ms::components::conic_moments_v4 {
struct Request {
    unsigned width=0,height=0;
    double pixelPitchRad=0,psfSigmaRad=0,cutoff=0;
    std::array<double,3> pointing{},up{};
    std::array<double,4> region{};
};
constexpr double fieldBudget=1e-9;
enum class Refusal {None,Input,ArithmeticEnvironment,Cone,Root,Topology,Nonfinite,Moment,ErrorBudget};
struct Work {
    Refusal refusal=Refusal::None;
    std::size_t preparedColumns=0,degree3Columns=0,degree7Columns=0,analyticColumns=0;
    std::size_t normalPolynomials=0,normalTails=0;
};
struct Result {std::vector<double> field,absoluteError;};
struct FieldWorkspace {
    std::vector<double> field;
    unsigned width=0,height=0;
    std::array<unsigned,128> activeRows{};
    unsigned activeRowCount=0;
    unsigned colBegin=0,colEnd=0;
    double maxError=0;
    bool dirtyAll=false;
};
struct MidPair {double value=0,error=0;};
/// Column-major reticle weights for direct zero-materialization V5 contraction
/// of occulted ground radiance against one sub-exposure's optical transmission.
struct ColumnWeightsView {
    const double* weights=nullptr;         ///< Packed column-major values; entry for (col,row) is at colOffsets[col] + (row - rowBegin[col]).
    const std::uint32_t* colOffsets=nullptr;
    const std::uint16_t* rowBegin=nullptr;
    const std::uint16_t* rowEnd=nullptr;
    unsigned width=0,height=0;
};
/// Cutoff-independent vertical/horizontal Gaussian rectangle factors for
/// 0-ULP bit-identical reuse across multiple horizon cutoffs on the same optics.
struct RegionMoments {
    std::array<double,4> region{};
    double maxOmittedError=0;
    unsigned width=0,height=0;
    unsigned activeRowCount=0,activeRow0=0;
    unsigned colBegin=0,colEnd=0;
    bool rowsContiguous=false,empty=false,valid=false;
    std::vector<unsigned> activeRows;
    std::vector<MidPair> lower,heightArr;
    std::vector<double> lowerV,lowerE;
    std::vector<MidPair> mass0;
    std::vector<std::array<MidPair,4>> mass3;
    std::vector<unsigned char> mass0Ok,mass3Ok;
};
struct Bounds {double low=0,high=0;};
struct GaussianMemoWork {std::size_t hits=0,misses=0,entries=0,chargedBytes=0;};
class GaussianMemo {
public:
    explicit GaussianMemo(const Request&,std::size_t capacityBytes=64u*1024u*1024u);
    ~GaussianMemo();
    GaussianMemo(const GaussianMemo&)=delete;
    GaussianMemo& operator=(const GaussianMemo&)=delete;
    GaussianMemoWork work() const;
private:
    friend class Bank;
    struct Impl;
    std::unique_ptr<Impl> implementation_;
};

bool arithmeticAvailable() noexcept;

/// Scoped x87 64-bit extended-precision guard for foreign host threads (e.g. MSVC
/// CPython, which initializes x87 PC to 53-bit 0x027f instead of MinGW's 64-bit
/// 0x037f). Only upgrades precision control bits when rounding is already
/// FE_TONEAREST and all x87 exceptions are masked; directed rounding or unmasked
/// exception environments remain untouched and continue to refuse acceleration.
class ScopedX87ExtendedPrecision {
public:
    ScopedX87ExtendedPrecision() noexcept {
#if defined(__GNUC__) && (defined(__i386__) || defined(__x86_64__))
        if (std::fegetround() != FE_TONEAREST) return;
        unsigned short cw = 0;
        __asm__ __volatile__("fnstcw %0" : "=m"(cw));
        if ((cw & 0x0c3fu) == 0x003fu && (cw & 0x0300u) != 0x0300u) {
            saved_ = cw;
            const unsigned short extended = static_cast<unsigned short>((cw & ~0x0300u) | 0x0300u);
            __asm__ __volatile__("fldcw %0" : : "m"(extended));
            active_ = true;
        }
#endif
    }
    ~ScopedX87ExtendedPrecision() noexcept {
#if defined(__GNUC__) && (defined(__i386__) || defined(__x86_64__))
        if (active_) {
            __asm__ __volatile__("fldcw %0" : : "m"(saved_));
        }
#endif
    }
    ScopedX87ExtendedPrecision(const ScopedX87ExtendedPrecision&) = delete;
    ScopedX87ExtendedPrecision& operator=(const ScopedX87ExtendedPrecision&) = delete;
private:
    unsigned short saved_ = 0;
    bool active_ = false;
};
// Private numeric calibration seam; no SDK/public V1 layout changes.
std::array<long double,2> outwardForCalibration(long double);
std::optional<Bounds> normalPdfForCalibration(double);
std::optional<Bounds> normalCdfForCalibration(double);
std::optional<std::array<Bounds,8>> momentsForCalibration(
    double low,double high,double detectorLow,double detectorHigh,double sigma,double anchor);

/// Explicit fast arithmetic calibration; retained momentsForCalibration stays exact.
std::optional<std::array<Bounds,8>> fastMomentsForCalibration(
    double low,double high,double detectorLow,double detectorHigh,double sigma,double anchor);

// Bank coefficients depend only on the optical policy/pose/cutoff, never on
// photons, source identity or request history. The ordinary bank is serial.
class Bank {
public:
    static std::unique_ptr<Bank> prepare(const Request&,Work* = nullptr);
    /// Own one bank per cutoff and allow concurrent V5 field evaluations.
    static std::unique_ptr<Bank> prepareSharedV5(const Request&,Work* = nullptr);
    /// Process-wide cached shared V5 bank for concurrent work==nullptr callers
    /// with identical optical policy, pointing, up vector, and horizon cutoff.
    static std::unique_ptr<Bank> prepareCachedSharedV5(const Request&);
    ~Bank();
    Bank(Bank&&) noexcept;
    Bank& operator=(Bank&&) noexcept;
    Bank(const Bank&)=delete;
    Bank& operator=(const Bank&)=delete;
    std::optional<Result> evaluate(const std::array<double,4>& region,Work* = nullptr) const;
    /// Version5 materialized field, same per-component budget and refusal fallback.
    std::optional<Result> evaluateFastMoments(const std::array<double,4>& region,Work* = nullptr) const;
    /// Exact bounded Gaussian-factor reuse; no terrain/final-field caching.
    std::optional<Result> evaluateFastMemoV5(const std::array<double,4>& region,GaussianMemo&,Work* = nullptr) const;
    /// Zero-allocation V5 field evaluation into a caller-owned workspace.
    bool evaluateFastIntoV5(const std::array<double,4>& region,FieldWorkspace& workspace,Work* = nullptr) const;
    /// Direct zero-materialization V5 contraction sum_{col,row} occ[row,col] * weights[col,row],
    /// retaining every per-pixel certified fieldBudget check on active reticle pixels.
    bool evaluateFastContractV5(const std::array<double,4>& region,const ColumnWeightsView& weights,
        double& outDot,double& outMaxError) const;
    /// Batched column-major contraction of up to 16 regions sharing the same bank
    /// and non-negative reticle weights, reusing column data, uncut zero-lower
    /// contractions, pure-ground weight sums and certified degree-3 linear sums.
    bool evaluateFastContractBatchV5(const std::array<double,4>* regions,unsigned count,
        const ColumnWeightsView& weights,double* outDots,double* outMaxErrors) const;
    /// Batched contraction on this bank plus optional cutoff-perturbed banks
    /// evaluated on baseRegion, reusing lower profiles, cut moments and weight sums.
    /// Any extra bank hitting an unhandled edge sets outExtraOk[e]=false without
    /// invalidating the primary batch results.
    bool evaluateFastContractBatchPlusBanksV5(const std::array<double,4>* regions,unsigned count,
        const std::array<double,4>& baseRegion,
        const Bank* const* extraBanks,unsigned extraCount,
        const ColumnWeightsView& weights,
        double* outDots,double* outMaxErrors,
        double* outExtraDots,double* outExtraMaxErrors,bool* outExtraOk) const;
    /// Multi-bank batched column-major contraction across up to 128 primary banks
    /// (evaluated on up to 16 masked regions) plus up to 256 extra banks (evaluated
    /// on optional baseRegion), sharing one optical policy and one sub-exposure's
    /// reticle weights. Reuses cutoff-independent lower/height profiles, 4-wide
    /// cut3/cut7 horizontal moments, lower-weight dot products and weight prefixes across
    /// all banks.
    static bool evaluateFastContractBatchMultiBanksV5(
        const std::array<double,4>* regions,unsigned count,
        const Bank* const* banks,const std::uint16_t* bankSlotMask,unsigned bankCount,
        const std::array<double,4>* baseRegion,
        const Bank* const* extraBanks,unsigned extraCount,
        const ColumnWeightsView& weights,
        double* outDots,double* outMaxErrors,unsigned char* outOk,
        double* outExtraDots,double* outExtraMaxErrors,unsigned char* outExtraOk);
    /// Batched column-major contraction of up to 4 (region, weights) pairs sharing
    /// the same bank (e.g. exposure subsamples of one reticle phase), vectorizing
    /// lower profiles and degree-3 cut moments 4-wide and streaming bank columns once.
    bool evaluateFastContractMultiWeightsV5(const std::array<double,4>* regions,
        const ColumnWeightsView* weightsArr,unsigned count,
        double* outDots,double* outMaxErrors) const;
    /// Precompute cutoff-independent Gaussian row and column moments for a region.
    bool prepareRegionV5(const std::array<double,4>& region,RegionMoments& out) const;
    /// Zero-allocation V5 field evaluation reusing precomputed cutoff-independent moments.
    bool evaluateFastPreparedIntoV5(const RegionMoments& pre,FieldWorkspace& workspace) const;
    /// Thread-safe degree-3 column pre-warming for shared V5 banks.
    bool ensureColumnV5(unsigned col) const;
private:
    struct Impl;
    std::shared_ptr<Impl> implementation_;
    explicit Bank(std::shared_ptr<Impl>);
};
} // namespace fsim::ms::components::conic_moments_v4
