#include "MovingConicMomentsV4.h"
#include "CertifiedNormalTableV4.h"
#include "simulation/mission_systems/components/support/MeasuredSeekerV2.h"
#include <algorithm>
#include <atomic>
#include <cfenv>
#include <cfloat>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <utility>
#include <unordered_map>
#include <list>
#include <mutex>
#include <thread>
#include <stdexcept>
#if defined(__x86_64__) || defined(_M_X64) || defined(__AVX2__)
#include <immintrin.h>
#elif defined(__SSE__) || (defined(_M_IX86_FP) && _M_IX86_FP>=1)
#include <xmmintrin.h>
#endif

namespace fsim::ms::components::conic_moments_v4 {
namespace {
#if (defined(__GNUC__) || defined(__clang__)) && defined(__x86_64__)
#define FSIM_CONIC_HAS_AVX2 1
inline bool conicHasAvx2Fma() noexcept {
    static const bool supported=[]() noexcept {
        return __builtin_cpu_supports("avx2")&&__builtin_cpu_supports("fma");
    }();
    return supported;
}
#else
#define FSIM_CONIC_HAS_AVX2 0
inline bool conicHasAvx2Fma() noexcept {return false;}
#endif
using L=long double;
struct DiagConicV5 {
    std::atomic<std::uint64_t> coreCalls{0}, coreUs{0}, coreClip{0}, coreDeg7{0}, coreFail{0};
    std::atomic<std::uint64_t> bpCalls{0}, bpUs{0}, bpClip{0}, bpDeg7{0}, bpFail{0}, bpFields{0};
    std::atomic<std::uint64_t> mbCalls{0}, mbUs{0}, mbOk{0}, mbFailSlot{0}, mbTopoFail{0}, mbCertFail{0}, mbExtOk{0}, mbExtFail{0}, mbExtTopoFail{0}, mbExtCertFail{0};
    std::atomic<std::uint64_t> mwCalls{0}, mwUs{0}, mwFail{0};
    std::atomic<std::uint64_t> intoCalls{0}, intoUs{0};
    std::atomic<std::uint64_t> build3{0}, build3Us{0}, build7{0}, build7Us{0};
    std::atomic<std::uint64_t> clipCalls{0}, clipUs{0}, clipDeg7{0};
    std::atomic<std::uint64_t> bpU3F{0}, bpU3S{0}, bpC3F{0}, bpC3S{0}, bpU7F{0}, bpU7S{0}, bpC7F{0}, bpC7S{0}, bpGnd{0};
    std::atomic<std::uint64_t> bpLowerUs{0}, bpHeightUs{0}, bpGndUs{0}, bpClipUs{0}, bpCutMomUs{0}, bpU7SUs{0}, bpC7SUs{0}, bpC7FUs{0}, bpExtUs{0};
    std::atomic<std::uint64_t> bpTopoUs{0}, bpCut3Us{0}, bpDeg7PrepUs{0};
    std::atomic<std::uint64_t> mbU3F{0}, mbU3S{0}, mbC3F{0}, mbC3S{0}, mbU7F{0}, mbU7S{0}, mbC7F{0}, mbC7S{0}, mbGnd{0};
    std::atomic<std::uint64_t> mbLowerUs{0}, mbHeightUs{0}, mbGndUs{0}, mbClipUs{0}, mbCutMomUs{0}, mbU7SUs{0}, mbC7SUs{0}, mbC7FUs{0}, mbExtUs{0}, mbC3FUs{0}, mbU3FUs{0};
    std::atomic<std::uint64_t> mbTopoUs{0}, mbCut3Us{0}, mbDeg7PrepUs{0}, mbLvlCalls{0};
    ~DiagConicV5() {
        if (std::getenv("FSIM_CONIC_DIAG")) {
            std::fprintf(stderr,
                "CDIAG core=%llu(%.1fms clip=%llu d7=%llu fail=%llu) bp=%llu(%.1fms fld=%llu clip=%llu d7=%llu fail=%llu) "
                "mb=%llu(%.1fms ok=%llu fail=%llu topo=%llu cert=%llu extOk=%llu extFail=%llu eTopo=%llu eCert=%llu) "
                "mw=%llu(%.1fms fail=%llu) into=%llu(%.1fms) clip=%llu(%.1fms d7=%llu) b3=%llu(%.1fms) b7=%llu(%.1fms)\n"
                "CDIAG_BP u3=%llu/%llu c3=%llu/%llu u7=%llu/%llu(%.1fms) c7=%llu(%.1fms)/%llu(%.1fms) gnd=%llu(%.1fms) low=%.1fms hgt=%.1fms clp=%.1fms mom=%.1fms ext=%.1fms topo=%.1fms cut3=%.1fms d7p=%.1fms\n"
                "CDIAG_MB u3=%llu(%.1fms)/%llu c3=%llu(%.1fms)/%llu u7=%llu/%llu(%.1fms) c7=%llu(%.1fms)/%llu(%.1fms) gnd=%llu(%.1fms) low=%.1fms hgt=%.1fms clp=%.1fms mom=%.1fms ext=%.1fms topo=%.1fms cut3=%.1fms d7p=%.1fms lvl=%llu\n",
                static_cast<unsigned long long>(coreCalls.load()), static_cast<double>(coreUs.load()) / 1e6,
                static_cast<unsigned long long>(coreClip.load()), static_cast<unsigned long long>(coreDeg7.load()), static_cast<unsigned long long>(coreFail.load()),
                static_cast<unsigned long long>(bpCalls.load()), static_cast<double>(bpUs.load()) / 1e6,
                static_cast<unsigned long long>(bpFields.load()), static_cast<unsigned long long>(bpClip.load()), static_cast<unsigned long long>(bpDeg7.load()), static_cast<unsigned long long>(bpFail.load()),
                static_cast<unsigned long long>(mbCalls.load()), static_cast<double>(mbUs.load()) / 1e6,
                static_cast<unsigned long long>(mbOk.load()), static_cast<unsigned long long>(mbFailSlot.load()),
                static_cast<unsigned long long>(mbTopoFail.load()), static_cast<unsigned long long>(mbCertFail.load()),
                static_cast<unsigned long long>(mbExtOk.load()), static_cast<unsigned long long>(mbExtFail.load()),
                static_cast<unsigned long long>(mbExtTopoFail.load()), static_cast<unsigned long long>(mbExtCertFail.load()),
                static_cast<unsigned long long>(mwCalls.load()), static_cast<double>(mwUs.load()) / 1e6, static_cast<unsigned long long>(mwFail.load()),
                static_cast<unsigned long long>(intoCalls.load()), static_cast<double>(intoUs.load()) / 1e6,
                static_cast<unsigned long long>(clipCalls.load()), static_cast<double>(clipUs.load()) / 1e6, static_cast<unsigned long long>(clipDeg7.load()),
                static_cast<unsigned long long>(build3.load()), static_cast<double>(build3Us.load()) / 1e6,
                static_cast<unsigned long long>(build7.load()), static_cast<double>(build7Us.load()) / 1e6,
                static_cast<unsigned long long>(bpU3F.load()), static_cast<unsigned long long>(bpU3S.load()),
                static_cast<unsigned long long>(bpC3F.load()), static_cast<unsigned long long>(bpC3S.load()),
                static_cast<unsigned long long>(bpU7F.load()), static_cast<unsigned long long>(bpU7S.load()), static_cast<double>(bpU7SUs.load()) / 1e6,
                static_cast<unsigned long long>(bpC7F.load()), static_cast<double>(bpC7FUs.load()) / 1e6,
                static_cast<unsigned long long>(bpC7S.load()), static_cast<double>(bpC7SUs.load()) / 1e6,
                static_cast<unsigned long long>(bpGnd.load()), static_cast<double>(bpGndUs.load()) / 1e6,
                static_cast<double>(bpLowerUs.load()) / 1e6, static_cast<double>(bpHeightUs.load()) / 1e6,
                static_cast<double>(bpClipUs.load()) / 1e6, static_cast<double>(bpCutMomUs.load()) / 1e6, static_cast<double>(bpExtUs.load()) / 1e6,
                static_cast<double>(bpTopoUs.load()) / 1e6, static_cast<double>(bpCut3Us.load()) / 1e6, static_cast<double>(bpDeg7PrepUs.load()) / 1e6,
                static_cast<unsigned long long>(mbU3F.load()), static_cast<double>(mbU3FUs.load()) / 1e6, static_cast<unsigned long long>(mbU3S.load()),
                static_cast<unsigned long long>(mbC3F.load()), static_cast<double>(mbC3FUs.load()) / 1e6, static_cast<unsigned long long>(mbC3S.load()),
                static_cast<unsigned long long>(mbU7F.load()), static_cast<unsigned long long>(mbU7S.load()), static_cast<double>(mbU7SUs.load()) / 1e6,
                static_cast<unsigned long long>(mbC7F.load()), static_cast<double>(mbC7FUs.load()) / 1e6,
                static_cast<unsigned long long>(mbC7S.load()), static_cast<double>(mbC7SUs.load()) / 1e6,
                static_cast<unsigned long long>(mbGnd.load()), static_cast<double>(mbGndUs.load()) / 1e6,
                static_cast<double>(mbLowerUs.load()) / 1e6, static_cast<double>(mbHeightUs.load()) / 1e6,
                static_cast<double>(mbClipUs.load()) / 1e6, static_cast<double>(mbCutMomUs.load()) / 1e6, static_cast<double>(mbExtUs.load()) / 1e6,
                static_cast<double>(mbTopoUs.load()) / 1e6, static_cast<double>(mbCut3Us.load()) / 1e6, static_cast<double>(mbDeg7PrepUs.load()) / 1e6,
                static_cast<unsigned long long>(mbLvlCalls.load()));
        }
    }
};
DiagConicV5 gDiagConicV5;
inline std::uint64_t diagNowUs() noexcept {
    return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}
inline bool diagOn() noexcept {
    static const bool on = []() noexcept {
        const char* v = std::getenv("FSIM_CONIC_DIAG");
        return v && v[0] == '1';
    }();
    return on;
}
constexpr L infinity=std::numeric_limits<L>::infinity();
constexpr L lepsilon=std::numeric_limits<L>::epsilon();
constexpr L ltiny=std::numeric_limits<L>::denorm_min();
constexpr double depsilon=std::numeric_limits<double>::epsilon();
constexpr double dtiny=std::numeric_limits<double>::denorm_min();
constexpr unsigned maximumDegree=8;
constexpr L extraTail=5e-19L;
constexpr double extraTailD=5.000000000000001e-19;
constexpr double dminNormal=std::numeric_limits<double>::min();

double fromBits(std::uint64_t raw) {double value;std::memcpy(&value,&raw,sizeof(value));return value;}
double nextUpPositiveD(double x) noexcept {
    if(!std::isfinite(x))return std::numeric_limits<double>::infinity();
    if(x==0)return dtiny;
    std::uint64_t bits=0;std::memcpy(&bits,&x,sizeof(bits));
    return fromBits(bits+1);
}
template<bool subtract=false>
double padSubnormalD(double value,unsigned units) noexcept {
    if(value>=8.0*static_cast<double>(units)*dminNormal)return value;
    const double padding=static_cast<double>(units)*dtiny;
    if constexpr(subtract)return value-padding;
    return value+padding;
}
template<unsigned Ops>
double upperPositiveD(double value) noexcept {
    if(!(value>=0)||!std::isfinite(value))return std::numeric_limits<double>::infinity();
    constexpr double n=static_cast<double>(Ops);
    constexpr double gamma=n*depsilon/(1.0-n*depsilon);
    constexpr double scale=(1.0/(1.0-gamma))*(1.0+4.0*depsilon);
    return nextUpPositiveD(padSubnormalD(value,Ops)*scale);
}
// The installed MinGW nextafterl retains x's sign when x is -0.
// At zero the adjacent representable value is known exactly, regardless of
// the zero sign. On x86-64 80-bit extended precision, strictly-normal interior
// exponents (2..0x7FFD) step by +/-1 ULP directly in integer registers,
// bit-identical to std::nextafterl; subnormals, zero and extremes fall back.
inline L down(L x) noexcept {
    if(x==0)return -ltiny;
#if (defined(__x86_64__) || defined(__i386__)) && defined(__LDBL_MANT_DIG__) && (__LDBL_MANT_DIG__ == 64) && (__LDBL_MAX_EXP__ == 16384)
    std::uint64_t sig=0;std::uint16_t signExp=0;
    std::memcpy(&sig,&x,8);
    std::memcpy(&signExp,reinterpret_cast<const char*>(&x)+8,2);
    unsigned exp=signExp&0x7FFFu;
    if(exp>=2u&&exp<=0x7FFDu) {
        if((signExp&0x8000u)==0u) {
            if(sig==0x8000000000000000ull){--exp;signExp=static_cast<std::uint16_t>(exp);sig=0xFFFFFFFFFFFFFFFFull;}
            else --sig;
        } else {
            ++sig;
            if(sig==0ull){sig=0x8000000000000000ull;++exp;signExp=static_cast<std::uint16_t>(0x8000u|exp);}
        }
        L out=x;
        std::memcpy(&out,&sig,8);
        std::memcpy(reinterpret_cast<char*>(&out)+8,&signExp,2);
        return out;
    }
#endif
    return std::isfinite(x)?std::nextafter(x,-infinity):x;
}
inline L up(L x) noexcept {
    if(x==0)return ltiny;
#if (defined(__x86_64__) || defined(__i386__)) && defined(__LDBL_MANT_DIG__) && (__LDBL_MANT_DIG__ == 64) && (__LDBL_MAX_EXP__ == 16384)
    std::uint64_t sig=0;std::uint16_t signExp=0;
    std::memcpy(&sig,&x,8);
    std::memcpy(&signExp,reinterpret_cast<const char*>(&x)+8,2);
    unsigned exp=signExp&0x7FFFu;
    if(exp>=2u&&exp<=0x7FFDu) {
        if((signExp&0x8000u)==0u) {
            ++sig;
            if(sig==0ull){sig=0x8000000000000000ull;++exp;signExp=static_cast<std::uint16_t>(exp);}
        } else {
            if(sig==0x8000000000000000ull){--exp;signExp=static_cast<std::uint16_t>(0x8000u|exp);sig=0xFFFFFFFFFFFFFFFFull;}
            else --sig;
        }
        L out=x;
        std::memcpy(&out,&sig,8);
        std::memcpy(reinterpret_cast<char*>(&out)+8,&signExp,2);
        return out;
    }
#endif
    return std::isfinite(x)?std::nextafter(x,infinity):x;
}
struct I {
    L lo=0,hi=0;
    I()=default;explicit I(L x):lo(x),hi(x){}
    I(L low,L high):lo(low),hi(high){}
    bool valid() const {return std::isfinite(lo)&&std::isfinite(hi)&&lo<=hi;}
};
inline I invalid() noexcept {return {infinity,-infinity};}
inline bool exactZero(I a) noexcept {return a.lo==0&&a.hi==0;}
inline I operator+(I a,I b) noexcept {if(!a.valid()||!b.valid())return invalid();if(exactZero(a))return b;if(exactZero(b))return a;return {down(a.lo+b.lo),up(a.hi+b.hi)};}
inline I operator-(I a) noexcept {return {-a.hi,-a.lo};}
inline I operator-(I a,I b) noexcept {return a+-b;}
inline I operator*(I a,I b) noexcept {
    if(!a.valid()||!b.valid())return invalid();
    if(exactZero(a)||exactZero(b))return I(0);
    const L p0=a.lo*b.lo,p1=a.lo*b.hi,p2=a.hi*b.lo,p3=a.hi*b.hi;
    const L lo=std::min(std::min(p0,p1),std::min(p2,p3));
    const L hi=std::max(std::max(p0,p1),std::max(p2,p3));
    return {down(lo),up(hi)};
}
inline I operator/(I a,I b) noexcept {
    if(!a.valid()||!b.valid()||(b.lo<=0&&b.hi>=0))return invalid();
    if(exactZero(a))return I(0);
    const L p0=a.lo/b.lo,p1=a.lo/b.hi,p2=a.hi/b.lo,p3=a.hi/b.hi;
    const L lo=std::min(std::min(p0,p1),std::min(p2,p3));
    const L hi=std::max(std::max(p0,p1),std::max(p2,p3));
    return {down(lo),up(hi)};
}
inline I intersect(I a,L low,L high) noexcept {return {std::max(a.lo,low),std::min(a.hi,high)};}
inline L magnitude(I a) noexcept {return std::max(std::abs(a.lo),std::abs(a.hi));}
I square(I a){
    const L low=a.lo<=0&&a.hi>=0?0:std::min(a.lo*a.lo,a.hi*a.hi);
    return {std::max(0.L,down(low)),up(std::max(a.lo*a.lo,a.hi*a.hi))};
}
I power(I a,unsigned n){I value(1);while(n){if(n&1u)value=value*a;a=a*a;n>>=1u;}return value;}
I encoded(table::Bounds a){return {fromBits(a.low),fromBits(a.high)};}
template<bool subtract=false>
L padSubnormalV5(L value,unsigned units) {
    // V5 admits full precision and round-to-nearest only. At 8*units*min
    // even the gap to the preceding number is strictly wider than twice
    // units*denorm_min. The rounded value is therefore unchanged. Keep
    // the original operation throughout the small-operand domain.
    constexpr L minimumNormal=std::numeric_limits<L>::min();
    if(value>=8*static_cast<L>(units)*minimumNormal)return value;
    const L padding=static_cast<L>(units)*ltiny;
    if constexpr(subtract)return value-padding;
    return value+padding;
}

template<bool fastPadding=false>
double upperPositive(L value,unsigned operations=32){
    if(!(value>=0)||!std::isfinite(value))return std::numeric_limits<double>::infinity();
    const L n=operations,gamma=n*lepsilon/(1-n*lepsilon);
    if(!(gamma<1))return std::numeric_limits<double>::infinity();
    const L padded=fastPadding?padSubnormalV5(value,operations):value+n*ltiny;
    const L bound=padded/(1-gamma);
    const double stored=static_cast<double>(bound);
    if constexpr(fastPadding) {
        if(!std::isfinite(stored))return stored;
        // The caller admits binary64. Positive finite encodings advance by
        // one integer bit pattern, with either zero mapped to the first subnormal.
        if(stored==0)return dtiny;
        std::uint64_t bits=0;
        std::memcpy(&bits,&stored,sizeof(bits));
        return fromBits(bits+1);
    }
    return std::nextafter(stored,std::numeric_limits<double>::infinity());
}
struct Mid {double value=0,error=0;};
struct GaussianRows {
    std::vector<Mid> lower,height;
    std::vector<unsigned> active;
    std::vector<double> omitted;
};
struct GaussianKey {
    std::array<std::uint64_t,4> bits{};unsigned kind=0;
    bool operator==(const GaussianKey& other) const {return bits==other.bits&&kind==other.kind;}
};
struct GaussianHash {
    std::size_t operator()(const GaussianKey& key) const noexcept {
        std::uint64_t value=key.kind;
        for(const auto bits:key.bits)value^=bits+0x9e3779b97f4a7c15ull+(value<<6)+(value>>2);
        return static_cast<std::size_t>(value);
    }
};
bool samePointV5(I value,double& stored) {
    if(!value.valid()||value.lo!=value.hi)return false;
    if(value.lo==0&&std::signbit(value.lo)!=std::signbit(value.hi))return false;
    stored=static_cast<double>(value.lo);
    return std::isfinite(stored)&&static_cast<L>(stored)==value.lo&&
        (stored!=0||std::signbit(stored)==std::signbit(value.lo));
}
std::uint64_t gaussianBitsV5(double value) {std::uint64_t bits=0;std::memcpy(&bits,&value,sizeof(bits));return bits;}
struct GaussianCache {
    const Request policy;const std::size_t capacity;
    std::size_t bytes=0,hits=0,misses=0;
    struct Entry {
        std::shared_ptr<const GaussianRows> rows;
        std::shared_ptr<const std::array<I,8>> moments;
        std::shared_ptr<const std::array<Mid,8>> fastMid;
        std::list<GaussianKey>::iterator position;
        std::size_t charge=0;
    };
    mutable std::mutex mutex;
    std::list<GaussianKey> order;
    std::unordered_map<GaussianKey,Entry,GaussianHash> entries;
    GaussianCache(const Request& request,std::size_t limit):policy(request),capacity(limit){}
    Entry get(const GaussianKey& key) {
        std::lock_guard<std::mutex> lock(mutex);
        const auto found=entries.find(key);
        if(found==entries.end()){++misses;return {};}
        ++hits;order.splice(order.begin(),order,found->second.position);return found->second;
    }
    void put(const GaussianKey& key,Entry value) {
        if(value.charge>capacity)return;
        std::lock_guard<std::mutex> lock(mutex);
        const auto found=entries.find(key);
        if(found!=entries.end()){order.splice(order.begin(),order,found->second.position);return;}
        order.push_front(key);value.position=order.begin();
        try {entries.emplace(key,value);}catch(...){order.pop_front();throw;}
        bytes+=value.charge;
        while(bytes>capacity&&!order.empty()) {
            const auto last=entries.find(order.back());
            if(last==entries.end())throw std::logic_error("Gaussian memo order invariant violated");
            bytes-=last->second.charge;
            entries.erase(last);order.pop_back();
        }
    }
    GaussianMemoWork work() const {
        std::lock_guard<std::mutex> lock(mutex);return {hits,misses,entries.size(),bytes};
    }
};
thread_local GaussianCache* activeGaussianCacheV5=nullptr;
struct GaussianScope {
    GaussianCache* previous;
    explicit GaussianScope(GaussianCache* cache):previous(activeGaussianCacheV5){activeGaussianCacheV5=cache;}
    ~GaussianScope(){activeGaussianCacheV5=previous;}
};
template<bool fastPadding=false>
Mid midpoint(I a){
    if(!a.valid())return {0,std::numeric_limits<double>::infinity()};
    const double centre=static_cast<double>(.5L*a.lo+.5L*a.hi);
    return {centre,upperPositive<fastPadding>(std::max(std::abs(a.lo-centre),std::abs(a.hi-centre)),8)};
}
I sqrtI(I a){
    if(!a.valid()||a.lo<0)return invalid();
    L low=a.lo==0?0:std::sqrt(a.lo),high=a.hi==0?0:std::sqrt(a.hi);
    // sqrt is ONLY a seed. The squared endpoint inequalities certify the
    // result, so no unsupported libm ulp assertion enters the enclosure.
    for(unsigned attempt=0;attempt<16;++attempt){
        const bool lower=low==0||up(low*low)<=a.lo;
        const bool higher=high==0?a.hi==0:down(high*high)>=a.hi;
        if(lower&&higher)return {low,high};
        if(!lower)low=std::max(0.L,down(low));
        if(!higher)high=up(high);
    }
    return invalid();
}
I atanSmall(I x){
    if(!x.valid()||magnitude(x)>.5L)return invalid();
    I value,p=x;
    for(unsigned n=0;n<64;++n){const I term=p/I(2*n+1);value=n%2?value-term:value+term;p=p*x*x;}
    const L remainder=up(magnitude(p)/129);
    return {down(value.lo-remainder),up(value.hi+remainder)};
}
I atanPoint(L x);
I atanI(I x){if(!x.valid())return invalid();return {atanPoint(x.lo).lo,atanPoint(x.hi).hi};}
I atanPoint(L x){
    if(!std::isfinite(x))return invalid();
    if(x<0)return -atanPoint(-x);
    if(x>1)return encoded(table::pi)/I(2)-atanI(I(1)/I(x));
    if(x>.5L)return encoded(table::pi)/I(4)+atanSmall((I(x)-I(1))/(I(x)+I(1)));
    return atanSmall(I(x));
}
std::pair<I,I> sinCosPoint(L x){
    if(!std::isfinite(x)||std::abs(x)>1.55L)return {invalid(),invalid()};
    const I xx=I(x)*I(x);I s(x),c(1),st(x),ct(1);
    for(unsigned n=1;n<24;++n){
        st=-st*xx/I((2*n)*(2*n+1));ct=-ct*xx/I((2*n-1)*(2*n));s=s+st;c=c+ct;
    }
    const L se=up(magnitude(st*xx/I(48*49))),ce=up(magnitude(ct*xx/I(47*48)));
    return {{down(s.lo-se),up(s.hi+se)},{down(c.lo-ce),up(c.hi+ce)}};
}
I tanPoint(L x){const auto sc=sinCosPoint(x);return sc.first/sc.second;}
I tanI(I x){if(!x.valid())return invalid();return {tanPoint(x.lo).lo,tanPoint(x.hi).hi};}

// V5-only certified early-stop trig helpers. Retain exact alternating-series
// remainder envelopes while avoiding redundant high-order terms for small angles.
I divPosV5(I a,L k){
    if(!a.valid()||!(k>0)||!std::isfinite(k))return invalid();
    return {down(a.lo/k),up(a.hi/k)};
}
I atanSmallV5(I x){
    if(!x.valid()||magnitude(x)>.5L)return invalid();
    const I xx=x*x;
    I value,p=x;
    for(unsigned n=0;n<64;++n){
        const I term=divPosV5(p,static_cast<L>(2*n+1));
        value=(n&1u)?value-term:value+term;
        p=p*xx;
        const L rem=up(magnitude(p)/static_cast<L>(2*n+3));
        if(rem<=.25L*lepsilon*std::max(1.L,magnitude(value))||n==63)
            return {down(value.lo-rem),up(value.hi+rem)};
    }
    return invalid();
}
I atanPointV5(L x);
I atanIV5(I x){if(!x.valid())return invalid();if(x.lo==x.hi)return atanPointV5(x.lo);return {atanPointV5(x.lo).lo,atanPointV5(x.hi).hi};}
I atanPointV5(L x){
    if(!std::isfinite(x))return invalid();
    if(x<0)return -atanPointV5(-x);
    if(x>1)return encoded(table::pi)/I(2)-atanIV5(I(1)/I(x));
    if(x>.5L)return encoded(table::pi)/I(4)+atanSmallV5((I(x)-I(1))/(I(x)+I(1)));
    return atanSmallV5(I(x));
}
std::pair<I,I> sinCosPointV5(L x){
    if(!std::isfinite(x)||std::abs(x)>1.55L)return {invalid(),invalid()};
    const I xx=I(x)*I(x);I s(x),c(1),st(x),ct(1);
    for(unsigned n=1;n<24;++n){
        st=-divPosV5(st*xx,static_cast<L>((2*n)*(2*n+1)));
        ct=-divPosV5(ct*xx,static_cast<L>((2*n-1)*(2*n)));
        s=s+st;c=c+ct;
        const L se=up(magnitude(st*xx)/static_cast<L>((2*n+2)*(2*n+3)));
        const L ce=up(magnitude(ct*xx)/static_cast<L>((2*n+1)*(2*n+2)));
        if((se<=.25L*lepsilon&&ce<=.25L*lepsilon)||n==23)
            return {{down(s.lo-se),up(s.hi+se)},{down(c.lo-ce),up(c.hi+ce)}};
    }
    return {invalid(),invalid()};
}
I tanPointV5(L x){const auto sc=sinCosPointV5(x);return sc.first/sc.second;}
I tanIV5(I x){if(!x.valid())return invalid();if(x.lo==x.hi)return tanPointV5(x.lo);return {tanPointV5(x.lo).lo,tanPointV5(x.hi).hi};}

template<std::size_t N>
I normalPolynomial(const std::array<table::CentreRadius,N>& data,double z,bool tail,L argumentError,Work* work,unsigned cell){
    const double centre=(static_cast<double>(cell)+.5)/4,delta=z-centre,absolute=std::abs(delta);
    double value=fromBits(data.back().centre),absoluteSum=std::abs(value),radius=fromBits(data.back().radius);
    for(std::size_t n=N-1;n>0;--n){
        const double coefficient=fromBits(data[n-1].centre);
        value=value*delta+coefficient;absoluteSum=absoluteSum*absolute+std::abs(coefficient);
        radius=radius*absolute+fromBits(data[n-1].radius);
    }
    const L operations=2*static_cast<L>(N)+4;
    const L gamma=operations*depsilon/(1-operations*depsilon);
    const L absoluteUpper=(static_cast<L>(absoluteSum)+operations*dtiny)/(1-gamma);
    const L radiusUpper=(static_cast<L>(radius)+operations*dtiny)/(1-gamma);
    const L deltaError=depsilon*(std::abs(static_cast<L>(z))+centre)+dtiny;
    const L lipschitz=tail?.4L:.25L;
    const I remainder=encoded(table::cells[cell].remainder);
    L error=radiusUpper+gamma*absoluteUpper+operations*dtiny+
        lipschitz*(argumentError+deltaError)+remainder.hi*(tail?absolute:1.);
    error=upperPositive(error,8*static_cast<unsigned>(N)+32);
    if(work)++work->normalPolynomials;
    return {down(static_cast<L>(value)-error),up(static_cast<L>(value)+error)};
}
I qPoint(L x,Work* work){
    if(!std::isfinite(x)||x<0)return invalid();
    if(x>=12){if(work)++work->normalTails;return {0,encoded(table::q12).hi};}
    const double rounded=static_cast<double>(x);
    if(rounded>=12){
        const L error=.4L*std::abs(x-rounded);
        const I q=encoded(table::q12);return {std::max(0.L,down(q.lo-error)),up(q.hi+error)};
    }
    const unsigned cell=std::min(47u,static_cast<unsigned>(rounded*4));
    return intersect(normalPolynomial(table::cells[cell].qFast,rounded,true,std::abs(x-rounded),work,cell),0,.5L);
}
I pdfPoint(L x,Work* work){
    x=std::abs(x);if(!std::isfinite(x))return invalid();
    if(x>=12){if(work)++work->normalTails;return {0,encoded(table::density12).hi};}
    const double rounded=static_cast<double>(x);
    if(rounded>=12){const L error=.25L*std::abs(x-rounded);return {0,up(encoded(table::density12).hi+error)};}
    const unsigned cell=std::min(47u,static_cast<unsigned>(rounded*4));
    return intersect(normalPolynomial(table::cells[cell].pdfFast,rounded,false,std::abs(x-rounded),work,cell),0,.4L);
}
I qI(I x,Work* work){if(!x.valid()||x.lo<0)return invalid();return {qPoint(x.hi,work).lo,qPoint(x.lo,work).hi};}
I cdfPoint(L x,Work* work){return x<0?qPoint(-x,work):I(1)-qPoint(x,work);}
I cdfI(I x,Work* work){if(!x.valid())return invalid();return {cdfPoint(x.lo,work).lo,cdfPoint(x.hi,work).hi};}
I pdfI(I x,Work* work){
    if(!x.valid())return invalid();
    const L minimum=x.lo<=0&&x.hi>=0?0:std::min(std::abs(x.lo),std::abs(x.hi));
    return {pdfPoint(magnitude(x),work).lo,pdfPoint(minimum,work).hi};
}
I cdfDifference(I high,I low,Work* work){
    I value;
    if(low.lo>=0)value=qI(low,work)-qI(high,work);
    else if(high.hi<=0)value=qI(-high,work)-qI(-low,work);
    else value=cdfI(high,work)-cdfI(low,work);
    return intersect(value,0,1);
}
I gaussianPrimitive(I z,Work* work){
    if(!z.valid())return invalid();
    // J0 is monotone; evaluating endpoints avoids interval cancellation.
    const auto point=[&](L x){
        if(x>0)return I(x)+intersect(I(-x)*qPoint(x,work)+pdfPoint(x,work),0,infinity);
        return intersect(I(x)*qPoint(-x,work)+pdfPoint(x,work),0,infinity);
    };
    return {point(z.lo).lo,point(z.hi).hi};
}
I gaussianCumulative(I y,I low,I high,I sigma,Work* work){
    const I value=sigma*(gaussianPrimitive((y-low)/sigma,work)-gaussianPrimitive((y-high)/sigma,work));
    return intersect(value,0,(high-low).hi);
}

using Jet=std::array<I,maximumDegree+1>;
Jet constant(I value){Jet result{};result[0]=value;return result;}
Jet plus(const Jet& a,const Jet& b,unsigned degree){Jet out{};for(unsigned n=0;n<=degree;++n)out[n]=a[n]+b[n];return out;}
Jet negative(const Jet& a,unsigned degree){Jet out{};for(unsigned n=0;n<=degree;++n)out[n]=-a[n];return out;}
Jet times(const Jet& a,const Jet& b,unsigned degree){Jet out{};for(unsigned n=0;n<=degree;++n)for(unsigned k=0;k<=n;++k)out[n]=out[n]+a[k]*b[n-k];return out;}
Jet scaled(const Jet& a,I b,unsigned degree){Jet out{};for(unsigned n=0;n<=degree;++n)out[n]=a[n]*b;return out;}
Jet reciprocal(const Jet& a,unsigned degree){Jet out{};out[0]=I(1)/a[0];for(unsigned n=1;n<=degree;++n){I sum;for(unsigned k=1;k<=n;++k)sum=sum+a[k]*out[n-k];out[n]=-sum/a[0];}return out;}
Jet squareRoot(const Jet& a,unsigned degree){Jet out{};out[0]=sqrtI(a[0]);for(unsigned n=1;n<=degree;++n){I sum;for(unsigned k=1;k<n;++k)sum=sum+out[k]*out[n-k];out[n]=(a[n]-sum)/(I(2)*out[0]);}return out;}
Jet tangentVariable(I x,unsigned degree){Jet out{};out[0]=tanI(x);for(unsigned n=0;n<degree;++n){I sum(n==0?1:0);for(unsigned k=0;k<=n;++k)sum=sum+out[k]*out[n-k];out[n+1]=sum/I(n+1);}return out;}
Jet tangentVariableV5(I x,unsigned degree){Jet out{};out[0]=tanIV5(x);for(unsigned n=0;n<degree;++n){I sum(n==0?1:0);for(unsigned k=0;k<=n;++k)sum=sum+out[k]*out[n-k];out[n+1]=divPosV5(sum,static_cast<L>(n+1));}return out;}
Jet arctangent(const Jet& y,unsigned degree){Jet out{};out[0]=atanI(y[0]);
    auto denominator=times(y,y,degree);denominator[0]=denominator[0]+I(1);const auto inverse=reciprocal(denominator,degree);
    for(unsigned n=1;n<=degree;++n){I sum;for(unsigned k=0;k<n;++k)sum=sum+I(k+1)*y[k+1]*inverse[n-1-k];out[n]=sum/I(n);}return out;}
Jet arctangentV5(const Jet& y,unsigned degree){Jet out{};out[0]=atanIV5(y[0]);
    auto denominator=times(y,y,degree);denominator[0]=denominator[0]+I(1);const auto inverse=reciprocal(denominator,degree);
    for(unsigned n=1;n<=degree;++n){I sum;for(unsigned k=0;k<n;++k)sum=sum+I(k+1)*y[k+1]*inverse[n-1-k];out[n]=divPosV5(sum,static_cast<L>(n));}return out;}
bool valid(const Jet& a,unsigned degree){for(unsigned n=0;n<=degree;++n)if(!a[n].valid())return false;return true;}

struct Geometry {
    std::array<I,3> f{},r{},v{},u{};
    I a,b,c,h,g00,g01,g02,g11,g12,g22;
    I denominator(I x,I y) const {I answer;for(unsigned k=0;k<3;++k)answer=answer+square(f[k]+r[k]*x+v[k]*y);return answer;}
    I level(I x,I y) const {return (a+b*x+c*y)/sqrtI(denominator(x,y));}
    bool monotone(I x,I y) const {
        const I d=denominator(x,y),n=a+b*x+c*y,by=g02+g12*x+g22*y;
        return d.valid()&&d.lo>0&&(c*d-n*by).lo>0;
    }
    Jet horizon(I angle,unsigned degree,bool fastTrig=false) const {
        const Jet x=fastTrig?tangentVariableV5(angle,degree):tangentVariable(angle,degree);const auto n=plus(constant(a),scaled(x,b,degree),degree);
        Jet y{};
        if(h.lo==0&&h.hi==0)y=scaled(n,-I(1)/c,degree);
        else {
            const I aa=c*c-h*h*g22;
            if(!aa.valid()||(aa.lo<=0&&aa.hi>=0))return constant(invalid());
            const auto bb=scaled(plus(scaled(n,c,degree),negative(scaled(plus(constant(g02),scaled(x,g12,degree),degree),h*h,degree),degree),degree),I(2),degree);
            auto dd=plus(constant(g00),scaled(x,I(2)*g01,degree),degree);dd=plus(dd,scaled(times(x,x,degree),g11,degree),degree);
            const auto cc=plus(times(n,n,degree),negative(scaled(dd,h*h,degree),degree),degree);
            const auto discriminant=plus(times(bb,bb,degree),negative(scaled(cc,I(4)*aa,degree),degree),degree);
            if(!discriminant[0].valid()||discriminant[0].lo<=0)return constant(invalid());
            y=scaled(plus(negative(bb,degree),scaled(squareRoot(discriminant,degree),I(h.lo>0?1:-1),degree),degree),I(1)/(I(2)*aa),degree);
            const I numerator=n[0]+c*y[0];
            if((h.lo>0&&numerator.lo<=0)||(h.hi<0&&numerator.hi>=0))return constant(invalid());
        }
        return fastTrig?arctangentV5(y,degree):arctangent(y,degree);
    }
    I horizon0V5(I angle) const {
        const I x=tanIV5(angle);
        const I n=a+b*x;
        I y;
        if(h.lo==0&&h.hi==0)y=n*(-I(1)/c);
        else {
            const I hh=h*h,aa=c*c-hh*g22;
            if(!aa.valid()||(aa.lo<=0&&aa.hi>=0))return invalid();
            const I bb=I(2)*(n*c-(g02+g12*x)*hh);
            const I dd=g00+(I(2)*g01)*x+(x*x)*g11;
            const I cc=n*n-dd*hh;
            const I discriminant=bb*bb-(I(4)*aa)*cc;
            if(!discriminant.valid()||discriminant.lo<=0)return invalid();
            const I radical=sqrtI(discriminant);
            if(!radical.valid())return invalid();
            y=(-bb+(h.lo>0?radical:-radical))/(I(2)*aa);
            const I numerator=n+c*y;
            if((h.lo>0&&numerator.lo<=0)||(h.hi<0&&numerator.hi>=0))return invalid();
        }
        return atanIV5(y);
    }
};

unsigned binomial(unsigned n,unsigned k) noexcept {
    static constexpr unsigned table[9][9]={
        {1,0,0,0,0,0,0,0,0},
        {1,1,0,0,0,0,0,0,0},
        {1,2,1,0,0,0,0,0,0},
        {1,3,3,1,0,0,0,0,0},
        {1,4,6,4,1,0,0,0,0},
        {1,5,10,10,5,1,0,0,0},
        {1,6,15,20,15,6,1,0,0},
        {1,7,21,35,35,21,7,1,0},
        {1,8,28,56,70,56,28,8,1}
    };
    if(n<=8&&k<=n)return table[n][k];
    unsigned result=1;for(unsigned i=1;i<=k;++i)result=result*(n+1-i)/i;return result;
}
std::array<I,8> moments(I low,I high,I detectorLow,I detectorHigh,I sigma,I anchor,unsigned degree,Work* work){
    std::array<I,8> answer{};
    for(unsigned edge=0;edge<2;++edge){
        const I pixel=edge?detectorHigh:detectorLow;
        std::array<std::array<I,8>,2> primitives{};
        for(unsigned side=0;side<2;++side){
            const I z=(pixel-(side?high:low))/sigma;
            const I cdf=cdfI(z,work),density=pdfI(z,work);
            std::array<I,10> zpower{};zpower[0]=I(1);for(unsigned n=1;n<=degree+1;++n)zpower[n]=zpower[n-1]*z;
            std::array<I,10> normal{};normal[0]=cdf;normal[1]=-density;
            for(unsigned n=2;n<=degree+1;++n)normal[n]=-zpower[n-1]*density+I(n-1)*normal[n-2];
            for(unsigned n=0;n<=degree;++n)primitives[side][n]=(zpower[n+1]*cdf-normal[n+1])/I(n+1);
        }
        for(unsigned n=0;n<=degree;++n){
            I value;
            for(unsigned k=0;k<=n;++k)value=value+I(binomial(n,k))*power(pixel-anchor,n-k)*power(-sigma,k)*(primitives[0][k]-primitives[1][k]);
            value=sigma*value;answer[n]=edge?answer[n]+value:answer[n]-value;
        }
    }
    answer[0]=intersect(answer[0],0,(detectorHigh-detectorLow).hi);
    for(unsigned n=2;n<=degree;n+=2)answer[n]=intersect(answer[n],0,infinity);
    return answer;
}
// Separate explicitly selected fast-moment arithmetic strategy. The materialized V4 operator
// retains its original outward interval recurrence.
struct Ball {
    double value=0;
    double radius=0;
    Ball()=default;
    explicit Ball(double x):value(x){}
    Ball(double x,double r):value(x),radius(r){}
    bool valid() const noexcept {return std::isfinite(value)&&std::isfinite(radius)&&radius>=0;}
};
Ball badBall() noexcept {return {0,std::numeric_limits<double>::infinity()};}
inline double radiusUpper(double x) noexcept {
    // Strictly dominates nextUpPositiveD(padSubnormalD(x,64)*(1+64*depsilon))
    // for all x>=0 with zero branches; NaN/+Inf propagate naturally and are
    // rejected at valid()/isfinite() boundaries.
    constexpr double factor=1.0+128.0*depsilon;
    constexpr double minPad=256.0*dtiny;
    return x*factor+minPad;
}
inline double centreError(double x) noexcept {return depsilon*std::abs(x)+dtiny;}
Ball ball(I x) noexcept {
    if(!x.valid())return badBall();
    const double centre=static_cast<double>(.5L*x.lo+.5L*x.hi);
    const L gap=std::max(std::abs(x.lo-centre),std::abs(x.hi-centre));
    return {centre,nextUpPositiveD(static_cast<double>(padSubnormalV5(gap,8)*(1.L+16.L*lepsilon)))};
}
inline Ball ballFromL(L v) noexcept {
    if(!std::isfinite(v))return badBall();
    const double d=static_cast<double>(v);
    if(std::isfinite(d)&&static_cast<L>(d)==v)return {d,0.0};
    const L gap=std::abs(v-static_cast<L>(d));
    return {d,nextUpPositiveD(static_cast<double>(padSubnormalV5(gap,8)*(1.L+16.L*lepsilon)))};
}
I interval(Ball x) noexcept {
    if(!x.valid())return invalid();
    return {down(static_cast<L>(x.value)-static_cast<L>(x.radius)),
            up(static_cast<L>(x.value)+static_cast<L>(x.radius))};
}
inline Ball operator-(Ball a) noexcept {return {-a.value,a.radius};}
inline Ball operator+(Ball a,Ball b) noexcept {
    const double centre=a.value+b.value;
    return {centre,radiusUpper(a.radius+b.radius+centreError(centre))};
}
inline Ball operator-(Ball a,Ball b) noexcept {return a+-b;}
inline Ball operator*(Ball a,Ball b) noexcept {
    const double centre=a.value*b.value;
    return {centre,radiusUpper(std::abs(a.value)*b.radius+
        std::abs(b.value)*a.radius+a.radius*b.radius+centreError(centre))};
}
Ball operator/(Ball a,Ball b) noexcept {
    if(!a.valid()||!b.valid())return badBall();
    const double centre=a.value/b.value;
    const double difference=std::abs(b.value)-b.radius;
    if(!(difference>0)||!std::isfinite(centre))return badBall();
    // A strict positive lower bound is required. Absolute underflow padding
    // enters the numerator BEFORE division, so small divisors amplify it.
    const double denominator=padSubnormalD<true>(difference,64)*(1.0-64.0*depsilon);
    if(!(denominator>0))return badBall();
    const double numerator=radiusUpper(a.radius+std::abs(centre)*b.radius+
        centreError(centre)*std::abs(b.value));
    return {centre,radiusUpper(numerator/denominator)};
}
inline double ballLoD(Ball a) noexcept {
    const double raw=a.value-a.radius;
    return raw-(2.0*depsilon*(std::abs(a.value)+a.radius)+4.0*dtiny);
}
inline double ballHiD(Ball a) noexcept {
    const double raw=a.value+a.radius;
    return raw+(2.0*depsilon*(std::abs(a.value)+a.radius)+4.0*dtiny);
}
inline Ball ballFromBoundsD(double lo,double hi) noexcept {
    if(!std::isfinite(lo)||!std::isfinite(hi)||!(lo<=hi))return badBall();
    const double c=0.5*lo+0.5*hi;
    const double r=std::max(std::abs(lo-c),std::abs(hi-c));
    return {c,radiusUpper(r+2.0*centreError(c))};
}
inline Ball ballSquare(Ball a) noexcept {
    if(!a.valid())return badBall();
    const double c=a.value*a.value;
    const double r=radiusUpper(2.0*std::abs(a.value)*a.radius+a.radius*a.radius+centreError(c));
    return {c,r};
}
inline Ball ballSqrt(Ball a) noexcept {
    if(!a.valid())return badBall();
    const double lo=ballLoD(a),hi=ballHiD(a);
    if(!(lo>0.0)||!std::isfinite(hi))return badBall();
    double sLo=std::sqrt(lo)*(1.0-4.0*depsilon);
    double sHi=std::sqrt(hi)*(1.0+4.0*depsilon);
    if(!(sLo>0.0)||!std::isfinite(sLo)||!std::isfinite(sHi))return badBall();
    for(unsigned k=0u;k<8u;++k) {
        const double sq=sLo*sLo;
        if(sq+(2.0*depsilon*sq+4.0*dtiny)<=lo)break;
        sLo=std::nextafter(sLo,0.0);
        if(!(sLo>0.0))return badBall();
    }
    {const double sq=sLo*sLo;if(sq+(2.0*depsilon*sq+4.0*dtiny)>lo)return badBall();}
    for(unsigned k=0u;k<8u;++k) {
        const double sq=sHi*sHi;
        if(sq-(2.0*depsilon*sq+4.0*dtiny)>=hi)break;
        sHi=std::nextafter(sHi,std::numeric_limits<double>::infinity());
        if(!std::isfinite(sHi))return badBall();
    }
    {const double sq=sHi*sHi;if(sq-(2.0*depsilon*sq+4.0*dtiny)<hi)return badBall();}
    return ballFromBoundsD(sLo,sHi);
}
inline Ball ballTanPoint(double x) noexcept {
    if(!std::isfinite(x)||std::abs(x)>1.55)return badBall();
    const Ball bx(x),xx=ballSquare(bx);
    const double x2Hi=ballHiD(xx);
    Ball s=bx,c(1.0),st=bx,ct(1.0);
    for(unsigned n=1u;n<18u;++n) {
        const double dS=static_cast<double>((2u*n)*(2u*n+1u));
        const double dC=static_cast<double>((2u*n-1u)*(2u*n));
        const Ball nst=-(st*xx),nct=-(ct*xx);
        st={nst.value/dS,radiusUpper(nst.radius/dS+centreError(nst.value/dS))};
        ct={nct.value/dC,radiusUpper(nct.radius/dC+centreError(nct.value/dC))};
        s=s+st;c=c+ct;
        const double se=radiusUpper(((std::abs(st.value)+st.radius)*x2Hi)/static_cast<double>((2u*n+2u)*(2u*n+3u)));
        const double ce=radiusUpper(((std::abs(ct.value)+ct.radius)*x2Hi)/static_cast<double>((2u*n+1u)*(2u*n+2u)));
        if((se<=depsilon&&ce<=depsilon)||n==17u) {
            s.radius=radiusUpper(s.radius+se);
            c.radius=radiusUpper(c.radius+ce);
            return s/c;
        }
    }
    return badBall();
}
inline Ball ballTan(Ball a) noexcept {
    if(!a.valid())return badBall();
    if(a.radius==0.0)return ballTanPoint(a.value);
    const double lo=ballLoD(a),hi=ballHiD(a);
    if(std::abs(lo)>1.55||std::abs(hi)>1.55)return badBall();
    const Ball tLo=ballTanPoint(lo),tHi=ballTanPoint(hi);
    if(!tLo.valid()||!tHi.valid())return badBall();
    return ballFromBoundsD(ballLoD(tLo),ballHiD(tHi));
}
inline Ball ballAtanSmall(Ball x) noexcept {
    if(!x.valid()||std::abs(x.value)+x.radius>0.55)return badBall();
    const Ball xx=ballSquare(x);
    Ball value(0.0),p=x;
    for(unsigned n=0u;n<32u;++n) {
        const double d=static_cast<double>(2u*n+1u);
        const Ball term{p.value/d,radiusUpper(p.radius/d+centreError(p.value/d))};
        value=(n&1u)?(value-term):(value+term);
        p=p*xx;
        const double rem=radiusUpper((std::abs(p.value)+p.radius)/static_cast<double>(2u*n+3u));
        if(rem<=depsilon*std::max(1.0,std::abs(value.value))||n==31u) {
            value.radius=radiusUpper(value.radius+rem);
            return value;
        }
    }
    return badBall();
}
inline Ball ballAtanPoint(double x) noexcept {
    if(!std::isfinite(x))return badBall();
    if(x<0.0)return -ballAtanPoint(-x);
    static const Ball piB=ball(encoded(table::pi));
    static const Ball halfPiB={0.5*piB.value,radiusUpper(0.5*piB.radius+centreError(0.5*piB.value))};
    static const Ball quarterPiB={0.25*piB.value,radiusUpper(0.25*piB.radius+centreError(0.25*piB.value))};
    if(x>2.0)return halfPiB-ballAtanSmall(Ball(1.0)/Ball(x));
    if(x>0.5)return quarterPiB+ballAtanSmall((Ball(x)-Ball(1.0))/(Ball(x)+Ball(1.0)));
    return ballAtanSmall(Ball(x));
}
inline Ball ballAtan(Ball a) noexcept {
    if(!a.valid())return badBall();
    if(a.radius==0.0)return ballAtanPoint(a.value);
    const Ball tLo=ballAtanPoint(ballLoD(a)),tHi=ballAtanPoint(ballHiD(a));
    if(!tLo.valid()||!tHi.valid())return badBall();
    return ballFromBoundsD(ballLoD(tLo),ballHiD(tHi));
}
using BallJet5=std::array<Ball,5>;
inline BallJet5 bjConst5(Ball v) noexcept {return {{v,Ball(0.0),Ball(0.0),Ball(0.0),Ball(0.0)}};}
inline BallJet5 bjPlus5(const BallJet5& a,const BallJet5& b) noexcept {
    return {{a[0]+b[0],a[1]+b[1],a[2]+b[2],a[3]+b[3],a[4]+b[4]}};
}
inline BallJet5 bjNeg5(const BallJet5& a) noexcept {
    return {{-a[0],-a[1],-a[2],-a[3],-a[4]}};
}
inline BallJet5 bjScaled5(const BallJet5& a,Ball s) noexcept {
    return {{a[0]*s,a[1]*s,a[2]*s,a[3]*s,a[4]*s}};
}
inline BallJet5 bjTimes5(const BallJet5& a,const BallJet5& b) noexcept {
    BallJet5 out{};
    for(unsigned n=0u;n<=4u;++n) {
        Ball s=a[0]*b[n];
        for(unsigned k=1u;k<=n;++k)s=s+a[k]*b[n-k];
        out[n]=s;
    }
    return out;
}
inline BallJet5 bjRecip5(const BallJet5& a) noexcept {
    BallJet5 out{};
    out[0]=Ball(1.0)/a[0];
    for(unsigned n=1u;n<=4u;++n) {
        Ball s=a[1]*out[n-1u];
        for(unsigned k=2u;k<=n;++k)s=s+a[k]*out[n-k];
        out[n]=(-s)/a[0];
    }
    return out;
}
inline BallJet5 bjSqrt5(const BallJet5& a) noexcept {
    BallJet5 out{};
    out[0]=ballSqrt(a[0]);
    const Ball two0=Ball(2.0)*out[0];
    for(unsigned n=1u;n<=4u;++n) {
        Ball s(0.0);
        for(unsigned k=1u;k<n;++k)s=s+out[k]*out[n-k];
        out[n]=(a[n]-s)/two0;
    }
    return out;
}
inline BallJet5 bjTanVar5(Ball angle) noexcept {
    BallJet5 out{};
    out[0]=ballTan(angle);
    for(unsigned n=0u;n<4u;++n) {
        Ball s(n==0u?1.0:0.0);
        for(unsigned k=0u;k<=n;++k)s=s+out[k]*out[n-k];
        const double d=static_cast<double>(n+1u);
        out[n+1u]={s.value/d,radiusUpper(s.radius/d+centreError(s.value/d))};
    }
    return out;
}
inline BallJet5 bjAtan5(const BallJet5& y) noexcept {
    BallJet5 out{};
    out[0]=ballAtan(y[0]);
    BallJet5 denom=bjTimes5(y,y);
    denom[0]=denom[0]+Ball(1.0);
    const BallJet5 inv=bjRecip5(denom);
    for(unsigned n=1u;n<=4u;++n) {
        Ball s=y[1]*inv[n-1u];
        for(unsigned k=1u;k<n;++k)s=s+Ball(static_cast<double>(k+1u))*y[k+1u]*inv[n-1u-k];
        const double d=static_cast<double>(n);
        out[n]={s.value/d,radiusUpper(s.radius/d+centreError(s.value/d))};
    }
    return out;
}
inline bool bjValid5(const BallJet5& a) noexcept {
    return a[0].valid()&&a[1].valid()&&a[2].valid()&&a[3].valid()&&a[4].valid();
}
using BallJet9=std::array<Ball,9>;
inline BallJet9 bjConst9(Ball v) noexcept {return {{v,Ball(0.0),Ball(0.0),Ball(0.0),Ball(0.0),Ball(0.0),Ball(0.0),Ball(0.0),Ball(0.0)}};}
inline BallJet9 bjPlus9(const BallJet9& a,const BallJet9& b) noexcept {
    BallJet9 out{};for(unsigned n=0u;n<=8u;++n)out[n]=a[n]+b[n];return out;
}
inline BallJet9 bjNeg9(const BallJet9& a) noexcept {
    BallJet9 out{};for(unsigned n=0u;n<=8u;++n)out[n]=-a[n];return out;
}
inline BallJet9 bjScaled9(const BallJet9& a,Ball s) noexcept {
    BallJet9 out{};for(unsigned n=0u;n<=8u;++n)out[n]=a[n]*s;return out;
}
inline BallJet9 bjTimes9(const BallJet9& a,const BallJet9& b) noexcept {
    BallJet9 out{};
    for(unsigned n=0u;n<=8u;++n) {
        Ball s=a[0]*b[n];
        for(unsigned k=1u;k<=n;++k)s=s+a[k]*b[n-k];
        out[n]=s;
    }
    return out;
}
inline BallJet9 bjRecip9(const BallJet9& a) noexcept {
    BallJet9 out{};
    out[0]=Ball(1.0)/a[0];
    for(unsigned n=1u;n<=8u;++n) {
        Ball s=a[1]*out[n-1u];
        for(unsigned k=2u;k<=n;++k)s=s+a[k]*out[n-k];
        out[n]=(-s)/a[0];
    }
    return out;
}
inline BallJet9 bjSqrt9(const BallJet9& a) noexcept {
    BallJet9 out{};
    out[0]=ballSqrt(a[0]);
    const Ball two0=Ball(2.0)*out[0];
    for(unsigned n=1u;n<=8u;++n) {
        Ball s(0.0);
        for(unsigned k=1u;k<n;++k)s=s+out[k]*out[n-k];
        out[n]=(a[n]-s)/two0;
    }
    return out;
}
inline BallJet9 bjTanVar9(Ball angle) noexcept {
    BallJet9 out{};
    out[0]=ballTan(angle);
    for(unsigned n=0u;n<8u;++n) {
        Ball s(n==0u?1.0:0.0);
        for(unsigned k=0u;k<=n;++k)s=s+out[k]*out[n-k];
        const double d=static_cast<double>(n+1u);
        out[n+1u]={s.value/d,radiusUpper(s.radius/d+centreError(s.value/d))};
    }
    return out;
}
inline BallJet9 bjAtan9(const BallJet9& y) noexcept {
    BallJet9 out{};
    out[0]=ballAtan(y[0]);
    BallJet9 denom=bjTimes9(y,y);
    denom[0]=denom[0]+Ball(1.0);
    const BallJet9 inv=bjRecip9(denom);
    for(unsigned n=1u;n<=8u;++n) {
        Ball s=y[1]*inv[n-1u];
        for(unsigned k=1u;k<n;++k)s=s+Ball(static_cast<double>(k+1u))*y[k+1u]*inv[n-1u-k];
        const double d=static_cast<double>(n);
        out[n]={s.value/d,radiusUpper(s.radius/d+centreError(s.value/d))};
    }
    return out;
}
inline bool bjValid9(const BallJet9& a) noexcept {
    for(unsigned n=0u;n<=8u;++n)if(!a[n].valid())return false;
    return true;
}
struct GeometryBall {
    std::array<Ball,3> f{},r{},v{};
    Ball a,b,c,h,hh,aa,inv2Aa,fourAa,g00,g01,twoG01,g02,g11,g12,g22;
    bool hZero=false,hPos=false,hNeg=false,aaValid=false;
    void init(const Geometry& g) noexcept {
        for(unsigned k=0u;k<3u;++k){f[k]=ball(g.f[k]);r[k]=ball(g.r[k]);v[k]=ball(g.v[k]);}
        a=ball(g.a);b=ball(g.b);c=ball(g.c);h=ball(g.h);
        g00=ball(g.g00);g01=ball(g.g01);twoG01=Ball(2.0)*g01;g02=ball(g.g02);
        g11=ball(g.g11);g12=ball(g.g12);g22=ball(g.g22);
        hZero=(g.h.lo==0.L&&g.h.hi==0.L);
        hPos=(g.h.lo>0.L);
        hNeg=(g.h.hi<0.L);
        hh=ballSquare(h);
        aa=ballSquare(c)-hh*g22;
        const double aaLo=ballLoD(aa),aaHi=ballHiD(aa);
        aaValid=aa.valid()&&!(aaLo<=0.0&&aaHi>=0.0);
        if(aaValid) {
            inv2Aa=Ball(1.0)/(Ball(2.0)*aa);
            fourAa=Ball(4.0)*aa;
        }
    }
    Ball level(Ball x,Ball y) const noexcept {
        Ball d(0.0);
        for(unsigned k=0u;k<3u;++k)d=d+ballSquare(f[k]+r[k]*x+v[k]*y);
        return (a+b*x+c*y)/ballSqrt(d);
    }
    BallJet5 horizonDeg4FromTan(const BallJet5& x) const noexcept {
        if(!bjValid5(x))return bjConst5(badBall());
        const BallJet5 n=bjPlus5(bjConst5(a),bjScaled5(x,b));
        BallJet5 y{};
        if(hZero) {
            y=bjScaled5(n,Ball(-1.0)/c);
        } else {
            if(!aaValid)return bjConst5(badBall());
            const BallJet5 bb=bjScaled5(bjPlus5(bjScaled5(n,c),
                bjNeg5(bjScaled5(bjPlus5(bjConst5(g02),bjScaled5(x,g12)),hh))),Ball(2.0));
            const BallJet5 xx=bjTimes5(x,x);
            BallJet5 dd=bjPlus5(bjConst5(g00),bjScaled5(x,twoG01));
            dd=bjPlus5(dd,bjScaled5(xx,g11));
            const BallJet5 cc=bjPlus5(bjTimes5(n,n),bjNeg5(bjScaled5(dd,hh)));
            const BallJet5 disc=bjPlus5(bjTimes5(bb,bb),bjNeg5(bjScaled5(cc,fourAa)));
            if(!disc[0].valid()||!(ballLoD(disc[0])>0.0))return bjConst5(badBall());
            const BallJet5 rad=bjSqrt5(disc);
            y=bjScaled5(bjPlus5(bjNeg5(bb),hPos?rad:bjNeg5(rad)),inv2Aa);
            const Ball numer=n[0]+c*y[0];
            if(!numer.valid()||(hPos&&!(ballLoD(numer)>0.0))||(hNeg&&!(ballHiD(numer)<0.0)))
                return bjConst5(badBall());
        }
        return bjAtan5(y);
    }
    BallJet5 horizonDeg4(Ball angle) const noexcept {
        return horizonDeg4FromTan(bjTanVar5(angle));
    }
    BallJet9 horizonDeg8FromTan(const BallJet9& x) const noexcept {
        if(!bjValid9(x))return bjConst9(badBall());
        const BallJet9 n=bjPlus9(bjConst9(a),bjScaled9(x,b));
        BallJet9 y{};
        if(hZero) {
            y=bjScaled9(n,Ball(-1.0)/c);
        } else {
            if(!aaValid)return bjConst9(badBall());
            const BallJet9 bb=bjScaled9(bjPlus9(bjScaled9(n,c),
                bjNeg9(bjScaled9(bjPlus9(bjConst9(g02),bjScaled9(x,g12)),hh))),Ball(2.0));
            const BallJet9 xx=bjTimes9(x,x);
            BallJet9 dd=bjPlus9(bjConst9(g00),bjScaled9(x,twoG01));
            dd=bjPlus9(dd,bjScaled9(xx,g11));
            const BallJet9 cc=bjPlus9(bjTimes9(n,n),bjNeg9(bjScaled9(dd,hh)));
            const BallJet9 disc=bjPlus9(bjTimes9(bb,bb),bjNeg9(bjScaled9(cc,fourAa)));
            if(!disc[0].valid()||!(ballLoD(disc[0])>0.0))return bjConst9(badBall());
            const BallJet9 rad=bjSqrt9(disc);
            y=bjScaled9(bjPlus9(bjNeg9(bb),hPos?rad:bjNeg9(rad)),inv2Aa);
            const Ball numer=n[0]+c*y[0];
            if(!numer.valid()||(hPos&&!(ballLoD(numer)>0.0))||(hNeg&&!(ballHiD(numer)<0.0)))
                return bjConst9(badBall());
        }
        return bjAtan9(y);
    }
    Ball horizon0Ball(Ball angle) const noexcept {
        const Ball x=ballTan(angle);
        if(!x.valid())return badBall();
        const Ball n=a+b*x;
        Ball y;
        if(hZero) {
            y=n*(Ball(-1.0)/c);
        } else {
            if(!aaValid)return badBall();
            const Ball bb=Ball(2.0)*(n*c-(g02+g12*x)*hh);
            const Ball dd=g00+twoG01*x+ballSquare(x)*g11;
            const Ball cc=ballSquare(n)-dd*hh;
            const Ball disc=ballSquare(bb)-fourAa*cc;
            if(!disc.valid()||!(ballLoD(disc)>0.0))return badBall();
            const Ball rad=ballSqrt(disc);
            y=(-bb+(hPos?rad:-rad))*inv2Aa;
            const Ball numer=n+c*y;
            if(!numer.valid()||(hPos&&!(ballLoD(numer)>0.0))||(hNeg&&!(ballHiD(numer)<0.0)))
                return badBall();
        }
        return ballAtan(y);
    }
};
struct alignas(32) DecodedCellV5 {
    double centre=0;
    double qErrBase=0;
    double pErrBase=0;
    double pad_=0;
    alignas(32) double qpPair[7][4]{};
    double qC[14]{};
    double pC[13]{};
};
const std::array<DecodedCellV5,48>& decodedCellsV5() noexcept {
    static const std::array<DecodedCellV5,48> cells=[]() {
        std::array<DecodedCellV5,48> out{};
        constexpr L deltaMax=0.125L*(1.0L+8.0L*static_cast<L>(depsilon));
        constexpr L qOps=2.0L*14.0L+4.0L;
        constexpr L qGamma=qOps*static_cast<L>(depsilon)/(1.0L-qOps*static_cast<L>(depsilon));
        constexpr L qInv=(1.0L/(1.0L-qGamma))*(1.0L+4.0L*static_cast<L>(depsilon));
        constexpr L pOps=2.0L*13.0L+4.0L;
        constexpr L pGamma=pOps*static_cast<L>(depsilon)/(1.0L-pOps*static_cast<L>(depsilon));
        constexpr L pInv=(1.0L/(1.0L-pGamma))*(1.0L+4.0L*static_cast<L>(depsilon));
        for(unsigned idx=0;idx<48u;++idx) {
            const auto& src=table::cells[idx];
            auto& dst=out[idx];
            dst.centre=(static_cast<double>(idx)+0.5)*0.25;
            const L remHi=static_cast<L>(fromBits(src.remainder.high));
            for(std::size_t n=0;n<14;++n)dst.qC[n]=fromBits(src.qFast[n].centre);
            for(std::size_t n=0;n<13;++n)dst.pC[n]=fromBits(src.pdfFast[n].centre);
            for(std::size_t k=0;k<7;++k) {
                dst.qpPair[k][0]=dst.qC[2u*k];
                dst.qpPair[k][1]=dst.qC[2u*k+1u];
                dst.qpPair[k][2]=dst.pC[2u*k];
                dst.qpPair[k][3]=(2u*k+1u<13u)?dst.pC[2u*k+1u]:0.0;
            }
            L qAbsMax=0.0L,qRadMax=0.0L;
            for(int n=13;n>=0;--n) {
                const std::size_t un=static_cast<std::size_t>(n);
                qAbsMax=qAbsMax*deltaMax+std::abs(static_cast<L>(dst.qC[un]));
                qRadMax=qRadMax*deltaMax+static_cast<L>(fromBits(src.qFast[un].radius));
            }
            L pAbsMax=0.0L,pRadMax=0.0L;
            for(int n=12;n>=0;--n) {
                const std::size_t un=static_cast<std::size_t>(n);
                pAbsMax=pAbsMax*deltaMax+std::abs(static_cast<L>(dst.pC[un]));
                pRadMax=pRadMax*deltaMax+static_cast<L>(fromBits(src.pdfFast[un].radius));
            }
            const L qBase=((qRadMax+qOps*static_cast<L>(dtiny))*qInv+
                qGamma*((qAbsMax+qOps*static_cast<L>(dtiny))*qInv)+
                qOps*static_cast<L>(dtiny)+remHi*deltaMax)*(1.0L+16.0L*static_cast<L>(depsilon))+16.0L*static_cast<L>(dtiny);
            const L pBase=((pRadMax+pOps*static_cast<L>(dtiny))*pInv+
                pGamma*((pAbsMax+pOps*static_cast<L>(dtiny))*pInv)+
                pOps*static_cast<L>(dtiny)+remHi)*(1.0L+16.0L*static_cast<L>(depsilon))+16.0L*static_cast<L>(dtiny);
            dst.qErrBase=nextUpPositiveD(static_cast<double>(qBase));
            dst.pErrBase=nextUpPositiveD(static_cast<double>(pBase));
        }
        return out;
    }();
    return cells;
}
#if FSIM_CONIC_HAS_AVX2
__attribute__((target("avx2,fma")))
inline void evalNormalPairCellAvx2(const DecodedCellV5& c,double x,double argRadius,Ball& tailOut,Ball& pdfOut) noexcept {
    const double centre=c.centre,delta=x-centre;
    const __m256d d2=_mm256_set1_pd(delta*delta);
    __m256d acc=_mm256_load_pd(c.qpPair[6]);
    acc=_mm256_fmadd_pd(acc,d2,_mm256_load_pd(c.qpPair[5]));
    acc=_mm256_fmadd_pd(acc,d2,_mm256_load_pd(c.qpPair[4]));
    acc=_mm256_fmadd_pd(acc,d2,_mm256_load_pd(c.qpPair[3]));
    acc=_mm256_fmadd_pd(acc,d2,_mm256_load_pd(c.qpPair[2]));
    acc=_mm256_fmadd_pd(acc,d2,_mm256_load_pd(c.qpPair[1]));
    acc=_mm256_fmadd_pd(acc,d2,_mm256_load_pd(c.qpPair[0]));
    alignas(32) double out[4];
    _mm256_store_pd(out,acc);
    const double qVal=out[1]*delta+out[0];
    const double pVal=out[3]*delta+out[2];
    const double argPlusDelta=argRadius+(depsilon*(x+centre)+dtiny);
    constexpr double qBGamma=(8.0*14.0+32.0)*depsilon/(1.0-(8.0*14.0+32.0)*depsilon);
    constexpr double qBScale=(1.0/(1.0-qBGamma))*(1.0+8.0*depsilon);
    constexpr double pBGamma=(8.0*13.0+32.0)*depsilon/(1.0-(8.0*13.0+32.0)*depsilon);
    constexpr double pBScale=(1.0/(1.0-pBGamma))*(1.0+8.0*depsilon);
    const double qErr=0.4*argPlusDelta+c.qErrBase;
    const double pErr=0.25*argPlusDelta+c.pErrBase;
    tailOut={qVal,qErr*qBScale+(8.0*14.0+40.0)*dtiny};
    pdfOut={pVal,pErr*pBScale+(8.0*13.0+40.0)*dtiny};
}
// 4-wide AVX2 Estrin polynomial evaluation for 4 non-negative points x4[0..3]
// sharing the exact same table cell c (0 <= x4[k] < 12.0). Precomputed per-cell
// certified error envelopes strictly dominate evalNormalPairCellAvx2 on every lane.
__attribute__((target("avx2,fma")))
inline void evalNormalPair4SameCellAvx2(const DecodedCellV5& c,
    const double x4[4],const double rad4[4],
    double qValOut[4],double qRadOut[4],double pValOut[4],double pRadOut[4]) noexcept {
    const __m256d vx=_mm256_loadu_pd(x4);
    const __m256d vRad=_mm256_loadu_pd(rad4);
    const __m256d vCentre=_mm256_set1_pd(c.centre);
    const __m256d vDelta=_mm256_sub_pd(vx,vCentre);
    const __m256d vDelta2=_mm256_mul_pd(vDelta,vDelta);
    const __m256d vArgPlusDelta=_mm256_add_pd(vRad,_mm256_fmadd_pd(_mm256_set1_pd(depsilon),_mm256_add_pd(vx,vCentre),_mm256_set1_pd(dtiny)));

    // Fused Q + PDF Estrin evaluation (4 live accumulators + vDelta2 -> zero spills).
    __m256d qEv=_mm256_set1_pd(c.qC[12]),qOd=_mm256_set1_pd(c.qC[13]);
    __m256d pEv=_mm256_set1_pd(c.pC[12]),pOd=_mm256_set1_pd(c.pC[11]);
    qEv=_mm256_fmadd_pd(qEv,vDelta2,_mm256_set1_pd(c.qC[10]));
    qOd=_mm256_fmadd_pd(qOd,vDelta2,_mm256_set1_pd(c.qC[11]));
    pEv=_mm256_fmadd_pd(pEv,vDelta2,_mm256_set1_pd(c.pC[10]));
    for(int n=8;n>=0;n-=2) {
        const std::size_t idx=static_cast<std::size_t>(n);
        qEv=_mm256_fmadd_pd(qEv,vDelta2,_mm256_set1_pd(c.qC[idx]));
        qOd=_mm256_fmadd_pd(qOd,vDelta2,_mm256_set1_pd(c.qC[idx+1u]));
        pEv=_mm256_fmadd_pd(pEv,vDelta2,_mm256_set1_pd(c.pC[idx]));
        pOd=_mm256_fmadd_pd(pOd,vDelta2,_mm256_set1_pd(c.pC[idx+1u]));
    }
    const __m256d qVal=_mm256_fmadd_pd(qOd,vDelta,qEv);
    const __m256d pVal=_mm256_fmadd_pd(pOd,vDelta,pEv);
    constexpr double qBGamma=(8.0*14.0+32.0)*depsilon/(1.0-(8.0*14.0+32.0)*depsilon);
    constexpr double qBScale=(1.0/(1.0-qBGamma))*(1.0+8.0*depsilon);
    constexpr double pBGamma=(8.0*13.0+32.0)*depsilon/(1.0-(8.0*13.0+32.0)*depsilon);
    constexpr double pBScale=(1.0/(1.0-pBGamma))*(1.0+8.0*depsilon);
    const __m256d vQErr=_mm256_fmadd_pd(_mm256_set1_pd(0.4),vArgPlusDelta,_mm256_set1_pd(c.qErrBase));
    const __m256d vPErr=_mm256_fmadd_pd(_mm256_set1_pd(0.25),vArgPlusDelta,_mm256_set1_pd(c.pErrBase));
    const __m256d vQBound=_mm256_fmadd_pd(vQErr,_mm256_set1_pd(qBScale),_mm256_set1_pd((8.0*14.0+40.0)*dtiny));
    const __m256d vPBound=_mm256_fmadd_pd(vPErr,_mm256_set1_pd(pBScale),_mm256_set1_pd((8.0*13.0+40.0)*dtiny));
    _mm256_storeu_pd(qValOut,qVal);
    _mm256_storeu_pd(qRadOut,vQBound);
    _mm256_storeu_pd(pValOut,pVal);
    _mm256_storeu_pd(pRadOut,vPBound);
}
#endif
template<std::size_t N>
Ball normalBallPolynomial(const std::array<table::CentreRadius,N>& data,double z,bool tail,
    double argumentError,Work* work,unsigned cell) noexcept {
    const double centre=(static_cast<double>(cell)+.5)/4,delta=z-centre,absolute=std::abs(delta);
    double value=fromBits(data.back().centre),absoluteSum=std::abs(value),radius=fromBits(data.back().radius);
    for(std::size_t n=N-1;n>0;--n) {
        const double coefficient=fromBits(data[n-1].centre);
        value=value*delta+coefficient;absoluteSum=absoluteSum*absolute+std::abs(coefficient);
        radius=radius*absolute+fromBits(data[n-1].radius);
    }
    constexpr double operations=2.0*static_cast<double>(N)+4.0;
    constexpr double gamma=operations*depsilon/(1.0-operations*depsilon);
    constexpr double invOneMinusGamma=(1.0/(1.0-gamma))*(1.0+4.0*depsilon);
    const double absoluteUpper=(absoluteSum+operations*dtiny)*invOneMinusGamma;
    const double radiusUpperBound=(radius+operations*dtiny)*invOneMinusGamma;
    const double deltaError=depsilon*(std::abs(z)+centre)+dtiny;
    const double lipschitz=tail?0.4:0.25;
    const double remainderHi=fromBits(table::cells[cell].remainder.high);
    const double error=radiusUpperBound+gamma*absoluteUpper+operations*dtiny+
        lipschitz*(argumentError+deltaError)+remainderHi*(tail?absolute:1.0);
    if(work)++work->normalPolynomials;
    return {value,upperPositiveD<8*N+32>(error)};
}
Ball fastNormalAtMagnitude(Ball argument,bool tail,Work* work) noexcept {
    if(!argument.valid())return badBall();
    const double x=std::abs(argument.value);
    if(x>=12) {
        if(work)++work->normalTails;
        const double limitHi=fromBits(tail?table::q12.high:table::density12.high);
        Ball result(0.5*limitHi,nextUpPositiveD(0.5*limitHi));
        if(x-argument.radius<=12.0+4.0*depsilon*x)
            result.radius=radiusUpper(result.radius+(tail?0.4:0.25)*argument.radius);
        return result;
    }
    const unsigned cell=std::min(47u,static_cast<unsigned>(x*4));
    return tail?normalBallPolynomial(table::cells[cell].qFast,x,true,argument.radius,work,cell):
        normalBallPolynomial(table::cells[cell].pdfFast,x,false,argument.radius,work,cell);
}
void fastNormalPair(Ball argument,Ball& tailOut,Ball& pdfOut,Work* work) noexcept {
    if(!argument.valid()){tailOut=badBall();pdfOut=badBall();return;}
    const double x=std::abs(argument.value);
    if(x>=12) {
        if(work)work->normalTails+=2;
        const double qHi=fromBits(table::q12.high),pHi=fromBits(table::density12.high);
        tailOut={0.5*qHi,nextUpPositiveD(0.5*qHi)};
        pdfOut={0.5*pHi,nextUpPositiveD(0.5*pHi)};
        if(x-argument.radius<=12.0+4.0*depsilon*x) {
            tailOut.radius=radiusUpper(tailOut.radius+0.4*argument.radius);
            pdfOut.radius=radiusUpper(pdfOut.radius+0.25*argument.radius);
        }
        return;
    }
    const unsigned cell=std::min(47u,static_cast<unsigned>(x*4));
    const auto& c=decodedCellsV5()[cell];
    if(work)work->normalPolynomials+=2;
#if FSIM_CONIC_HAS_AVX2
    if(conicHasAvx2Fma()) {
        evalNormalPairCellAvx2(c,x,argument.radius,tailOut,pdfOut);
        return;
    }
#endif
    const double centre=c.centre,delta=x-centre;
    double qVal=c.qC[13];
    for(int n=12;n>=0;--n)qVal=qVal*delta+c.qC[static_cast<std::size_t>(n)];
    double pVal=c.pC[12];
    for(int n=11;n>=0;--n)pVal=pVal*delta+c.pC[static_cast<std::size_t>(n)];
    const double argPlusDelta=argument.radius+(depsilon*(x+centre)+dtiny);
    tailOut={qVal,upperPositiveD<8*14+32>(0.4*argPlusDelta+c.qErrBase)};
    pdfOut={pVal,upperPositiveD<8*13+32>(0.25*argPlusDelta+c.pErrBase)};
}
inline Ball mulInt(Ball a,unsigned k) noexcept {
    if(k==1)return a;
    const double kd=static_cast<double>(k);
    const double c=a.value*kd;
    return {c,radiusUpper(a.radius*kd+centreError(c))};
}
inline Ball divInt(Ball a,unsigned k) noexcept {
    if(k==1)return a;
    const double kd=static_cast<double>(k);
    const double c=a.value/kd;
    return {c,radiusUpper(a.radius/kd+centreError(c))};
}
inline Ball divPosExact(Ball a,double s) noexcept {
    const double c=a.value/s;
    return {c,radiusUpper(a.radius/s+centreError(c))};
}
inline Ball mulPosExact(Ball a,double s) noexcept {
    const double c=a.value*s;
    return {c,radiusUpper(a.radius*s+centreError(c))};
}
Mid clampBallToMid(Ball b,double loLim,double hiLim) noexcept {
    if(!b.valid())return {0.0,std::numeric_limits<double>::infinity()};
    const double rawLo=b.value-b.radius,rawHi=b.value+b.radius;
    if(rawLo>=loLim&&rawHi<=hiLim)return {b.value,nextUpPositiveD(b.radius)};
    double lo=rawLo-(depsilon*std::abs(rawLo)+dtiny);
    double hi=rawHi+(depsilon*std::abs(rawHi)+dtiny);
    if(lo<loLim)lo=loLim;
    if(hi>hiLim)hi=hiLim;
    if(!(lo<=hi)||!std::isfinite(lo)||!std::isfinite(hi))
        return {0.0,std::numeric_limits<double>::infinity()};
    const double c=0.5*lo+0.5*hi;
    const double r=std::max(std::abs(lo-c),std::abs(hi-c));
    return {c,upperPositiveD<16>(r)};
}
Ball fastGaussianPrimitive(Ball z,Work* work) noexcept {
    if(!z.valid())return badBall();
    Ball tail,density;
    fastNormalPair(z,tail,density,work);
    return z.value>=0?z+(-z*tail+density):z*tail+density;
}
inline void fastNormalPointPairI(L x,I& qOut,I& pdfOut,Work* work) noexcept {
    const L ax=std::abs(x);
    if(!std::isfinite(ax)){qOut=invalid();pdfOut=invalid();return;}
    if(ax>=12.L) {
        if(work)work->normalTails+=2;
        qOut={0.L,encoded(table::q12).hi};
        pdfOut={0.L,encoded(table::density12).hi};
        return;
    }
    const double xd=static_cast<double>(ax);
    const double gap=nextUpPositiveD(static_cast<double>(std::abs(ax-static_cast<L>(xd))));
    Ball qB,pB;
    fastNormalPair(Ball(xd,gap),qB,pB,work);
    qOut=intersect(interval(qB),0.L,.5L);
    pdfOut=intersect(interval(pB),0.L,.4L);
}
struct ColumnEdgeCache {
    struct Side {
        bool valid=false;
        double bound=0;
        std::uint64_t pixelBits=0;
        unsigned degree=0;
        std::array<Ball,8> prims{};
    };
    Side s0{},s1{};
};
struct ColumnDomPrims {
    bool valid=false;
    bool valid7=false;
    L xDomLo=0,xDomHi=0;
    Ball loPrim0[2]{};
    Ball hiPrim0[2]{};
    Ball loPrims3[2][4]{};
    Ball hiPrims3[2][4]{};
    Ball loPrims7[2][8]{};
    Ball hiPrims7[2][8]{};
};
inline void evalMomentPrims7V5(double pixelVal,const Ball& bound,double sigmaD,
    Ball out[8],Ball* prim0Out,Work* work) noexcept {
    const Ball z=divPosExact(Ball(pixelVal)-bound,sigmaD);
    Ball tail,density;
    fastNormalPair(z,tail,density,work);
    if(prim0Out)*prim0Out=z.value>=0?z+(-z*tail+density):z*tail+density;
    const Ball cdf=z.value<0?tail:Ball(1.0)-tail;
    Ball zpow[9];zpow[0]=Ball(1.0);
    for(unsigned n=1u;n<=8u;++n)zpow[n]=zpow[n-1u]*z;
    Ball norm[9];norm[0]=cdf;norm[1]=-density;
    for(unsigned n=2u;n<=8u;++n)norm[n]=-zpow[n-1u]*density+mulInt(norm[n-2u],n-1u);
    for(unsigned n=0u;n<8u;++n)out[n]=divInt(zpow[n+1u]*cdf-norm[n+1u],n+1u);
}
inline void evalMomentPrims3V5(double pixelVal,const Ball& bound,double sigmaD,
    Ball& p0,Ball& p1,Ball& p2,Ball& p3,Ball* prim0Out,Work* work) noexcept {
    const Ball z=divPosExact(Ball(pixelVal)-bound,sigmaD);
    Ball tail,density;
    fastNormalPair(z,tail,density,work);
    if(prim0Out)*prim0Out=z.value>=0?z+(-z*tail+density):z*tail+density;
    const Ball cdf=z.value<0?tail:Ball(1.0)-tail;
    const Ball z2=z*z;
    const Ball z3=z2*z;
    const Ball z4=z3*z;
    const Ball n1=-density;
    const Ball n2=-z*density+cdf;
    const Ball n3=-z2*density+mulInt(n1,2u);
    const Ball n4=-z3*density+mulInt(n2,3u);
    p0=z*cdf-n1;
    p1=divInt(z2*cdf-n2,2u);
    p2=divInt(z3*cdf-n3,3u);
    p3=divInt(z4*cdf-n4,4u);
}
inline void initColumnDomPrimsV5(ColumnDomPrims& dp,L xDomLo,L xDomHi,
    double detectorLow,double detectorHigh,double sigmaD) noexcept {
#if FLT_EVAL_METHOD != 0
    (void)dp;(void)xDomLo;(void)xDomHi;(void)detectorLow;(void)detectorHigh;(void)sigmaD;
#else
    dp.xDomLo=xDomLo;dp.xDomHi=xDomHi;
    const Ball bLo=ballFromL(xDomLo),bHi=ballFromL(xDomHi);
    for(unsigned edge=0;edge<2u;++edge) {
        const double pv=edge?detectorHigh:detectorLow;
        evalMomentPrims7V5(pv,bLo,sigmaD,dp.loPrims7[edge],&dp.loPrim0[edge],nullptr);
        evalMomentPrims7V5(pv,bHi,sigmaD,dp.hiPrims7[edge],&dp.hiPrim0[edge],nullptr);
        for(unsigned k=0u;k<4u;++k) {
            dp.loPrims3[edge][k]=dp.loPrims7[edge][k];
            dp.hiPrims3[edge][k]=dp.hiPrims7[edge][k];
        }
    }
    dp.valid=true;
    dp.valid7=true;
#endif
}
#if FSIM_CONIC_HAS_AVX2
__attribute__((target("avx2,fma")))
inline double nextUpPositiveDAvx2(double x) noexcept {
    if(!std::isfinite(x))return std::numeric_limits<double>::infinity();
    if(x==0.0)return dtiny;
    std::uint64_t bits=0;std::memcpy(&bits,&x,sizeof(bits));
    ++bits;
    double out=0.0;std::memcpy(&out,&bits,sizeof(out));
    return out;
}
__attribute__((target("avx2,fma")))
inline Mid clampBallToMidAvx2(Ball b,double loLim,double hiLim) noexcept {
    if(!b.valid())return {0.0,std::numeric_limits<double>::infinity()};
    const double rawLo=b.value-b.radius,rawHi=b.value+b.radius;
    if(rawLo>=loLim&&rawHi<=hiLim)return {b.value,nextUpPositiveDAvx2(b.radius)};
    double lo=rawLo-(depsilon*std::abs(rawLo)+dtiny);
    double hi=rawHi+(depsilon*std::abs(rawHi)+dtiny);
    if(lo<loLim)lo=loLim;
    if(hi>hiLim)hi=hiLim;
    if(!(lo<=hi)||!std::isfinite(lo)||!std::isfinite(hi))
        return {0.0,std::numeric_limits<double>::infinity()};
    const double c=0.5*lo+0.5*hi;
    const double r=std::max(std::abs(lo-c),std::abs(hi-c));
    constexpr double g16=16.0*depsilon/(1.0-16.0*depsilon);
    constexpr double sc16=(1.0/(1.0-g16))*(1.0+4.0*depsilon);
    return {c,nextUpPositiveDAvx2((r+16.0*dtiny)*sc16)};
}
__attribute__((target("avx2,fma")))
inline void fastNormalPairAvx2(Ball argument,Ball& tailOut,Ball& pdfOut) noexcept {
    if(!argument.valid()){tailOut=badBall();pdfOut=badBall();return;}
    const double x=std::abs(argument.value);
    if(x>=12.0) {
        const double qHi=fromBits(table::q12.high),pHi=fromBits(table::density12.high);
        tailOut={0.5*qHi,nextUpPositiveDAvx2(0.5*qHi)};
        pdfOut={0.5*pHi,nextUpPositiveDAvx2(0.5*pHi)};
        if(x-argument.radius<=12.0+4.0*depsilon*x) {
            tailOut.radius=radiusUpper(tailOut.radius+0.4*argument.radius);
            pdfOut.radius=radiusUpper(pdfOut.radius+0.25*argument.radius);
        }
        return;
    }
    const unsigned cell=std::min(47u,static_cast<unsigned>(x*4.0));
    evalNormalPairCellAvx2(decodedCellsV5()[cell],x,argument.radius,tailOut,pdfOut);
}
__attribute__((target("avx2,fma")))
inline Ball fastGaussianPrimitiveAvx2(Ball z) noexcept {
    if(!z.valid())return badBall();
    Ball tail,density;
    fastNormalPairAvx2(z,tail,density);
    return z.value>=0.0?z+(-z*tail+density):z*tail+density;
}
__attribute__((target("avx2,fma")))
inline void prims3FromPairAvx2(const Ball& z,const Ball& tail,const Ball& density,
    Ball& p0,Ball& p1,Ball& p2,Ball& p3) noexcept {
    const Ball cdf=z.value<0.0?tail:Ball(1.0)-tail;
    const Ball z2=z*z;
    const Ball z3=z2*z;
    const Ball z4=z3*z;
    const Ball n1=-density;
    const Ball n2=-z*density+cdf;
    const Ball n3=-z2*density+mulInt(n1,2u);
    const Ball n4=-z3*density+mulInt(n2,3u);
    p0=z*cdf-n1;
    p1=divInt(z2*cdf-n2,2u);
    p2=divInt(z3*cdf-n3,3u);
    p3=divInt(z4*cdf-n4,4u);
}
__attribute__((target("avx2,fma")))
inline void evalMomentPrims3Avx2(double pixelVal,const Ball& bound,double sigmaD,
    Ball& p0,Ball& p1,Ball& p2,Ball& p3) noexcept {
    const Ball z=divPosExact(Ball(pixelVal)-bound,sigmaD);
    Ball tail,density;
    fastNormalPairAvx2(z,tail,density);
    prims3FromPairAvx2(z,tail,density,p0,p1,p2,p3);
}
__attribute__((target("avx2,fma")))
inline bool combineMomentsDeg3Avx2(double detectorLow,double detectorHigh,double sigmaD,
    const Ball& reference,double spanLim,
    const Ball loPrims[2][4],const Ball hiPrims[2][4],
    std::array<Mid,8>& outMid) noexcept {
    const double negSigma=-sigmaD;
    const double s1v=negSigma,s1r=radiusUpper(centreError(s1v));
    const Ball sp1{s1v,s1r};
    const double s2v=s1v*negSigma,s2r=radiusUpper(s1r*sigmaD+centreError(s2v));
    const Ball sp2{s2v,s2r};
    const double s3v=s2v*negSigma,s3r=radiusUpper(s2r*sigmaD+centreError(s3v));
    const Ball sp3{s3v,s3r};
    Ball ans0(0.0),ans1(0.0),ans2(0.0),ans3(0.0);
    for(unsigned edge=0;edge<2;++edge) {
        const Ball pixel(edge?detectorHigh:detectorLow);
        const Ball dx=pixel-reference;
        const Ball off2=dx*dx;
        const Ball off3=off2*dx;
        const Ball d0=loPrims[edge][0]-hiPrims[edge][0];
        const Ball d1=sp1*(loPrims[edge][1]-hiPrims[edge][1]);
        const Ball d2=sp2*(loPrims[edge][2]-hiPrims[edge][2]);
        const Ball d3=sp3*(loPrims[edge][3]-hiPrims[edge][3]);
        const Ball v0=mulPosExact(d0,sigmaD);
        const Ball v1=mulPosExact(dx*d0+d1,sigmaD);
        const Ball v2=mulPosExact(off2*d0+mulInt(dx*d1,2u)+d2,sigmaD);
        const Ball v3=mulPosExact(off3*d0+mulInt(off2*d1,3u)+mulInt(dx*d2,3u)+d3,sigmaD);
        if(edge) {
            ans0=ans0+v0;ans1=ans1+v1;ans2=ans2+v2;ans3=ans3+v3;
        } else {
            ans0=-v0;ans1=-v1;ans2=-v2;ans3=-v3;
        }
    }
    outMid[0]=clampBallToMidAvx2(ans0,0.0,spanLim);
    outMid[1]={ans1.value,nextUpPositiveDAvx2(ans1.radius)};
    outMid[2]=clampBallToMidAvx2(ans2,0.0,std::numeric_limits<double>::infinity());
    outMid[3]={ans3.value,nextUpPositiveDAvx2(ans3.radius)};
    return std::isfinite(outMid[0].error)&&ans1.valid()&&std::isfinite(outMid[1].error)&&
        ans2.valid()&&std::isfinite(outMid[2].error)&&ans3.valid()&&std::isfinite(outMid[3].error);
}
struct Ball4Avx2 {
    __m256d v,r;
};
__attribute__((target("avx2,fma")))
inline __m256d b4RadiusUpper(__m256d x) noexcept {
    const __m256d vFac=_mm256_set1_pd(1.0+128.0*depsilon);
    const __m256d vPad=_mm256_set1_pd(256.0*dtiny);
    return _mm256_fmadd_pd(x,vFac,vPad);
}
__attribute__((target("avx2,fma")))
inline __m256d b4CentreErr(__m256d c) noexcept {
    const __m256d signMask=_mm256_set1_pd(-0.0);
    return _mm256_fmadd_pd(_mm256_set1_pd(depsilon),_mm256_andnot_pd(signMask,c),_mm256_set1_pd(dtiny));
}
__attribute__((target("avx2,fma")))
inline Ball4Avx2 b4Neg(Ball4Avx2 a) noexcept {
    return {_mm256_xor_pd(a.v,_mm256_set1_pd(-0.0)),a.r};
}
__attribute__((target("avx2,fma")))
inline Ball4Avx2 b4Add(Ball4Avx2 a,Ball4Avx2 b) noexcept {
    const __m256d c=_mm256_add_pd(a.v,b.v);
    return {c,b4RadiusUpper(_mm256_add_pd(_mm256_add_pd(a.r,b.r),b4CentreErr(c)))};
}
__attribute__((target("avx2,fma")))
inline Ball4Avx2 b4Sub(Ball4Avx2 a,Ball4Avx2 b) noexcept {
    const __m256d c=_mm256_sub_pd(a.v,b.v);
    return {c,b4RadiusUpper(_mm256_add_pd(_mm256_add_pd(a.r,b.r),b4CentreErr(c)))};
}
__attribute__((target("avx2,fma")))
inline Ball4Avx2 b4Mul(Ball4Avx2 a,Ball4Avx2 b) noexcept {
    const __m256d signMask=_mm256_set1_pd(-0.0);
    const __m256d c=_mm256_mul_pd(a.v,b.v);
    const __m256d av=_mm256_andnot_pd(signMask,a.v),bv=_mm256_andnot_pd(signMask,b.v);
    const __m256d r=_mm256_fmadd_pd(av,b.r,_mm256_fmadd_pd(bv,a.r,_mm256_fmadd_pd(a.r,b.r,b4CentreErr(c))));
    return {c,b4RadiusUpper(r)};
}
__attribute__((target("avx2,fma")))
inline Ball4Avx2 b4MulPos(Ball4Avx2 a,__m256d vS) noexcept {
    const __m256d c=_mm256_mul_pd(a.v,vS);
    return {c,b4RadiusUpper(_mm256_fmadd_pd(a.r,vS,b4CentreErr(c)))};
}
__attribute__((target("avx2,fma")))
inline Ball4Avx2 b4DivPos(Ball4Avx2 a,__m256d vS) noexcept {
    const __m256d c=_mm256_div_pd(a.v,vS);
    return {c,b4RadiusUpper(_mm256_add_pd(_mm256_div_pd(a.r,vS),b4CentreErr(c)))};
}
__attribute__((target("avx2,fma")))
inline void prims3FromPair4Avx2(Ball4Avx2 z,Ball4Avx2 tail,Ball4Avx2 dens,
    Ball4Avx2 inv3B4,Ball4Avx2& p0,Ball4Avx2& p1,Ball4Avx2& p2,Ball4Avx2& p3) noexcept {
    const __m256d vZero=_mm256_setzero_pd(),vOne=_mm256_set1_pd(1.0);
    const __m256d maskNeg=_mm256_cmp_pd(z.v,vZero,_CMP_LT_OQ);
    const Ball4Avx2 oneMinusTail=b4Sub({vOne,vZero},tail);
    const Ball4Avx2 cdf{_mm256_blendv_pd(oneMinusTail.v,tail.v,maskNeg),
                        _mm256_blendv_pd(oneMinusTail.r,tail.r,maskNeg)};
    const Ball4Avx2 z2=b4Mul(z,z);
    const Ball4Avx2 z3=b4Mul(z2,z);
    const Ball4Avx2 z4=b4Mul(z3,z);
    const Ball4Avx2 n1=b4Neg(dens);
    const Ball4Avx2 n2=b4Add(b4Neg(b4Mul(z,dens)),cdf);
    const Ball4Avx2 n3=b4Add(b4Neg(b4Mul(z2,dens)),b4MulPos(n1,_mm256_set1_pd(2.0)));
    const Ball4Avx2 n4=b4Add(b4Neg(b4Mul(z3,dens)),b4MulPos(n2,_mm256_set1_pd(3.0)));
    p0=b4Sub(b4Mul(z,cdf),n1);
    p1=b4MulPos(b4Sub(b4Mul(z2,cdf),n2),_mm256_set1_pd(0.5));
    p2=b4Mul(b4Sub(b4Mul(z3,cdf),n3),inv3B4);
    p3=b4MulPos(b4Sub(b4Mul(z4,cdf),n4),_mm256_set1_pd(0.25));
}
__attribute__((target("avx2,fma")))
inline double fastNextUpPositiveDAvx2(double r) noexcept {
    // Strictly dominates nextUpPositiveD(r) for every finite r >= 0 without bit casts.
    return r*(1.0+4.0*depsilon)+4.0*dtiny;
}
__attribute__((target("avx2,fma")))
inline bool combineMomentsDeg3_4Avx2(double sigmaD,
    const Ball& sp1B,const Ball& sp2B,const Ball& sp3B,
    const Ball dxEdgeB[2],const Ball off2EdgeB[2],const Ball off3EdgeB[2],
    double spanLim,unsigned gLen,
    const Ball4Avx2 loPrims[2][4],const Ball4Avx2 hiPrims[2][4],
    std::array<Mid,4>* outMids[4]) noexcept {
    const Ball4Avx2 sp1{_mm256_set1_pd(sp1B.value),_mm256_set1_pd(sp1B.radius)};
    const Ball4Avx2 sp2{_mm256_set1_pd(sp2B.value),_mm256_set1_pd(sp2B.radius)};
    const Ball4Avx2 sp3{_mm256_set1_pd(sp3B.value),_mm256_set1_pd(sp3B.radius)};
    const __m256d vSigma=_mm256_set1_pd(sigmaD);
    const __m256d vTwo=_mm256_set1_pd(2.0),vThree=_mm256_set1_pd(3.0);
    Ball4Avx2 ans0,ans1,ans2,ans3;
    for(unsigned edge=0u;edge<2u;++edge) {
        const Ball4Avx2 dx{_mm256_set1_pd(dxEdgeB[edge].value),_mm256_set1_pd(dxEdgeB[edge].radius)};
        const Ball4Avx2 off2{_mm256_set1_pd(off2EdgeB[edge].value),_mm256_set1_pd(off2EdgeB[edge].radius)};
        const Ball4Avx2 off3{_mm256_set1_pd(off3EdgeB[edge].value),_mm256_set1_pd(off3EdgeB[edge].radius)};
        const Ball4Avx2 d0=b4Sub(loPrims[edge][0],hiPrims[edge][0]);
        const Ball4Avx2 d1=b4Mul(sp1,b4Sub(loPrims[edge][1],hiPrims[edge][1]));
        const Ball4Avx2 d2=b4Mul(sp2,b4Sub(loPrims[edge][2],hiPrims[edge][2]));
        const Ball4Avx2 d3=b4Mul(sp3,b4Sub(loPrims[edge][3],hiPrims[edge][3]));
        const Ball4Avx2 v0=b4MulPos(d0,vSigma);
        const Ball4Avx2 v1=b4MulPos(b4Add(b4Mul(dx,d0),d1),vSigma);
        const Ball4Avx2 v2=b4MulPos(b4Add(b4Add(b4Mul(off2,d0),b4MulPos(b4Mul(dx,d1),vTwo)),d2),vSigma);
        const Ball4Avx2 v3=b4MulPos(b4Add(b4Add(b4Add(b4Mul(off3,d0),b4MulPos(b4Mul(off2,d1),vThree)),
            b4MulPos(b4Mul(dx,d2),vThree)),d3),vSigma);
        if(edge) {
            ans0=b4Add(ans0,v0);ans1=b4Add(ans1,v1);ans2=b4Add(ans2,v2);ans3=b4Add(ans3,v3);
        } else {
            ans0=b4Neg(v0);ans1=b4Neg(v1);ans2=b4Neg(v2);ans3=b4Neg(v3);
        }
    }
    const __m256d vUpScale=_mm256_set1_pd(1.0+4.0*depsilon),vUpPad=_mm256_set1_pd(4.0*dtiny);
    const __m256d r0Up=_mm256_fmadd_pd(ans0.r,vUpScale,vUpPad);
    const __m256d r1Up=_mm256_fmadd_pd(ans1.r,vUpScale,vUpPad);
    const __m256d r2Up=_mm256_fmadd_pd(ans2.r,vUpScale,vUpPad);
    const __m256d r3Up=_mm256_fmadd_pd(ans3.r,vUpScale,vUpPad);
    alignas(32) double a0v[4],a0r[4],a0u[4],a1v[4],a1r[4],a1u[4],a2v[4],a2r[4],a2u[4],a3v[4],a3r[4],a3u[4];
    _mm256_store_pd(a0v,ans0.v);_mm256_store_pd(a0r,ans0.r);_mm256_store_pd(a0u,r0Up);
    _mm256_store_pd(a1v,ans1.v);_mm256_store_pd(a1r,ans1.r);_mm256_store_pd(a1u,r1Up);
    _mm256_store_pd(a2v,ans2.v);_mm256_store_pd(a2r,ans2.r);_mm256_store_pd(a2u,r2Up);
    _mm256_store_pd(a3v,ans3.v);_mm256_store_pd(a3r,ans3.r);_mm256_store_pd(a3u,r3Up);
    for(unsigned k=0u;k<gLen;++k) {
        auto& out=*outMids[k];
        if(a0r[k]>=0.0&&a0v[k]-a0r[k]>=0.0&&a0v[k]+a0r[k]<=spanLim)out[0]={a0v[k],a0u[k]};
        else out[0]=clampBallToMidAvx2({a0v[k],a0r[k]},0.0,spanLim);
        out[1]={a1v[k],a1u[k]};
        if(a2r[k]>=0.0&&a2v[k]-a2r[k]>=0.0)out[2]={a2v[k],a2u[k]};
        else out[2]=clampBallToMidAvx2({a2v[k],a2r[k]},0.0,std::numeric_limits<double>::infinity());
        out[3]={a3v[k],a3u[k]};
        if(!std::isfinite(out[0].error)||!std::isfinite(a1v[k])||!(a1r[k]>=0.0)||!std::isfinite(out[1].error)||
           !std::isfinite(out[2].error)||!std::isfinite(a3v[k])||!(a3r[k]>=0.0)||!std::isfinite(out[3].error))
            return false;
    }
    return true;
}
__attribute__((target("avx2,fma")))
inline bool fastMomentsDeg3DAvx2(double lowD,double highD,double detectorLow,double detectorHigh,
    double sigmaD,const Ball& anchorBall,double spanLim,ColumnEdgeCache* edgeCache,
    std::array<Mid,8>& outMid,const ColumnDomPrims* domPrims) noexcept {
#if FLT_EVAL_METHOD != 0
    (void)lowD;(void)highD;(void)detectorLow;(void)detectorHigh;(void)sigmaD;(void)anchorBall;(void)spanLim;(void)edgeCache;(void)outMid;(void)domPrims;
    return false;
#else
    const bool useDomLo=(domPrims&&domPrims->valid&&static_cast<L>(lowD)==domPrims->xDomLo);
    const bool useDomHi=(domPrims&&domPrims->valid&&static_cast<L>(highD)==domPrims->xDomHi);
    const Ball bottom(lowD),top(highD);
    Ball loPrims[2][4],hiPrims[2][4];
    for(unsigned edge=0u;edge<2u;++edge) {
        const double pixelVal=edge?detectorHigh:detectorLow;
        const std::uint64_t pixBits=gaussianBitsV5(pixelVal);
        if(useDomLo) {
            for(unsigned k=0u;k<4u;++k)loPrims[edge][k]=domPrims->loPrims3[edge][k];
        } else if(edge==0u&&edgeCache&&edgeCache->s0.valid&&edgeCache->s0.degree>=3u&&
           edgeCache->s0.bound==lowD&&edgeCache->s0.pixelBits==pixBits) {
            for(unsigned k=0u;k<4u;++k)loPrims[edge][k]=edgeCache->s0.prims[k];
        } else {
            evalMomentPrims3Avx2(pixelVal,bottom,sigmaD,loPrims[edge][0],loPrims[edge][1],loPrims[edge][2],loPrims[edge][3]);
        }
        if(useDomHi) {
            for(unsigned k=0u;k<4u;++k)hiPrims[edge][k]=domPrims->hiPrims3[edge][k];
        } else if(edge==0u&&edgeCache&&edgeCache->s1.valid&&edgeCache->s1.degree>=3u&&
           edgeCache->s1.bound==highD&&edgeCache->s1.pixelBits==pixBits) {
            for(unsigned k=0u;k<4u;++k)hiPrims[edge][k]=edgeCache->s1.prims[k];
        } else {
            evalMomentPrims3Avx2(pixelVal,top,sigmaD,hiPrims[edge][0],hiPrims[edge][1],hiPrims[edge][2],hiPrims[edge][3]);
        }
        if(edge==1u&&edgeCache) {
            if(!useDomLo) {
                edgeCache->s0.valid=true;edgeCache->s0.bound=lowD;
                edgeCache->s0.pixelBits=pixBits;edgeCache->s0.degree=3u;
                for(unsigned k=0u;k<4u;++k)edgeCache->s0.prims[k]=loPrims[edge][k];
            }
            if(!useDomHi) {
                edgeCache->s1.valid=true;edgeCache->s1.bound=highD;
                edgeCache->s1.pixelBits=pixBits;edgeCache->s1.degree=3u;
                for(unsigned k=0u;k<4u;++k)edgeCache->s1.prims[k]=hiPrims[edge][k];
            }
        }
    }
    return combineMomentsDeg3Avx2(detectorLow,detectorHigh,sigmaD,anchorBall,spanLim,loPrims,hiPrims,outMid);
#endif
}
__attribute__((target("avx2,fma")))
inline void prims7FromPairAvx2(const Ball& z,const Ball& tail,const Ball& density,Ball out[8]) noexcept {
    const Ball cdf=z.value<0.0?tail:Ball(1.0)-tail;
    Ball zpow[9];zpow[0]=Ball(1.0);
    for(unsigned n=1u;n<=8u;++n)zpow[n]=zpow[n-1u]*z;
    Ball norm[9];norm[0]=cdf;norm[1]=-density;
    for(unsigned n=2u;n<=8u;++n)norm[n]=-zpow[n-1u]*density+mulInt(norm[n-2u],n-1u);
    for(unsigned n=0u;n<8u;++n)out[n]=divInt(zpow[n+1u]*cdf-norm[n+1u],n+1u);
}
__attribute__((target("avx2,fma")))
inline void evalMomentPrims7Avx2(double pixelVal,const Ball& bound,double sigmaD,Ball out[8]) noexcept {
    const Ball z=divPosExact(Ball(pixelVal)-bound,sigmaD);
    Ball tail,density;
    fastNormalPairAvx2(z,tail,density);
    prims7FromPairAvx2(z,tail,density,out);
}
__attribute__((target("avx2,fma")))
inline bool combineMomentsDeg7Avx2(double sigmaD,const Ball spB[8],const Ball offEdgeB[2][8],double spanLim,
    const Ball loPrims[2][8],const Ball hiPrims[2][8],std::array<Mid,8>& outMid) noexcept {
    Ball ans[8]{};
    for(unsigned edge=0u;edge<2u;++edge) {
        Ball d[8];
        for(unsigned k=0u;k<8u;++k)d[k]=spB[k]*(loPrims[edge][k]-hiPrims[edge][k]);
        for(unsigned n=0u;n<8u;++n) {
            Ball val(0.0);
            for(unsigned k=0u;k<=n;++k) {
                const Ball term=offEdgeB[edge][n-k]*d[k];
                const unsigned bn=binomial(n,k);
                val=val+(bn==1u?term:mulInt(term,bn));
            }
            val=mulPosExact(val,sigmaD);
            ans[n]=edge?(ans[n]+val):(-val);
        }
    }
    outMid[0]=clampBallToMidAvx2(ans[0],0.0,spanLim);
    if(!std::isfinite(outMid[0].error))return false;
    for(unsigned n=1u;n<8u;++n) {
        if((n&1u)==0u)outMid[n]=clampBallToMidAvx2(ans[n],0.0,std::numeric_limits<double>::infinity());
        else outMid[n]={ans[n].value,nextUpPositiveDAvx2(ans[n].radius)};
        if(!ans[n].valid()||!std::isfinite(outMid[n].error))return false;
    }
    return true;
}
__attribute__((target("avx2,fma")))
inline bool fastMomentsDeg7DAvx2(double lowD,double highD,double detectorLow,double detectorHigh,
    double sigmaD,const Ball spB[8],const Ball offEdgeB[2][8],double spanLim,
    ColumnEdgeCache* edgeCache,std::array<Mid,8>& outMid,const ColumnDomPrims* domPrims) noexcept {
#if FLT_EVAL_METHOD != 0
    (void)lowD;(void)highD;(void)detectorLow;(void)detectorHigh;(void)sigmaD;(void)spB;(void)offEdgeB;(void)spanLim;(void)edgeCache;(void)outMid;(void)domPrims;
    return false;
#else
    const bool useDomLo=(domPrims&&domPrims->valid7&&static_cast<L>(lowD)==domPrims->xDomLo);
    const bool useDomHi=(domPrims&&domPrims->valid7&&static_cast<L>(highD)==domPrims->xDomHi);
    const Ball bottom(lowD),top(highD);
    Ball loPrims[2][8],hiPrims[2][8];
    for(unsigned edge=0u;edge<2u;++edge) {
        const double pixelVal=edge?detectorHigh:detectorLow;
        const std::uint64_t pixBits=gaussianBitsV5(pixelVal);
        if(useDomLo) {
            for(unsigned k=0u;k<8u;++k)loPrims[edge][k]=domPrims->loPrims7[edge][k];
        } else if(edge==0u&&edgeCache&&edgeCache->s0.valid&&edgeCache->s0.degree>=7u&&
           edgeCache->s0.bound==lowD&&edgeCache->s0.pixelBits==pixBits) {
            for(unsigned k=0u;k<8u;++k)loPrims[edge][k]=edgeCache->s0.prims[k];
        } else {
            evalMomentPrims7Avx2(pixelVal,bottom,sigmaD,loPrims[edge]);
        }
        if(useDomHi) {
            for(unsigned k=0u;k<8u;++k)hiPrims[edge][k]=domPrims->hiPrims7[edge][k];
        } else if(edge==0u&&edgeCache&&edgeCache->s1.valid&&edgeCache->s1.degree>=7u&&
           edgeCache->s1.bound==highD&&edgeCache->s1.pixelBits==pixBits) {
            for(unsigned k=0u;k<8u;++k)hiPrims[edge][k]=edgeCache->s1.prims[k];
        } else {
            evalMomentPrims7Avx2(pixelVal,top,sigmaD,hiPrims[edge]);
        }
        if(edge==1u&&edgeCache) {
            if(!useDomLo) {
                edgeCache->s0.valid=true;edgeCache->s0.bound=lowD;
                edgeCache->s0.pixelBits=pixBits;edgeCache->s0.degree=7u;
                for(unsigned k=0u;k<8u;++k)edgeCache->s0.prims[k]=loPrims[edge][k];
            }
            if(!useDomHi) {
                edgeCache->s1.valid=true;edgeCache->s1.bound=highD;
                edgeCache->s1.pixelBits=pixBits;edgeCache->s1.degree=7u;
                for(unsigned k=0u;k<8u;++k)edgeCache->s1.prims[k]=hiPrims[edge][k];
            }
        }
    }
    return combineMomentsDeg7Avx2(sigmaD,spB,offEdgeB,spanLim,loPrims,hiPrims,outMid);
#endif
}
__attribute__((target("avx2,fma")))
inline void prims7FromPair4Avx2(Ball4Avx2 z,Ball4Avx2 tail,Ball4Avx2 dens,
    const Ball4Avx2 invK4[8],Ball4Avx2 p[8]) noexcept {
    const __m256d vZero=_mm256_setzero_pd(),vOne=_mm256_set1_pd(1.0);
    const __m256d maskNeg=_mm256_cmp_pd(z.v,vZero,_CMP_LT_OQ);
    const Ball4Avx2 oneMinusTail=b4Sub({vOne,vZero},tail);
    const Ball4Avx2 cdf{_mm256_blendv_pd(oneMinusTail.v,tail.v,maskNeg),
                        _mm256_blendv_pd(oneMinusTail.r,tail.r,maskNeg)};
    Ball4Avx2 zp[9];
    zp[0]={vOne,vZero};zp[1]=z;
    for(unsigned n=2u;n<=8u;++n)zp[n]=b4Mul(zp[n-1u],z);
    Ball4Avx2 nm[9];
    nm[0]=cdf;nm[1]=b4Neg(dens);
    nm[2]=b4Add(b4Neg(b4Mul(z,dens)),cdf);
    for(unsigned n=3u;n<=8u;++n) {
        nm[n]=b4Add(b4Neg(b4Mul(zp[n-1u],dens)),b4MulPos(nm[n-2u],_mm256_set1_pd(static_cast<double>(n-1u))));
    }
    p[0]=b4Sub(b4Mul(zp[1],cdf),nm[1]);
    p[1]=b4MulPos(b4Sub(b4Mul(zp[2],cdf),nm[2]),_mm256_set1_pd(0.5));
    p[2]=b4Mul(b4Sub(b4Mul(zp[3],cdf),nm[3]),invK4[2]);
    p[3]=b4MulPos(b4Sub(b4Mul(zp[4],cdf),nm[4]),_mm256_set1_pd(0.25));
    p[4]=b4Mul(b4Sub(b4Mul(zp[5],cdf),nm[5]),invK4[4]);
    p[5]=b4Mul(b4Sub(b4Mul(zp[6],cdf),nm[6]),invK4[5]);
    p[6]=b4Mul(b4Sub(b4Mul(zp[7],cdf),nm[7]),invK4[6]);
    p[7]=b4MulPos(b4Sub(b4Mul(zp[8],cdf),nm[8]),_mm256_set1_pd(0.125));
}
__attribute__((target("avx2,fma")))
inline bool combineMomentsDeg7_4Avx2(double sigmaD,const Ball spB[8],const Ball offEdgeB[2][8],
    double spanLim,unsigned gLen,
    const Ball4Avx2 loPrims[2][8],const Ball4Avx2 hiPrims[2][8],
    std::array<Mid,8>* outMids[4]) noexcept {
    // Symmetric offset folding: offEdgeB[1][k] == +h^k and offEdgeB[0][k] == (-1)^k * h^k
    // (enclosed via exact hull for any 1-ULP grid asymmetry), halving the 8x8 binomial triangle.
    Ball4Avx2 sp4[8],offSym4[8],dEven[8],dOdd[8];
    for(unsigned k=0u;k<8u;++k) {
        sp4[k]={_mm256_set1_pd(spB[k].value),_mm256_set1_pd(spB[k].radius)};
        const double v1=offEdgeB[1][k].value,r1=offEdgeB[1][k].radius;
        const double v0Signed=(k&1u)?-offEdgeB[0][k].value:offEdgeB[0][k].value;
        const double r0=offEdgeB[0][k].radius;
        const double rSym=(v1==v0Signed)?std::max(r1,r0)
            :std::max(r1,radiusUpper(r0+std::abs(v1-v0Signed)));
        offSym4[k]={_mm256_set1_pd(v1),_mm256_set1_pd(rSym)};
        const Ball4Avx2 diff0=b4Sub(loPrims[0][k],hiPrims[0][k]);
        const Ball4Avx2 diff1=b4Sub(loPrims[1][k],hiPrims[1][k]);
        const Ball4Avx2 s0=b4Sub(diff1,diff0); // used when (n-k) is even
        const Ball4Avx2 s1=b4Add(diff1,diff0); // used when (n-k) is odd
        dEven[k]=(k==0u)?s0:b4Mul(sp4[k],s0);
        dOdd[k]=(k==0u)?s1:b4Mul(sp4[k],s1);
    }
    const __m256d vSigma=_mm256_set1_pd(sigmaD);
    Ball4Avx2 ans[8];
    for(unsigned n=0u;n<8u;++n) {
        Ball4Avx2 val=(n==0u)?dEven[0]:b4Mul(offSym4[n],(n&1u)?dOdd[0]:dEven[0]);
        for(unsigned k=1u;k<n;++k) {
            const unsigned dnk=n-k;
            const Ball4Avx2 term=b4Mul(offSym4[dnk],(dnk&1u)?dOdd[k]:dEven[k]);
            val=b4Add(val,b4MulPos(term,_mm256_set1_pd(static_cast<double>(binomial(n,k)))));
        }
        if(n>0u)val=b4Add(val,dEven[n]);
        ans[n]=b4MulPos(val,vSigma);
    }
    const __m256d vUpScale=_mm256_set1_pd(1.0+4.0*depsilon),vUpPad=_mm256_set1_pd(4.0*dtiny);
    alignas(32) double av[8][4],ar[8][4],au[8][4];
    for(unsigned n=0u;n<8u;++n) {
        const __m256d rUp=_mm256_fmadd_pd(ans[n].r,vUpScale,vUpPad);
        _mm256_store_pd(av[n],ans[n].v);
        _mm256_store_pd(ar[n],ans[n].r);
        _mm256_store_pd(au[n],rUp);
    }
    for(unsigned k=0u;k<gLen;++k) {
        auto& out=*outMids[k];
        if(ar[0][k]>=0.0&&av[0][k]-ar[0][k]>=0.0&&av[0][k]+ar[0][k]<=spanLim)out[0]={av[0][k],au[0][k]};
        else out[0]=clampBallToMidAvx2({av[0][k],ar[0][k]},0.0,spanLim);
        if(!std::isfinite(out[0].error))return false;
        for(unsigned n=1u;n<8u;++n) {
            if((n&1u)==0u) {
                if(ar[n][k]>=0.0&&av[n][k]-ar[n][k]>=0.0)out[n]={av[n][k],au[n][k]};
                else out[n]=clampBallToMidAvx2({av[n][k],ar[n][k]},0.0,std::numeric_limits<double>::infinity());
                if(!std::isfinite(out[n].error))return false;
            } else {
                out[n]={av[n][k],au[n][k]};
                if(!std::isfinite(av[n][k])||!(ar[n][k]>=0.0)||!std::isfinite(out[n].error))return false;
            }
        }
    }
    return true;
}
__attribute__((target("avx2,fma")))
inline bool fastMomentsDeg3Avx2(L lowL,L highL,double detectorLow,double detectorHigh,
    double sigmaD,L anchorL,ColumnEdgeCache* edgeCache,
    std::array<Mid,8>& outMid,const ColumnDomPrims* domPrims) noexcept {
#if FLT_EVAL_METHOD != 0
    (void)lowL;(void)highL;(void)detectorLow;(void)detectorHigh;(void)sigmaD;(void)anchorL;(void)edgeCache;(void)outMid;(void)domPrims;
    return false;
#else
    const bool useDomLo=(domPrims&&domPrims->valid&&lowL==domPrims->xDomLo);
    const bool useDomHi=(domPrims&&domPrims->valid&&highL==domPrims->xDomHi);
    const Ball bottom=useDomLo?Ball{}:ballFromL(lowL);
    const Ball top=useDomHi?Ball{}:ballFromL(highL);
    const double spanLim=static_cast<double>(up(static_cast<L>(detectorHigh)-static_cast<L>(detectorLow)));
    const bool exactBot=!useDomLo&&bottom.radius==0.0;
    const bool exactTop=!useDomHi&&top.radius==0.0;
    const Ball reference=ballFromL(anchorL);
    Ball loPrims[2][4],hiPrims[2][4];
    for(unsigned edge=0;edge<2;++edge) {
        const double pixelVal=edge?detectorHigh:detectorLow;
        const std::uint64_t pixBits=gaussianBitsV5(pixelVal);
        if(useDomLo) {
            for(unsigned k=0;k<4u;++k)loPrims[edge][k]=domPrims->loPrims3[edge][k];
        } else if(edge==0&&edgeCache&&exactBot&&edgeCache->s0.valid&&edgeCache->s0.degree>=3u&&
           edgeCache->s0.bound==bottom.value&&edgeCache->s0.pixelBits==pixBits) {
            for(unsigned k=0;k<4u;++k)loPrims[edge][k]=edgeCache->s0.prims[k];
        } else {
            evalMomentPrims3Avx2(pixelVal,bottom,sigmaD,loPrims[edge][0],loPrims[edge][1],loPrims[edge][2],loPrims[edge][3]);
        }
        if(useDomHi) {
            for(unsigned k=0;k<4u;++k)hiPrims[edge][k]=domPrims->hiPrims3[edge][k];
        } else if(edge==0&&edgeCache&&exactTop&&edgeCache->s1.valid&&edgeCache->s1.degree>=3u&&
           edgeCache->s1.bound==top.value&&edgeCache->s1.pixelBits==pixBits) {
            for(unsigned k=0;k<4u;++k)hiPrims[edge][k]=edgeCache->s1.prims[k];
        } else {
            evalMomentPrims3Avx2(pixelVal,top,sigmaD,hiPrims[edge][0],hiPrims[edge][1],hiPrims[edge][2],hiPrims[edge][3]);
        }
        if(edge==1&&edgeCache) {
            if(exactBot) {
                edgeCache->s0.valid=true;edgeCache->s0.bound=bottom.value;
                edgeCache->s0.pixelBits=pixBits;edgeCache->s0.degree=3u;
                for(unsigned k=0;k<4u;++k)edgeCache->s0.prims[k]=loPrims[edge][k];
            }
            if(exactTop) {
                edgeCache->s1.valid=true;edgeCache->s1.bound=top.value;
                edgeCache->s1.pixelBits=pixBits;edgeCache->s1.degree=3u;
                for(unsigned k=0;k<4u;++k)edgeCache->s1.prims[k]=hiPrims[edge][k];
            }
        }
    }
    return combineMomentsDeg3Avx2(detectorLow,detectorHigh,sigmaD,reference,spanLim,loPrims,hiPrims,outMid);
#endif
}
__attribute__((target("avx2,fma")))
inline bool fastMomentsDeg0DAvx2(L lowL,L highL,double detectorLow,double detectorHigh,
    double sigmaD,ColumnEdgeCache* edgeCache,Mid& outMid0,const ColumnDomPrims* domPrims) noexcept {
#if FLT_EVAL_METHOD != 0
    (void)lowL;(void)highL;(void)detectorLow;(void)detectorHigh;(void)sigmaD;(void)edgeCache;(void)outMid0;(void)domPrims;
    return false;
#else
    const bool useDomLo=(domPrims&&domPrims->valid&&lowL==domPrims->xDomLo);
    const bool useDomHi=(domPrims&&domPrims->valid&&highL==domPrims->xDomHi);
    const Ball bottom=useDomLo?Ball{}:ballFromL(lowL);
    const Ball top=useDomHi?Ball{}:ballFromL(highL);
    const double spanLim=static_cast<double>(up(static_cast<L>(detectorHigh)-static_cast<L>(detectorLow)));
    const bool exactBot=!useDomLo&&bottom.radius==0.0;
    const bool exactTop=!useDomHi&&top.radius==0.0;
    const std::uint64_t lowBits=gaussianBitsV5(detectorLow);
    const std::uint64_t highBits=gaussianBitsV5(detectorHigh);
    const Ball p0(detectorLow),p1(detectorHigh);
    const Ball a0=useDomLo?domPrims->loPrim0[0]:
        ((edgeCache&&exactBot&&edgeCache->s0.valid&&edgeCache->s0.bound==bottom.value&&edgeCache->s0.pixelBits==lowBits)
        ?edgeCache->s0.prims[0]:fastGaussianPrimitiveAvx2(divPosExact(p0-bottom,sigmaD)));
    const Ball b0=useDomHi?domPrims->hiPrim0[0]:
        ((edgeCache&&exactTop&&edgeCache->s1.valid&&edgeCache->s1.bound==top.value&&edgeCache->s1.pixelBits==lowBits)
        ?edgeCache->s1.prims[0]:fastGaussianPrimitiveAvx2(divPosExact(p0-top,sigmaD)));
    const Ball a1=useDomLo?domPrims->loPrim0[1]:fastGaussianPrimitiveAvx2(divPosExact(p1-bottom,sigmaD));
    const Ball b1=useDomHi?domPrims->hiPrim0[1]:fastGaussianPrimitiveAvx2(divPosExact(p1-top,sigmaD));
    if(edgeCache) {
        if(!useDomLo&&exactBot){edgeCache->s0.valid=true;edgeCache->s0.bound=bottom.value;edgeCache->s0.pixelBits=highBits;edgeCache->s0.degree=0;edgeCache->s0.prims[0]=a1;}
        if(!useDomHi&&exactTop){edgeCache->s1.valid=true;edgeCache->s1.bound=top.value;edgeCache->s1.pixelBits=highBits;edgeCache->s1.degree=0;edgeCache->s1.prims[0]=b1;}
    }
    outMid0=clampBallToMidAvx2(mulPosExact((a1-b1)-(a0-b0),sigmaD),0.0,spanLim);
    return std::isfinite(outMid0.error);
#endif
}
#endif
bool fastMomentsMidUncachedV5(L lowL,L highL,double detectorLow,double detectorHigh,
    double sigmaD,L anchorL,unsigned degree,ColumnEdgeCache* edgeCache,
    std::array<Mid,8>& outMid,Work* work,const ColumnDomPrims* domPrims=nullptr) noexcept {
#if FLT_EVAL_METHOD != 0
    (void)lowL;(void)highL;(void)detectorLow;(void)detectorHigh;(void)sigmaD;(void)anchorL;(void)degree;(void)edgeCache;(void)outMid;(void)work;(void)domPrims;
    return false;
#else
    const bool useDomLo=(domPrims&&domPrims->valid&&lowL==domPrims->xDomLo);
    const bool useDomHi=(domPrims&&domPrims->valid&&highL==domPrims->xDomHi);
    const Ball bottom=ballFromL(lowL),top=ballFromL(highL);
    const double spanLim=static_cast<double>(up(static_cast<L>(detectorHigh)-static_cast<L>(detectorLow)));
    const bool exactBot=bottom.radius==0.0,exactTop=top.radius==0.0;
    if(degree==0) {
        const std::uint64_t lowBits=gaussianBitsV5(detectorLow);
        const std::uint64_t highBits=gaussianBitsV5(detectorHigh);
        const Ball p0(detectorLow);
        const Ball a0=useDomLo?domPrims->loPrim0[0]:
            ((edgeCache&&exactBot&&edgeCache->s0.valid&&edgeCache->s0.bound==bottom.value&&edgeCache->s0.pixelBits==lowBits)
            ?edgeCache->s0.prims[0]:fastGaussianPrimitive(divPosExact(p0-bottom,sigmaD),work));
        const Ball b0=useDomHi?domPrims->hiPrim0[0]:
            ((edgeCache&&exactTop&&edgeCache->s1.valid&&edgeCache->s1.bound==top.value&&edgeCache->s1.pixelBits==lowBits)
            ?edgeCache->s1.prims[0]:fastGaussianPrimitive(divPosExact(p0-top,sigmaD),work));
        const Ball e0=a0-b0;
        const Ball p1(detectorHigh);
        const Ball a1=useDomLo?domPrims->loPrim0[1]:fastGaussianPrimitive(divPosExact(p1-bottom,sigmaD),work);
        const Ball b1=useDomHi?domPrims->hiPrim0[1]:fastGaussianPrimitive(divPosExact(p1-top,sigmaD),work);
        const Ball e1=a1-b1;
        if(edgeCache) {
            if(!useDomLo&&exactBot){edgeCache->s0.valid=true;edgeCache->s0.bound=bottom.value;edgeCache->s0.pixelBits=highBits;edgeCache->s0.degree=0;edgeCache->s0.prims[0]=a1;}
            if(!useDomHi&&exactTop){edgeCache->s1.valid=true;edgeCache->s1.bound=top.value;edgeCache->s1.pixelBits=highBits;edgeCache->s1.degree=0;edgeCache->s1.prims[0]=b1;}
        }
        outMid[0]=clampBallToMid(mulPosExact(e1-e0,sigmaD),0.0,spanLim);
        return std::isfinite(outMid[0].error);
    }
    if(degree==3u) {
        const Ball reference=ballFromL(anchorL);
        const double negSigma=-sigmaD;
        const double s1v=negSigma,s1r=radiusUpper(centreError(s1v));
        const Ball sp1{s1v,s1r};
        const double s2v=s1v*negSigma,s2r=radiusUpper(s1r*sigmaD+centreError(s2v));
        const Ball sp2{s2v,s2r};
        const double s3v=s2v*negSigma,s3r=radiusUpper(s2r*sigmaD+centreError(s3v));
        const Ball sp3{s3v,s3r};
        Ball ans0(0.0),ans1(0.0),ans2(0.0),ans3(0.0);
        for(unsigned edge=0;edge<2;++edge) {
            const double pixelVal=edge?detectorHigh:detectorLow;
            const std::uint64_t pixBits=gaussianBitsV5(pixelVal);
            const Ball pixel(pixelVal);
            Ball p00,p01,p02,p03,p10,p11,p12,p13;
            if(useDomLo) {
                p00=domPrims->loPrims3[edge][0];p01=domPrims->loPrims3[edge][1];
                p02=domPrims->loPrims3[edge][2];p03=domPrims->loPrims3[edge][3];
            } else if(edge==0&&edgeCache&&exactBot&&edgeCache->s0.valid&&edgeCache->s0.degree>=3u&&
               edgeCache->s0.bound==bottom.value&&edgeCache->s0.pixelBits==pixBits) {
                p00=edgeCache->s0.prims[0];p01=edgeCache->s0.prims[1];
                p02=edgeCache->s0.prims[2];p03=edgeCache->s0.prims[3];
            } else {
                evalMomentPrims3V5(pixelVal,bottom,sigmaD,p00,p01,p02,p03,nullptr,work);
            }
            if(useDomHi) {
                p10=domPrims->hiPrims3[edge][0];p11=domPrims->hiPrims3[edge][1];
                p12=domPrims->hiPrims3[edge][2];p13=domPrims->hiPrims3[edge][3];
            } else if(edge==0&&edgeCache&&exactTop&&edgeCache->s1.valid&&edgeCache->s1.degree>=3u&&
               edgeCache->s1.bound==top.value&&edgeCache->s1.pixelBits==pixBits) {
                p10=edgeCache->s1.prims[0];p11=edgeCache->s1.prims[1];
                p12=edgeCache->s1.prims[2];p13=edgeCache->s1.prims[3];
            } else {
                evalMomentPrims3V5(pixelVal,top,sigmaD,p10,p11,p12,p13,nullptr,work);
            }
            if(edge==1&&edgeCache) {
                if(!useDomLo&&exactBot) {
                    edgeCache->s0.valid=true;edgeCache->s0.bound=bottom.value;
                    edgeCache->s0.pixelBits=pixBits;edgeCache->s0.degree=3u;
                    edgeCache->s0.prims[0]=p00;edgeCache->s0.prims[1]=p01;
                    edgeCache->s0.prims[2]=p02;edgeCache->s0.prims[3]=p03;
                }
                if(!useDomHi&&exactTop) {
                    edgeCache->s1.valid=true;edgeCache->s1.bound=top.value;
                    edgeCache->s1.pixelBits=pixBits;edgeCache->s1.degree=3u;
                    edgeCache->s1.prims[0]=p10;edgeCache->s1.prims[1]=p11;
                    edgeCache->s1.prims[2]=p12;edgeCache->s1.prims[3]=p13;
                }
            }
            const Ball dx=pixel-reference;
            const Ball off2=dx*dx;
            const Ball off3=off2*dx;
            const Ball d0=p00-p10;
            const Ball d1=sp1*(p01-p11);
            const Ball d2=sp2*(p02-p12);
            const Ball d3=sp3*(p03-p13);
            const Ball v0=mulPosExact(d0,sigmaD);
            const Ball v1=mulPosExact(dx*d0+d1,sigmaD);
            const Ball v2=mulPosExact(off2*d0+mulInt(dx*d1,2u)+d2,sigmaD);
            const Ball v3=mulPosExact(off3*d0+mulInt(off2*d1,3u)+mulInt(dx*d2,3u)+d3,sigmaD);
            if(edge) {
                ans0=ans0+v0;ans1=ans1+v1;ans2=ans2+v2;ans3=ans3+v3;
            } else {
                ans0=-v0;ans1=-v1;ans2=-v2;ans3=-v3;
            }
        }
        outMid[0]=clampBallToMid(ans0,0.0,spanLim);
        outMid[1]={ans1.value,nextUpPositiveD(ans1.radius)};
        outMid[2]=clampBallToMid(ans2,0.0,std::numeric_limits<double>::infinity());
        outMid[3]={ans3.value,nextUpPositiveD(ans3.radius)};
        return std::isfinite(outMid[0].error)&&ans1.valid()&&std::isfinite(outMid[1].error)&&
            ans2.valid()&&std::isfinite(outMid[2].error)&&ans3.valid()&&std::isfinite(outMid[3].error);
    }
    std::array<Ball,8> answer{};
    const Ball reference=ball(I(anchorL));
    const double negSigma=-sigmaD;
    for(unsigned edge=0;edge<2;++edge){
        const double pixelVal=edge?detectorHigh:detectorLow;
        const std::uint64_t pixBits=gaussianBitsV5(pixelVal);
        const Ball pixel(pixelVal);
        std::array<std::array<Ball,8>,2> primitives{};
        for(unsigned side=0;side<2;++side){
            const bool exSide=side?exactTop:exactBot;
            const Ball& bnd=side?top:bottom;
            auto* cs=edgeCache?(side?&edgeCache->s1:&edgeCache->s0):nullptr;
            if(edge==0&&cs&&exSide&&cs->valid&&cs->degree>=degree&&cs->bound==bnd.value&&cs->pixelBits==pixBits) {
                primitives[side]=cs->prims;
                continue;
            }
            const Ball z=divPosExact(pixel-bnd,sigmaD);
            Ball tail,density;
            fastNormalPair(z,tail,density,work);
            const Ball cdf=z.value<0?tail:Ball(1.0)-tail;
            std::array<Ball,10> zpower{};zpower[0]=Ball(1.0);
            for(unsigned n=1;n<=degree+1;++n)zpower[n]=zpower[n-1]*z;
            std::array<Ball,10> normal{};normal[0]=cdf;normal[1]=-density;
            for(unsigned n=2;n<=degree+1;++n)normal[n]=-zpower[n-1]*density+mulInt(normal[n-2],n-1);
            for(unsigned n=0;n<=degree;++n)primitives[side][n]=divInt(zpower[n+1]*cdf-normal[n+1],n+1);
            if(edge==1&&cs&&exSide) {
                cs->valid=true;cs->bound=bnd.value;cs->pixelBits=pixBits;cs->degree=degree;cs->prims=primitives[side];
            }
        }
        std::array<Ball,8> offset{},spread{},diff{};offset[0]=Ball(1.0);spread[0]=Ball(1.0);
        const Ball dx=pixel-reference;
        for(unsigned n=1;n<=degree;++n){
            offset[n]=offset[n-1]*dx;
            const double sv=spread[n-1].value*negSigma;
            spread[n]={sv,radiusUpper(spread[n-1].radius*sigmaD+centreError(sv))};
        }
        for(unsigned k=0;k<=degree;++k)diff[k]=spread[k]*(primitives[0][k]-primitives[1][k]);
        if(degree==3) {
            const Ball v0=mulPosExact(diff[0],sigmaD);
            const Ball v1=mulPosExact(offset[1]*diff[0]+diff[1],sigmaD);
            const Ball v2=mulPosExact(offset[2]*diff[0]+mulInt(offset[1]*diff[1],2u)+diff[2],sigmaD);
            const Ball v3=mulPosExact(offset[3]*diff[0]+mulInt(offset[2]*diff[1],3u)+mulInt(offset[1]*diff[2],3u)+diff[3],sigmaD);
            if(edge) {
                answer[0]=answer[0]+v0;answer[1]=answer[1]+v1;answer[2]=answer[2]+v2;answer[3]=answer[3]+v3;
            } else {
                answer[0]=-v0;answer[1]=-v1;answer[2]=-v2;answer[3]=-v3;
            }
        } else {
            for(unsigned n=0;n<=degree;++n){
                Ball value;
                for(unsigned k=0;k<=n;++k)value=value+mulInt(offset[n-k]*diff[k],binomial(n,k));
                value=mulPosExact(value,sigmaD);
                answer[n]=edge?answer[n]+value:answer[n]-value;
            }
        }
    }
    outMid[0]=clampBallToMid(answer[0],0.0,spanLim);
    if(!std::isfinite(outMid[0].error))return false;
    for(unsigned n=1;n<=degree;++n) {
        if((n&1u)==0)outMid[n]=clampBallToMid(answer[n],0.0,std::numeric_limits<double>::infinity());
        else outMid[n]={answer[n].value,nextUpPositiveD(answer[n].radius)};
        if(!answer[n].valid()||!std::isfinite(outMid[n].error))return false;
    }
    return true;
#endif
}
bool fastMomentsMidV5(L lowL,L highL,double detectorLow,double detectorHigh,
    double sigmaD,L anchorL,unsigned degree,ColumnEdgeCache* edgeCache,
    std::array<Mid,8>& outMid,Work* work,const ColumnDomPrims* domPrims=nullptr) {
    auto* cache=activeGaussianCacheV5;
    if(!cache)return fastMomentsMidUncachedV5(lowL,highL,detectorLow,detectorHigh,sigmaD,anchorL,degree,edgeCache,outMid,work,domPrims);
    std::array<double,4> values{};
    if(!samePointV5(I(lowL),values[0])||!samePointV5(I(highL),values[1])||
       gaussianBitsV5(sigmaD)!=gaussianBitsV5(cache->policy.psfSigmaRad)||
       anchorL!=.5L*detectorLow+.5L*detectorHigh||
       (anchorL==0&&std::signbit(anchorL)!=std::signbit(.5L*detectorLow+.5L*detectorHigh)))
        return fastMomentsMidUncachedV5(lowL,highL,detectorLow,detectorHigh,sigmaD,anchorL,degree,nullptr,outMid,work,domPrims);
    values[2]=detectorLow;values[3]=detectorHigh;
    GaussianKey key;key.kind=degree;
    for(unsigned i=0;i<4;++i)key.bits[i]=gaussianBitsV5(values[i]);
    if(const auto saved=cache->get(key);saved.fastMid){outMid=*saved.fastMid;return true;}
    if(!fastMomentsMidUncachedV5(lowL,highL,detectorLow,detectorHigh,sigmaD,anchorL,degree,nullptr,outMid,work,domPrims))return false;
    GaussianCache::Entry entry;
    entry.fastMid=std::make_shared<const std::array<Mid,8>>(outMid);
    entry.charge=sizeof(entry)+sizeof(key)+sizeof(outMid)+256;
    cache->put(key,std::move(entry));
    return true;
}
std::array<I,8> fastMomentsUncached(I low,I high,I detectorLow,I detectorHigh,I sigma,I anchor,unsigned degree,Work* work){
#if FLT_EVAL_METHOD != 0
    (void)low;(void)high;(void)detectorLow;(void)detectorHigh;(void)sigma;(void)anchor;(void)degree;(void)work;
    std::array<I,8> refused{};refused.fill(invalid());return refused;
#else
    const Ball scale=ball(sigma),bottom=ball(low),top=ball(high);
    if(degree==0) {
        const Ball p0=ball(detectorLow),p1=ball(detectorHigh);
        const Ball e0=fastGaussianPrimitive((p0-bottom)/scale,work)-fastGaussianPrimitive((p0-top)/scale,work);
        const Ball e1=fastGaussianPrimitive((p1-bottom)/scale,work)-fastGaussianPrimitive((p1-top)/scale,work);
        std::array<I,8> result{};
        result[0]=intersect(interval(scale*(e1-e0)),0,(detectorHigh-detectorLow).hi);
        return result;
    }
    std::array<Ball,8> answer{};
    const Ball reference=ball(anchor);
    for(unsigned edge=0;edge<2;++edge){
        const Ball pixel=ball(edge?detectorHigh:detectorLow);
        std::array<std::array<Ball,8>,2> primitives{};
        for(unsigned side=0;side<2;++side){
            const Ball z=(pixel-(side?top:bottom))/scale;
            Ball tail,density;
            fastNormalPair(z,tail,density,work);
            const Ball cdf=z.value<0?tail:Ball(1.0)-tail;
            std::array<Ball,10> zpower{};zpower[0]=Ball(1);
            for(unsigned n=1;n<=degree+1;++n)zpower[n]=zpower[n-1]*z;
            std::array<Ball,10> normal{};normal[0]=cdf;normal[1]=-density;
            for(unsigned n=2;n<=degree+1;++n)normal[n]=-zpower[n-1]*density+mulInt(normal[n-2],n-1);
            for(unsigned n=0;n<=degree;++n)primitives[side][n]=divInt(zpower[n+1]*cdf-normal[n+1],n+1);
        }
        std::array<Ball,8> offset{},spread{};offset[0]=Ball(1);spread[0]=Ball(1);
        for(unsigned n=1;n<=degree;++n){offset[n]=offset[n-1]*(pixel-reference);spread[n]=spread[n-1]*(-scale);}
        for(unsigned n=0;n<=degree;++n){
            Ball value;
            for(unsigned k=0;k<=n;++k)value=value+mulInt(offset[n-k]*spread[k]*(primitives[0][k]-primitives[1][k]),binomial(n,k));
            value=scale*value;answer[n]=edge?answer[n]+value:answer[n]-value;
        }
    }
    std::array<I,8> result{};for(unsigned n=0;n<=degree;++n)result[n]=interval(answer[n]);
    result[0]=intersect(result[0],0,(detectorHigh-detectorLow).hi);
    for(unsigned n=2;n<=degree;n+=2)result[n]=intersect(result[n],0,infinity);
    return result;
#endif
}

std::array<I,8> fastMoments(I low,I high,I detectorLow,I detectorHigh,I sigma,I anchor,unsigned degree,Work* work) {
    auto* cache=activeGaussianCacheV5;
    std::array<double,4> values{};double scale=0;
    if(!cache||!samePointV5(low,values[0])||!samePointV5(high,values[1])||
       !samePointV5(detectorLow,values[2])||!samePointV5(detectorHigh,values[3])||
       !samePointV5(sigma,scale)||gaussianBitsV5(scale)!=gaussianBitsV5(cache->policy.psfSigmaRad)||
       anchor.lo!=anchor.hi||anchor.lo!=.5L*values[2]+.5L*values[3]||
       (anchor.lo==0&&std::signbit(anchor.lo)!=std::signbit(.5L*values[2]+.5L*values[3])))
        return fastMomentsUncached(low,high,detectorLow,detectorHigh,sigma,anchor,degree,work);
    GaussianKey key;key.kind=degree;
    for(unsigned i=0;i<4;++i)key.bits[i]=gaussianBitsV5(values[i]);
    if(const auto saved=cache->get(key);saved.moments)return *saved.moments;
    const auto result=fastMomentsUncached(low,high,detectorLow,detectorHigh,sigma,anchor,degree,work);
    bool validResult=true;for(unsigned n=0;n<=degree;++n)validResult=validResult&&result[n].valid();
    if(validResult) {
        GaussianCache::Entry value;value.moments=std::make_shared<const std::array<I,8>>(result);
        value.charge=sizeof(value)+sizeof(key)+sizeof(result)+256;cache->put(key,std::move(value));
    }
    return result;
}


I weightedEvenMoment(unsigned n,I width,I sigma,I offset){
    I sum;
    for(unsigned j=0;j<=n;j+=2){
        I central;
        for(unsigned k=0;k<=j;k+=2){
            unsigned gaussian=1;for(unsigned z=1;z<j-k;z+=2)gaussian*=z;
            central=central+I(binomial(j,k)*gaussian)*power(width,k)*power(sigma,j-k)/I((1u<<k)*(k+1));
        }
        sum=sum+I(binomial(n,j))*power(offset,n-j)*central;
    }
    return sum;
}

std::optional<Bounds> exported(I value){
    if(!value.valid())return std::nullopt;
    double low=static_cast<double>(value.lo),high=static_cast<double>(value.hi);
    low=std::nextafter(low,-std::numeric_limits<double>::infinity());high=std::nextafter(high,std::numeric_limits<double>::infinity());
    return Bounds{low,high};
}
} // namespace

struct GaussianMemo::Impl : GaussianCache {
    Impl(const Request& request,std::size_t limit):GaussianCache(request,limit){}
};
GaussianMemo::GaussianMemo(const Request& request,std::size_t capacity)
    :implementation_(std::make_unique<Impl>(request,capacity)){}
GaussianMemo::~GaussianMemo()=default;
GaussianMemoWork GaussianMemo::work() const {return implementation_->work();}

std::array<long double,2> outwardForCalibration(long double x){return {{down(x),up(x)}};}

bool arithmeticAvailable() noexcept {
#if defined(__FAST_MATH__) || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__>0)
    return false;
#endif
#if defined(__SSE__) || defined(_M_X64) || (defined(_M_IX86_FP) && _M_IX86_FP>=1)
    if((_mm_getcsr()&0xe040u)!=0||(_mm_getcsr()&0x1f80u)!=0x1f80u)return false;
#else
    return false;
#endif
#if defined(__GNUC__) && (defined(__i386__) || defined(__x86_64__))
    unsigned short control=0;__asm__ __volatile__("fnstcw %0":"=m"(control));
    if((control&0x0f00u)!=0x0300u||(control&0x003fu)!=0x003fu)return false;
#else
    return false;
#endif
    return std::fegetround()==FE_TONEAREST&&std::numeric_limits<double>::is_iec559&&
        std::numeric_limits<L>::digits>=64&&std::numeric_limits<L>::max_exponent>2*std::numeric_limits<double>::max_exponent&&
        std::numeric_limits<L>::min_exponent<2*(std::numeric_limits<double>::min_exponent-std::numeric_limits<double>::digits);
}
std::optional<Bounds> normalPdfForCalibration(double x){if(!arithmeticAvailable())return std::nullopt;return exported(pdfI(I(x),nullptr));}
std::optional<Bounds> normalCdfForCalibration(double x){if(!arithmeticAvailable())return std::nullopt;return exported(cdfI(I(x),nullptr));}
std::optional<std::array<Bounds,8>> momentsForCalibration(double low,double high,double detectorLow,double detectorHigh,double sigma,double anchor){
    if(!arithmeticAvailable()||!(high>low)||!(detectorHigh>detectorLow)||!(sigma>0))return std::nullopt;
    const auto values=moments(I(low),I(high),I(detectorLow),I(detectorHigh),I(sigma),I(anchor),7,nullptr);
    std::array<Bounds,8> result{};for(unsigned n=0;n<8;++n){const auto value=exported(values[n]);if(!value)return std::nullopt;result[n]=*value;}return result;
}

std::optional<std::array<Bounds,8>> fastMomentsForCalibration(
    double low,double high,double detectorLow,double detectorHigh,double sigma,double anchor){
    if(!arithmeticAvailable()||!(sigma>0)||!(high>=low)||!(detectorHigh>detectorLow))return std::nullopt;
    const auto values=fastMoments(I(low),I(high),I(detectorLow),I(detectorHigh),I(sigma),I(anchor),7,nullptr);
    std::array<Bounds,8> result{};
    for(unsigned n=0;n<8;++n){const auto value=exported(values[n]);if(!value)return std::nullopt;result[n]=*value;}
    return result;
}

struct SharedColGeom {
    struct ColData {
        double pixelLow=0,pixelHigh=0,spanLim=0;
        L anchor=0;
        Ball anchorBall{},xDomBall{};
        Ball dxEdgeB[2]{},off2EdgeB[2]{},off3EdgeB[2]{};
        Ball offEdgeB[2][8]{};
        I xDomain;
        double xDomLoD=0.0,xDomHiD=0.0;
        Ball xDomTanB{};
        BallJet5 anchorTanJet5{},xDomTanJet5{};
        BallJet9 anchorTanJet9{},xDomTanJet9{};
        ColumnDomPrims domPrims{};
        Mid uncutMass0{};
        std::array<Mid,8> uncutMass3{},uncutMass7{};
        bool uncut0Valid=false,uncut3Valid=false,uncut7Valid=false;
    };
    unsigned width=0,height=0;
    std::uint64_t pitchBits=0,sigmaBits=0;
    L left=0,right=0,bottom=0,top=0;
    I pitch,sigma,area;
    double invAreaHiD=0;
    Ball tanBottomB{},tanTopB{};
    I tanLeftRightV5{},tanBottomTopV5{};
    Ball invSigmaPowB[7]{};
    Ball invSigmaB{},inv3B{},sp1B{},sp2B{},sp3B{};
    Ball spB[8]{},invK[8]{};
    double widthHiD=0,mu4HiD=0,mu8HiD=0,farMarginD=0,farErrD=0;
    std::vector<ColData> cols;

    static std::shared_ptr<const SharedColGeom> get(unsigned w,unsigned h,double pitchD,double sigmaD) {
        const std::uint64_t pBits=gaussianBitsV5(pitchD),sBits=gaussianBitsV5(sigmaD);
        static std::mutex cacheMtx;
        static std::vector<std::shared_ptr<const SharedColGeom>> cache;
        {
            std::lock_guard<std::mutex> lock(cacheMtx);
            for(const auto& item:cache) {
                if(item->width==w&&item->height==h&&item->pitchBits==pBits&&item->sigmaBits==sBits)return item;
            }
        }
        auto g=std::make_shared<SharedColGeom>();
        g->width=w;g->height=h;g->pitchBits=pBits;g->sigmaBits=sBits;
        const double margin=9.0*sigmaD;
        g->left=std::max(-1.55,-0.5*w*pitchD-margin);g->right=std::min(1.55,0.5*w*pitchD+margin);
        g->bottom=std::max(-1.55,-0.5*h*pitchD-margin);g->top=std::min(1.55,0.5*h*pitchD+margin);
        g->pitch=I(pitchD);g->sigma=I(sigmaD);g->area=I(pitchD*pitchD);
        g->invAreaHiD=nextUpPositiveD(static_cast<double>(up(1.L/g->area.lo)));
        g->tanBottomB=ballTan(ballFromL(g->bottom));
        g->tanTopB=ballTan(ballFromL(g->top));
        g->tanLeftRightV5=tanIV5({g->left,g->right});
        g->tanBottomTopV5=tanIV5({g->bottom,g->top});
        const Ball sigB(sigmaD);
        Ball sp=sigB;
        for(unsigned k=0u;k<7u;++k) {
            g->invSigmaPowB[k]=Ball(1.0)/sp;
            sp=sp*sigB;
        }
        g->invSigmaB=g->invSigmaPowB[0];
        g->inv3B=Ball(1.0)/Ball(3.0);
        for(unsigned k=0u;k<8u;++k)g->invK[k]=Ball(1.0)/Ball(static_cast<double>(k+1u));
        const double negSigma=-sigmaD;
        g->spB[0]=Ball(1.0);
        for(unsigned k=1u;k<8u;++k) {
            const double sv=g->spB[k-1u].value*negSigma;
            g->spB[k]={sv,radiusUpper(g->spB[k-1u].radius*sigmaD+centreError(sv))};
        }
        g->sp1B=g->spB[1];g->sp2B=g->spB[2];g->sp3B=g->spB[3];
        const double halfSpan=0.5*static_cast<double>(w)*pitchD;
        const I wUpper=I(pitchD)*I(1.L+64.L*lepsilon)+I(64.L*ltiny);
        const I offUpper=I(64.L*depsilon*std::max(1.0,halfSpan));
        const I mu4=weightedEvenMoment(4u,wUpper,g->sigma,offUpper);
        const I mu8=weightedEvenMoment(8u,wUpper,g->sigma,offUpper);
        g->widthHiD=nextUpPositiveD(static_cast<double>(wUpper.hi));
        g->mu4HiD=nextUpPositiveD(static_cast<double>(mu4.hi));
        g->mu8HiD=nextUpPositiveD(static_cast<double>(mu8.hi));
        g->farMarginD=12.0*sigmaD*(1.0+64.0*depsilon);
        g->farErrD=upperPositive<true>((I(pitchD).hi*wUpper.hi*encoded(table::q12).hi)/g->area.lo+ltiny);
        g->cols.resize(w);
        for(unsigned col=0u;col<w;++col) {
            auto& c=g->cols[col];
            c.pixelLow=(col-0.5*w)*pitchD;c.pixelHigh=c.pixelLow+pitchD;
            c.spanLim=static_cast<double>(up(static_cast<L>(c.pixelHigh)-static_cast<L>(c.pixelLow)));
            c.anchor=0.5L*c.pixelLow+0.5L*c.pixelHigh;
            c.anchorBall=ballFromL(c.anchor);
            for(unsigned edge=0u;edge<2u;++edge) {
                const Ball dxS=Ball(edge?c.pixelHigh:c.pixelLow)-c.anchorBall;
                c.offEdgeB[edge][0]=Ball(1.0);
                for(unsigned k=1u;k<8u;++k)c.offEdgeB[edge][k]=c.offEdgeB[edge][k-1u]*dxS;
                c.dxEdgeB[edge]=c.offEdgeB[edge][1];
                c.off2EdgeB[edge]=c.offEdgeB[edge][2];
                c.off3EdgeB[edge]=c.offEdgeB[edge][3];
            }
            c.xDomLoD=std::max(static_cast<double>(g->left),c.pixelLow-margin);
            c.xDomHiD=std::min(static_cast<double>(g->right),c.pixelHigh+margin);
            c.xDomain={static_cast<L>(c.xDomLoD),static_cast<L>(c.xDomHiD)};
            c.xDomBall=ball(c.xDomain);
            c.xDomTanB=ballTan(c.xDomBall);
            c.anchorTanJet9=bjTanVar9(c.anchorBall);
            c.xDomTanJet9=bjTanVar9(c.xDomBall);
            for(unsigned k=0u;k<=4u;++k){c.anchorTanJet5[k]=c.anchorTanJet9[k];c.xDomTanJet5[k]=c.xDomTanJet9[k];}
            initColumnDomPrimsV5(c.domPrims,c.xDomain.lo,c.xDomain.hi,c.pixelLow,c.pixelHigh,sigmaD);
            bool u3Ok=false;
#if FSIM_CONIC_HAS_AVX2
            if(conicHasAvx2Fma())
                u3Ok=combineMomentsDeg3Avx2(c.pixelLow,c.pixelHigh,sigmaD,c.anchorBall,c.spanLim,
                    c.domPrims.loPrims3,c.domPrims.hiPrims3,c.uncutMass3);
            else
#endif
                u3Ok=fastMomentsMidUncachedV5(c.xDomain.lo,c.xDomain.hi,c.pixelLow,c.pixelHigh,
                    sigmaD,c.anchor,3,nullptr,c.uncutMass3,nullptr,&c.domPrims);
            if(u3Ok) {
                c.uncutMass0=c.uncutMass3[0];
                c.uncut0Valid=true;
                c.uncut3Valid=true;
            } else {
                std::array<Mid,8> m0{};
                if(fastMomentsMidUncachedV5(c.xDomain.lo,c.xDomain.hi,c.pixelLow,c.pixelHigh,
                    sigmaD,c.anchor,0,nullptr,m0,nullptr,&c.domPrims)) {
                    c.uncutMass0=m0[0];c.uncut0Valid=true;
                }
            }
            c.uncut7Valid=fastMomentsMidUncachedV5(c.xDomain.lo,c.xDomain.hi,c.pixelLow,c.pixelHigh,
                sigmaD,c.anchor,7,nullptr,c.uncutMass7,nullptr);
        }
        {
            std::lock_guard<std::mutex> lock(cacheMtx);
            for(const auto& item:cache) {
                if(item->width==w&&item->height==h&&item->pitchBits==pBits&&item->sigmaBits==sBits)return item;
            }
            if(cache.size()>=16u)cache.erase(cache.begin());
            cache.push_back(g);
        }
        return g;
    }
};

struct SlabPool {
    struct Block {
        std::size_t count=0;
        std::unique_ptr<double[]> mem;
    };
    std::mutex mtx;
    std::vector<Block> deg7List;
    std::vector<Block> otherList;
    static std::atomic<bool>& aliveFlag() noexcept {
        static std::atomic<bool> flag{false};
        return flag;
    }
    static bool isAlive() noexcept {
        return aliveFlag().load(std::memory_order_acquire);
    }
    SlabPool() { aliveFlag().store(true,std::memory_order_release); }
    ~SlabPool() { aliveFlag().store(false,std::memory_order_release); }
    static SlabPool& instance() {
        static SlabPool pool;
        return pool;
    }
    std::unique_ptr<double[]> acquire(std::size_t n) {
        std::lock_guard<std::mutex> lock(mtx);
        if(n==13u*128u&&!deg7List.empty()) {
            auto p=std::move(deg7List.back().mem);
            deg7List.pop_back();
            return p;
        }
        for(std::size_t i=otherList.size();i>0u;--i) {
            if(otherList[i-1u].count==n) {
                auto p=std::move(otherList[i-1u].mem);
                otherList[i-1u]=std::move(otherList.back());
                otherList.pop_back();
                return p;
            }
        }
        return std::unique_ptr<double[]>(new double[n]);
    }
    void release(std::unique_ptr<double[]> mem,std::size_t n) noexcept {
        if(!mem||n==0u)return;
        try {
            std::lock_guard<std::mutex> lock(mtx);
            if(n==13u*128u) {
                if(deg7List.size()<512u)deg7List.push_back({n,std::move(mem)});
            } else if(otherList.size()<256u) {
                otherList.push_back({n,std::move(mem)});
            }
        } catch(...) {}
    }
};

struct Bank::Impl {
    Request signature;
    std::shared_ptr<const SharedColGeom> sharedGeom;
    Geometry geometry;
    GeometryBall geomBall;
    Ball tanBottomB,tanTopB;
    Ball invSigmaPowB[7];
    Ball invSigmaB,inv3B,sp1B,sp2B,sp3B;
    Ball spB[8],invK[8];
    double widthHiD=0,mu4HiD=0,mu8HiD=0,farMarginD=0,farErrD=0;
    L left=0,right=0,bottom=0,top=0;
    I pitch,sigma,area;
    double invAreaHiD=0;
    std::size_t flatSlabCount=0;
    ~Impl() {
        if(flatSlabMem&&flatSlabCount>0u&&SlabPool::isAlive())SlabPool::instance().release(std::move(flatSlabMem),flatSlabCount);
    }
    struct Column {
        enum class Mask {Unknown,Sky,Ground,Horizon};
        struct PreHoriz {double value=0,absSum=0,errSum=0;};
        struct Deg3Slab {
            unsigned h=0;
            std::unique_ptr<double[]> mem; // owned when external view is not used
            double* c0v=nullptr;
            double* c1v=nullptr;
            double* c2v=nullptr;
            double* c3v=nullptr;
            double* uncutVal3=nullptr;
            double* c0e=nullptr;
            double* c1e=nullptr;
            double* c2e=nullptr;
            double* c3e=nullptr;
            double* remainder4=nullptr;
            double* rLast4=nullptr;
            double* uncutAbs3=nullptr;
            double* uncutErr3=nullptr;
            double* uncutZeroField3=nullptr;
            Deg3Slab()=default;
            void bind(double* p,unsigned height) noexcept {
                h=height;
                c0v=p; p+=h; c1v=p; p+=h; c2v=p; p+=h; c3v=p; p+=h; uncutVal3=p; p+=h;
                c0e=p; p+=h; c1e=p; p+=h; c2e=p; p+=h; c3e=p; p+=h; remainder4=p; p+=h; rLast4=p; p+=h;
                uncutAbs3=p; p+=h; uncutErr3=p; p+=h; uncutZeroField3=p;
            }
            explicit Deg3Slab(unsigned height) : h(height), mem(new double[14u*height]) {
                bind(mem.get(),height);
            }
            inline Mid coeff3(unsigned row,unsigned k) const noexcept {
                switch(k) {
                    case 0u: return {c0v[row],c0e[row]};
                    case 1u: return {c1v[row],c1e[row]};
                    case 2u: return {c2v[row],c2e[row]};
                    default: return {c3v[row],c3e[row]};
                }
            }
            inline void setCoeff3(unsigned row,unsigned k,Mid m) noexcept {
                switch(k) {
                    case 0u: c0v[row]=m.value;c0e[row]=m.error;break;
                    case 1u: c1v[row]=m.value;c1e[row]=m.error;break;
                    case 2u: c2v[row]=m.value;c2e[row]=m.error;break;
                    default: c3v[row]=m.value;c3e[row]=m.error;break;
                }
            }
        };
        struct Deg7Slab {
            unsigned h=0;
            std::unique_ptr<double[]> mem;
            double* c4v=nullptr;
            double* c5v=nullptr;
            double* c6v=nullptr;
            double* c7v=nullptr;
            double* c4e=nullptr;
            double* c5e=nullptr;
            double* c6e=nullptr;
            double* c7e=nullptr;
            double* rem8=nullptr;
            double* uncutVal7=nullptr;
            double* uncutAbs7=nullptr;
            double* uncutErr7=nullptr;
            double* uncutZeroField7=nullptr;
            explicit Deg7Slab(unsigned height) : h(height), mem(SlabPool::instance().acquire(13u*height)) {
                double* p=mem.get();
                c4v=p; p+=h; c5v=p; p+=h; c6v=p; p+=h; c7v=p; p+=h;
                c4e=p; p+=h; c5e=p; p+=h; c6e=p; p+=h; c7e=p; p+=h;
                rem8=p; p+=h;
                uncutVal7=p; p+=h; uncutAbs7=p; p+=h; uncutErr7=p; p+=h; uncutZeroField7=p;
            }
            ~Deg7Slab() {
                if(mem&&h>0u&&SlabPool::isAlive())SlabPool::instance().release(std::move(mem),13u*h);
            }
            inline Mid coeff7(unsigned row,unsigned k4) const noexcept {
                switch(k4) {
                    case 0u: return {c4v[row],c4e[row]};
                    case 1u: return {c5v[row],c5e[row]};
                    case 2u: return {c6v[row],c6e[row]};
                    default: return {c7v[row],c7e[row]};
                }
            }
            inline void setCoeff7(unsigned row,unsigned k4,Mid m) noexcept {
                switch(k4) {
                    case 0u: c4v[row]=m.value;c4e[row]=m.error;break;
                    case 1u: c5v[row]=m.value;c5e[row]=m.error;break;
                    case 2u: c6v[row]=m.value;c6e[row]=m.error;break;
                    default: c7v[row]=m.value;c7e[row]=m.error;break;
                }
            }
        };
        Mask mask=Mask::Unknown;
        unsigned degree=0;
        double pixelLow=0,pixelHigh=0,spanLim=0;
        L anchor=0;
        Ball anchorBall{},xDomBall{};
        Ball dxEdgeB[2]{},off2EdgeB[2]{},off3EdgeB[2]{};
        Ball offEdgeB[2][8]{};
        I xDomain,horizonRange;
        double xDomLoD=0.0,xDomHiD=0.0,horLoD=0.0,horHiD=0.0;
        double hAnchorLo=0.0,hAnchorHi=0.0,hSlopeLo=0.0,hSlopeHi=0.0;
        bool mvtReady=false;
        Deg3Slab* slab=nullptr;
        std::unique_ptr<Deg3Slab> ownedSlab;
        std::unique_ptr<Deg7Slab> slab7;
        inline Mid coeffAt(unsigned row,unsigned k) const noexcept {
            return k<4u?slab->coeff3(row,k):slab7->coeff7(row,k-4u);
        }
        inline bool mvtHorizonBoundsD(double x0d,double x1d,double& outLo,double& outHi) const noexcept {
            if(!mvtReady)return false;
            const double anc=anchorBall.value;
            const double aErr=anchorBall.radius;
            const double pad0=4.0*depsilon*(std::abs(x0d)+std::abs(anc))+aErr+8.0*dtiny;
            const double pad1=4.0*depsilon*(std::abs(x1d)+std::abs(anc))+aErr+8.0*dtiny;
            const double dxLo=(x0d-anc)-pad0,dxHi=(x1d-anc)+pad1;
            const double p0=hSlopeLo*dxLo,p1=hSlopeLo*dxHi,p2=hSlopeHi*dxLo,p3=hSlopeHi*dxHi;
            const double loP=std::min(std::min(p0,p1),std::min(p2,p3));
            const double hiP=std::max(std::max(p0,p1),std::max(p2,p3));
            const double maxMag=std::max(std::abs(hAnchorLo),std::abs(hAnchorHi))+std::max(std::abs(loP),std::abs(hiP));
            const double padH=16.0*depsilon*maxMag+64.0*dtiny;
            outLo=hAnchorLo+loP-padH;
            outHi=hAnchorHi+hiP+padH;
            return std::isfinite(outLo)&&std::isfinite(outHi)&&outLo<=outHi;
        }
        inline bool mvtHorizonBounds(L x0,L x1,double& outLo,double& outHi) const noexcept {
            return mvtHorizonBoundsD(static_cast<double>(x0),static_cast<double>(x1),outLo,outHi);
        }
        bool uncut0Valid=false,uncut3Valid=false,uncut7Valid=false,deg3SoaReady=false,deg7SoaReady=false;
        Mid uncutMass0{};
        std::array<Mid,8> uncutMass3{},uncutMass7{};
        // Precomputed SoA degree-3 & degree-7 uncut tables & row band bounds.
        unsigned groundRowEnd=0,skyRowBegin=0;
        bool uncutZeroAllOk=false,uncutZeroAllOk7=false,skyZeroOk=false;
        double uncutZeroMaxBound=0.0,uncutZeroMaxBound7=0.0,skyZeroBound=0.0;
        double groundC0MaxErr=0.0,groundFarErr=0.0;
        double hMaxC0v=0.0,hMaxC0e=0.0,hMaxC1v=0.0,hMaxC1e=0.0;
        double hMaxC2v=0.0,hMaxC2e=0.0,hMaxC3v=0.0,hMaxC3e=0.0,hMaxRem4=0.0,hMaxRLast4=0.0;
        double allMaxC0v=0.0,allMaxC0e=0.0,allMaxRem4=0.0;
        double uMaxAbs3=0.0,uMaxErr3=0.0;
        double hMaxC4v=0.0,hMaxC4e=0.0,hMaxC5v=0.0,hMaxC5e=0.0;
        double hMaxC6v=0.0,hMaxC6e=0.0,hMaxC7v=0.0,hMaxC7e=0.0,allMaxRem8=0.0;
        double uMaxAbs7=0.0,uMaxErr7=0.0;
        std::uint64_t deg3FailMaskLo=0u,deg3FailMaskHi=0u;
        inline bool colDeg3MustFail(unsigned r0,unsigned r1) const noexcept {
            if((deg3FailMaskLo|deg3FailMaskHi)==0u||r0>=r1)return false;
            if(r0<64u) {
                const unsigned e0=r1<64u?r1:64u;
                const unsigned len=e0-r0;
                const std::uint64_t m=(len>=64u)?~0ull:(((1ull<<len)-1ull)<<r0);
                if((deg3FailMaskLo&m)!=0u)return true;
            }
            if(r1>64u) {
                const unsigned s1=r0>64u?(r0-64u):0u;
                const unsigned e1=r1<128u?(r1-64u):64u;
                if(e1>s1) {
                    const unsigned len=e1-s1;
                    const std::uint64_t m=(len>=64u)?~0ull:(((1ull<<len)-1ull)<<s1);
                    if((deg3FailMaskHi&m)!=0u)return true;
                }
            }
            return false;
        }
        ColumnDomPrims domPrims{};
    };
    mutable std::vector<Column> columns;
    mutable std::unique_ptr<double[]> flatSlabMem;
    mutable std::vector<Column::Deg3Slab> slabViews;

    Column::Deg3Slab& ensureSlab(unsigned index) const {
        auto& column=columns[index];
        if(column.slab)return *column.slab;
        if(flatSlabMem&&index<slabViews.size()) {
            column.slab=&slabViews[index];
            return *column.slab;
        }
        column.ownedSlab=std::make_unique<Column::Deg3Slab>(signature.height);
        column.slab=column.ownedSlab.get();
        return *column.slab;
    }
    Column::Deg7Slab& ensureSlab7(unsigned index) const {
        auto& column=columns[index];
        if(!column.slab7)column.slab7=std::make_unique<Column::Deg7Slab>(signature.height);
        return *column.slab7;
    }

    enum class Publication : unsigned char { Pending=0, Building=1, Ready=2, Refused=3 };
    struct PublishedDegree {
        std::atomic<Publication> state{Publication::Pending};
    };
    struct alignas(64) SharedColumn {
        PublishedDegree degree3,degree7;
    };
    std::unique_ptr<SharedColumn[]> sharedColumns;

    bool colHasDeg3FailHint(unsigned index) const noexcept {
        if(sharedColumns&&sharedColumns[index].degree3.state.load(std::memory_order_acquire)!=Publication::Ready)return false;
        const auto& c=columns[index];
        return c.mask==Column::Mask::Horizon&&((c.deg3FailMaskLo|c.deg3FailMaskHi)!=0u);
    }

    inline bool ensureFast(unsigned index,unsigned degree,Work* work) const {
        if(sharedColumns) {
            const auto& pub=(degree==3u)?sharedColumns[index].degree3:sharedColumns[index].degree7;
            if(pub.state.load(std::memory_order_acquire)==Publication::Ready)return true;
        }
        return ensure(index,degree,work);
    }

    bool ensure(unsigned index,unsigned degree,Work* work) const {
        if(!sharedColumns)return buildColumn(index,degree,work);
        auto& shared=sharedColumns[index];
        if(degree==7&&!ensure(index,3,work))return false;
        auto& publication=degree==3?shared.degree3:shared.degree7;
        auto state=publication.state.load(std::memory_order_acquire);
        if(state==Publication::Pending) {
            Publication expected=Publication::Pending;
            if(publication.state.compare_exchange_strong(expected,Publication::Building,
                std::memory_order_acq_rel,std::memory_order_acquire)) {
                try {
                    const bool accepted=buildColumn(index,degree,work);
                    state=accepted?Publication::Ready:Publication::Refused;
                    publication.state.store(state,std::memory_order_release);
                } catch(...) {
                    publication.state.store(Publication::Refused,std::memory_order_release);
                    throw;
                }
            } else {
                state=expected;
            }
        }
        if(state==Publication::Building) {
            unsigned spin=0u;
            while((state=publication.state.load(std::memory_order_acquire))==Publication::Building) {
                if(spin<2048u) {
                    ++spin;
#if defined(__SSE__) || defined(_M_X64) || (defined(_M_IX86_FP) && _M_IX86_FP>=1)
                    _mm_pause();
#endif
                } else {
                    std::this_thread::yield();
                }
            }
        }
        return state==Publication::Ready;
    }

    bool buildColumnDeg3BallV5(unsigned index) const noexcept {
#if FLT_EVAL_METHOD != 0
        (void)index;
        return false;
#else
        auto& column=columns[index];
        const auto* cgCol=sharedGeom?&sharedGeom->cols[index]:nullptr;
        const double sigmaD=signature.psfSigmaRad,pitchD=signature.pixelPitchRad;
        if(column.mask==Column::Mask::Unknown) {
            const Ball xx=cgCol?cgCol->xDomTanB:ballTan(column.xDomBall);
            const Ball lowB=geomBall.level(xx,tanBottomB);
            const Ball highB=geomBall.level(xx,tanTopB);
            if(!lowB.valid()||!highB.valid())return false;
            const double hLo=ballLoD(geomBall.h),hHi=ballHiD(geomBall.h);
            if(ballLoD(lowB)>=hHi){column.mask=Column::Mask::Sky;return true;}
            if(ballHiD(highB)<hLo) {
                column.mask=Column::Mask::Ground;
                if(cgCol) {
                    column.domPrims=cgCol->domPrims;
                    column.uncutMass0=cgCol->uncutMass0;
                    column.uncut0Valid=cgCol->uncut0Valid;
                } else {
                    initColumnDomPrimsV5(column.domPrims,column.xDomain.lo,column.xDomain.hi,
                        column.pixelLow,column.pixelHigh,sigmaD);
                    std::array<Mid,8> m0{};
                    if(fastMomentsMidUncachedV5(column.xDomain.lo,column.xDomain.hi,column.pixelLow,column.pixelHigh,
                        sigmaD,column.anchor,0,nullptr,m0,nullptr,&column.domPrims)) {
                        column.uncutMass0=m0[0];column.uncut0Valid=true;
                    }
                }
                return true;
            }
            if(!(ballHiD(lowB)<hLo&&ballLoD(highB)>hHi))return false;
            column.mask=Column::Mask::Horizon;
        }
        const BallJet5 pointB=cgCol?geomBall.horizonDeg4FromTan(cgCol->anchorTanJet5):geomBall.horizonDeg4(column.anchorBall);
        const BallJet5 rangeB=cgCol?geomBall.horizonDeg4FromTan(cgCol->xDomTanJet5):geomBall.horizonDeg4(column.xDomBall);
        if(!bjValid5(pointB)||!bjValid5(rangeB))return false;
        const double rLo=ballLoD(rangeB[0]),rHi=ballHiD(rangeB[0]);
        if(rLo<static_cast<double>(bottom)||rHi>static_cast<double>(top))return false;

        BallJet5 pDelta=pointB;pDelta[0]=Ball(0.0);
        BallJet5 rDelta=rangeB;rDelta[0]=Ball(0.0);
        BallJet5 pTerm=bjConst5(Ball(1.0)),rTerm=bjConst5(Ball(1.0));
        BallJet5 pointTermsB[5]{},rangeTermsB[5]{};
        for(unsigned n=1u;n<=4u;++n) {
            pTerm=bjTimes5(pTerm,pDelta);
            rTerm=bjTimes5(rTerm,rDelta);
            if(!bjValid5(pTerm)||!bjValid5(rTerm))return false;
            pointTermsB[n]=pTerm;rangeTermsB[n]=rTerm;
        }

        auto& slab=ensureSlab(index);
        static const Ball pdfAtZeroB=[]() noexcept {
            Ball q0,p0;fastNormalPair(Ball(0.0),q0,p0,nullptr);return p0;
        }();
        struct EdgeBall {
            Ball z,prim,qLo,qHi,cdf;
            double zLo=0.0,zHi=0.0;
            Ball dDens[3]{};
        };
        const auto computeEdgeB=[&](Ball h0B,double yEdge,bool needPrim,EdgeBall& out) noexcept -> bool {
            out.z=divPosExact(h0B-Ball(yEdge),sigmaD);
            if(!out.z.valid())return false;
            out.zLo=ballLoD(out.z);out.zHi=ballHiD(out.z);
            Ball pdf;
            if(out.z.radius<=1e-12&&!(out.zLo<0.0&&out.zHi>0.0)) {
                Ball qB,pB;
                fastNormalPair(out.z,qB,pB,nullptr);
                if(!qB.valid()||!pB.valid())return false;
                const Ball qCl=ballFromBoundsD(std::max(0.0,ballLoD(qB)),std::min(0.5,ballHiD(qB)));
                pdf=ballFromBoundsD(std::max(0.0,ballLoD(pB)),std::min(0.4,ballHiD(pB)));
                if(!qCl.valid()||!pdf.valid())return false;
                out.qLo=qCl;out.qHi=qCl;
                out.cdf=(out.zHi<=0.0)?qCl:(Ball(1.0)-qCl);
                if(needPrim) {
                    const Ball pPrim=out.z.value>=0.0?(out.z+(-out.z*qB+pB)):(out.z*qB+pB);
                    if(!pPrim.valid())return false;
                    const double pLo=std::max(0.0,ballLoD(pPrim)),pHi=ballHiD(pPrim);
                    out.prim=ballFromBoundsD(pLo,std::max(pLo,pHi));
                    if(!out.prim.valid())return false;
                }
            } else {
                Ball qLo,pLo,qHi,pHi;
                fastNormalPair(Ball(out.zLo),qLo,pLo,nullptr);
                fastNormalPair(Ball(out.zHi),qHi,pHi,nullptr);
                if(!qLo.valid()||!pLo.valid()||!qHi.valid()||!pHi.valid())return false;
                out.qLo=ballFromBoundsD(std::max(0.0,ballLoD(qLo)),std::min(0.5,ballHiD(qLo)));
                out.qHi=ballFromBoundsD(std::max(0.0,ballLoD(qHi)),std::min(0.5,ballHiD(qHi)));
                const Ball cLo=(out.zLo<0.0)?out.qLo:(Ball(1.0)-out.qLo);
                const Ball cHi=(out.zHi<0.0)?out.qHi:(Ball(1.0)-out.qHi);
                out.cdf=ballFromBoundsD(std::max(0.0,ballLoD(cLo)),std::min(1.0,ballHiD(cHi)));
                const double absLo=std::abs(out.zLo),absHi=std::abs(out.zHi);
                const Ball pMinB=(absLo>=absHi)?pLo:pHi;
                const Ball pMaxB=(out.zLo<=0.0&&out.zHi>=0.0)?pdfAtZeroB:((absLo<=absHi)?pLo:pHi);
                pdf=ballFromBoundsD(std::max(0.0,ballLoD(pMinB)),std::min(0.4,ballHiD(pMaxB)));
                if(!out.cdf.valid()||!pdf.valid())return false;
                if(needPrim) {
                    const auto ptPrim=[](double xv,Ball qv,Ball pv) noexcept -> Ball {
                        const Ball bx(xv);
                        const Ball tail=xv>0.0?(-bx*qv+pv):(bx*qv+pv);
                        const double tLo=std::max(0.0,ballLoD(tail)),tHi=std::max(tLo,ballHiD(tail));
                        const Ball tc=ballFromBoundsD(tLo,tHi);
                        return xv>0.0?(bx+tc):tc;
                    };
                    const Ball prLo=ptPrim(out.zLo,out.qLo,pLo);
                    const Ball prHi=ptPrim(out.zHi,out.qHi,pHi);
                    out.prim=ballFromBoundsD(std::max(0.0,ballLoD(prLo)),ballHiD(prHi));
                    if(!out.prim.valid())return false;
                }
            }
            out.dDens[0]=pdf;
            out.dDens[1]=-(out.z*pdf);
            out.dDens[2]=(ballSquare(out.z)-Ball(1.0))*pdf;
            return out.dDens[1].valid()&&out.dDens[2].valid();
        };
        const auto fastCdfDiffB=[](const EdgeBall& hiE,const EdgeBall& loE) noexcept -> Ball {
            Ball val;
            if(loE.zLo>=0.0) {
                const Ball qLow=ballFromBoundsD(ballLoD(loE.qHi),ballHiD(loE.qLo));
                const Ball qHigh=ballFromBoundsD(ballLoD(hiE.qHi),ballHiD(hiE.qLo));
                val=qLow-qHigh;
            } else if(hiE.zHi<=0.0) {
                const Ball qNegHigh=ballFromBoundsD(ballLoD(hiE.qLo),ballHiD(hiE.qHi));
                const Ball qNegLow=ballFromBoundsD(ballLoD(loE.qLo),ballHiD(loE.qHi));
                val=qNegHigh-qNegLow;
            } else {
                val=hiE.cdf-loE.cdf;
            }
            if(!val.valid())return badBall();
            const double lo=std::max(0.0,ballLoD(val)),hi=std::min(1.0,ballHiD(val));
            if(!(lo<=hi))return badBall();
            return ballFromBoundsD(lo,hi);
        };

        const double skySkipY=rHi+farMarginD;
        const double groundSkipY=rLo-farMarginD;
        column.groundRowEnd=0u;column.skyRowBegin=signature.height;
        bool hasPrevEdge=false;double prevEdgeY=0.0;
        EdgeBall pPrev{},pCurr{},rPrev{},rCurr{};
        static constexpr unsigned kFact[5]={1u,1u,2u,6u,24u};
        for(unsigned row=0u;row<signature.height;++row) {
            const double low=(static_cast<double>(row)-0.5*signature.height)*pitchD,high=low+pitchD;
            if(low>=skySkipY) {
                if(column.skyRowBegin==signature.height)column.skyRowBegin=row;
                slab.c0v[row]=0.0;slab.c0e[row]=0.0;slab.c1v[row]=0.0;slab.c1e[row]=0.0;
                slab.c2v[row]=0.0;slab.c2e[row]=0.0;slab.c3v[row]=0.0;slab.c3e[row]=0.0;
                slab.remainder4[row]=farErrD;
                slab.rLast4[row]=0.0;
                hasPrevEdge=false;
                continue;
            }
            if(high<=groundSkipY) {
                column.groundRowEnd=row+1u;
                const Ball span=Ball(high)-Ball(low);
                slab.c0v[row]=span.value;slab.c0e[row]=nextUpPositiveD(span.radius);
                slab.c1v[row]=0.0;slab.c1e[row]=0.0;slab.c2v[row]=0.0;slab.c2e[row]=0.0;
                slab.c3v[row]=0.0;slab.c3e[row]=0.0;
                slab.remainder4[row]=farErrD;
                slab.rLast4[row]=0.0;
                hasPrevEdge=false;
                continue;
            }
            if(!hasPrevEdge||low!=prevEdgeY) {
                if(!computeEdgeB(pointB[0],low,true,pPrev)||!computeEdgeB(rangeB[0],low,false,rPrev))return false;
            }
            if(!computeEdgeB(pointB[0],high,true,pCurr)||!computeEdgeB(rangeB[0],high,false,rCurr))return false;
            Ball pDeriv[5]{},rDeriv[5]{};
            {
                const Ball raw0=mulPosExact(pPrev.prim-pCurr.prim,sigmaD);
                if(!raw0.valid())return false;
                const double spanHi=ballHiD(Ball(high)-Ball(low));
                const double lo0=std::max(0.0,ballLoD(raw0)),hi0=std::min(spanHi,ballHiD(raw0));
                if(!(lo0<=hi0))return false;
                pDeriv[0]=ballFromBoundsD(lo0,hi0);
            }
            pDeriv[1]=fastCdfDiffB(pPrev,pCurr);
            rDeriv[1]=fastCdfDiffB(rPrev,rCurr);
            if(!pDeriv[1].valid()||!rDeriv[1].valid())return false;
            for(unsigned n=2u;n<=4u;++n) {
                pDeriv[n]=(pPrev.dDens[n-2u]-pCurr.dDens[n-2u])*invSigmaPowB[n-2u];
                rDeriv[n]=(rPrev.dDens[n-2u]-rCurr.dDens[n-2u])*invSigmaPowB[n-2u];
                if(!pDeriv[n].valid()||!rDeriv[n].valid())return false;
            }
            Ball pScaled[5]{},rScaled[5]{};
            for(unsigned n=1u;n<=4u;++n) {
                pScaled[n]=divInt(pDeriv[n],kFact[n]);
                rScaled[n]=divInt(rDeriv[n],kFact[n]);
                if(!pScaled[n].valid()||!rScaled[n].valid())return false;
            }
            const Ball c0=pDeriv[0];
            const Ball c1=pointTermsB[1][1]*pScaled[1];
            const Ball c2=pointTermsB[1][2]*pScaled[1]+pointTermsB[2][2]*pScaled[2];
            const Ball c3=pointTermsB[1][3]*pScaled[1]+pointTermsB[2][3]*pScaled[2]+pointTermsB[3][3]*pScaled[3];
            if(!c0.valid()||!c1.valid()||!c2.valid()||!c3.valid())return false;
            slab.c0v[row]=c0.value;slab.c0e[row]=nextUpPositiveD(c0.radius);
            slab.c1v[row]=c1.value;slab.c1e[row]=nextUpPositiveD(c1.radius);
            slab.c2v[row]=c2.value;slab.c2e[row]=nextUpPositiveD(c2.radius);
            slab.c3v[row]=c3.value;slab.c3e[row]=nextUpPositiveD(c3.radius);
            const Ball rLast=rangeTermsB[1][4]*rScaled[1]+rangeTermsB[2][4]*rScaled[2]+
                             rangeTermsB[3][4]*rScaled[3]+rangeTermsB[4][4]*rScaled[4];
            if(!rLast.valid())return false;
            const double rLastAbsArea=upperPositiveD<32>((std::abs(rLast.value)+rLast.radius)*invAreaHiD);
            const double rem=upperPositiveD<64>((std::abs(rLast.value)+rLast.radius)*widthHiD*mu4HiD*invAreaHiD);
            if(!std::isfinite(rem)||!std::isfinite(rLastAbsArea))return false;
            if(rem>fieldBudget) {
                const double rLastLo=std::max(0.0,std::abs(rLast.value)-rLast.radius);
                const double remMin=rLastLo*(widthHiD*0.999)*(mu4HiD*0.999)*(invAreaHiD*0.999);
                if(remMin<=fieldBudget)return false;
            }
            slab.remainder4[row]=rem;
            slab.rLast4[row]=rLastAbsArea;
            pPrev=pCurr;rPrev=rCurr;prevEdgeY=high;hasPrevEdge=true;
        }
        column.horizonRange=interval(rangeB[0]);
        column.horLoD=rLo;column.horHiD=rHi;
        const double aLo=ballLoD(pointB[0]),aHi=ballHiD(pointB[0]);
        const double sLo=ballLoD(rangeB[1]),sHi=ballHiD(rangeB[1]);
        if(std::isfinite(aLo)&&std::isfinite(aHi)&&std::isfinite(sLo)&&std::isfinite(sHi)) {
            column.hAnchorLo=aLo;column.hAnchorHi=aHi;column.hSlopeLo=sLo;column.hSlopeHi=sHi;
            column.mvtReady=true;
        }
        return true;
#endif
    }

    bool buildColumnDeg7BallV5(unsigned index) const noexcept {
#if FLT_EVAL_METHOD != 0
        (void)index;
        return false;
#else
        auto& column=columns[index];
        if(column.mask!=Column::Mask::Horizon||column.degree<3u||!column.slab)return false;
        const auto* cgCol=sharedGeom?&sharedGeom->cols[index]:nullptr;
        if(!cgCol)return false;
        const double sigmaD=signature.psfSigmaRad,pitchD=signature.pixelPitchRad;
        const BallJet9 pointB=geomBall.horizonDeg8FromTan(cgCol->anchorTanJet9);
        const BallJet9 rangeB=geomBall.horizonDeg8FromTan(cgCol->xDomTanJet9);
        if(!bjValid9(pointB)||!bjValid9(rangeB))return false;
        const double rLo=ballLoD(rangeB[0]),rHi=ballHiD(rangeB[0]);
        if(rLo<static_cast<double>(bottom)||rHi>static_cast<double>(top))return false;

        BallJet9 pDelta=pointB;pDelta[0]=Ball(0.0);
        BallJet9 rDelta=rangeB;rDelta[0]=Ball(0.0);
        BallJet9 pTerm=bjConst9(Ball(1.0)),rTerm=bjConst9(Ball(1.0));
        BallJet9 pointTermsB[9]{},rangeTermsB[9]{};
        for(unsigned n=1u;n<=8u;++n) {
            pTerm=bjTimes9(pTerm,pDelta);
            rTerm=bjTimes9(rTerm,rDelta);
            if(!bjValid9(pTerm)||!bjValid9(rTerm))return false;
            pointTermsB[n]=pTerm;rangeTermsB[n]=rTerm;
        }

        auto& s7=ensureSlab7(index);
        static const Ball pdfAtZeroB=[]() noexcept {
            Ball q0,p0;fastNormalPair(Ball(0.0),q0,p0,nullptr);return p0;
        }();
        struct EdgeBall7 {
            Ball z,qLo,qHi,cdf;
            double zLo=0.0,zHi=0.0;
            Ball dDens[7]{};
        };
        const auto computeEdge7=[&](Ball h0B,double yEdge,EdgeBall7& out) noexcept -> bool {
            out.z=divPosExact(h0B-Ball(yEdge),sigmaD);
            if(!out.z.valid())return false;
            out.zLo=ballLoD(out.z);out.zHi=ballHiD(out.z);
            Ball pdf;
            if(out.z.radius<=1e-12&&!(out.zLo<0.0&&out.zHi>0.0)) {
                Ball qB,pB;
                fastNormalPair(out.z,qB,pB,nullptr);
                if(!qB.valid()||!pB.valid())return false;
                const Ball qCl=ballFromBoundsD(std::max(0.0,ballLoD(qB)),std::min(0.5,ballHiD(qB)));
                pdf=ballFromBoundsD(std::max(0.0,ballLoD(pB)),std::min(0.4,ballHiD(pB)));
                if(!qCl.valid()||!pdf.valid())return false;
                out.qLo=qCl;out.qHi=qCl;
                out.cdf=(out.zHi<=0.0)?qCl:(Ball(1.0)-qCl);
            } else {
                Ball qLo,pLo,qHi,pHi;
                fastNormalPair(Ball(out.zLo),qLo,pLo,nullptr);
                fastNormalPair(Ball(out.zHi),qHi,pHi,nullptr);
                if(!qLo.valid()||!pLo.valid()||!qHi.valid()||!pHi.valid())return false;
                out.qLo=ballFromBoundsD(std::max(0.0,ballLoD(qLo)),std::min(0.5,ballHiD(qLo)));
                out.qHi=ballFromBoundsD(std::max(0.0,ballLoD(qHi)),std::min(0.5,ballHiD(qHi)));
                const Ball cLo=(out.zLo<0.0)?out.qLo:(Ball(1.0)-out.qLo);
                const Ball cHi=(out.zHi<0.0)?out.qHi:(Ball(1.0)-out.qHi);
                out.cdf=ballFromBoundsD(std::max(0.0,ballLoD(cLo)),std::min(1.0,ballHiD(cHi)));
                const double absLo=std::abs(out.zLo),absHi=std::abs(out.zHi);
                const Ball pMinB=(absLo>=absHi)?pLo:pHi;
                const Ball pMaxB=(out.zLo<=0.0&&out.zHi>=0.0)?pdfAtZeroB:((absLo<=absHi)?pLo:pHi);
                pdf=ballFromBoundsD(std::max(0.0,ballLoD(pMinB)),std::min(0.4,ballHiD(pMaxB)));
                if(!out.cdf.valid()||!pdf.valid())return false;
            }
            Ball hPrev(1.0),hCurr=out.z;
            for(unsigned k=0u;k<=6u;++k) {
                const Ball hk=(k==0u)?Ball(1.0):((k==1u)?out.z:hCurr);
                const Ball val=hk*pdf;
                out.dDens[k]=(k&1u)?-val:val;
                if(!out.dDens[k].valid())return false;
                if(k>=1u&&k<6u) {
                    const Ball hNext=out.z*hCurr-mulInt(hPrev,k);
                    hPrev=hCurr;hCurr=hNext;
                }
            }
            return true;
        };
        const auto fastCdfDiff7=[](const EdgeBall7& hiE,const EdgeBall7& loE) noexcept -> Ball {
            Ball val;
            if(loE.zLo>=0.0) {
                const Ball qLow=ballFromBoundsD(ballLoD(loE.qHi),ballHiD(loE.qLo));
                const Ball qHigh=ballFromBoundsD(ballLoD(hiE.qHi),ballHiD(hiE.qLo));
                val=qLow-qHigh;
            } else if(hiE.zHi<=0.0) {
                const Ball qNegHigh=ballFromBoundsD(ballLoD(hiE.qLo),ballHiD(hiE.qHi));
                const Ball qNegLow=ballFromBoundsD(ballLoD(loE.qLo),ballHiD(loE.qHi));
                val=qNegHigh-qNegLow;
            } else {
                val=hiE.cdf-loE.cdf;
            }
            if(!val.valid())return badBall();
            const double lo=std::max(0.0,ballLoD(val)),hi=std::min(1.0,ballHiD(val));
            if(!(lo<=hi))return badBall();
            return ballFromBoundsD(lo,hi);
        };
        static constexpr unsigned kFact9[9]={1u,1u,2u,6u,24u,120u,720u,5040u,40320u};
        const double skySkipY=rHi+farMarginD;
        const double groundSkipY=rLo-farMarginD;
        bool hasPrevEdge=false;double prevEdgeY=0.0;
        EdgeBall7 pPrev{},pCurr{},rPrev{},rCurr{};
        for(unsigned row=0u;row<signature.height;++row) {
            const double low=(static_cast<double>(row)-0.5*signature.height)*pitchD,high=low+pitchD;
            if(low>=skySkipY||high<=groundSkipY) {
                s7.c4v[row]=0.0;s7.c4e[row]=0.0;s7.c5v[row]=0.0;s7.c5e[row]=0.0;
                s7.c6v[row]=0.0;s7.c6e[row]=0.0;s7.c7v[row]=0.0;s7.c7e[row]=0.0;
                s7.rem8[row]=farErrD;
                hasPrevEdge=false;
                continue;
            }
            if(!hasPrevEdge||low!=prevEdgeY) {
                if(!computeEdge7(pointB[0],low,pPrev)||!computeEdge7(rangeB[0],low,rPrev))return false;
            }
            if(!computeEdge7(pointB[0],high,pCurr)||!computeEdge7(rangeB[0],high,rCurr))return false;
            Ball pScaled[9]{},rScaled[9]{};
            pScaled[1]=fastCdfDiff7(pPrev,pCurr);
            rScaled[1]=fastCdfDiff7(rPrev,rCurr);
            if(!pScaled[1].valid()||!rScaled[1].valid())return false;
            for(unsigned n=2u;n<=8u;++n) {
                const Ball pd=(pPrev.dDens[n-2u]-pCurr.dDens[n-2u])*invSigmaPowB[n-2u];
                const Ball rd=(rPrev.dDens[n-2u]-rCurr.dDens[n-2u])*invSigmaPowB[n-2u];
                pScaled[n]=divInt(pd,kFact9[n]);
                rScaled[n]=divInt(rd,kFact9[n]);
                if(!pScaled[n].valid()||!rScaled[n].valid())return false;
            }
            for(unsigned k=4u;k<=7u;++k) {
                Ball coeff(0.0);
                for(unsigned n=1u;n<=k;++n)coeff=coeff+pointTermsB[n][k]*pScaled[n];
                if(!coeff.valid())return false;
                s7.setCoeff7(row,k-4u,{coeff.value,nextUpPositiveD(coeff.radius)});
            }
            Ball pLast(0.0),rLast(0.0);
            for(unsigned n=1u;n<=8u;++n) {
                pLast=pLast+pointTermsB[n][8]*pScaled[n];
                rLast=rLast+rangeTermsB[n][8]*rScaled[n];
            }
            if(!pLast.valid()||!rLast.valid())return false;
            const double rem=upperPositiveD<64>((std::abs(rLast.value)+rLast.radius)*widthHiD*mu8HiD*invAreaHiD);
            if(!std::isfinite(rem))return false;
            if(rem>fieldBudget) {
                const double rLastLo=std::max(0.0,std::abs(rLast.value)-rLast.radius);
                const double remMin=rLastLo*(widthHiD*0.999)*(mu8HiD*0.999)*(invAreaHiD*0.999);
                if(remMin<=fieldBudget)return false;
            }
            s7.rem8[row]=rem;
            pPrev=pCurr;rPrev=rCurr;prevEdgeY=high;hasPrevEdge=true;
        }
        return true;
#endif
    }

#if FSIM_CONIC_HAS_AVX2
    __attribute__((target("avx2,fma")))
    bool buildColumnDeg3BallV5Avx2(unsigned index) const noexcept {
#if FLT_EVAL_METHOD != 0
        (void)index;
        return false;
#else
        auto& column=columns[index];
        const auto* cgCol=sharedGeom?&sharedGeom->cols[index]:nullptr;
        const double sigmaD=signature.psfSigmaRad,pitchD=signature.pixelPitchRad;
        if(column.mask==Column::Mask::Unknown) {
            const Ball xx=cgCol?cgCol->xDomTanB:ballTan(column.xDomBall);
            const Ball lowB=geomBall.level(xx,tanBottomB);
            const Ball highB=geomBall.level(xx,tanTopB);
            if(!lowB.valid()||!highB.valid())return false;
            const double hLo=ballLoD(geomBall.h),hHi=ballHiD(geomBall.h);
            if(ballLoD(lowB)>=hHi){column.mask=Column::Mask::Sky;return true;}
            if(ballHiD(highB)<hLo) {
                column.mask=Column::Mask::Ground;
                if(cgCol) {
                    column.domPrims=cgCol->domPrims;
                    column.uncutMass0=cgCol->uncutMass0;
                    column.uncut0Valid=cgCol->uncut0Valid;
                } else {
                    initColumnDomPrimsV5(column.domPrims,column.xDomain.lo,column.xDomain.hi,
                        column.pixelLow,column.pixelHigh,sigmaD);
                    std::array<Mid,8> m0{};
                    if(fastMomentsMidUncachedV5(column.xDomain.lo,column.xDomain.hi,column.pixelLow,column.pixelHigh,
                        sigmaD,column.anchor,0,nullptr,m0,nullptr,&column.domPrims)) {
                        column.uncutMass0=m0[0];column.uncut0Valid=true;
                    }
                }
                return true;
            }
            if(!(ballHiD(lowB)<hLo&&ballLoD(highB)>hHi))return false;
            column.mask=Column::Mask::Horizon;
        }
        const BallJet5 pointB=cgCol?geomBall.horizonDeg4FromTan(cgCol->anchorTanJet5):geomBall.horizonDeg4(column.anchorBall);
        const BallJet5 rangeB=cgCol?geomBall.horizonDeg4FromTan(cgCol->xDomTanJet5):geomBall.horizonDeg4(column.xDomBall);
        if(!bjValid5(pointB)||!bjValid5(rangeB))return false;
        const double rLo=ballLoD(rangeB[0]),rHi=ballHiD(rangeB[0]);
        if(rLo<static_cast<double>(bottom)||rHi>static_cast<double>(top))return false;

        BallJet5 pDelta=pointB;pDelta[0]=Ball(0.0);
        BallJet5 rDelta=rangeB;rDelta[0]=Ball(0.0);
        BallJet5 pTerm=bjConst5(Ball(1.0)),rTerm=bjConst5(Ball(1.0));
        BallJet5 pointTermsB[5]{},rangeTermsB[5]{};
        for(unsigned n=1u;n<=4u;++n) {
            pTerm=bjTimes5(pTerm,pDelta);
            rTerm=bjTimes5(rTerm,rDelta);
            if(!bjValid5(pTerm)||!bjValid5(rTerm))return false;
            pointTermsB[n]=pTerm;rangeTermsB[n]=rTerm;
        }

        auto& slab=ensureSlab(index);
        static const Ball pdfAtZeroB=[]() noexcept {
            Ball q0,p0;fastNormalPair(Ball(0.0),q0,p0,nullptr);return p0;
        }();
        const auto& cellsTbl=decodedCellsV5();
        struct EdgeBall {
            Ball z,prim,qLo,qHi,cdf;
            double zLo=0.0,zHi=0.0;
            Ball dDens[3]{};
        };
        const auto finishEdge3=[&](EdgeBall& out,Ball pdf) noexcept -> bool {
            out.dDens[0]=pdf;
            out.dDens[1]=-(out.z*pdf);
            out.dDens[2]=(ballSquare(out.z)-Ball(1.0))*pdf;
            return out.dDens[1].valid()&&out.dDens[2].valid();
        };
        const auto computeEdgePair3=[&](double yEdge,EdgeBall& pOut,EdgeBall& rOut) noexcept __attribute__((target("avx2,fma"))) -> bool {
            pOut.z=divPosExact(pointB[0]-Ball(yEdge),sigmaD);
            rOut.z=divPosExact(rangeB[0]-Ball(yEdge),sigmaD);
            if(!pOut.z.valid()||!rOut.z.valid())return false;
            pOut.zLo=ballLoD(pOut.z);pOut.zHi=ballHiD(pOut.z);
            rOut.zLo=ballLoD(rOut.z);rOut.zHi=ballHiD(rOut.z);
            const bool pTight=(pOut.z.radius<=1e-12&&!(pOut.zLo<0.0&&pOut.zHi>0.0));
            const bool rTight=(rOut.z.radius<=1e-12&&!(rOut.zLo<0.0&&rOut.zHi>0.0));
            if(pTight&&!rTight) {
                const double ax0=std::abs(pOut.z.value),ax1=std::abs(rOut.zLo),ax2=std::abs(rOut.zHi);
                Ball pQ,pP,rQLo,rPLo,rQHi,rPHi;
                if(ax0<12.0&&ax1<12.0&&ax2<12.0) {
                    const unsigned c0=std::min(47u,static_cast<unsigned>(ax0*4.0));
                    const unsigned c1=std::min(47u,static_cast<unsigned>(ax1*4.0));
                    const unsigned c2=std::min(47u,static_cast<unsigned>(ax2*4.0));
                    if(c0==c1&&c0==c2) {
                        alignas(32) double x4[4]={ax0,ax1,ax2,ax0};
                        alignas(32) double r4[4]={pOut.z.radius,0.0,0.0,pOut.z.radius};
                        alignas(32) double qv[4],qr[4],pv[4],pr[4];
                        evalNormalPair4SameCellAvx2(cellsTbl[c0],x4,r4,qv,qr,pv,pr);
                        pQ={qv[0],qr[0]};pP={pv[0],pr[0]};
                        rQLo={qv[1],qr[1]};rPLo={pv[1],pr[1]};
                        rQHi={qv[2],qr[2]};rPHi={pv[2],pr[2]};
                    } else {
                        fastNormalPairAvx2(pOut.z,pQ,pP);
                        fastNormalPairAvx2(Ball(rOut.zLo),rQLo,rPLo);
                        fastNormalPairAvx2(Ball(rOut.zHi),rQHi,rPHi);
                    }
                } else {
                    fastNormalPairAvx2(pOut.z,pQ,pP);
                    fastNormalPairAvx2(Ball(rOut.zLo),rQLo,rPLo);
                    fastNormalPairAvx2(Ball(rOut.zHi),rQHi,rPHi);
                }
                if(!pQ.valid()||!pP.valid()||!rQLo.valid()||!rPLo.valid()||!rQHi.valid()||!rPHi.valid())return false;
                const Ball pQCl=ballFromBoundsD(std::max(0.0,ballLoD(pQ)),std::min(0.5,ballHiD(pQ)));
                const Ball pPdf=ballFromBoundsD(std::max(0.0,ballLoD(pP)),std::min(0.4,ballHiD(pP)));
                if(!pQCl.valid()||!pPdf.valid())return false;
                pOut.qLo=pQCl;pOut.qHi=pQCl;
                pOut.cdf=(pOut.zHi<=0.0)?pQCl:(Ball(1.0)-pQCl);
                const Ball pPrim=pOut.z.value>=0.0?(pOut.z+(-pOut.z*pQ+pP)):(pOut.z*pQ+pP);
                if(!pPrim.valid())return false;
                const double prLo=std::max(0.0,ballLoD(pPrim)),prHi=ballHiD(pPrim);
                pOut.prim=ballFromBoundsD(prLo,std::max(prLo,prHi));
                if(!pOut.prim.valid()||!finishEdge3(pOut,pPdf))return false;

                rOut.qLo=ballFromBoundsD(std::max(0.0,ballLoD(rQLo)),std::min(0.5,ballHiD(rQLo)));
                rOut.qHi=ballFromBoundsD(std::max(0.0,ballLoD(rQHi)),std::min(0.5,ballHiD(rQHi)));
                const Ball cLo=(rOut.zLo<0.0)?rOut.qLo:(Ball(1.0)-rOut.qLo);
                const Ball cHi=(rOut.zHi<0.0)?rOut.qHi:(Ball(1.0)-rOut.qHi);
                rOut.cdf=ballFromBoundsD(std::max(0.0,ballLoD(cLo)),std::min(1.0,ballHiD(cHi)));
                const double absLo=std::abs(rOut.zLo),absHi=std::abs(rOut.zHi);
                const Ball pMinB=(absLo>=absHi)?rPLo:rPHi;
                const Ball pMaxB=(rOut.zLo<=0.0&&rOut.zHi>=0.0)?pdfAtZeroB:((absLo<=absHi)?rPLo:rPHi);
                const Ball rPdf=ballFromBoundsD(std::max(0.0,ballLoD(pMinB)),std::min(0.4,ballHiD(pMaxB)));
                if(!rOut.cdf.valid()||!rPdf.valid()||!finishEdge3(rOut,rPdf))return false;
                return true;
            }
            const auto evalOne=[&](EdgeBall& out,bool needPrim) noexcept __attribute__((target("avx2,fma"))) -> bool {
                Ball pdf;
                if(out.z.radius<=1e-12&&!(out.zLo<0.0&&out.zHi>0.0)) {
                    Ball qB,pB;fastNormalPairAvx2(out.z,qB,pB);
                    if(!qB.valid()||!pB.valid())return false;
                    const Ball qCl=ballFromBoundsD(std::max(0.0,ballLoD(qB)),std::min(0.5,ballHiD(qB)));
                    pdf=ballFromBoundsD(std::max(0.0,ballLoD(pB)),std::min(0.4,ballHiD(pB)));
                    if(!qCl.valid()||!pdf.valid())return false;
                    out.qLo=qCl;out.qHi=qCl;
                    out.cdf=(out.zHi<=0.0)?qCl:(Ball(1.0)-qCl);
                    if(needPrim) {
                        const Ball pPrim=out.z.value>=0.0?(out.z+(-out.z*qB+pB)):(out.z*qB+pB);
                        if(!pPrim.valid())return false;
                        const double pLo=std::max(0.0,ballLoD(pPrim)),pHi=ballHiD(pPrim);
                        out.prim=ballFromBoundsD(pLo,std::max(pLo,pHi));
                        if(!out.prim.valid())return false;
                    }
                } else {
                    Ball qLo,pLo,qHi,pHi;
                    fastNormalPairAvx2(Ball(out.zLo),qLo,pLo);
                    fastNormalPairAvx2(Ball(out.zHi),qHi,pHi);
                    if(!qLo.valid()||!pLo.valid()||!qHi.valid()||!pHi.valid())return false;
                    out.qLo=ballFromBoundsD(std::max(0.0,ballLoD(qLo)),std::min(0.5,ballHiD(qLo)));
                    out.qHi=ballFromBoundsD(std::max(0.0,ballLoD(qHi)),std::min(0.5,ballHiD(qHi)));
                    const Ball cLo=(out.zLo<0.0)?out.qLo:(Ball(1.0)-out.qLo);
                    const Ball cHi=(out.zHi<0.0)?out.qHi:(Ball(1.0)-out.qHi);
                    out.cdf=ballFromBoundsD(std::max(0.0,ballLoD(cLo)),std::min(1.0,ballHiD(cHi)));
                    const double absLo=std::abs(out.zLo),absHi=std::abs(out.zHi);
                    const Ball pMinB=(absLo>=absHi)?pLo:pHi;
                    const Ball pMaxB=(out.zLo<=0.0&&out.zHi>=0.0)?pdfAtZeroB:((absLo<=absHi)?pLo:pHi);
                    pdf=ballFromBoundsD(std::max(0.0,ballLoD(pMinB)),std::min(0.4,ballHiD(pMaxB)));
                    if(!out.cdf.valid()||!pdf.valid())return false;
                    if(needPrim) {
                        const auto ptPrim=[](double xv,Ball qv,Ball pv) noexcept -> Ball {
                            const Ball bx(xv);
                            const Ball tail=xv>0.0?(-bx*qv+pv):(bx*qv+pv);
                            const double tLo=std::max(0.0,ballLoD(tail)),tHi=std::max(tLo,ballHiD(tail));
                            const Ball tc=ballFromBoundsD(tLo,tHi);
                            return xv>0.0?(bx+tc):tc;
                        };
                        const Ball prLo=ptPrim(out.zLo,out.qLo,pLo);
                        const Ball prHi=ptPrim(out.zHi,out.qHi,pHi);
                        out.prim=ballFromBoundsD(std::max(0.0,ballLoD(prLo)),ballHiD(prHi));
                        if(!out.prim.valid())return false;
                    }
                }
                return finishEdge3(out,pdf);
            };
            return evalOne(pOut,true)&&evalOne(rOut,false);
        };
        const auto fastCdfDiffB=[](const EdgeBall& hiE,const EdgeBall& loE) noexcept -> Ball {
            Ball val;
            if(loE.zLo>=0.0) {
                const Ball qLow=ballFromBoundsD(ballLoD(loE.qHi),ballHiD(loE.qLo));
                const Ball qHigh=ballFromBoundsD(ballLoD(hiE.qHi),ballHiD(hiE.qLo));
                val=qLow-qHigh;
            } else if(hiE.zHi<=0.0) {
                const Ball qNegHigh=ballFromBoundsD(ballLoD(hiE.qLo),ballHiD(hiE.qHi));
                const Ball qNegLow=ballFromBoundsD(ballLoD(loE.qLo),ballHiD(loE.qHi));
                val=qNegHigh-qNegLow;
            } else {
                val=hiE.cdf-loE.cdf;
            }
            if(!val.valid())return badBall();
            const double lo=std::max(0.0,ballLoD(val)),hi=std::min(1.0,ballHiD(val));
            if(!(lo<=hi))return badBall();
            return ballFromBoundsD(lo,hi);
        };

        const double skySkipY=rHi+farMarginD;
        const double groundSkipY=rLo-farMarginD;
        column.groundRowEnd=0u;column.skyRowBegin=signature.height;
        bool hasPrevEdge=false;double prevEdgeY=0.0;
        EdgeBall pPrev{},pCurr{},rPrev{},rCurr{};
        static constexpr unsigned kFact[5]={1u,1u,2u,6u,24u};
        for(unsigned row=0u;row<signature.height;++row) {
            const double low=(static_cast<double>(row)-0.5*signature.height)*pitchD,high=low+pitchD;
            if(low>=skySkipY) {
                if(column.skyRowBegin==signature.height)column.skyRowBegin=row;
                slab.c0v[row]=0.0;slab.c0e[row]=0.0;slab.c1v[row]=0.0;slab.c1e[row]=0.0;
                slab.c2v[row]=0.0;slab.c2e[row]=0.0;slab.c3v[row]=0.0;slab.c3e[row]=0.0;
                slab.remainder4[row]=farErrD;
                slab.rLast4[row]=0.0;
                hasPrevEdge=false;
                continue;
            }
            if(high<=groundSkipY) {
                column.groundRowEnd=row+1u;
                const Ball span=Ball(high)-Ball(low);
                slab.c0v[row]=span.value;slab.c0e[row]=nextUpPositiveDAvx2(span.radius);
                slab.c1v[row]=0.0;slab.c1e[row]=0.0;slab.c2v[row]=0.0;slab.c2e[row]=0.0;
                slab.c3v[row]=0.0;slab.c3e[row]=0.0;
                slab.remainder4[row]=farErrD;
                slab.rLast4[row]=0.0;
                hasPrevEdge=false;
                continue;
            }
            if(!hasPrevEdge||low!=prevEdgeY) {
                if(!computeEdgePair3(low,pPrev,rPrev))return false;
            }
            if(!computeEdgePair3(high,pCurr,rCurr))return false;
            Ball pDeriv[5]{},rDeriv[5]{};
            {
                const Ball raw0=mulPosExact(pPrev.prim-pCurr.prim,sigmaD);
                if(!raw0.valid())return false;
                const double spanHi=ballHiD(Ball(high)-Ball(low));
                const double lo0=std::max(0.0,ballLoD(raw0)),hi0=std::min(spanHi,ballHiD(raw0));
                if(!(lo0<=hi0))return false;
                pDeriv[0]=ballFromBoundsD(lo0,hi0);
            }
            pDeriv[1]=fastCdfDiffB(pPrev,pCurr);
            rDeriv[1]=fastCdfDiffB(rPrev,rCurr);
            if(!pDeriv[1].valid()||!rDeriv[1].valid())return false;
            for(unsigned n=2u;n<=4u;++n) {
                pDeriv[n]=(pPrev.dDens[n-2u]-pCurr.dDens[n-2u])*invSigmaPowB[n-2u];
                rDeriv[n]=(rPrev.dDens[n-2u]-rCurr.dDens[n-2u])*invSigmaPowB[n-2u];
                if(!pDeriv[n].valid()||!rDeriv[n].valid())return false;
            }
            Ball pScaled[5]{},rScaled[5]{};
            for(unsigned n=1u;n<=4u;++n) {
                pScaled[n]=divInt(pDeriv[n],kFact[n]);
                rScaled[n]=divInt(rDeriv[n],kFact[n]);
                if(!pScaled[n].valid()||!rScaled[n].valid())return false;
            }
            const Ball c0=pDeriv[0];
            const Ball c1=pointTermsB[1][1]*pScaled[1];
            const Ball c2=pointTermsB[1][2]*pScaled[1]+pointTermsB[2][2]*pScaled[2];
            const Ball c3=pointTermsB[1][3]*pScaled[1]+pointTermsB[2][3]*pScaled[2]+pointTermsB[3][3]*pScaled[3];
            if(!c0.valid()||!c1.valid()||!c2.valid()||!c3.valid())return false;
            slab.c0v[row]=c0.value;slab.c0e[row]=nextUpPositiveDAvx2(c0.radius);
            slab.c1v[row]=c1.value;slab.c1e[row]=nextUpPositiveDAvx2(c1.radius);
            slab.c2v[row]=c2.value;slab.c2e[row]=nextUpPositiveDAvx2(c2.radius);
            slab.c3v[row]=c3.value;slab.c3e[row]=nextUpPositiveDAvx2(c3.radius);
            const Ball rLast=rangeTermsB[1][4]*rScaled[1]+rangeTermsB[2][4]*rScaled[2]+
                             rangeTermsB[3][4]*rScaled[3]+rangeTermsB[4][4]*rScaled[4];
            if(!rLast.valid())return false;
            const double rLastAbsArea=upperPositiveD<32>((std::abs(rLast.value)+rLast.radius)*invAreaHiD);
            const double rem=upperPositiveD<64>((std::abs(rLast.value)+rLast.radius)*widthHiD*mu4HiD*invAreaHiD);
            if(!std::isfinite(rem)||!std::isfinite(rLastAbsArea))return false;
            if(rem>fieldBudget) {
                const double rLastLo=std::max(0.0,std::abs(rLast.value)-rLast.radius);
                const double remMin=rLastLo*(widthHiD*0.999)*(mu4HiD*0.999)*(invAreaHiD*0.999);
                if(remMin<=fieldBudget)return false;
            }
            slab.remainder4[row]=rem;
            slab.rLast4[row]=rLastAbsArea;
            pPrev=pCurr;rPrev=rCurr;prevEdgeY=high;hasPrevEdge=true;
        }
        column.horizonRange=interval(rangeB[0]);
        column.horLoD=rLo;column.horHiD=rHi;
        const double aLo=ballLoD(pointB[0]),aHi=ballHiD(pointB[0]);
        const double sLo=ballLoD(rangeB[1]),sHi=ballHiD(rangeB[1]);
        if(std::isfinite(aLo)&&std::isfinite(aHi)&&std::isfinite(sLo)&&std::isfinite(sHi)) {
            column.hAnchorLo=aLo;column.hAnchorHi=aHi;column.hSlopeLo=sLo;column.hSlopeHi=sHi;
            column.mvtReady=true;
        }
        return true;
#endif
    }

    __attribute__((target("avx2,fma")))
    bool buildColumnDeg7BallV5Avx2(unsigned index) const noexcept {
#if FLT_EVAL_METHOD != 0
        (void)index;
        return false;
#else
        auto& column=columns[index];
        if(column.mask!=Column::Mask::Horizon||column.degree<3u||!column.slab)return false;
        const auto* cgCol=sharedGeom?&sharedGeom->cols[index]:nullptr;
        if(!cgCol)return false;
        const double sigmaD=signature.psfSigmaRad,pitchD=signature.pixelPitchRad;
        const BallJet9 pointB=geomBall.horizonDeg8FromTan(cgCol->anchorTanJet9);
        const BallJet9 rangeB=geomBall.horizonDeg8FromTan(cgCol->xDomTanJet9);
        if(!bjValid9(pointB)||!bjValid9(rangeB))return false;
        const double rLo=ballLoD(rangeB[0]),rHi=ballHiD(rangeB[0]);
        if(rLo<static_cast<double>(bottom)||rHi>static_cast<double>(top))return false;

        BallJet9 pDelta=pointB;pDelta[0]=Ball(0.0);
        BallJet9 rDelta=rangeB;rDelta[0]=Ball(0.0);
        BallJet9 pTerm=bjConst9(Ball(1.0)),rTerm=bjConst9(Ball(1.0));
        BallJet9 pointTermsB[9]{},rangeTermsB[9]{};
        for(unsigned n=1u;n<=8u;++n) {
            pTerm=bjTimes9(pTerm,pDelta);
            rTerm=bjTimes9(rTerm,rDelta);
            if(!bjValid9(pTerm)||!bjValid9(rTerm))return false;
            pointTermsB[n]=pTerm;rangeTermsB[n]=rTerm;
        }

        auto& s7=ensureSlab7(index);
        static const Ball pdfAtZeroB=[]() noexcept {
            Ball q0,p0;fastNormalPair(Ball(0.0),q0,p0,nullptr);return p0;
        }();
        const auto& cellsTbl=decodedCellsV5();
        struct EdgeBall7 {
            Ball z,qLo,qHi,cdf;
            double zLo=0.0,zHi=0.0;
            Ball dDens[7]{};
        };
        const auto finishEdge7=[&](EdgeBall7& out,Ball pdf) noexcept -> bool {
            Ball hPrev(1.0),hCurr=out.z;
            for(unsigned k=0u;k<=6u;++k) {
                const Ball hk=(k==0u)?Ball(1.0):((k==1u)?out.z:hCurr);
                const Ball val=hk*pdf;
                out.dDens[k]=(k&1u)?-val:val;
                if(!out.dDens[k].valid())return false;
                if(k>=1u&&k<6u) {
                    const Ball hNext=out.z*hCurr-mulInt(hPrev,k);
                    hPrev=hCurr;hCurr=hNext;
                }
            }
            return true;
        };
        const auto computeEdgePair7=[&](double yEdge,EdgeBall7& pOut,EdgeBall7& rOut) noexcept __attribute__((target("avx2,fma"))) -> bool {
            pOut.z=divPosExact(pointB[0]-Ball(yEdge),sigmaD);
            rOut.z=divPosExact(rangeB[0]-Ball(yEdge),sigmaD);
            if(!pOut.z.valid()||!rOut.z.valid())return false;
            pOut.zLo=ballLoD(pOut.z);pOut.zHi=ballHiD(pOut.z);
            rOut.zLo=ballLoD(rOut.z);rOut.zHi=ballHiD(rOut.z);
            const bool pTight=(pOut.z.radius<=1e-12&&!(pOut.zLo<0.0&&pOut.zHi>0.0));
            const bool rTight=(rOut.z.radius<=1e-12&&!(rOut.zLo<0.0&&rOut.zHi>0.0));
            if(pTight&&!rTight) {
                const double ax0=std::abs(pOut.z.value),ax1=std::abs(rOut.zLo),ax2=std::abs(rOut.zHi);
                Ball pQ,pP,rQLo,rPLo,rQHi,rPHi;
                if(ax0<12.0&&ax1<12.0&&ax2<12.0) {
                    const unsigned c0=std::min(47u,static_cast<unsigned>(ax0*4.0));
                    const unsigned c1=std::min(47u,static_cast<unsigned>(ax1*4.0));
                    const unsigned c2=std::min(47u,static_cast<unsigned>(ax2*4.0));
                    if(c0==c1&&c0==c2) {
                        alignas(32) double x4[4]={ax0,ax1,ax2,ax0};
                        alignas(32) double r4[4]={pOut.z.radius,0.0,0.0,pOut.z.radius};
                        alignas(32) double qv[4],qr[4],pv[4],pr[4];
                        evalNormalPair4SameCellAvx2(cellsTbl[c0],x4,r4,qv,qr,pv,pr);
                        pQ={qv[0],qr[0]};pP={pv[0],pr[0]};
                        rQLo={qv[1],qr[1]};rPLo={pv[1],pr[1]};
                        rQHi={qv[2],qr[2]};rPHi={pv[2],pr[2]};
                    } else {
                        fastNormalPairAvx2(pOut.z,pQ,pP);
                        fastNormalPairAvx2(Ball(rOut.zLo),rQLo,rPLo);
                        fastNormalPairAvx2(Ball(rOut.zHi),rQHi,rPHi);
                    }
                } else {
                    fastNormalPairAvx2(pOut.z,pQ,pP);
                    fastNormalPairAvx2(Ball(rOut.zLo),rQLo,rPLo);
                    fastNormalPairAvx2(Ball(rOut.zHi),rQHi,rPHi);
                }
                if(!pQ.valid()||!pP.valid()||!rQLo.valid()||!rPLo.valid()||!rQHi.valid()||!rPHi.valid())return false;
                const Ball pQCl=ballFromBoundsD(std::max(0.0,ballLoD(pQ)),std::min(0.5,ballHiD(pQ)));
                const Ball pPdf=ballFromBoundsD(std::max(0.0,ballLoD(pP)),std::min(0.4,ballHiD(pP)));
                if(!pQCl.valid()||!pPdf.valid())return false;
                pOut.qLo=pQCl;pOut.qHi=pQCl;
                pOut.cdf=(pOut.zHi<=0.0)?pQCl:(Ball(1.0)-pQCl);
                if(!finishEdge7(pOut,pPdf))return false;

                rOut.qLo=ballFromBoundsD(std::max(0.0,ballLoD(rQLo)),std::min(0.5,ballHiD(rQLo)));
                rOut.qHi=ballFromBoundsD(std::max(0.0,ballLoD(rQHi)),std::min(0.5,ballHiD(rQHi)));
                const Ball cLo=(rOut.zLo<0.0)?rOut.qLo:(Ball(1.0)-rOut.qLo);
                const Ball cHi=(rOut.zHi<0.0)?rOut.qHi:(Ball(1.0)-rOut.qHi);
                rOut.cdf=ballFromBoundsD(std::max(0.0,ballLoD(cLo)),std::min(1.0,ballHiD(cHi)));
                const double absLo=std::abs(rOut.zLo),absHi=std::abs(rOut.zHi);
                const Ball pMinB=(absLo>=absHi)?rPLo:rPHi;
                const Ball pMaxB=(rOut.zLo<=0.0&&rOut.zHi>=0.0)?pdfAtZeroB:((absLo<=absHi)?rPLo:rPHi);
                const Ball rPdf=ballFromBoundsD(std::max(0.0,ballLoD(pMinB)),std::min(0.4,ballHiD(pMaxB)));
                if(!rOut.cdf.valid()||!rPdf.valid()||!finishEdge7(rOut,rPdf))return false;
                return true;
            }
            const auto evalOne=[&](EdgeBall7& out) noexcept __attribute__((target("avx2,fma"))) -> bool {
                Ball pdf;
                if(out.z.radius<=1e-12&&!(out.zLo<0.0&&out.zHi>0.0)) {
                    Ball qB,pB;fastNormalPairAvx2(out.z,qB,pB);
                    if(!qB.valid()||!pB.valid())return false;
                    const Ball qCl=ballFromBoundsD(std::max(0.0,ballLoD(qB)),std::min(0.5,ballHiD(qB)));
                    pdf=ballFromBoundsD(std::max(0.0,ballLoD(pB)),std::min(0.4,ballHiD(pB)));
                    if(!qCl.valid()||!pdf.valid())return false;
                    out.qLo=qCl;out.qHi=qCl;
                    out.cdf=(out.zHi<=0.0)?qCl:(Ball(1.0)-qCl);
                } else {
                    Ball qLo,pLo,qHi,pHi;
                    fastNormalPairAvx2(Ball(out.zLo),qLo,pLo);
                    fastNormalPairAvx2(Ball(out.zHi),qHi,pHi);
                    if(!qLo.valid()||!pLo.valid()||!qHi.valid()||!pHi.valid())return false;
                    out.qLo=ballFromBoundsD(std::max(0.0,ballLoD(qLo)),std::min(0.5,ballHiD(qLo)));
                    out.qHi=ballFromBoundsD(std::max(0.0,ballLoD(qHi)),std::min(0.5,ballHiD(qHi)));
                    const Ball cLo=(out.zLo<0.0)?out.qLo:(Ball(1.0)-out.qLo);
                    const Ball cHi=(out.zHi<0.0)?out.qHi:(Ball(1.0)-out.qHi);
                    out.cdf=ballFromBoundsD(std::max(0.0,ballLoD(cLo)),std::min(1.0,ballHiD(cHi)));
                    const double absLo=std::abs(out.zLo),absHi=std::abs(out.zHi);
                    const Ball pMinB=(absLo>=absHi)?pLo:pHi;
                    const Ball pMaxB=(out.zLo<=0.0&&out.zHi>=0.0)?pdfAtZeroB:((absLo<=absHi)?pLo:pHi);
                    pdf=ballFromBoundsD(std::max(0.0,ballLoD(pMinB)),std::min(0.4,ballHiD(pMaxB)));
                    if(!out.cdf.valid()||!pdf.valid())return false;
                }
                return finishEdge7(out,pdf);
            };
            return evalOne(pOut)&&evalOne(rOut);
        };
        const auto fastCdfDiff7=[](const EdgeBall7& hiE,const EdgeBall7& loE) noexcept -> Ball {
            Ball val;
            if(loE.zLo>=0.0) {
                const Ball qLow=ballFromBoundsD(ballLoD(loE.qHi),ballHiD(loE.qLo));
                const Ball qHigh=ballFromBoundsD(ballLoD(hiE.qHi),ballHiD(hiE.qLo));
                val=qLow-qHigh;
            } else if(hiE.zHi<=0.0) {
                const Ball qNegHigh=ballFromBoundsD(ballLoD(hiE.qLo),ballHiD(hiE.qHi));
                const Ball qNegLow=ballFromBoundsD(ballLoD(loE.qLo),ballHiD(loE.qHi));
                val=qNegHigh-qNegLow;
            } else {
                val=hiE.cdf-loE.cdf;
            }
            if(!val.valid())return badBall();
            const double lo=std::max(0.0,ballLoD(val)),hi=std::min(1.0,ballHiD(val));
            if(!(lo<=hi))return badBall();
            return ballFromBoundsD(lo,hi);
        };
        static constexpr unsigned kFact9[9]={1u,1u,2u,6u,24u,120u,720u,5040u,40320u};
        const double skySkipY=rHi+farMarginD;
        const double groundSkipY=rLo-farMarginD;
        bool hasPrevEdge=false;double prevEdgeY=0.0;
        EdgeBall7 pPrev{},pCurr{},rPrev{},rCurr{};
        for(unsigned row=0u;row<signature.height;++row) {
            const double low=(static_cast<double>(row)-0.5*signature.height)*pitchD,high=low+pitchD;
            if(low>=skySkipY||high<=groundSkipY) {
                s7.c4v[row]=0.0;s7.c4e[row]=0.0;s7.c5v[row]=0.0;s7.c5e[row]=0.0;
                s7.c6v[row]=0.0;s7.c6e[row]=0.0;s7.c7v[row]=0.0;s7.c7e[row]=0.0;
                s7.rem8[row]=farErrD;
                hasPrevEdge=false;
                continue;
            }
            if(!hasPrevEdge||low!=prevEdgeY) {
                if(!computeEdgePair7(low,pPrev,rPrev))return false;
            }
            if(!computeEdgePair7(high,pCurr,rCurr))return false;
            Ball pScaled[9]{},rScaled[9]{};
            pScaled[1]=fastCdfDiff7(pPrev,pCurr);
            rScaled[1]=fastCdfDiff7(rPrev,rCurr);
            if(!pScaled[1].valid()||!rScaled[1].valid())return false;
            for(unsigned n=2u;n<=8u;++n) {
                const Ball pd=(pPrev.dDens[n-2u]-pCurr.dDens[n-2u])*invSigmaPowB[n-2u];
                const Ball rd=(rPrev.dDens[n-2u]-rCurr.dDens[n-2u])*invSigmaPowB[n-2u];
                pScaled[n]=divInt(pd,kFact9[n]);
                rScaled[n]=divInt(rd,kFact9[n]);
                if(!pScaled[n].valid()||!rScaled[n].valid())return false;
            }
            for(unsigned k=4u;k<=7u;++k) {
                Ball coeff(0.0);
                for(unsigned n=1u;n<=k;++n)coeff=coeff+pointTermsB[n][k]*pScaled[n];
                if(!coeff.valid())return false;
                s7.setCoeff7(row,k-4u,{coeff.value,nextUpPositiveDAvx2(coeff.radius)});
            }
            Ball rLast(0.0);
            for(unsigned n=1u;n<=8u;++n) {
                rLast=rLast+rangeTermsB[n][8]*rScaled[n];
            }
            if(!rLast.valid())return false;
            const double rem=upperPositiveD<64>((std::abs(rLast.value)+rLast.radius)*widthHiD*mu8HiD*invAreaHiD);
            if(!std::isfinite(rem))return false;
            if(rem>fieldBudget) {
                const double rLastLo=std::max(0.0,std::abs(rLast.value)-rLast.radius);
                const double remMin=rLastLo*(widthHiD*0.999)*(mu8HiD*0.999)*(invAreaHiD*0.999);
                if(remMin<=fieldBudget)return false;
            }
            s7.rem8[row]=rem;
            pPrev=pCurr;rPrev=rCurr;prevEdgeY=high;hasPrevEdge=true;
        }
        return true;
#endif
    }
#endif

    bool buildColumn(unsigned index,unsigned degree,Work* work) const {
        auto& column=columns[index];
        if(column.mask==Column::Mask::Sky||column.mask==Column::Mask::Ground)return true;
        if(column.degree>=degree)return true;
        double farErr=farErrD;
        bool builtViaBall=false;
        if(degree==3u&&column.degree==0u&&work==nullptr) {
            const auto t0=diagOn()?diagNowUs():0ull;
            const bool ballOk=
#if FSIM_CONIC_HAS_AVX2
                conicHasAvx2Fma()?buildColumnDeg3BallV5Avx2(index):buildColumnDeg3BallV5(index);
#else
                buildColumnDeg3BallV5(index);
#endif
            if(ballOk) {
                if(t0){gDiagConicV5.build3.fetch_add(1u,std::memory_order_relaxed);gDiagConicV5.build3Us.fetch_add(diagNowUs()-t0,std::memory_order_relaxed);}
                if(column.mask==Column::Mask::Sky||column.mask==Column::Mask::Ground)return true;
                builtViaBall=true;
            }
        } else if(degree==7u&&column.degree>=3u&&work==nullptr) {
            const auto t0=diagOn()?diagNowUs():0ull;
            const bool ballOk=
#if FSIM_CONIC_HAS_AVX2
                conicHasAvx2Fma()?buildColumnDeg7BallV5Avx2(index):buildColumnDeg7BallV5(index);
#else
                buildColumnDeg7BallV5(index);
#endif
            if(ballOk) {
                if(t0){gDiagConicV5.build7.fetch_add(1u,std::memory_order_relaxed);gDiagConicV5.build7Us.fetch_add(diagNowUs()-t0,std::memory_order_relaxed);}
                builtViaBall=true;
            }
        }
        const unsigned jetDegree=degree==3?4u:8u;
        constexpr bool fastV5=true;
        if(!builtViaBall) {
        if(column.mask==Column::Mask::Unknown){
            const I xx=fastV5?tanIV5(column.xDomain):tanI(column.xDomain);
            const I low=geometry.level(xx,fastV5?tanPointV5(bottom):tanI(I(bottom)));
            const I high=geometry.level(xx,fastV5?tanPointV5(top):tanI(I(top)));
            if(!low.valid()||!high.valid())return false;
            if(low.lo>=geometry.h.hi){column.mask=Column::Mask::Sky;return true;}
            if(high.hi<geometry.h.lo){
                column.mask=Column::Mask::Ground;
                initColumnDomPrimsV5(column.domPrims,column.xDomain.lo,column.xDomain.hi,
                    column.pixelLow,column.pixelHigh,signature.psfSigmaRad);
                std::array<Mid,8> m0{};
                if(fastMomentsMidUncachedV5(column.xDomain.lo,column.xDomain.hi,column.pixelLow,column.pixelHigh,
                    signature.psfSigmaRad,column.anchor,0,nullptr,m0,nullptr,&column.domPrims)) {
                    column.uncutMass0=m0[0];column.uncut0Valid=true;
                }
                return true;
            }
            if(!(low.hi<geometry.h.lo&&high.lo>geometry.h.hi))return false;
            column.mask=Column::Mask::Horizon;
        }
        const auto point=geometry.horizon(I(column.anchor),jetDegree,fastV5);
        const auto range=geometry.horizon(column.xDomain,jetDegree,fastV5);
        if(!valid(point,jetDegree)||!valid(range,jetDegree)||range[0].lo<bottom||range[0].hi>top)return false;
        // The constant jet term is independent of degree. In the shared bank
        // degree seven adds coefficients 4..7 and remainder8. Readers of the
        // published degree-three prefix may still be using the horizon range.
        if(!sharedColumns||degree==3) {
            column.horizonRange=range[0];
            column.horLoD=std::nextafter(static_cast<double>(range[0].lo),-std::numeric_limits<double>::infinity());
            column.horHiD=std::nextafter(static_cast<double>(range[0].hi),std::numeric_limits<double>::infinity());
            const double aLo=std::nextafter(static_cast<double>(point[0].lo),-std::numeric_limits<double>::infinity());
            const double aHi=std::nextafter(static_cast<double>(point[0].hi),std::numeric_limits<double>::infinity());
            const double sLo=std::nextafter(static_cast<double>(range[1].lo),-std::numeric_limits<double>::infinity());
            const double sHi=std::nextafter(static_cast<double>(range[1].hi),std::numeric_limits<double>::infinity());
            if(std::isfinite(aLo)&&std::isfinite(aHi)&&std::isfinite(sLo)&&std::isfinite(sHi)) {
                column.hAnchorLo=aLo;column.hAnchorHi=aHi;column.hSlopeLo=sLo;column.hSlopeHi=sHi;
                column.mvtReady=true;
            }
        }
        auto& slab=ensureSlab(index);
        const I width=I(column.pixelHigh)-I(column.pixelLow);
        const I mean=(I(column.pixelLow)+I(column.pixelHigh))/I(2);
        const I offset=mean-I(column.anchor);
        const I mu=weightedEvenMoment(jetDegree,width,sigma,offset);
        double* errors=nullptr;
        Column::Deg7Slab* s7Build=nullptr;
        if(degree==3) {
            errors=slab.remainder4;
        } else {
            s7Build=&ensureSlab7(index);
            errors=s7Build->rem8;
        }
        // Hoist row-independent jet power towers (delta^n / n!) once per column
        // and share adjacent row edges (high of row r == low of row r+1).
        std::array<Jet,maximumDegree+1> pointTerms{},rangeTerms{};
        std::array<I,maximumDegree+1> factorials{};
        {
            Jet pointDelta=point;pointDelta[0]=I(0);
            Jet rangeDelta=range;rangeDelta[0]=I(0);
            Jet pTerm=constant(I(1)),rTerm=constant(I(1));
            I fact(1);
            for(unsigned n=1;n<=jetDegree;++n) {
                pTerm=times(pTerm,pointDelta,jetDegree);
                rTerm=times(rTerm,rangeDelta,jetDegree);
                fact=fact*I(n);
                pointTerms[n]=pTerm;
                rangeTerms[n]=rTerm;
                factorials[n]=fact;
                if(!valid(pTerm,jetDegree)||!valid(rTerm,jetDegree)||!fact.valid())return false;
            }
        }
        std::array<I,maximumDegree+1> sigmaPowers{};
        sigmaPowers[0]=sigma;
        for(unsigned n=1;n<jetDegree;++n)sigmaPowers[n]=sigmaPowers[n-1]*sigma;
        struct EdgeCache {
            I z;
            I prim;
            I qLo,qHi,cdf;
            bool fastQ=false;
            std::array<I,maximumDegree> dDens{};
        };
#if FLT_EVAL_METHOD == 0
        const bool useAvx2Edge=(work==nullptr);
#else
        const bool useAvx2Edge=false;
#endif
        const I pdfAtZeroI=useAvx2Edge?[&](){I q0,p0;fastNormalPointPairI(0.L,q0,p0,nullptr);return p0;}():I(0);
        const auto computeEdge=[&](I h0,double yEdge,bool needPrim,EdgeCache& out)->bool {
            out.z=(h0-I(yEdge))/sigma;
            if(!out.z.valid())return false;
            out.fastQ=false;
            I pdf;
            if(useAvx2Edge) {
                const bool sameEndpoints=(out.z.lo==out.z.hi);
                const bool tightPoint=!sameEndpoints&&((out.z.hi-out.z.lo)<=1e-12L)&&!(out.z.lo<0.L&&out.z.hi>0.L);
                if(sameEndpoints||tightPoint) {
                    const Ball zB=ball(out.z);
                    if(!zB.valid())return false;
                    Ball qB,pB;
                    fastNormalPair(zB,qB,pB,nullptr);
                    const I qIval=intersect(interval(qB),0.L,.5L);
                    pdf=intersect(interval(pB),0.L,.4L);
                    if(!qIval.valid()||!pdf.valid())return false;
                    out.qLo=qIval;out.qHi=qIval;
                    out.cdf=(out.z.hi<=0.L)?qIval:(I(1)-qIval);
                    out.fastQ=true;
                    if(needPrim) {
                        const Ball pPrim=zB.value>=0.0?zB+(-zB*qB+pB):zB*qB+pB;
                        out.prim=intersect(interval(pPrim),0.L,infinity);
                        if(!out.prim.valid())return false;
                    }
                } else {
                    I qLo,pLo,qHi,pHi;
                    fastNormalPointPairI(out.z.lo,qLo,pLo,nullptr);
                    fastNormalPointPairI(out.z.hi,qHi,pHi,nullptr);
                    if(!qLo.valid()||!pLo.valid()||!qHi.valid()||!pHi.valid())return false;
                    out.qLo=qLo;out.qHi=qHi;
                    const I cLo=(out.z.lo<0.L)?qLo:(I(1)-qLo);
                    const I cHi=(out.z.hi<0.L)?qHi:(I(1)-qHi);
                    out.cdf={cLo.lo,cHi.hi};
                    out.fastQ=true;
                    const L absLo=std::abs(out.z.lo),absHi=std::abs(out.z.hi);
                    const I pMax=(absLo>=absHi)?pLo:pHi;
                    const I pMin=(out.z.lo<=0.L&&out.z.hi>=0.L)?pdfAtZeroI:((absLo<=absHi)?pLo:pHi);
                    pdf={pMax.lo,pMin.hi};
                    if(needPrim) {
                        const auto ptPrim=[&](L xv,const I& qv,const I& pv) {
                            if(xv>0.L)return I(xv)+intersect(I(-xv)*qv+pv,0.L,infinity);
                            return intersect(I(xv)*qv+pv,0.L,infinity);
                        };
                        out.prim={ptPrim(out.z.lo,qLo,pLo).lo,ptPrim(out.z.hi,qHi,pHi).hi};
                        if(!out.prim.valid())return false;
                    }
                }
            } else {
                if(needPrim) {
                    out.prim=gaussianPrimitive(out.z,work);
                    if(!out.prim.valid())return false;
                }
                pdf=pdfI(out.z,work);
                if(!pdf.valid())return false;
            }
            I hPrev(1),hCurr=out.z;
            for(unsigned k=0;k<=jetDegree-2;++k) {
                const I hk=(k==0)?I(1):(k==1?out.z:hCurr);
                const I val=hk*pdf;
                out.dDens[k]=(k&1u)?-val:val;
                if(!out.dDens[k].valid())return false;
                if(k>=1&&k<jetDegree-2) {
                    const I hNext=out.z*hCurr-I(k)*hPrev;
                    hPrev=hCurr;hCurr=hNext;
                }
            }
            return true;
        };
        const auto fastCdfDiff=[&](const EdgeCache& hiE,const EdgeCache& loE)->I {
            if(!hiE.fastQ||!loE.fastQ)return cdfDifference(hiE.z,loE.z,work);
            I value;
            if(loE.z.lo>=0.L) {
                const I qLow={loE.qHi.lo,loE.qLo.hi};
                const I qHigh={hiE.qHi.lo,hiE.qLo.hi};
                value=qLow-qHigh;
            } else if(hiE.z.hi<=0.L) {
                const I qNegHigh={hiE.qLo.lo,hiE.qHi.hi};
                const I qNegLow={loE.qLo.lo,loE.qHi.hi};
                value=qNegHigh-qNegLow;
            } else {
                value=hiE.cdf-loE.cdf;
            }
            return intersect(value,0.L,1.L);
        };
        bool hasPrevEdge=false;double prevEdgeY=0;
        EdgeCache pPrev{},pCurr{},rPrev{},rCurr{};
        const unsigned coeffStart=column.degree==0?0u:column.degree+1u;
        const L farMargin=12.0L*sigma.hi*(1.0L+64.0L*lepsilon);
        const L skySkipY=range[0].hi+farMargin;
        const L groundSkipY=range[0].lo-farMargin;
        farErr=upperPositive<true>((I(signature.pixelPitchRad).hi*width.hi*encoded(table::q12).hi)/area.lo+ltiny);
        if(degree==3){column.groundRowEnd=0u;column.skyRowBegin=signature.height;}
        for(unsigned row=0;row<signature.height;++row){
            const double low=(row-.5*signature.height)*signature.pixelPitchRad,high=low+signature.pixelPitchRad;
            if(static_cast<L>(low)>=skySkipY) {
                if(degree==3&&column.skyRowBegin==signature.height)column.skyRowBegin=row;
                for(unsigned k=coeffStart;k<=degree;++k) {
                    if(k<4u)slab.setCoeff3(row,k,{0.0,0.0});
                    else s7Build->setCoeff7(row,k-4u,{0.0,0.0});
                }
                errors[row]=farErr;
                if(degree==3u)slab.rLast4[row]=0.0;
                hasPrevEdge=false;
                continue;
            }
            if(static_cast<L>(high)<=groundSkipY) {
                if(degree==3)column.groundRowEnd=row+1u;
                if(coeffStart==0u)slab.setCoeff3(row,0u,midpoint<true>(I(high)-I(low)));
                for(unsigned k=std::max(1u,coeffStart);k<=degree;++k) {
                    if(k<4u)slab.setCoeff3(row,k,{0.0,0.0});
                    else s7Build->setCoeff7(row,k-4u,{0.0,0.0});
                }
                errors[row]=farErr;
                if(degree==3u)slab.rLast4[row]=0.0;
                hasPrevEdge=false;
                continue;
            }
            if(!hasPrevEdge||low!=prevEdgeY) {
                if(!computeEdge(point[0],low,true,pPrev)||!computeEdge(range[0],low,false,rPrev))return false;
            }
            if(!computeEdge(point[0],high,true,pCurr)||!computeEdge(range[0],high,false,rCurr))return false;
            std::array<I,maximumDegree+1> pDeriv{},rDeriv{};
            pDeriv[0]=intersect(sigma*(pPrev.prim-pCurr.prim),0,(I(high)-I(low)).hi);
            pDeriv[1]=fastCdfDiff(pPrev,pCurr);
            rDeriv[1]=fastCdfDiff(rPrev,rCurr);
            if(!pDeriv[0].valid()||!pDeriv[1].valid()||!rDeriv[1].valid())return false;
            for(unsigned n=2;n<=jetDegree;++n) {
                pDeriv[n]=(pPrev.dDens[n-2]-pCurr.dDens[n-2])/sigmaPowers[n-2];
                rDeriv[n]=(rPrev.dDens[n-2]-rCurr.dDens[n-2])/sigmaPowers[n-2];
                if(!pDeriv[n].valid()||!rDeriv[n].valid())return false;
            }
            std::array<I,maximumDegree+1> pScaled{},rScaled{};
            for(unsigned n=1;n<=jetDegree;++n) {
                pScaled[n]=pDeriv[n]/factorials[n];
                rScaled[n]=rDeriv[n]/factorials[n];
                if(!pScaled[n].valid()||!rScaled[n].valid())return false;
            }
            // Compute only the newly needed coefficients [coeffStart..degree]
            // (identical operation prefix: term[n][k] == 0 for k < n), plus
            // verify jetDegree validity, and compute bound[jetDegree] directly.
            for(unsigned k=coeffStart;k<=degree;++k) {
                I coeff=(k==0)?pDeriv[0]:I(0);
                for(unsigned n=1;n<=k;++n)coeff=coeff+pointTerms[n][k]*pScaled[n];
                if(!coeff.valid())return false;
                const Mid m=midpoint<true>(coeff);
                if(!std::isfinite(m.error))return false;
                if(k<4u)slab.setCoeff3(row,k,m);
                else s7Build->setCoeff7(row,k-4u,m);
            }
            I pLast(0),rLast(0);
            for(unsigned n=1;n<=jetDegree;++n) {
                pLast=pLast+pointTerms[n][jetDegree]*pScaled[n];
                rLast=rLast+rangeTerms[n][jetDegree]*rScaled[n];
            }
            if(!pLast.valid()||!rLast.valid())return false;
            errors[row]=upperPositive<true>((I(magnitude(rLast))*width*mu/area).hi);
            if(degree==3u)slab.rLast4[row]=upperPositive<true>((I(magnitude(rLast))/area).hi);
            pPrev=pCurr;
            rPrev=rCurr;
            prevEdgeY=high;
            hasPrevEdge=true;
        }
        } // !builtViaBall
        auto& slab=*column.slab;
        // Precompute SoA degree-3 tables and exact uncut-column V5 contractions
        // once per column (safely published under sharedColumns::once).
        if(degree==3) {
            column.deg3SoaReady=true;
            {
                const double pitchD=signature.pixelPitchRad;
                double gndErr=0.0;
                const unsigned gEnd=std::min<unsigned>(column.groundRowEnd,signature.height);
                for(unsigned row=0;row<gEnd;++row) {
                    const double e=upperPositiveD<16>(std::abs(slab.c0v[row]-pitchD)+slab.c0e[row]);
                    if(e>gndErr)gndErr=e;
                }
                column.groundC0MaxErr=gndErr;
                column.groundFarErr=farErr;
                double mc0v=0,mc0e=0,mc1v=0,mc1e=0,mc2v=0,mc2e=0,mc3v=0,mc3e=0,mrem=0,mrl4=0;
                const unsigned sBeg=std::min<unsigned>(column.skyRowBegin,signature.height);
                for(unsigned row=gEnd;row<sBeg;++row) {
                    mc0v=std::max(mc0v,std::abs(slab.c0v[row]));mc0e=std::max(mc0e,slab.c0e[row]);
                    mc1v=std::max(mc1v,std::abs(slab.c1v[row]));mc1e=std::max(mc1e,slab.c1e[row]);
                    mc2v=std::max(mc2v,std::abs(slab.c2v[row]));mc2e=std::max(mc2e,slab.c2e[row]);
                    mc3v=std::max(mc3v,std::abs(slab.c3v[row]));mc3e=std::max(mc3e,slab.c3e[row]);
                    mrem=std::max(mrem,slab.remainder4[row]);
                    mrl4=std::max(mrl4,slab.rLast4[row]);
                }
                column.hMaxC0v=mc0v;column.hMaxC0e=mc0e;
                column.hMaxC1v=mc1v;column.hMaxC1e=mc1e;
                column.hMaxC2v=mc2v;column.hMaxC2e=mc2e;
                column.hMaxC3v=mc3v;column.hMaxC3e=mc3e;
                column.hMaxRem4=mrem;column.hMaxRLast4=mrl4;
                double ac0v=mc0v,ac0e=std::max(mc0e,column.groundC0MaxErr),arem=mrem;
                for(unsigned row=0;row<gEnd;++row) {
                    ac0v=std::max(ac0v,std::abs(slab.c0v[row]));
                    ac0e=std::max(ac0e,slab.c0e[row]);
                    arem=std::max(arem,slab.remainder4[row]);
                }
                for(unsigned row=sBeg;row<signature.height;++row) {
                    arem=std::max(arem,slab.remainder4[row]);
                }
                column.allMaxC0v=std::max(ac0v,pitchD);column.allMaxC0e=ac0e;column.allMaxRem4=arem;
                std::uint64_t fLo=0u,fHi=0u;
                for(unsigned row=0u;row<signature.height;++row) {
                    if(upperPositiveD<256>(slab.remainder4[row]+extraTailD)>fieldBudget) {
                        if(row<64u)fLo|=(1ull<<row);
                        else if(row<128u)fHi|=(1ull<<(row-64u));
                    }
                }
                column.deg3FailMaskLo=fLo;column.deg3FailMaskHi=fHi;
            }
            const auto* cgCol=sharedGeom?&sharedGeom->cols[index]:nullptr;
            bool uncutOk=false;
            if(cgCol) {
                column.domPrims=cgCol->domPrims;
                if(cgCol->uncut3Valid) {
                    column.uncutMass3=cgCol->uncutMass3;
                    uncutOk=true;
                }
            } else {
                initColumnDomPrimsV5(column.domPrims,column.xDomain.lo,column.xDomain.hi,
                    column.pixelLow,column.pixelHigh,signature.psfSigmaRad);
#if FSIM_CONIC_HAS_AVX2
                if(conicHasAvx2Fma())
                    uncutOk=combineMomentsDeg3Avx2(column.pixelLow,column.pixelHigh,signature.psfSigmaRad,
                        column.anchorBall,column.spanLim,column.domPrims.loPrims3,column.domPrims.hiPrims3,column.uncutMass3);
                else
#endif
                    uncutOk=fastMomentsMidUncachedV5(column.xDomain.lo,column.xDomain.hi,column.pixelLow,column.pixelHigh,
                        signature.psfSigmaRad,column.anchor,3,nullptr,column.uncutMass3,nullptr,&column.domPrims);
            }
            if(uncutOk) {
                column.uncutMass0=column.uncutMass3[0];
                column.uncut0Valid=true;
                const double normalizer=signature.pixelPitchRad*signature.pixelPitchRad;
                const double invNorm=1.0/normalizer;
                const double m0v=column.uncutMass3[0].value,m0e=column.uncutMass3[0].error,absM0=std::abs(m0v);
                const double m1v=column.uncutMass3[1].value,m1e=column.uncutMass3[1].error,absM1=std::abs(m1v);
                const double m2v=column.uncutMass3[2].value,m2e=column.uncutMass3[2].error,absM2=std::abs(m2v);
                const double m3v=column.uncutMass3[3].value,m3e=column.uncutMass3[3].error,absM3=std::abs(m3v);
                constexpr double ops3=14.0;
                constexpr double gamma3=ops3*depsilon/(1.0-ops3*depsilon);
                constexpr double maxZeroLowerErr=1e-18;
                const double zeroBaseErr=absM0*maxZeroLowerErr+maxZeroLowerErr*m0e+ops3*dtiny;
                const unsigned gEnd=std::min<unsigned>(column.groundRowEnd,signature.height);
                const unsigned sBeg=std::min<unsigned>(column.skyRowBegin,signature.height);
                bool allZeroOk=true;
                double maxZeroB=0.0,uAbsM=0.0,uErrM=0.0;
                for(unsigned row=0u;row<gEnd;++row) {
                    const double cv=slab.c0v[row],ce=slab.c0e[row];
                    const double val=cv*m0v;
                    const double absS=std::abs(val);
                    const double errS=std::abs(cv)*m0e+absM0*ce+ce*m0e;
                    slab.uncutVal3[row]=val;
                    slab.uncutAbs3[row]=absS;
                    slab.uncutErr3[row]=errS;
                    if(absS>uAbsM)uAbsM=absS;
                    if(errS>uErrM)uErrM=errS;
                    const double err0=errS+zeroBaseErr+gamma3*absS;
                    const double v0=val*invNorm;
                    const double tot0=err0*invAreaHiD+depsilon*std::abs(v0)+dtiny+slab.remainder4[row]+extraTailD;
                    const double cl0=std::clamp(v0,0.0,1.0);
                    const double b0=upperPositiveD<256>(tot0+std::abs(v0-cl0));
                    slab.uncutZeroField3[row]=cl0;
                    if(!std::isfinite(v0)||!std::isfinite(b0)||b0>fieldBudget)allZeroOk=false;
                    else if(b0>maxZeroB)maxZeroB=b0;
                }
                for(unsigned row=gEnd;row<sBeg;++row) {
                    const double c0v=slab.c0v[row],c0e=slab.c0e[row];
                    const double c1v=slab.c1v[row],c1e=slab.c1e[row];
                    const double c2v=slab.c2v[row],c2e=slab.c2e[row];
                    const double c3v=slab.c3v[row],c3e=slab.c3e[row];
                    const double p0=c0v*m0v,p1=c1v*m1v,p2=c2v*m2v,p3=c3v*m3v;
                    const double val=p0+p1+p2+p3;
                    const double absS=std::abs(p0)+std::abs(p1)+std::abs(p2)+std::abs(p3);
                    const double errS=
                        (std::abs(c0v)*m0e+absM0*c0e+c0e*m0e)+
                        (std::abs(c1v)*m1e+absM1*c1e+c1e*m1e)+
                        (std::abs(c2v)*m2e+absM2*c2e+c2e*m2e)+
                        (std::abs(c3v)*m3e+absM3*c3e+c3e*m3e);
                    slab.uncutVal3[row]=val;
                    slab.uncutAbs3[row]=absS;
                    slab.uncutErr3[row]=errS;
                    if(absS>uAbsM)uAbsM=absS;
                    if(errS>uErrM)uErrM=errS;
                    const double err0=errS+zeroBaseErr+gamma3*absS;
                    const double v0=val*invNorm;
                    const double tot0=err0*invAreaHiD+depsilon*std::abs(v0)+dtiny+slab.remainder4[row]+extraTailD;
                    const double cl0=std::clamp(v0,0.0,1.0);
                    const double b0=upperPositiveD<256>(tot0+std::abs(v0-cl0));
                    slab.uncutZeroField3[row]=cl0;
                    if(!std::isfinite(v0)||!std::isfinite(b0)||b0>fieldBudget)allZeroOk=false;
                    else if(b0>maxZeroB)maxZeroB=b0;
                }
                if(sBeg<signature.height) {
                    const double totSky=zeroBaseErr*invAreaHiD+dtiny+farErr+extraTailD;
                    const double bSky=upperPositiveD<256>(totSky);
                    if(!std::isfinite(bSky)||bSky>fieldBudget)allZeroOk=false;
                    else if(bSky>maxZeroB)maxZeroB=bSky;
                    const unsigned nSky=signature.height-sBeg;
                    std::memset(slab.uncutVal3+sBeg,0,nSky*sizeof(double));
                    std::memset(slab.uncutAbs3+sBeg,0,nSky*sizeof(double));
                    std::memset(slab.uncutErr3+sBeg,0,nSky*sizeof(double));
                    std::memset(slab.uncutZeroField3+sBeg,0,nSky*sizeof(double));
                }
                column.uncutZeroAllOk=allZeroOk;
                column.uncutZeroMaxBound=maxZeroB;
                column.uMaxAbs3=uAbsM;
                column.uMaxErr3=uErrM;
                column.uncut3Valid=true;
            }
            // Pre-certify zero sky-row skip bound when lower[row] == {0, <= 1e-18}
            // and |mass[0].value| <= pitch + 1e-6, mass[0].error <= 1e-6.
            {
                constexpr double ops3=12.0;
                const double c0eMax=(1e-18+dtiny)*(1.0+32.0*depsilon);
                const double errMax=(signature.pixelPitchRad+1e-6)*c0eMax+c0eMax*1e-6+ops3*dtiny;
                const double totMax=errMax*invAreaHiD+dtiny+farErr+extraTailD;
                const double skyB=upperPositiveD<256>(totMax);
                column.skyZeroBound=skyB;
                column.skyZeroOk=std::isfinite(skyB)&&skyB<=fieldBudget;
            }
        } else if(degree==7) {
            auto& s7=*column.slab7;
            const unsigned gEnd=std::min<unsigned>(column.groundRowEnd,signature.height);
            const unsigned sBeg=std::min<unsigned>(column.skyRowBegin,signature.height);
            double mc4v=0.0,mc4e=0.0,mc5v=0.0,mc5e=0.0,mc6v=0.0,mc6e=0.0,mc7v=0.0,mc7e=0.0;
            double arem8=(gEnd>0u||sBeg<signature.height)?farErr:0.0;
            for(unsigned row=gEnd;row<sBeg;++row) {
                mc4v=std::max(mc4v,std::abs(s7.c4v[row]));mc4e=std::max(mc4e,s7.c4e[row]);
                mc5v=std::max(mc5v,std::abs(s7.c5v[row]));mc5e=std::max(mc5e,s7.c5e[row]);
                mc6v=std::max(mc6v,std::abs(s7.c6v[row]));mc6e=std::max(mc6e,s7.c6e[row]);
                mc7v=std::max(mc7v,std::abs(s7.c7v[row]));mc7e=std::max(mc7e,s7.c7e[row]);
                if(s7.rem8[row]>arem8)arem8=s7.rem8[row];
            }
            for(unsigned row=0u;row<gEnd;++row)if(s7.rem8[row]>arem8)arem8=s7.rem8[row];
            for(unsigned row=sBeg;row<signature.height;++row)if(s7.rem8[row]>arem8)arem8=s7.rem8[row];
            column.hMaxC4v=mc4v;column.hMaxC4e=mc4e;
            column.hMaxC5v=mc5v;column.hMaxC5e=mc5e;
            column.hMaxC6v=mc6v;column.hMaxC6e=mc6e;
            column.hMaxC7v=mc7v;column.hMaxC7e=mc7e;
            column.allMaxRem8=arem8;
            const auto* cgCol=sharedGeom?&sharedGeom->cols[index]:nullptr;
            bool u7Ok=false;
            if(cgCol&&cgCol->uncut7Valid) {
                column.uncutMass7=cgCol->uncutMass7;
                u7Ok=true;
            } else {
                u7Ok=fastMomentsMidUncachedV5(column.xDomain.lo,column.xDomain.hi,column.pixelLow,column.pixelHigh,
                    signature.psfSigmaRad,column.anchor,7,nullptr,column.uncutMass7,nullptr);
            }
            if(u7Ok) {
                const double normalizer=signature.pixelPitchRad*signature.pixelPitchRad;
                const double invNorm=1.0/normalizer;
                const double m0v=column.uncutMass7[0].value,m0e=column.uncutMass7[0].error,absM0=std::abs(m0v);
                const double m1v=column.uncutMass7[1].value,m1e=column.uncutMass7[1].error,absM1=std::abs(m1v);
                const double m2v=column.uncutMass7[2].value,m2e=column.uncutMass7[2].error,absM2=std::abs(m2v);
                const double m3v=column.uncutMass7[3].value,m3e=column.uncutMass7[3].error,absM3=std::abs(m3v);
                const double m4v=column.uncutMass7[4].value,m4e=column.uncutMass7[4].error,absM4=std::abs(m4v);
                const double m5v=column.uncutMass7[5].value,m5e=column.uncutMass7[5].error,absM5=std::abs(m5v);
                const double m6v=column.uncutMass7[6].value,m6e=column.uncutMass7[6].error,absM6=std::abs(m6v);
                const double m7v=column.uncutMass7[7].value,m7e=column.uncutMass7[7].error,absM7=std::abs(m7v);
                constexpr double ops7=22.0;
                constexpr double gamma7=ops7*depsilon/(1.0-ops7*depsilon);
                constexpr double maxZeroLowerErr=1e-18;
                const double zeroBaseErr=absM0*maxZeroLowerErr+maxZeroLowerErr*m0e+ops7*dtiny;
                bool allZeroOk7=true;
                double maxZeroB7=0.0,uAbsM7=0.0,uErrM7=0.0;
                for(unsigned row=0u;row<gEnd;++row) {
                    const double cv=slab.c0v[row],ce=slab.c0e[row];
                    const double val=cv*m0v;
                    const double absS=std::abs(val);
                    const double errS=std::abs(cv)*m0e+absM0*ce+ce*m0e;
                    s7.uncutVal7[row]=val;
                    s7.uncutAbs7[row]=absS;
                    s7.uncutErr7[row]=errS;
                    if(absS>uAbsM7)uAbsM7=absS;
                    if(errS>uErrM7)uErrM7=errS;
                    const double err0=errS+zeroBaseErr+gamma7*absS;
                    const double v0=val*invNorm;
                    const double tot0=err0*invAreaHiD+depsilon*std::abs(v0)+dtiny+s7.rem8[row]+extraTailD;
                    const double cl0=std::clamp(v0,0.0,1.0);
                    const double b0=upperPositiveD<384>(tot0+std::abs(v0-cl0));
                    s7.uncutZeroField7[row]=cl0;
                    if(!std::isfinite(v0)||!std::isfinite(b0)||b0>fieldBudget)allZeroOk7=false;
                    else if(b0>maxZeroB7)maxZeroB7=b0;
                }
                for(unsigned row=gEnd;row<sBeg;++row) {
                    const double c0v=slab.c0v[row],c0e=slab.c0e[row],c1v=slab.c1v[row],c1e=slab.c1e[row];
                    const double c2v=slab.c2v[row],c2e=slab.c2e[row],c3v=slab.c3v[row],c3e=slab.c3e[row];
                    const double c4v=s7.c4v[row],c4e=s7.c4e[row],c5v=s7.c5v[row],c5e=s7.c5e[row];
                    const double c6v=s7.c6v[row],c6e=s7.c6e[row],c7v=s7.c7v[row],c7e=s7.c7e[row];
                    const double p0=c0v*m0v,p1=c1v*m1v,p2=c2v*m2v,p3=c3v*m3v;
                    const double p4=c4v*m4v,p5=c5v*m5v,p6=c6v*m6v,p7=c7v*m7v;
                    const double val=(p0+p1+p2+p3)+(p4+p5+p6+p7);
                    const double absS=(std::abs(p0)+std::abs(p1)+std::abs(p2)+std::abs(p3))+
                                      (std::abs(p4)+std::abs(p5)+std::abs(p6)+std::abs(p7));
                    const double errS=
                        (std::abs(c0v)*m0e+absM0*c0e+c0e*m0e)+(std::abs(c1v)*m1e+absM1*c1e+c1e*m1e)+
                        (std::abs(c2v)*m2e+absM2*c2e+c2e*m2e)+(std::abs(c3v)*m3e+absM3*c3e+c3e*m3e)+
                        (std::abs(c4v)*m4e+absM4*c4e+c4e*m4e)+(std::abs(c5v)*m5e+absM5*c5e+c5e*m5e)+
                        (std::abs(c6v)*m6e+absM6*c6e+c6e*m6e)+(std::abs(c7v)*m7e+absM7*c7e+c7e*m7e);
                    s7.uncutVal7[row]=val;
                    s7.uncutAbs7[row]=absS;
                    s7.uncutErr7[row]=errS;
                    if(absS>uAbsM7)uAbsM7=absS;
                    if(errS>uErrM7)uErrM7=errS;
                    const double err0=errS+zeroBaseErr+gamma7*absS;
                    const double v0=val*invNorm;
                    const double tot0=err0*invAreaHiD+depsilon*std::abs(v0)+dtiny+s7.rem8[row]+extraTailD;
                    const double cl0=std::clamp(v0,0.0,1.0);
                    const double b0=upperPositiveD<384>(tot0+std::abs(v0-cl0));
                    s7.uncutZeroField7[row]=cl0;
                    if(!std::isfinite(v0)||!std::isfinite(b0)||b0>fieldBudget)allZeroOk7=false;
                    else if(b0>maxZeroB7)maxZeroB7=b0;
                }
                if(sBeg<signature.height) {
                    const double totSky=zeroBaseErr*invAreaHiD+dtiny+farErr+extraTailD;
                    const double bSky=upperPositiveD<384>(totSky);
                    if(!std::isfinite(bSky)||bSky>fieldBudget)allZeroOk7=false;
                    else if(bSky>maxZeroB7)maxZeroB7=bSky;
                    const unsigned nSky=signature.height-sBeg;
                    std::memset(s7.uncutVal7+sBeg,0,nSky*sizeof(double));
                    std::memset(s7.uncutAbs7+sBeg,0,nSky*sizeof(double));
                    std::memset(s7.uncutErr7+sBeg,0,nSky*sizeof(double));
                    std::memset(s7.uncutZeroField7+sBeg,0,nSky*sizeof(double));
                }
                column.uncutZeroAllOk7=allZeroOk7;
                column.uncutZeroMaxBound7=maxZeroB7;
                column.uMaxAbs7=uAbsM7;
                column.uMaxErr7=uErrM7;
                column.uncut7Valid=true;
            }
            column.deg7SoaReady=true;
        }
        column.degree=degree;if(work)++work->preparedColumns;return true;
    }

    bool clippedRootsBallV5(Ball yB,L leftEdge,L rightEdge,std::array<I,4>& roots,unsigned& rootCount) const noexcept {
        if(!yB.valid())return false;
        const auto& g=geomBall;
        const Ball n=g.a+g.c*yB;
        Ball cands[2]{};unsigned candCount=0u;
        if(g.hZero) {
            const double bLo=ballLoD(g.b),bHi=ballHiD(g.b);
            if(bLo<=0.0&&bHi>=0.0)return false;
            cands[candCount++]=(-n)/g.b;
        } else {
            const Ball aa=ballSquare(g.b)-g.hh*g.g11;
            if(!aa.valid()||(ballLoD(aa)<=0.0&&ballHiD(aa)>=0.0))return false;
            const Ball bb=Ball(2.0)*(n*g.b-g.hh*(g.g01+g.g12*yB));
            const Ball cc=ballSquare(n)-g.hh*(g.g00+Ball(2.0)*g.g02*yB+g.g22*ballSquare(yB));
            const Ball disc=ballSquare(bb)-Ball(4.0)*aa*cc;
            if(!disc.valid())return false;
            if(ballHiD(disc)<0.0)return true;
            if(ballLoD(disc)<=0.0)return false;
            const Ball rad=ballSqrt(disc);
            if(!rad.valid())return false;
            const Ball denom=Ball(2.0)*aa;
            cands[candCount++]=(-bb-rad)/denom;
            cands[candCount++]=(-bb+rad)/denom;
        }
        const double leftD=static_cast<double>(leftEdge),rightD=static_cast<double>(rightEdge);
        const unsigned savedCount=rootCount;
        for(unsigned idx=0u;idx<candCount;++idx) {
            const Ball cand=cands[idx];
            const Ball ang=ballAtan(cand);
            if(!ang.valid()){rootCount=savedCount;return false;}
            const double angLo=ballLoD(ang),angHi=ballHiD(ang);
            if(angHi<=leftD||angLo>=rightD)continue;
            if(!g.hZero) {
                const Ball num=n+g.b*cand;
                if(!num.valid()){rootCount=savedCount;return false;}
                const double nLo=ballLoD(num),nHi=ballHiD(num);
                if((g.hPos&&nHi<0.0)||(g.hNeg&&nLo>0.0))continue;
                if(!((g.hPos&&nLo>0.0)||(g.hNeg&&nHi<0.0))){rootCount=savedCount;return false;}
            }
            if(rootCount>=4u){rootCount=savedCount;return false;}
            const I angI=interval(ang);
            if(!angI.valid()){rootCount=savedCount;return false;}
            roots[rootCount++]=intersect(angI,leftEdge,rightEdge);
        }
        return true;
    }

    bool clippedRootsV5(I y,L leftEdge,L rightEdge,std::array<I,4>& roots,unsigned& rootCount) const {
        const auto& g=geometry;const I n=g.a+g.c*y;
        std::array<I,2> candidates{};unsigned candidateCount=0;
        if(exactZero(g.h)) {
            if(g.b.lo<=0&&g.b.hi>=0) {
                const I range=n+g.b*tanIV5(I(leftEdge,rightEdge));
                return range.valid()&&(range.lo>0||range.hi<0);
            }
            candidates[candidateCount++]=-n/g.b;
        } else {
            const I hh=g.h*g.h,aa=g.b*g.b-hh*g.g11;
            const I bb=I(2)*(n*g.b-hh*(g.g01+g.g12*y));
            const I cc=n*n-hh*(g.g00+I(2)*g.g02*y+g.g22*y*y);
            if(!aa.valid()||(aa.lo<=0&&aa.hi>=0))return false;
            const I discriminant=bb*bb-I(4)*aa*cc;
            if(!discriminant.valid())return false;
            if(discriminant.hi<0)return true;
            if(discriminant.lo<=0)return false; // Uncertain tangent: native fallback.
            const I radical=sqrtI(discriminant);
            if(!radical.valid())return false;
            const I denom=I(2)*aa;
            candidates[candidateCount++]=(-bb-radical)/denom;
            candidates[candidateCount++]=(-bb+radical)/denom;
        }
        for(unsigned idx=0;idx<candidateCount;++idx) {
            const I candidate=candidates[idx];
            const I angle=atanIV5(candidate);
            if(!angle.valid())return false;
            if(angle.hi<=leftEdge||angle.lo>=rightEdge)continue;
            const I numerator=n+g.b*candidate;
            if(!exactZero(g.h)) {
                if((g.h.lo>0&&numerator.hi<0)||(g.h.hi<0&&numerator.lo>0))continue;
                if(!((g.h.lo>0&&numerator.lo>0)||(g.h.hi<0&&numerator.hi<0)))return false;
            }
            if(rootCount>=4)return false;
            roots[rootCount++]=intersect(angle,leftEdge,rightEdge);
        }
        return true;
    }

#if FSIM_CONIC_HAS_AVX2
    __attribute__((target("avx2,fma")))
    bool sumV5Batch3Avx2(unsigned col,unsigned row0,unsigned rowCount,
        const std::array<Mid,8>& mass,const double* lowerV,const double* lowerE,
        double* colField,double* colError) const noexcept {
        const auto& column=columns[col];
        const auto& slab=*column.slab;
        const double* __restrict c0vP=slab.c0v+row0;
        const double* __restrict c0eP=slab.c0e+row0;
        const double* __restrict c1vP=slab.c1v+row0;
        const double* __restrict c1eP=slab.c1e+row0;
        const double* __restrict c2vP=slab.c2v+row0;
        const double* __restrict c2eP=slab.c2e+row0;
        const double* __restrict c3vP=slab.c3v+row0;
        const double* __restrict c3eP=slab.c3e+row0;
        const double* __restrict remP=slab.remainder4+row0;
        const double* __restrict lvP=lowerV+row0;
        const double* __restrict leP=lowerE+row0;
        double* __restrict outFP=colField+row0;
        double* __restrict outEP=colError+row0;

        const __m256d signMask=_mm256_set1_pd(-0.0);
        const __m256d vEps=_mm256_set1_pd(depsilon);
        const __m256d vTiny=_mm256_set1_pd(dtiny);
        const __m256d vC0Scale=_mm256_set1_pd(1.0+32.0*depsilon);
        const __m256d m0v=_mm256_set1_pd(mass[0].value),m0e=_mm256_set1_pd(mass[0].error),am0=_mm256_set1_pd(std::abs(mass[0].value));
        const __m256d m1v=_mm256_set1_pd(mass[1].value),m1e=_mm256_set1_pd(mass[1].error),am1=_mm256_set1_pd(std::abs(mass[1].value));
        const __m256d m2v=_mm256_set1_pd(mass[2].value),m2e=_mm256_set1_pd(mass[2].error),am2=_mm256_set1_pd(std::abs(mass[2].value));
        const __m256d m3v=_mm256_set1_pd(mass[3].value),m3e=_mm256_set1_pd(mass[3].error),am3=_mm256_set1_pd(std::abs(mass[3].value));
        constexpr double ops=12.0;
        constexpr double gammaVal=ops*depsilon/(1.0-ops*depsilon);
        const __m256d vGamma=_mm256_set1_pd(gammaVal);
        const __m256d vOpsTiny=_mm256_set1_pd(ops*dtiny);
        const __m256d vNorm=_mm256_set1_pd(signature.pixelPitchRad*signature.pixelPitchRad);
        const __m256d vInvArea=_mm256_set1_pd(invAreaHiD);
        const __m256d vExtraTail=_mm256_set1_pd(extraTailD);
        const __m256d vZero=_mm256_setzero_pd(),vOne=_mm256_set1_pd(1.0);
        constexpr double bGamma=256.0*depsilon/(1.0-256.0*depsilon);
        constexpr double bScale=(1.0/(1.0-bGamma))*(1.0+4.0*depsilon);
        const __m256d vBScale=_mm256_set1_pd(bScale);
        const __m256d vBPad=_mm256_set1_pd(512.0*dtiny);
        const __m256d vBudget=_mm256_set1_pd(fieldBudget);
        const __m256i vOneI=_mm256_set1_epi64x(1);

        unsigned i=0;
        for(;i+4u<=rowCount;i+=4u) {
            const __m256d rawC0v=_mm256_loadu_pd(c0vP+i),rawC0e=_mm256_loadu_pd(c0eP+i);
            const __m256d lv=_mm256_loadu_pd(lvP+i),le=_mm256_loadu_pd(leP+i);
            const __m256d c0v=_mm256_sub_pd(rawC0v,lv);
            const __m256d aRawC0=_mm256_andnot_pd(signMask,rawC0v);
            const __m256d aLv=_mm256_andnot_pd(signMask,lv);
            const __m256d c0e=_mm256_mul_pd(_mm256_add_pd(_mm256_add_pd(_mm256_add_pd(rawC0e,le),
                _mm256_mul_pd(vEps,_mm256_add_pd(aRawC0,aLv))),vTiny),vC0Scale);
            const __m256d c1v=_mm256_loadu_pd(c1vP+i),c1e=_mm256_loadu_pd(c1eP+i);
            const __m256d c2v=_mm256_loadu_pd(c2vP+i),c2e=_mm256_loadu_pd(c2eP+i);
            const __m256d c3v=_mm256_loadu_pd(c3vP+i),c3e=_mm256_loadu_pd(c3eP+i);

            const __m256d p0=_mm256_mul_pd(c0v,m0v);
            const __m256d p1=_mm256_mul_pd(c1v,m1v);
            const __m256d p2=_mm256_mul_pd(c2v,m2v);
            const __m256d p3=_mm256_mul_pd(c3v,m3v);
            const __m256d num=_mm256_add_pd(_mm256_add_pd(_mm256_add_pd(p0,p1),p2),p3);

            const __m256d absS=_mm256_add_pd(
                _mm256_add_pd(_mm256_andnot_pd(signMask,p0),_mm256_andnot_pd(signMask,p1)),
                _mm256_add_pd(_mm256_andnot_pd(signMask,p2),_mm256_andnot_pd(signMask,p3)));

            __m256d err=_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c0v),m0e,_mm256_fmadd_pd(am0,c0e,_mm256_mul_pd(c0e,m0e)));
            err=_mm256_add_pd(err,_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c1v),m1e,_mm256_fmadd_pd(am1,c1e,_mm256_mul_pd(c1e,m1e))));
            err=_mm256_add_pd(err,_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c2v),m2e,_mm256_fmadd_pd(am2,c2e,_mm256_mul_pd(c2e,m2e))));
            err=_mm256_add_pd(err,_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c3v),m3e,_mm256_fmadd_pd(am3,c3e,_mm256_mul_pd(c3e,m3e))));
            err=_mm256_add_pd(_mm256_fmadd_pd(vGamma,absS,err),vOpsTiny);

            const __m256d val=_mm256_div_pd(num,vNorm);
            const __m256d aVal=_mm256_andnot_pd(signMask,val);
            const __m256d rem=_mm256_loadu_pd(remP+i);
            const __m256d totalErr=_mm256_add_pd(_mm256_add_pd(_mm256_fmadd_pd(err,vInvArea,_mm256_fmadd_pd(vEps,aVal,vTiny)),rem),vExtraTail);
            const __m256d clamped=_mm256_min_pd(_mm256_max_pd(val,vZero),vOne);
            const __m256d clampGap=_mm256_andnot_pd(signMask,_mm256_sub_pd(val,clamped));
            const __m256d scaled=_mm256_fmadd_pd(_mm256_add_pd(totalErr,clampGap),vBScale,vBPad);
            const __m256d bound=_mm256_castsi256_pd(_mm256_add_epi64(_mm256_castpd_si256(scaled),vOneI));
            const __m256d okB=_mm256_cmp_pd(bound,vBudget,_CMP_LE_OQ);
            const __m256d okV=_mm256_cmp_pd(val,val,_CMP_EQ_OQ);
            if(_mm256_movemask_pd(_mm256_and_pd(okB,okV))!=0xF)return false;
            _mm256_storeu_pd(outFP+i,clamped);
            _mm256_storeu_pd(outEP+i,bound);
        }
        for(;i<rowCount;++i) {
            const unsigned row=row0+i;
            double v=0,e=0;
            if(!sumV5(row,col,3u,mass,{lowerV[row],lowerE[row]},v,e))return false;
            colField[row]=v;colError[row]=e;
        }
        return true;
    }

    __attribute__((target("avx2,fma")))
    bool sumV5Batch7Avx2(unsigned col,unsigned row0,unsigned rowCount,
        const std::array<Mid,8>& mass,const double* lowerV,const double* lowerE,
        double* colField,double* colError) const noexcept {
        const auto& column=columns[col];
        const auto& slab=*column.slab;
        const auto& slab7=*column.slab7;
        const double* __restrict c0vP=slab.c0v+row0;
        const double* __restrict c0eP=slab.c0e+row0;
        const double* __restrict c1vP=slab.c1v+row0;
        const double* __restrict c1eP=slab.c1e+row0;
        const double* __restrict c2vP=slab.c2v+row0;
        const double* __restrict c2eP=slab.c2e+row0;
        const double* __restrict c3vP=slab.c3v+row0;
        const double* __restrict c3eP=slab.c3e+row0;
        const double* __restrict c4vP=slab7.c4v+row0;
        const double* __restrict c4eP=slab7.c4e+row0;
        const double* __restrict c5vP=slab7.c5v+row0;
        const double* __restrict c5eP=slab7.c5e+row0;
        const double* __restrict c6vP=slab7.c6v+row0;
        const double* __restrict c6eP=slab7.c6e+row0;
        const double* __restrict c7vP=slab7.c7v+row0;
        const double* __restrict c7eP=slab7.c7e+row0;
        const double* __restrict remP=slab7.rem8+row0;
        const double* __restrict lvP=lowerV+row0;
        const double* __restrict leP=lowerE+row0;
        double* __restrict outFP=colField+row0;
        double* __restrict outEP=colError+row0;

        const __m256d signMask=_mm256_set1_pd(-0.0);
        const __m256d vEps=_mm256_set1_pd(depsilon);
        const __m256d vTiny=_mm256_set1_pd(dtiny);
        const __m256d vC0Scale=_mm256_set1_pd(1.0+32.0*depsilon);
        const __m256d m0v=_mm256_set1_pd(mass[0].value),m0e=_mm256_set1_pd(mass[0].error),am0=_mm256_set1_pd(std::abs(mass[0].value));
        const __m256d m1v=_mm256_set1_pd(mass[1].value),m1e=_mm256_set1_pd(mass[1].error),am1=_mm256_set1_pd(std::abs(mass[1].value));
        const __m256d m2v=_mm256_set1_pd(mass[2].value),m2e=_mm256_set1_pd(mass[2].error),am2=_mm256_set1_pd(std::abs(mass[2].value));
        const __m256d m3v=_mm256_set1_pd(mass[3].value),m3e=_mm256_set1_pd(mass[3].error),am3=_mm256_set1_pd(std::abs(mass[3].value));
        const __m256d m4v=_mm256_set1_pd(mass[4].value),m4e=_mm256_set1_pd(mass[4].error),am4=_mm256_set1_pd(std::abs(mass[4].value));
        const __m256d m5v=_mm256_set1_pd(mass[5].value),m5e=_mm256_set1_pd(mass[5].error),am5=_mm256_set1_pd(std::abs(mass[5].value));
        const __m256d m6v=_mm256_set1_pd(mass[6].value),m6e=_mm256_set1_pd(mass[6].error),am6=_mm256_set1_pd(std::abs(mass[6].value));
        const __m256d m7v=_mm256_set1_pd(mass[7].value),m7e=_mm256_set1_pd(mass[7].error),am7=_mm256_set1_pd(std::abs(mass[7].value));
        constexpr double ops=20.0;
        constexpr double gammaVal=ops*depsilon/(1.0-ops*depsilon);
        const __m256d vGamma=_mm256_set1_pd(gammaVal),vOpsTiny=_mm256_set1_pd(ops*dtiny);
        const __m256d vNorm=_mm256_set1_pd(signature.pixelPitchRad*signature.pixelPitchRad);
        const __m256d vInvArea=_mm256_set1_pd(invAreaHiD),vExtraTail=_mm256_set1_pd(extraTailD);
        const __m256d vZero=_mm256_setzero_pd(),vOne=_mm256_set1_pd(1.0);
        constexpr double bGamma=384.0*depsilon/(1.0-384.0*depsilon);
        constexpr double bScale=(1.0/(1.0-bGamma))*(1.0+4.0*depsilon);
        const __m256d vBScale=_mm256_set1_pd(bScale),vBPad=_mm256_set1_pd(768.0*dtiny);
        const __m256d vBudget=_mm256_set1_pd(fieldBudget);
        const __m256i vOneI=_mm256_set1_epi64x(1);

        unsigned i=0u;
        for(;i+4u<=rowCount;i+=4u) {
            const __m256d rawC0v=_mm256_loadu_pd(c0vP+i),rawC0e=_mm256_loadu_pd(c0eP+i);
            const __m256d lv=_mm256_loadu_pd(lvP+i),le=_mm256_loadu_pd(leP+i);
            const __m256d c0v=_mm256_sub_pd(rawC0v,lv);
            const __m256d c0e=_mm256_mul_pd(_mm256_add_pd(_mm256_add_pd(_mm256_add_pd(rawC0e,le),
                _mm256_mul_pd(vEps,_mm256_add_pd(_mm256_andnot_pd(signMask,rawC0v),_mm256_andnot_pd(signMask,lv)))),vTiny),vC0Scale);
            const __m256d c1v=_mm256_loadu_pd(c1vP+i),c1e=_mm256_loadu_pd(c1eP+i);
            const __m256d c2v=_mm256_loadu_pd(c2vP+i),c2e=_mm256_loadu_pd(c2eP+i);
            const __m256d c3v=_mm256_loadu_pd(c3vP+i),c3e=_mm256_loadu_pd(c3eP+i);
            const __m256d c4v=_mm256_loadu_pd(c4vP+i),c4e=_mm256_loadu_pd(c4eP+i);
            const __m256d c5v=_mm256_loadu_pd(c5vP+i),c5e=_mm256_loadu_pd(c5eP+i);
            const __m256d c6v=_mm256_loadu_pd(c6vP+i),c6e=_mm256_loadu_pd(c6eP+i);
            const __m256d c7v=_mm256_loadu_pd(c7vP+i),c7e=_mm256_loadu_pd(c7eP+i);

            const __m256d p0=_mm256_mul_pd(c0v,m0v),p1=_mm256_mul_pd(c1v,m1v);
            const __m256d p2=_mm256_mul_pd(c2v,m2v),p3=_mm256_mul_pd(c3v,m3v);
            const __m256d p4=_mm256_mul_pd(c4v,m4v),p5=_mm256_mul_pd(c5v,m5v);
            const __m256d p6=_mm256_mul_pd(c6v,m6v),p7=_mm256_mul_pd(c7v,m7v);
            const __m256d num=_mm256_add_pd(
                _mm256_add_pd(_mm256_add_pd(p0,p1),_mm256_add_pd(p2,p3)),
                _mm256_add_pd(_mm256_add_pd(p4,p5),_mm256_add_pd(p6,p7)));
            const __m256d absS=_mm256_add_pd(
                _mm256_add_pd(_mm256_add_pd(_mm256_andnot_pd(signMask,p0),_mm256_andnot_pd(signMask,p1)),
                              _mm256_add_pd(_mm256_andnot_pd(signMask,p2),_mm256_andnot_pd(signMask,p3))),
                _mm256_add_pd(_mm256_add_pd(_mm256_andnot_pd(signMask,p4),_mm256_andnot_pd(signMask,p5)),
                              _mm256_add_pd(_mm256_andnot_pd(signMask,p6),_mm256_andnot_pd(signMask,p7))));

            __m256d err=_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c0v),m0e,_mm256_fmadd_pd(am0,c0e,_mm256_mul_pd(c0e,m0e)));
            err=_mm256_add_pd(err,_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c1v),m1e,_mm256_fmadd_pd(am1,c1e,_mm256_mul_pd(c1e,m1e))));
            err=_mm256_add_pd(err,_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c2v),m2e,_mm256_fmadd_pd(am2,c2e,_mm256_mul_pd(c2e,m2e))));
            err=_mm256_add_pd(err,_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c3v),m3e,_mm256_fmadd_pd(am3,c3e,_mm256_mul_pd(c3e,m3e))));
            err=_mm256_add_pd(err,_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c4v),m4e,_mm256_fmadd_pd(am4,c4e,_mm256_mul_pd(c4e,m4e))));
            err=_mm256_add_pd(err,_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c5v),m5e,_mm256_fmadd_pd(am5,c5e,_mm256_mul_pd(c5e,m5e))));
            err=_mm256_add_pd(err,_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c6v),m6e,_mm256_fmadd_pd(am6,c6e,_mm256_mul_pd(c6e,m6e))));
            err=_mm256_add_pd(err,_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c7v),m7e,_mm256_fmadd_pd(am7,c7e,_mm256_mul_pd(c7e,m7e))));
            err=_mm256_add_pd(_mm256_fmadd_pd(vGamma,absS,err),vOpsTiny);

            const __m256d val=_mm256_div_pd(num,vNorm);
            const __m256d aVal=_mm256_andnot_pd(signMask,val);
            const __m256d totalErr=_mm256_add_pd(_mm256_add_pd(_mm256_fmadd_pd(err,vInvArea,_mm256_fmadd_pd(vEps,aVal,vTiny)),_mm256_loadu_pd(remP+i)),vExtraTail);
            const __m256d clamped=_mm256_min_pd(_mm256_max_pd(val,vZero),vOne);
            const __m256d clampGap=_mm256_andnot_pd(signMask,_mm256_sub_pd(val,clamped));
            const __m256d scaled=_mm256_fmadd_pd(_mm256_add_pd(totalErr,clampGap),vBScale,vBPad);
            const __m256d bound=_mm256_castsi256_pd(_mm256_add_epi64(_mm256_castpd_si256(scaled),vOneI));
            const __m256d okB=_mm256_cmp_pd(bound,vBudget,_CMP_LE_OQ);
            const __m256d okV=_mm256_cmp_pd(val,val,_CMP_EQ_OQ);
            if(_mm256_movemask_pd(_mm256_and_pd(okB,okV))!=0xF)return false;
            _mm256_storeu_pd(outFP+i,clamped);
            _mm256_storeu_pd(outEP+i,bound);
        }
        for(;i<rowCount;++i) {
            const unsigned row=row0+i;
            double v=0,e=0;
            if(!sumV5(row,col,7u,mass,{lowerV[row],lowerE[row]},v,e))return false;
            colField[row]=v;colError[row]=e;
        }
        return true;
    }

    __attribute__((target("avx2,fma")))
    static void fmaddScaledRowAvx2(double* __restrict dst,const double* __restrict src,double scale,unsigned n) noexcept {
        const __m256d vS=_mm256_set1_pd(scale);
        unsigned i=0;
        for(;i+8u<=n;i+=8u) {
            _mm256_storeu_pd(dst+i,_mm256_fmadd_pd(_mm256_loadu_pd(src+i),vS,_mm256_loadu_pd(dst+i)));
            _mm256_storeu_pd(dst+i+4u,_mm256_fmadd_pd(_mm256_loadu_pd(src+i+4u),vS,_mm256_loadu_pd(dst+i+4u)));
        }
        for(;i+4u<=n;i+=4u)
            _mm256_storeu_pd(dst+i,_mm256_fmadd_pd(_mm256_loadu_pd(src+i),vS,_mm256_loadu_pd(dst+i)));
        for(;i<n;++i)dst[i]+=src[i]*scale;
    }

    __attribute__((target("avx2,fma")))
    static double dotProductAvx2(const double* __restrict a,const double* __restrict b,unsigned n) noexcept {
        __m256d acc0=_mm256_setzero_pd(),acc1=_mm256_setzero_pd();
        unsigned i=0;
        for(;i+8u<=n;i+=8u) {
            acc0=_mm256_fmadd_pd(_mm256_loadu_pd(a+i),_mm256_loadu_pd(b+i),acc0);
            acc1=_mm256_fmadd_pd(_mm256_loadu_pd(a+i+4u),_mm256_loadu_pd(b+i+4u),acc1);
        }
        acc0=_mm256_add_pd(acc0,acc1);
        for(;i+4u<=n;i+=4u)acc0=_mm256_fmadd_pd(_mm256_loadu_pd(a+i),_mm256_loadu_pd(b+i),acc0);
        alignas(32) double tmp[4];
        _mm256_store_pd(tmp,acc0);
        double sum=(tmp[0]+tmp[1])+(tmp[2]+tmp[3]);
        for(;i<n;++i)sum+=a[i]*b[i];
        return sum;
    }

    __attribute__((target("avx2,fma")))
    static double sumWeightsAvx2(const double* __restrict w,unsigned n) noexcept {
        __m256d acc0=_mm256_setzero_pd(),acc1=_mm256_setzero_pd();
        unsigned i=0;
        for(;i+8u<=n;i+=8u) {
            acc0=_mm256_add_pd(acc0,_mm256_loadu_pd(w+i));
            acc1=_mm256_add_pd(acc1,_mm256_loadu_pd(w+i+4u));
        }
        acc0=_mm256_add_pd(acc0,acc1);
        for(;i+4u<=n;i+=4u)acc0=_mm256_add_pd(acc0,_mm256_loadu_pd(w+i));
        alignas(32) double tmp[4];
        _mm256_store_pd(tmp,acc0);
        double sum=(tmp[0]+tmp[1])+(tmp[2]+tmp[3]);
        for(;i<n;++i)sum+=w[i];
        return sum;
    }

    __attribute__((target("avx2,fma")))
    static void dot4MomentsAvx2(const double* __restrict c0,const double* __restrict c1,
        const double* __restrict c2,const double* __restrict c3,
        const double* __restrict w,unsigned n,
        double& s0,double& s1,double& s2,double& s3) noexcept {
        __m256d a0=_mm256_setzero_pd(),a1=_mm256_setzero_pd(),a2=_mm256_setzero_pd(),a3=_mm256_setzero_pd();
        unsigned i=0;
        for(;i+4u<=n;i+=4u) {
            const __m256d vw=_mm256_loadu_pd(w+i);
            a0=_mm256_fmadd_pd(_mm256_loadu_pd(c0+i),vw,a0);
            a1=_mm256_fmadd_pd(_mm256_loadu_pd(c1+i),vw,a1);
            a2=_mm256_fmadd_pd(_mm256_loadu_pd(c2+i),vw,a2);
            a3=_mm256_fmadd_pd(_mm256_loadu_pd(c3+i),vw,a3);
        }
        alignas(32) double t0[4],t1[4],t2[4],t3[4];
        _mm256_store_pd(t0,a0);_mm256_store_pd(t1,a1);_mm256_store_pd(t2,a2);_mm256_store_pd(t3,a3);
        double r0=(t0[0]+t0[1])+(t0[2]+t0[3]);
        double r1=(t1[0]+t1[1])+(t1[2]+t1[3]);
        double r2=(t2[0]+t2[1])+(t2[2]+t2[3]);
        double r3=(t3[0]+t3[1])+(t3[2]+t3[3]);
        for(;i<n;++i) {
            const double wi=w[i];
            r0+=c0[i]*wi;r1+=c1[i]*wi;r2+=c2[i]*wi;r3+=c3[i]*wi;
        }
        s0=r0;s1=r1;s2=r2;s3=r3;
    }

    __attribute__((target("avx2,fma")))
    static void dot8MomentsAvx2(
        const double* __restrict c0,const double* __restrict c1,
        const double* __restrict c2,const double* __restrict c3,
        const double* __restrict c4,const double* __restrict c5,
        const double* __restrict c6,const double* __restrict c7,
        const double* __restrict w,unsigned n,
        double& s0,double& s1,double& s2,double& s3,
        double& s4,double& s5,double& s6,double& s7) noexcept {
        __m256d a0=_mm256_setzero_pd(),a1=_mm256_setzero_pd(),a2=_mm256_setzero_pd(),a3=_mm256_setzero_pd();
        __m256d a4=_mm256_setzero_pd(),a5=_mm256_setzero_pd(),a6=_mm256_setzero_pd(),a7=_mm256_setzero_pd();
        unsigned i=0;
        for(;i+4u<=n;i+=4u) {
            const __m256d vw=_mm256_loadu_pd(w+i);
            a0=_mm256_fmadd_pd(_mm256_loadu_pd(c0+i),vw,a0);
            a1=_mm256_fmadd_pd(_mm256_loadu_pd(c1+i),vw,a1);
            a2=_mm256_fmadd_pd(_mm256_loadu_pd(c2+i),vw,a2);
            a3=_mm256_fmadd_pd(_mm256_loadu_pd(c3+i),vw,a3);
            a4=_mm256_fmadd_pd(_mm256_loadu_pd(c4+i),vw,a4);
            a5=_mm256_fmadd_pd(_mm256_loadu_pd(c5+i),vw,a5);
            a6=_mm256_fmadd_pd(_mm256_loadu_pd(c6+i),vw,a6);
            a7=_mm256_fmadd_pd(_mm256_loadu_pd(c7+i),vw,a7);
        }
        alignas(32) double t[8][4];
        _mm256_store_pd(t[0],a0);_mm256_store_pd(t[1],a1);_mm256_store_pd(t[2],a2);_mm256_store_pd(t[3],a3);
        _mm256_store_pd(t[4],a4);_mm256_store_pd(t[5],a5);_mm256_store_pd(t[6],a6);_mm256_store_pd(t[7],a7);
        double r0=(t[0][0]+t[0][1])+(t[0][2]+t[0][3]);
        double r1=(t[1][0]+t[1][1])+(t[1][2]+t[1][3]);
        double r2=(t[2][0]+t[2][1])+(t[2][2]+t[2][3]);
        double r3=(t[3][0]+t[3][1])+(t[3][2]+t[3][3]);
        double r4=(t[4][0]+t[4][1])+(t[4][2]+t[4][3]);
        double r5=(t[5][0]+t[5][1])+(t[5][2]+t[5][3]);
        double r6=(t[6][0]+t[6][1])+(t[6][2]+t[6][3]);
        double r7=(t[7][0]+t[7][1])+(t[7][2]+t[7][3]);
        for(;i<n;++i) {
            const double wi=w[i];
            r0+=c0[i]*wi;r1+=c1[i]*wi;r2+=c2[i]*wi;r3+=c3[i]*wi;
            r4+=c4[i]*wi;r5+=c5[i]*wi;r6+=c6[i]*wi;r7+=c7[i]*wi;
        }
        s0=r0;s1=r1;s2=r2;s3=r3;s4=r4;s5=r5;s6=r6;s7=r7;
    }

    bool certifyCut3GroundScalar(const Column& col,const Mid& m0,double lowerZeroErr,
        double& outClamped,double& outBound) const noexcept {
        const double pitchD=signature.pixelPitchRad;
        const double normalizer=pitchD*pitchD;
        const double c0e=(col.groundC0MaxErr+lowerZeroErr+depsilon*pitchD+dtiny)*(1.0+32.0*depsilon);
        const double m0v=m0.value,m0e=m0.error,am0=std::abs(m0v);
        const double num=pitchD*m0v;
        const double absS=std::abs(num);
        constexpr double ops=12.0,gammaVal=ops*depsilon/(1.0-ops*depsilon);
        const double err=pitchD*m0e+am0*c0e+c0e*m0e+gammaVal*absS+ops*dtiny;
        const double val=num/normalizer;
        const double totalErr=err*invAreaHiD+depsilon*std::abs(val)+dtiny+col.groundFarErr+extraTailD;
        const double clamped=std::clamp(val,0.0,1.0);
        const double bound=upperPositiveD<256>(totalErr+std::abs(val-clamped));
        if(!std::isfinite(val)||!std::isfinite(bound)||bound>fieldBudget)return false;
        outClamped=clamped;
        outBound=bound;
        return true;
    }

    bool certifyCut3HorizonScalar(const Column& col,const Mid* mass,
        double lowerZeroErr,double& outBound) const noexcept {
        const double c0eMax=(col.hMaxC0e+lowerZeroErr+depsilon*col.hMaxC0v+dtiny)*(1.0+32.0*depsilon);
        const double am0=std::abs(mass[0].value),am1=std::abs(mass[1].value),am2=std::abs(mass[2].value),am3=std::abs(mass[3].value);
        const double absSumMax=col.hMaxC0v*am0+col.hMaxC1v*am1+col.hMaxC2v*am2+col.hMaxC3v*am3;
        constexpr double ops=12.0,gammaVal=ops*depsilon/(1.0-ops*depsilon);
        const double errMax=
            (col.hMaxC0v*mass[0].error+am0*c0eMax+c0eMax*mass[0].error)+
            (col.hMaxC1v*mass[1].error+am1*col.hMaxC1e+col.hMaxC1e*mass[1].error)+
            (col.hMaxC2v*mass[2].error+am2*col.hMaxC2e+col.hMaxC2e*mass[2].error)+
            (col.hMaxC3v*mass[3].error+am3*col.hMaxC3e+col.hMaxC3e*mass[3].error)+
            gammaVal*absSumMax+ops*dtiny;
        const double valMax=absSumMax*invAreaHiD;
        // Include 128*eps*valMax for linear weight-sum rearrangement over <=128 non-negative row weights.
        const double totalErrMax=errMax*invAreaHiD+132.0*depsilon*valMax+dtiny+col.hMaxRem4+extraTailD;
        const double bound=upperPositiveD<256>(totalErrMax);
        if(!std::isfinite(bound)||bound>fieldBudget)return false;
        outBound=bound;
        return true;
    }
    inline bool certifyCut3HorizonScalar(const Column& col,const std::array<Mid,8>& mass,
        double lowerZeroErr,double& outBound) const noexcept {
        return certifyCut3HorizonScalar(col,mass.data(),lowerZeroErr,outBound);
    }

    bool certifyUncut3FullScalar(const Column& col,double maxLowerV,double maxLowerE,
        double& outBound) const noexcept {
        const Mid m0=col.uncutMass3[0];
        const double am0=std::abs(m0.value),m0e=m0.error;
        const double absSumMax=col.uMaxAbs3+maxLowerV*am0;
        constexpr double ops=14.0,gammaVal=ops*depsilon/(1.0-ops*depsilon);
        const double errMax=col.uMaxErr3+maxLowerV*m0e+am0*maxLowerE+maxLowerE*m0e+gammaVal*absSumMax+ops*dtiny;
        const double valMax=absSumMax*invAreaHiD;
        const double rearrEps=static_cast<double>(signature.width+signature.height+16u)*depsilon;
        const double totalErrMax=errMax*invAreaHiD+rearrEps*valMax+dtiny+col.allMaxRem4+extraTailD;
        const double bound=upperPositiveD<256>(totalErrMax);
        if(!std::isfinite(bound)||bound>fieldBudget)return false;
        outBound=bound;
        return true;
    }

    inline double cutMom4Upper(const Column& col,double x0D,double x1D,const Mid& m0,const Mid& m2) const noexcept {
        const double anc=col.anchorBall.value,aErr=col.anchorBall.radius;
        const double dMax=upperPositiveD<16>(std::max(std::abs(x0D-anc),std::abs(x1D-anc))+aErr);
        const double d2=upperPositiveD<16>(dMax*dMax);
        const double d4=upperPositiveD<16>(d2*d2);
        const double m0Hi=upperPositiveD<8>(std::abs(m0.value)+m0.error);
        const double m2Hi=upperPositiveD<8>(std::abs(m2.value)+m2.error);
        return std::min(upperPositiveD<16>(d2*m2Hi),upperPositiveD<16>(d4*m0Hi));
    }

    inline double cutRem4FromMom4(const Column& col,double mom4) const noexcept {
        if(!(col.hMaxRLast4>0.0))return col.groundFarErr;
        const double cutHRem=std::min(col.hMaxRem4,upperPositiveD<32>(col.hMaxRLast4*mom4));
        return std::max(col.groundFarErr,cutHRem);
    }

    inline double cutRem4Upper(const Column& col,double x0D,double x1D,const Mid& m0,const Mid& m2) const noexcept {
        if(!(col.hMaxRLast4>0.0))return col.groundFarErr;
        return cutRem4FromMom4(col,cutMom4Upper(col,x0D,x1D,m0,m2));
    }

    inline bool cutIntervalMayCertifyDeg3(const Column& col,double x0D,double x1D,unsigned r0,unsigned r1) const noexcept {
        if(!col.colDeg3MustFail(r0,r1))return true;
        if(!(col.hMaxRLast4>0.0))return true;
        const double sigmaD=signature.psfSigmaRad,pitchD=signature.pixelPitchRad;
        const double anc=col.anchorBall.value;
        const double dMax=std::max(std::abs(x0D-anc),std::abs(x1D-anc));
        const double d2=dMax*dMax,d4=d2*d2;
        if(col.hMaxRLast4*d4*std::min(x1D-x0D,pitchD)<=0.85*fieldBudget)return true;
        if(x1D<col.pixelLow-7.0*sigmaD||x0D>col.pixelHigh+7.0*sigmaD) {
            // Q(z) <= exp(-0.5*z^2)/(z*sqrt(2*pi)); quick estimate for z >= 7.0 -> Q(7) ~ 1.3e-12.
            const double z=(x1D<col.pixelLow)?((col.pixelLow-x1D)/sigmaD):((x0D-col.pixelHigh)/sigmaD);
            if(z>=7.2)return true;
            if(col.hMaxRLast4*d4*pitchD*1.5e-12<=0.85*fieldBudget)return true;
        }
        return false;
    }

    bool certifyCut3FullScalarWithRem(const Column& col,const Mid* mass,
        double maxLowerV,double maxLowerE,double cutRem4,double& outBound) const noexcept {
        const double c0vAbsMax=col.allMaxC0v+maxLowerV;
        const double c0eMax=(col.allMaxC0e+maxLowerE+depsilon*c0vAbsMax+dtiny)*(1.0+32.0*depsilon);
        const double am0=std::abs(mass[0].value),am1=std::abs(mass[1].value),am2=std::abs(mass[2].value),am3=std::abs(mass[3].value);
        const double absSumMax=c0vAbsMax*am0+col.hMaxC1v*am1+col.hMaxC2v*am2+col.hMaxC3v*am3;
        constexpr double ops=12.0,gammaVal=ops*depsilon/(1.0-ops*depsilon);
        const double errMax=
            (c0vAbsMax*mass[0].error+am0*c0eMax+c0eMax*mass[0].error)+
            (col.hMaxC1v*mass[1].error+am1*col.hMaxC1e+col.hMaxC1e*mass[1].error)+
            (col.hMaxC2v*mass[2].error+am2*col.hMaxC2e+col.hMaxC2e*mass[2].error)+
            (col.hMaxC3v*mass[3].error+am3*col.hMaxC3e+col.hMaxC3e*mass[3].error)+
            gammaVal*absSumMax+ops*dtiny;
        const double valMax=absSumMax*invAreaHiD;
        const double rearrEps=static_cast<double>(signature.width+signature.height+16u)*depsilon;
        const double totalErrMax=errMax*invAreaHiD+rearrEps*valMax+dtiny+cutRem4+extraTailD;
        const double bound=upperPositiveD<256>(totalErrMax);
        if(!std::isfinite(bound)||bound>fieldBudget)return false;
        outBound=bound;
        return true;
    }

    bool certifyCut3FullScalar(const Column& col,const Mid* mass,
        double maxLowerV,double maxLowerE,double& outBound) const noexcept {
        return certifyCut3FullScalarWithRem(col,mass,maxLowerV,maxLowerE,col.allMaxRem4,outBound);
    }
    inline bool certifyCut3FullScalar(const Column& col,const std::array<Mid,8>& mass,
        double maxLowerV,double maxLowerE,double& outBound) const noexcept {
        return certifyCut3FullScalar(col,mass.data(),maxLowerV,maxLowerE,outBound);
    }
    inline bool certifyCut3FullScalar(const Column& col,const std::array<Mid,4>& mass,
        double maxLowerV,double maxLowerE,double& outBound) const noexcept {
        return certifyCut3FullScalar(col,mass.data(),maxLowerV,maxLowerE,outBound);
    }

    bool certifyUncut7FullScalar(const Column& col,double maxLowerV,double maxLowerE,
        double& outBound) const noexcept {
        const Mid m0=col.uncutMass7[0];
        const double am0=std::abs(m0.value),m0e=m0.error;
        const double absSumMax=col.uMaxAbs7+maxLowerV*am0;
        constexpr double ops=22.0,gammaVal=ops*depsilon/(1.0-ops*depsilon);
        const double errMax=col.uMaxErr7+maxLowerV*m0e+am0*maxLowerE+maxLowerE*m0e+gammaVal*absSumMax+ops*dtiny;
        const double valMax=absSumMax*invAreaHiD;
        const double rearrEps=static_cast<double>(signature.width+signature.height+32u)*depsilon;
        const double totalErrMax=errMax*invAreaHiD+rearrEps*valMax+dtiny+col.allMaxRem8+extraTailD;
        const double bound=upperPositiveD<384>(totalErrMax);
        if(!std::isfinite(bound)||bound>fieldBudget)return false;
        outBound=bound;
        return true;
    }

    bool certifyCut7FullScalar(const Column& col,const Mid* mass,
        double maxLowerV,double maxLowerE,double& outBound) const noexcept {
        const double c0vAbsMax=col.allMaxC0v+maxLowerV;
        const double c0eMax=(col.allMaxC0e+maxLowerE+depsilon*c0vAbsMax+dtiny)*(1.0+32.0*depsilon);
        const double am0=std::abs(mass[0].value),am1=std::abs(mass[1].value),am2=std::abs(mass[2].value),am3=std::abs(mass[3].value);
        const double am4=std::abs(mass[4].value),am5=std::abs(mass[5].value),am6=std::abs(mass[6].value),am7=std::abs(mass[7].value);
        const double absSumMax=
            c0vAbsMax*am0+col.hMaxC1v*am1+col.hMaxC2v*am2+col.hMaxC3v*am3+
            col.hMaxC4v*am4+col.hMaxC5v*am5+col.hMaxC6v*am6+col.hMaxC7v*am7;
        constexpr double ops=20.0,gammaVal=ops*depsilon/(1.0-ops*depsilon);
        const double errMax=
            (c0vAbsMax*mass[0].error+am0*c0eMax+c0eMax*mass[0].error)+
            (col.hMaxC1v*mass[1].error+am1*col.hMaxC1e+col.hMaxC1e*mass[1].error)+
            (col.hMaxC2v*mass[2].error+am2*col.hMaxC2e+col.hMaxC2e*mass[2].error)+
            (col.hMaxC3v*mass[3].error+am3*col.hMaxC3e+col.hMaxC3e*mass[3].error)+
            (col.hMaxC4v*mass[4].error+am4*col.hMaxC4e+col.hMaxC4e*mass[4].error)+
            (col.hMaxC5v*mass[5].error+am5*col.hMaxC5e+col.hMaxC5e*mass[5].error)+
            (col.hMaxC6v*mass[6].error+am6*col.hMaxC6e+col.hMaxC6e*mass[6].error)+
            (col.hMaxC7v*mass[7].error+am7*col.hMaxC7e+col.hMaxC7e*mass[7].error)+
            gammaVal*absSumMax+ops*dtiny;
        const double valMax=absSumMax*invAreaHiD;
        const double rearrEps=static_cast<double>(signature.width+signature.height+32u)*depsilon;
        const double totalErrMax=errMax*invAreaHiD+rearrEps*valMax+dtiny+col.allMaxRem8+extraTailD;
        const double bound=upperPositiveD<384>(totalErrMax);
        if(!std::isfinite(bound)||bound>fieldBudget)return false;
        outBound=bound;
        return true;
    }
    inline bool certifyCut7FullScalar(const Column& col,const std::array<Mid,8>& mass,
        double maxLowerV,double maxLowerE,double& outBound) const noexcept {
        return certifyCut7FullScalar(col,mass.data(),maxLowerV,maxLowerE,outBound);
    }

    __attribute__((target("avx2,fma")))
    bool uncut3ContractAvx2(unsigned col,unsigned row0,unsigned rowCount,
        const double* __restrict lowerV,const double* __restrict lowerE,
        const double* __restrict wPtr,double& dotAcc,double& maxErrorOut) const noexcept {
        const auto& column=columns[col];
        const auto& slab=*column.slab;
        const double* __restrict pVP=slab.uncutVal3+row0;
        const double* __restrict pAP=slab.uncutAbs3+row0;
        const double* __restrict pEP=slab.uncutErr3+row0;
        const double* __restrict remP=slab.remainder4+row0;
        const double* __restrict lvP=lowerV+row0;
        const double* __restrict leP=lowerE+row0;

        const Mid m0=column.uncutMass3[0];
        const double m0vS=m0.value,m0eS=m0.error,absM0S=std::abs(m0vS);
        const __m256d signMask=_mm256_set1_pd(-0.0);
        const __m256d vM0v=_mm256_set1_pd(m0vS),vM0e=_mm256_set1_pd(m0eS),vAbsM0=_mm256_set1_pd(absM0S);
        constexpr double ops=14.0;
        constexpr double gammaVal=ops*depsilon/(1.0-ops*depsilon);
        const __m256d vGamma=_mm256_set1_pd(gammaVal),vOpsTiny=_mm256_set1_pd(ops*dtiny);
        const __m256d vEps=_mm256_set1_pd(depsilon),vTiny=_mm256_set1_pd(dtiny);
        const __m256d vNorm=_mm256_set1_pd(signature.pixelPitchRad*signature.pixelPitchRad);
        const __m256d vInvArea=_mm256_set1_pd(invAreaHiD),vExtraTail=_mm256_set1_pd(extraTailD);
        const __m256d vZero=_mm256_setzero_pd(),vOne=_mm256_set1_pd(1.0);
        constexpr double bGamma=256.0*depsilon/(1.0-256.0*depsilon);
        constexpr double bScale=(1.0/(1.0-bGamma))*(1.0+4.0*depsilon);
        const __m256d vBScale=_mm256_set1_pd(bScale),vBPad=_mm256_set1_pd(512.0*dtiny);
        const __m256d vBudget=_mm256_set1_pd(fieldBudget);
        const __m256i vOneI=_mm256_set1_epi64x(1);

        __m256d vAcc=_mm256_setzero_pd(),vMaxErr=_mm256_set1_pd(maxErrorOut);
        unsigned i=0;
        for(;i+4u<=rowCount;i+=4u) {
            const __m256d lv=_mm256_loadu_pd(lvP+i),le=_mm256_loadu_pd(leP+i);
            const __m256d subProd=_mm256_mul_pd(lv,vM0v);
            const __m256d num=_mm256_sub_pd(_mm256_loadu_pd(pVP+i),subProd);
            const __m256d absS=_mm256_add_pd(_mm256_loadu_pd(pAP+i),_mm256_andnot_pd(signMask,subProd));
            __m256d err=_mm256_add_pd(_mm256_loadu_pd(pEP+i),
                _mm256_fmadd_pd(_mm256_andnot_pd(signMask,lv),vM0e,_mm256_fmadd_pd(vAbsM0,le,_mm256_mul_pd(le,vM0e))));
            err=_mm256_add_pd(_mm256_fmadd_pd(vGamma,absS,err),vOpsTiny);
            const __m256d val=_mm256_div_pd(num,vNorm);
            const __m256d aVal=_mm256_andnot_pd(signMask,val);
            const __m256d totalErr=_mm256_add_pd(_mm256_add_pd(_mm256_fmadd_pd(err,vInvArea,_mm256_fmadd_pd(vEps,aVal,vTiny)),_mm256_loadu_pd(remP+i)),vExtraTail);
            const __m256d clamped=_mm256_min_pd(_mm256_max_pd(val,vZero),vOne);
            const __m256d clampGap=_mm256_andnot_pd(signMask,_mm256_sub_pd(val,clamped));
            const __m256d scaled=_mm256_fmadd_pd(_mm256_add_pd(totalErr,clampGap),vBScale,vBPad);
            const __m256d bound=_mm256_castsi256_pd(_mm256_add_epi64(_mm256_castpd_si256(scaled),vOneI));
            const __m256d okB=_mm256_cmp_pd(bound,vBudget,_CMP_LE_OQ);
            const __m256d okV=_mm256_cmp_pd(val,val,_CMP_EQ_OQ);
            if(_mm256_movemask_pd(_mm256_and_pd(okB,okV))!=0xF)return false;
            vAcc=_mm256_fmadd_pd(clamped,_mm256_loadu_pd(wPtr+i),vAcc);
            vMaxErr=_mm256_max_pd(vMaxErr,bound);
        }
        alignas(32) double tmpA[4],tmpE[4];
        _mm256_store_pd(tmpA,vAcc);_mm256_store_pd(tmpE,vMaxErr);
        double localAcc=(tmpA[0]+tmpA[1])+(tmpA[2]+tmpA[3]);
        double localErr=std::max({tmpE[0],tmpE[1],tmpE[2],tmpE[3]});
        const double normalizer=signature.pixelPitchRad*signature.pixelPitchRad;
        for(;i<rowCount;++i) {
            const double lv=lvP[i],le=leP[i];
            const double subProd=lv*m0vS;
            const double num=pVP[i]-subProd;
            const double absS=pAP[i]+std::abs(subProd);
            const double err=pEP[i]+std::abs(lv)*m0eS+absM0S*le+le*m0eS+gammaVal*absS+ops*dtiny;
            const double val=num/normalizer;
            const double totalErr=err*invAreaHiD+depsilon*std::abs(val)+dtiny+remP[i]+extraTailD;
            const double clamped=std::clamp(val,0.0,1.0);
            const double bound=upperPositiveD<256>(totalErr+std::abs(val-clamped));
            if(!std::isfinite(val)||!std::isfinite(bound)||bound>fieldBudget)return false;
            localAcc+=clamped*wPtr[i];
            if(bound>localErr)localErr=bound;
        }
        dotAcc+=localAcc;
        if(localErr>maxErrorOut)maxErrorOut=localErr;
        return true;
    }

    __attribute__((target("avx2,fma")))
    bool sumV5Contract3Avx2(unsigned col,unsigned row0,unsigned rowCount,
        const std::array<Mid,8>& mass,const double* __restrict lowerV,const double* __restrict lowerE,
        const double* __restrict wPtr,double& dotAcc,double& maxErrorOut) const noexcept {
        const auto& column=columns[col];
        const auto& slab=*column.slab;
        const double* __restrict c0vP=slab.c0v+row0;
        const double* __restrict c0eP=slab.c0e+row0;
        const double* __restrict c1vP=slab.c1v+row0;
        const double* __restrict c1eP=slab.c1e+row0;
        const double* __restrict c2vP=slab.c2v+row0;
        const double* __restrict c2eP=slab.c2e+row0;
        const double* __restrict c3vP=slab.c3v+row0;
        const double* __restrict c3eP=slab.c3e+row0;
        const double* __restrict remP=slab.remainder4+row0;
        const double* __restrict lvP=lowerV+row0;
        const double* __restrict leP=lowerE+row0;

        const __m256d signMask=_mm256_set1_pd(-0.0);
        const __m256d vEps=_mm256_set1_pd(depsilon),vTiny=_mm256_set1_pd(dtiny);
        const __m256d vC0Scale=_mm256_set1_pd(1.0+32.0*depsilon);
        const __m256d m0v=_mm256_set1_pd(mass[0].value),m0e=_mm256_set1_pd(mass[0].error),am0=_mm256_set1_pd(std::abs(mass[0].value));
        const __m256d m1v=_mm256_set1_pd(mass[1].value),m1e=_mm256_set1_pd(mass[1].error),am1=_mm256_set1_pd(std::abs(mass[1].value));
        const __m256d m2v=_mm256_set1_pd(mass[2].value),m2e=_mm256_set1_pd(mass[2].error),am2=_mm256_set1_pd(std::abs(mass[2].value));
        const __m256d m3v=_mm256_set1_pd(mass[3].value),m3e=_mm256_set1_pd(mass[3].error),am3=_mm256_set1_pd(std::abs(mass[3].value));
        constexpr double ops=12.0;
        constexpr double gammaVal=ops*depsilon/(1.0-ops*depsilon);
        const __m256d vGamma=_mm256_set1_pd(gammaVal),vOpsTiny=_mm256_set1_pd(ops*dtiny);
        const __m256d vNorm=_mm256_set1_pd(signature.pixelPitchRad*signature.pixelPitchRad);
        const __m256d vInvArea=_mm256_set1_pd(invAreaHiD),vExtraTail=_mm256_set1_pd(extraTailD);
        const __m256d vZero=_mm256_setzero_pd(),vOne=_mm256_set1_pd(1.0);
        constexpr double bGamma=256.0*depsilon/(1.0-256.0*depsilon);
        constexpr double bScale=(1.0/(1.0-bGamma))*(1.0+4.0*depsilon);
        const __m256d vBScale=_mm256_set1_pd(bScale),vBPad=_mm256_set1_pd(512.0*dtiny);
        const __m256d vBudget=_mm256_set1_pd(fieldBudget);
        const __m256i vOneI=_mm256_set1_epi64x(1);

        __m256d vAcc=_mm256_setzero_pd(),vMaxErr=_mm256_set1_pd(maxErrorOut);
        unsigned i=0;
        for(;i+4u<=rowCount;i+=4u) {
            const __m256d rawC0v=_mm256_loadu_pd(c0vP+i),rawC0e=_mm256_loadu_pd(c0eP+i);
            const __m256d lv=_mm256_loadu_pd(lvP+i),le=_mm256_loadu_pd(leP+i);
            const __m256d c0v=_mm256_sub_pd(rawC0v,lv);
            const __m256d c0e=_mm256_mul_pd(_mm256_add_pd(_mm256_add_pd(_mm256_add_pd(rawC0e,le),
                _mm256_mul_pd(vEps,_mm256_add_pd(_mm256_andnot_pd(signMask,rawC0v),_mm256_andnot_pd(signMask,lv)))),vTiny),vC0Scale);
            const __m256d c1v=_mm256_loadu_pd(c1vP+i),c1e=_mm256_loadu_pd(c1eP+i);
            const __m256d c2v=_mm256_loadu_pd(c2vP+i),c2e=_mm256_loadu_pd(c2eP+i);
            const __m256d c3v=_mm256_loadu_pd(c3vP+i),c3e=_mm256_loadu_pd(c3eP+i);

            const __m256d p0=_mm256_mul_pd(c0v,m0v);
            const __m256d p1=_mm256_mul_pd(c1v,m1v);
            const __m256d p2=_mm256_mul_pd(c2v,m2v);
            const __m256d p3=_mm256_mul_pd(c3v,m3v);
            const __m256d num=_mm256_add_pd(_mm256_add_pd(_mm256_add_pd(p0,p1),p2),p3);
            const __m256d absS=_mm256_add_pd(
                _mm256_add_pd(_mm256_andnot_pd(signMask,p0),_mm256_andnot_pd(signMask,p1)),
                _mm256_add_pd(_mm256_andnot_pd(signMask,p2),_mm256_andnot_pd(signMask,p3)));

            __m256d err=_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c0v),m0e,_mm256_fmadd_pd(am0,c0e,_mm256_mul_pd(c0e,m0e)));
            err=_mm256_add_pd(err,_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c1v),m1e,_mm256_fmadd_pd(am1,c1e,_mm256_mul_pd(c1e,m1e))));
            err=_mm256_add_pd(err,_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c2v),m2e,_mm256_fmadd_pd(am2,c2e,_mm256_mul_pd(c2e,m2e))));
            err=_mm256_add_pd(err,_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c3v),m3e,_mm256_fmadd_pd(am3,c3e,_mm256_mul_pd(c3e,m3e))));
            err=_mm256_add_pd(_mm256_fmadd_pd(vGamma,absS,err),vOpsTiny);

            const __m256d val=_mm256_div_pd(num,vNorm);
            const __m256d aVal=_mm256_andnot_pd(signMask,val);
            const __m256d totalErr=_mm256_add_pd(_mm256_add_pd(_mm256_fmadd_pd(err,vInvArea,_mm256_fmadd_pd(vEps,aVal,vTiny)),_mm256_loadu_pd(remP+i)),vExtraTail);
            const __m256d clamped=_mm256_min_pd(_mm256_max_pd(val,vZero),vOne);
            const __m256d clampGap=_mm256_andnot_pd(signMask,_mm256_sub_pd(val,clamped));
            const __m256d scaled=_mm256_fmadd_pd(_mm256_add_pd(totalErr,clampGap),vBScale,vBPad);
            const __m256d bound=_mm256_castsi256_pd(_mm256_add_epi64(_mm256_castpd_si256(scaled),vOneI));
            const __m256d okB=_mm256_cmp_pd(bound,vBudget,_CMP_LE_OQ);
            const __m256d okV=_mm256_cmp_pd(val,val,_CMP_EQ_OQ);
            if(_mm256_movemask_pd(_mm256_and_pd(okB,okV))!=0xF)return false;
            vAcc=_mm256_fmadd_pd(clamped,_mm256_loadu_pd(wPtr+i),vAcc);
            vMaxErr=_mm256_max_pd(vMaxErr,bound);
        }
        alignas(32) double tmpA[4],tmpE[4];
        _mm256_store_pd(tmpA,vAcc);_mm256_store_pd(tmpE,vMaxErr);
        double localAcc=(tmpA[0]+tmpA[1])+(tmpA[2]+tmpA[3]);
        double localErr=std::max({tmpE[0],tmpE[1],tmpE[2],tmpE[3]});
        for(;i<rowCount;++i) {
            const unsigned row=row0+i;
            double v=0,e=0;
            if(!sumV5(row,col,3u,mass,{lowerV[row],lowerE[row]},v,e))return false;
            localAcc+=v*wPtr[i];
            if(e>localErr)localErr=e;
        }
        dotAcc+=localAcc;
        if(localErr>maxErrorOut)maxErrorOut=localErr;
        return true;
    }

    __attribute__((target("avx2,fma")))
    bool groundContractAvx2(double hv,double he,unsigned row0,unsigned rowCount,
        const double* __restrict heightV,const double* __restrict heightE,
        const double* __restrict wPtr,double& dotAcc,double& maxErrorOut) const noexcept {
        const double* __restrict yvP=heightV+row0;
        const double* __restrict yeP=heightE+row0;
        const double absHvS=std::abs(hv);
        const __m256d signMask=_mm256_set1_pd(-0.0);
        const __m256d vHv=_mm256_set1_pd(hv),vHe=_mm256_set1_pd(he),vAbsHv=_mm256_set1_pd(absHvS);
        const __m256d v4Eps=_mm256_set1_pd(4.0*depsilon),v4Tiny=_mm256_set1_pd(4.0*dtiny);
        const __m256d vEps=_mm256_set1_pd(depsilon);
        const __m256d vNorm=_mm256_set1_pd(signature.pixelPitchRad*signature.pixelPitchRad);
        const __m256d vInvArea=_mm256_set1_pd(invAreaHiD),vExtraTail=_mm256_set1_pd(extraTailD);
        const __m256d vZero=_mm256_setzero_pd(),vOne=_mm256_set1_pd(1.0);
        constexpr double bGamma=64.0*depsilon/(1.0-64.0*depsilon);
        constexpr double bScale=(1.0/(1.0-bGamma))*(1.0+4.0*depsilon);
        const __m256d vBScale=_mm256_set1_pd(bScale),vBPad=_mm256_set1_pd(128.0*dtiny);
        const __m256d vBudget=_mm256_set1_pd(fieldBudget);
        const __m256i vOneI=_mm256_set1_epi64x(1);

        __m256d vAcc=_mm256_setzero_pd(),vMaxErr=_mm256_set1_pd(maxErrorOut);
        unsigned i=0;
        for(;i+4u<=rowCount;i+=4u) {
            const __m256d yv=_mm256_loadu_pd(yvP+i),ye=_mm256_loadu_pd(yeP+i);
            const __m256d prod=_mm256_mul_pd(vHv,yv);
            const __m256d val=_mm256_div_pd(prod,vNorm);
            const __m256d aProd=_mm256_andnot_pd(signMask,prod);
            const __m256d aYv=_mm256_andnot_pd(signMask,yv);
            const __m256d aVal=_mm256_andnot_pd(signMask,val);
            const __m256d eNum=_mm256_add_pd(
                _mm256_fmadd_pd(vAbsHv,ye,_mm256_fmadd_pd(aYv,vHe,_mm256_mul_pd(vHe,ye))),
                _mm256_fmadd_pd(v4Eps,aProd,v4Tiny));
            const __m256d err=_mm256_fmadd_pd(eNum,vInvArea,_mm256_fmadd_pd(vEps,aVal,vExtraTail));
            const __m256d clamped=_mm256_min_pd(_mm256_max_pd(val,vZero),vOne);
            const __m256d clampGap=_mm256_andnot_pd(signMask,_mm256_sub_pd(val,clamped));
            const __m256d scaled=_mm256_fmadd_pd(_mm256_add_pd(err,clampGap),vBScale,vBPad);
            const __m256d bound=_mm256_castsi256_pd(_mm256_add_epi64(_mm256_castpd_si256(scaled),vOneI));
            const __m256d okB=_mm256_cmp_pd(bound,vBudget,_CMP_LE_OQ);
            const __m256d okV=_mm256_cmp_pd(val,val,_CMP_EQ_OQ);
            if(_mm256_movemask_pd(_mm256_and_pd(okB,okV))!=0xF)return false;
            vAcc=_mm256_fmadd_pd(clamped,_mm256_loadu_pd(wPtr+i),vAcc);
            vMaxErr=_mm256_max_pd(vMaxErr,bound);
        }
        alignas(32) double tmpA[4],tmpE[4];
        _mm256_store_pd(tmpA,vAcc);_mm256_store_pd(tmpE,vMaxErr);
        double localAcc=(tmpA[0]+tmpA[1])+(tmpA[2]+tmpA[3]);
        double localErr=std::max({tmpE[0],tmpE[1],tmpE[2],tmpE[3]});
        const double normalizer=signature.pixelPitchRad*signature.pixelPitchRad;
        for(;i<rowCount;++i) {
            const double yv=yvP[i],ye=yeP[i];
            const double val=hv*yv/normalizer;
            const double err=(absHvS*ye+std::abs(yv)*he+he*ye+4.0*depsilon*std::abs(hv*yv)+4.0*dtiny)*invAreaHiD+extraTailD+depsilon*std::abs(val);
            const double clamped=std::clamp(val,0.0,1.0);
            const double bound=upperPositiveD<64>(err+std::abs(val-clamped));
            if(!std::isfinite(val)||!std::isfinite(bound)||bound>fieldBudget)return false;
            localAcc+=clamped*wPtr[i];
            if(bound>localErr)localErr=bound;
        }
        dotAcc+=localAcc;
        if(localErr>maxErrorOut)maxErrorOut=localErr;
        return true;
    }

    __attribute__((target("avx2,fma")))
    bool uncut7ContractAvx2(unsigned col,unsigned row0,unsigned rowCount,
        const double* __restrict lowerV,const double* __restrict lowerE,
        const double* __restrict wPtr,double& dotAcc,double& maxErrorOut) const noexcept {
        const auto& column=columns[col];
        const auto& slab7=*column.slab7;
        const double* __restrict pVP=slab7.uncutVal7+row0;
        const double* __restrict pAP=slab7.uncutAbs7+row0;
        const double* __restrict pEP=slab7.uncutErr7+row0;
        const double* __restrict remP=slab7.rem8+row0;
        const double* __restrict lvP=lowerV+row0;
        const double* __restrict leP=lowerE+row0;

        const Mid m0=column.uncutMass7[0];
        const double m0vS=m0.value,m0eS=m0.error,absM0S=std::abs(m0vS);
        const __m256d signMask=_mm256_set1_pd(-0.0);
        const __m256d vM0v=_mm256_set1_pd(m0vS),vM0e=_mm256_set1_pd(m0eS),vAbsM0=_mm256_set1_pd(absM0S);
        constexpr double ops=22.0;
        constexpr double gammaVal=ops*depsilon/(1.0-ops*depsilon);
        const __m256d vGamma=_mm256_set1_pd(gammaVal),vOpsTiny=_mm256_set1_pd(ops*dtiny);
        const __m256d vEps=_mm256_set1_pd(depsilon),vTiny=_mm256_set1_pd(dtiny);
        const __m256d vNorm=_mm256_set1_pd(signature.pixelPitchRad*signature.pixelPitchRad);
        const __m256d vInvArea=_mm256_set1_pd(invAreaHiD),vExtraTail=_mm256_set1_pd(extraTailD);
        const __m256d vZero=_mm256_setzero_pd(),vOne=_mm256_set1_pd(1.0);
        constexpr double bGamma=384.0*depsilon/(1.0-384.0*depsilon);
        constexpr double bScale=(1.0/(1.0-bGamma))*(1.0+4.0*depsilon);
        const __m256d vBScale=_mm256_set1_pd(bScale),vBPad=_mm256_set1_pd(768.0*dtiny);
        const __m256d vBudget=_mm256_set1_pd(fieldBudget);
        const __m256i vOneI=_mm256_set1_epi64x(1);

        __m256d vAcc=_mm256_setzero_pd(),vMaxErr=_mm256_set1_pd(maxErrorOut);
        unsigned i=0u;
        for(;i+4u<=rowCount;i+=4u) {
            const __m256d lv=_mm256_loadu_pd(lvP+i),le=_mm256_loadu_pd(leP+i);
            const __m256d subProd=_mm256_mul_pd(lv,vM0v);
            const __m256d num=_mm256_sub_pd(_mm256_loadu_pd(pVP+i),subProd);
            const __m256d absS=_mm256_add_pd(_mm256_loadu_pd(pAP+i),_mm256_andnot_pd(signMask,subProd));
            __m256d err=_mm256_add_pd(_mm256_loadu_pd(pEP+i),
                _mm256_fmadd_pd(_mm256_andnot_pd(signMask,lv),vM0e,_mm256_fmadd_pd(vAbsM0,le,_mm256_mul_pd(le,vM0e))));
            err=_mm256_add_pd(_mm256_fmadd_pd(vGamma,absS,err),vOpsTiny);
            const __m256d val=_mm256_div_pd(num,vNorm);
            const __m256d aVal=_mm256_andnot_pd(signMask,val);
            const __m256d totalErr=_mm256_add_pd(_mm256_add_pd(_mm256_fmadd_pd(err,vInvArea,_mm256_fmadd_pd(vEps,aVal,vTiny)),_mm256_loadu_pd(remP+i)),vExtraTail);
            const __m256d clamped=_mm256_min_pd(_mm256_max_pd(val,vZero),vOne);
            const __m256d clampGap=_mm256_andnot_pd(signMask,_mm256_sub_pd(val,clamped));
            const __m256d scaled=_mm256_fmadd_pd(_mm256_add_pd(totalErr,clampGap),vBScale,vBPad);
            const __m256d bound=_mm256_castsi256_pd(_mm256_add_epi64(_mm256_castpd_si256(scaled),vOneI));
            const __m256d okB=_mm256_cmp_pd(bound,vBudget,_CMP_LE_OQ);
            const __m256d okV=_mm256_cmp_pd(val,val,_CMP_EQ_OQ);
            if(_mm256_movemask_pd(_mm256_and_pd(okB,okV))!=0xF)return false;
            vAcc=_mm256_fmadd_pd(clamped,_mm256_loadu_pd(wPtr+i),vAcc);
            vMaxErr=_mm256_max_pd(vMaxErr,bound);
        }
        alignas(32) double tmpA[4],tmpE[4];
        _mm256_store_pd(tmpA,vAcc);_mm256_store_pd(tmpE,vMaxErr);
        double localAcc=(tmpA[0]+tmpA[1])+(tmpA[2]+tmpA[3]);
        double localErr=std::max({tmpE[0],tmpE[1],tmpE[2],tmpE[3]});
        const double normalizer=signature.pixelPitchRad*signature.pixelPitchRad;
        for(;i<rowCount;++i) {
            const double lv=lvP[i],le=leP[i];
            const double subProd=lv*m0vS;
            const double num=pVP[i]-subProd;
            const double absS=pAP[i]+std::abs(subProd);
            const double err=pEP[i]+std::abs(lv)*m0eS+absM0S*le+le*m0eS+gammaVal*absS+ops*dtiny;
            const double val=num/normalizer;
            const double totalErr=err*invAreaHiD+depsilon*std::abs(val)+dtiny+remP[i]+extraTailD;
            const double clamped=std::clamp(val,0.0,1.0);
            const double bound=upperPositiveD<384>(totalErr+std::abs(val-clamped));
            if(!std::isfinite(val)||!std::isfinite(bound)||bound>fieldBudget)return false;
            localAcc+=clamped*wPtr[i];
            if(bound>localErr)localErr=bound;
        }
        dotAcc+=localAcc;
        if(localErr>maxErrorOut)maxErrorOut=localErr;
        return true;
    }

    __attribute__((target("avx2,fma")))
    bool sumV5Contract7Avx2(unsigned col,unsigned row0,unsigned rowCount,
        const std::array<Mid,8>& mass,const double* __restrict lowerV,const double* __restrict lowerE,
        const double* __restrict wPtr,double& dotAcc,double& maxErrorOut) const noexcept {
        const auto& column=columns[col];
        const auto& slab=*column.slab;
        const auto& slab7=*column.slab7;
        const double* __restrict c0vP=slab.c0v+row0;
        const double* __restrict c0eP=slab.c0e+row0;
        const double* __restrict c1vP=slab.c1v+row0;
        const double* __restrict c1eP=slab.c1e+row0;
        const double* __restrict c2vP=slab.c2v+row0;
        const double* __restrict c2eP=slab.c2e+row0;
        const double* __restrict c3vP=slab.c3v+row0;
        const double* __restrict c3eP=slab.c3e+row0;
        const double* __restrict c4vP=slab7.c4v+row0;
        const double* __restrict c4eP=slab7.c4e+row0;
        const double* __restrict c5vP=slab7.c5v+row0;
        const double* __restrict c5eP=slab7.c5e+row0;
        const double* __restrict c6vP=slab7.c6v+row0;
        const double* __restrict c6eP=slab7.c6e+row0;
        const double* __restrict c7vP=slab7.c7v+row0;
        const double* __restrict c7eP=slab7.c7e+row0;
        const double* __restrict remP=slab7.rem8+row0;
        const double* __restrict lvP=lowerV+row0;
        const double* __restrict leP=lowerE+row0;

        const __m256d signMask=_mm256_set1_pd(-0.0);
        const __m256d vEps=_mm256_set1_pd(depsilon),vTiny=_mm256_set1_pd(dtiny);
        const __m256d vC0Scale=_mm256_set1_pd(1.0+32.0*depsilon);
        const __m256d m0v=_mm256_set1_pd(mass[0].value),m0e=_mm256_set1_pd(mass[0].error),am0=_mm256_set1_pd(std::abs(mass[0].value));
        const __m256d m1v=_mm256_set1_pd(mass[1].value),m1e=_mm256_set1_pd(mass[1].error),am1=_mm256_set1_pd(std::abs(mass[1].value));
        const __m256d m2v=_mm256_set1_pd(mass[2].value),m2e=_mm256_set1_pd(mass[2].error),am2=_mm256_set1_pd(std::abs(mass[2].value));
        const __m256d m3v=_mm256_set1_pd(mass[3].value),m3e=_mm256_set1_pd(mass[3].error),am3=_mm256_set1_pd(std::abs(mass[3].value));
        const __m256d m4v=_mm256_set1_pd(mass[4].value),m4e=_mm256_set1_pd(mass[4].error),am4=_mm256_set1_pd(std::abs(mass[4].value));
        const __m256d m5v=_mm256_set1_pd(mass[5].value),m5e=_mm256_set1_pd(mass[5].error),am5=_mm256_set1_pd(std::abs(mass[5].value));
        const __m256d m6v=_mm256_set1_pd(mass[6].value),m6e=_mm256_set1_pd(mass[6].error),am6=_mm256_set1_pd(std::abs(mass[6].value));
        const __m256d m7v=_mm256_set1_pd(mass[7].value),m7e=_mm256_set1_pd(mass[7].error),am7=_mm256_set1_pd(std::abs(mass[7].value));
        constexpr double ops=20.0;
        constexpr double gammaVal=ops*depsilon/(1.0-ops*depsilon);
        const __m256d vGamma=_mm256_set1_pd(gammaVal),vOpsTiny=_mm256_set1_pd(ops*dtiny);
        const __m256d vNorm=_mm256_set1_pd(signature.pixelPitchRad*signature.pixelPitchRad);
        const __m256d vInvArea=_mm256_set1_pd(invAreaHiD),vExtraTail=_mm256_set1_pd(extraTailD);
        const __m256d vZero=_mm256_setzero_pd(),vOne=_mm256_set1_pd(1.0);
        constexpr double bGamma=384.0*depsilon/(1.0-384.0*depsilon);
        constexpr double bScale=(1.0/(1.0-bGamma))*(1.0+4.0*depsilon);
        const __m256d vBScale=_mm256_set1_pd(bScale),vBPad=_mm256_set1_pd(768.0*dtiny);
        const __m256d vBudget=_mm256_set1_pd(fieldBudget);
        const __m256i vOneI=_mm256_set1_epi64x(1);

        __m256d vAcc=_mm256_setzero_pd(),vMaxErr=_mm256_set1_pd(maxErrorOut);
        unsigned i=0u;
        for(;i+4u<=rowCount;i+=4u) {
            const __m256d rawC0v=_mm256_loadu_pd(c0vP+i),rawC0e=_mm256_loadu_pd(c0eP+i);
            const __m256d lv=_mm256_loadu_pd(lvP+i),le=_mm256_loadu_pd(leP+i);
            const __m256d c0v=_mm256_sub_pd(rawC0v,lv);
            const __m256d c0e=_mm256_mul_pd(_mm256_add_pd(_mm256_add_pd(_mm256_add_pd(rawC0e,le),
                _mm256_mul_pd(vEps,_mm256_add_pd(_mm256_andnot_pd(signMask,rawC0v),_mm256_andnot_pd(signMask,lv)))),vTiny),vC0Scale);
            const __m256d c1v=_mm256_loadu_pd(c1vP+i),c1e=_mm256_loadu_pd(c1eP+i);
            const __m256d c2v=_mm256_loadu_pd(c2vP+i),c2e=_mm256_loadu_pd(c2eP+i);
            const __m256d c3v=_mm256_loadu_pd(c3vP+i),c3e=_mm256_loadu_pd(c3eP+i);
            const __m256d c4v=_mm256_loadu_pd(c4vP+i),c4e=_mm256_loadu_pd(c4eP+i);
            const __m256d c5v=_mm256_loadu_pd(c5vP+i),c5e=_mm256_loadu_pd(c5eP+i);
            const __m256d c6v=_mm256_loadu_pd(c6vP+i),c6e=_mm256_loadu_pd(c6eP+i);
            const __m256d c7v=_mm256_loadu_pd(c7vP+i),c7e=_mm256_loadu_pd(c7eP+i);

            const __m256d p0=_mm256_mul_pd(c0v,m0v),p1=_mm256_mul_pd(c1v,m1v);
            const __m256d p2=_mm256_mul_pd(c2v,m2v),p3=_mm256_mul_pd(c3v,m3v);
            const __m256d p4=_mm256_mul_pd(c4v,m4v),p5=_mm256_mul_pd(c5v,m5v);
            const __m256d p6=_mm256_mul_pd(c6v,m6v),p7=_mm256_mul_pd(c7v,m7v);
            const __m256d num=_mm256_add_pd(
                _mm256_add_pd(_mm256_add_pd(p0,p1),_mm256_add_pd(p2,p3)),
                _mm256_add_pd(_mm256_add_pd(p4,p5),_mm256_add_pd(p6,p7)));
            const __m256d absS=_mm256_add_pd(
                _mm256_add_pd(_mm256_add_pd(_mm256_andnot_pd(signMask,p0),_mm256_andnot_pd(signMask,p1)),
                              _mm256_add_pd(_mm256_andnot_pd(signMask,p2),_mm256_andnot_pd(signMask,p3))),
                _mm256_add_pd(_mm256_add_pd(_mm256_andnot_pd(signMask,p4),_mm256_andnot_pd(signMask,p5)),
                              _mm256_add_pd(_mm256_andnot_pd(signMask,p6),_mm256_andnot_pd(signMask,p7))));

            __m256d err=_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c0v),m0e,_mm256_fmadd_pd(am0,c0e,_mm256_mul_pd(c0e,m0e)));
            err=_mm256_add_pd(err,_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c1v),m1e,_mm256_fmadd_pd(am1,c1e,_mm256_mul_pd(c1e,m1e))));
            err=_mm256_add_pd(err,_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c2v),m2e,_mm256_fmadd_pd(am2,c2e,_mm256_mul_pd(c2e,m2e))));
            err=_mm256_add_pd(err,_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c3v),m3e,_mm256_fmadd_pd(am3,c3e,_mm256_mul_pd(c3e,m3e))));
            err=_mm256_add_pd(err,_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c4v),m4e,_mm256_fmadd_pd(am4,c4e,_mm256_mul_pd(c4e,m4e))));
            err=_mm256_add_pd(err,_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c5v),m5e,_mm256_fmadd_pd(am5,c5e,_mm256_mul_pd(c5e,m5e))));
            err=_mm256_add_pd(err,_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c6v),m6e,_mm256_fmadd_pd(am6,c6e,_mm256_mul_pd(c6e,m6e))));
            err=_mm256_add_pd(err,_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c7v),m7e,_mm256_fmadd_pd(am7,c7e,_mm256_mul_pd(c7e,m7e))));
            err=_mm256_add_pd(_mm256_fmadd_pd(vGamma,absS,err),vOpsTiny);

            const __m256d val=_mm256_div_pd(num,vNorm);
            const __m256d aVal=_mm256_andnot_pd(signMask,val);
            const __m256d totalErr=_mm256_add_pd(_mm256_add_pd(_mm256_fmadd_pd(err,vInvArea,_mm256_fmadd_pd(vEps,aVal,vTiny)),_mm256_loadu_pd(remP+i)),vExtraTail);
            const __m256d clamped=_mm256_min_pd(_mm256_max_pd(val,vZero),vOne);
            const __m256d clampGap=_mm256_andnot_pd(signMask,_mm256_sub_pd(val,clamped));
            const __m256d scaled=_mm256_fmadd_pd(_mm256_add_pd(totalErr,clampGap),vBScale,vBPad);
            const __m256d bound=_mm256_castsi256_pd(_mm256_add_epi64(_mm256_castpd_si256(scaled),vOneI));
            const __m256d okB=_mm256_cmp_pd(bound,vBudget,_CMP_LE_OQ);
            const __m256d okV=_mm256_cmp_pd(val,val,_CMP_EQ_OQ);
            if(_mm256_movemask_pd(_mm256_and_pd(okB,okV))!=0xF)return false;
            vAcc=_mm256_fmadd_pd(clamped,_mm256_loadu_pd(wPtr+i),vAcc);
            vMaxErr=_mm256_max_pd(vMaxErr,bound);
        }
        alignas(32) double tmpA[4],tmpE[4];
        _mm256_store_pd(tmpA,vAcc);_mm256_store_pd(tmpE,vMaxErr);
        double localAcc=(tmpA[0]+tmpA[1])+(tmpA[2]+tmpA[3]);
        double localErr=std::max({tmpE[0],tmpE[1],tmpE[2],tmpE[3]});
        for(;i<rowCount;++i) {
            const unsigned row=row0+i;
            double v=0.0,e=0.0;
            if(!sumV5(row,col,7u,mass,{lowerV[row],lowerE[row]},v,e))return false;
            localAcc+=v*wPtr[i];
            if(e>localErr)localErr=e;
        }
        dotAcc+=localAcc;
        if(localErr>maxErrorOut)maxErrorOut=localErr;
        return true;
    }
#endif

    bool sumV5(unsigned row,unsigned col,unsigned degree,
        const std::array<Mid,8>& mass,Mid lower,double& outField,double& outError) const noexcept {
        const auto& column=columns[col];
        const auto& slab=*column.slab;
        double numerator=0,absolute=0,error=0;
        {
            const Mid c0=column.coeffAt(row,0u);
            const double c0v=c0.value-lower.value;
            const double c0e=(c0.error+lower.error+
                depsilon*(std::abs(c0.value)+std::abs(lower.value))+dtiny)*(1.0+32.0*depsilon);
            const double prod=c0v*mass[0].value;
            numerator+=prod;
            absolute+=std::abs(prod);
            error+=std::abs(c0v)*mass[0].error+std::abs(mass[0].value)*c0e+c0e*mass[0].error;
        }
        for(unsigned n=1;n<=degree;++n) {
            const Mid cn=column.coeffAt(row,n);
            const double cv=cn.value,ce=cn.error;
            const double mv=mass[n].value,me=mass[n].error;
            const double prod=cv*mv;
            numerator+=prod;
            absolute+=std::abs(prod);
            error+=std::abs(cv)*me+std::abs(mv)*ce+ce*me;
        }
        const double operations=2.0*static_cast<double>(degree+1)+4.0;
        const double gamma=operations*depsilon/(1.0-operations*depsilon);
        error+=gamma*absolute+operations*dtiny;
        const double normalizer=signature.pixelPitchRad*signature.pixelPitchRad;
        const double value=numerator/normalizer;
        const double totalErr=error*invAreaHiD+depsilon*std::abs(value)+dtiny+
            (degree==3?slab.remainder4[row]:column.slab7->rem8[row])+extraTailD;
        const double clamped=std::clamp(value,0.0,1.0);
        const double bound=degree==3?upperPositiveD<256>(totalErr+std::abs(value-clamped)):
            upperPositiveD<384>(totalErr+std::abs(value-clamped));
        if(!std::isfinite(value)||!std::isfinite(bound)||bound>fieldBudget)return false;
        outField=clamped;
        outError=bound;
        return true;
    }

    bool clippedFastColumnV5(unsigned col,L x0,L x1,L bottomEdge,L topEdge,I tanBottom,I tanTop,
        const std::array<I,4>& strips,unsigned stripCount,
        const unsigned* activeRows,unsigned activeRowCount,
        const Mid* lower,const Mid* height,
        double* colField,double* colError,ColumnEdgeCache* edgeCache,Work* work,bool requireMemoExact=false) const {
        const auto tClip0=diagOn()?diagNowUs():0ull;
        struct ClipGuard { std::uint64_t t0; ~ClipGuard(){ if(t0){ gDiagConicV5.clipCalls.fetch_add(1u,std::memory_order_relaxed); gDiagConicV5.clipUs.fetch_add(diagNowUs()-t0,std::memory_order_relaxed); } } } clipGuard{tClip0};
        struct Piece {I domain;bool ground=false;};
        std::array<Piece,5> pieces{};unsigned pieceCount=0;
        const Ball tanBotB=ball(tanBottom),tanTopBLocal=ball(tanTop);
        const double hLo=ballLoD(geomBall.h),hHi=ballHiD(geomBall.h);
        const auto append=[&](L a,L b) {
            if(!(b>a))return true;
            if(tanBotB.valid()&&tanTopBLocal.valid()) {
                const Ball xMidB=ballTan(ballFromL(.5L*a+.5L*b));
                if(xMidB.valid()) {
                    const Ball belowB=geomBall.level(xMidB,tanBotB);
                    const Ball aboveB=geomBall.level(xMidB,tanTopBLocal);
                    if(belowB.valid()&&aboveB.valid()) {
                        if(ballHiD(aboveB)<hLo){pieces[pieceCount++]={I(a,b),true};return true;}
                        if(ballLoD(belowB)>hHi){return true;}
                        if(ballHiD(belowB)<hLo&&ballLoD(aboveB)>hHi){pieces[pieceCount++]={I(a,b),false};return true;}
                    }
                }
            }
            const I x=tanPointV5(.5L*a+.5L*b);
            const I below=geometry.level(x,tanBottom),above=geometry.level(x,tanTop);
            if(!below.valid()||!above.valid())return false;
            // All possible boundary roots are enclosed in strips. A strict
            // midpoint sign therefore certifies the whole remaining piece.
            if(above.hi<geometry.h.lo)pieces[pieceCount++]={I(a,b),true};
            else if(below.lo>geometry.h.hi){} // Entire piece is sky.
            else if(below.hi<geometry.h.lo&&above.lo>geometry.h.hi)pieces[pieceCount++]={I(a,b),false};
            else return false;
            return true;
        };
        L next=x0;
        for(unsigned idx=0;idx<stripCount;++idx) {if(!append(next,strips[idx].lo))return false;next=strips[idx].hi;}
        if(!append(next,x1))return false;
        const auto& column=columns[col];
        const bool canAvx2Clip=(work==nullptr&&!requireMemoExact&&!activeGaussianCacheV5&&conicHasAvx2Fma());
        Ball groundBall(0.0);
        bool horizon=false;
        for(unsigned idx=0;idx<pieceCount;++idx)if(pieces[idx].ground) {
            Mid m0{};
            bool m0Ok=false;
#if FSIM_CONIC_HAS_AVX2
            if(canAvx2Clip) {
                m0Ok=fastMomentsDeg0DAvx2(pieces[idx].domain.lo,pieces[idx].domain.hi,column.pixelLow,column.pixelHigh,
                    signature.psfSigmaRad,edgeCache,m0,&column.domPrims);
            }
#endif
            if(!m0Ok) {
                std::array<Mid,8> mass{};
                if(!fastMomentsMidV5(pieces[idx].domain.lo,pieces[idx].domain.hi,column.pixelLow,column.pixelHigh,signature.psfSigmaRad,column.anchor,0,edgeCache,mass,work,&column.domPrims))
                    return false;
                m0=mass[0];
            }
            groundBall=groundBall+Ball(m0.value,m0.error);
        } else horizon=true;
        Ball stripFields[128];
        if(stripCount>0u) {
            for(unsigned r=0u;r<activeRowCount;++r)stripFields[activeRows[r]]=Ball(0.0);
        }
        const Ball areaBall=ball(area);
        for(unsigned idx=0;idx<stripCount;++idx) {
            const I strip=strips[idx];
            I root=invalid();
            const Ball rootB=geomBall.horizon0Ball(ball(strip));
            if(rootB.valid())root=interval(rootB);
            if(!root.valid())root=geometry.horizon0V5(strip);
            if(!root.valid())return false;
            const L low=std::clamp(root.lo,bottomEdge,topEdge),high=std::clamp(root.hi,bottomEdge,topEdge);
            const L at=.5L*low+.5L*high;
            const I distance=I(std::max(magnitude(I(at)-I(low)),magnitude(I(high)-I(at))));
            const I wedge=(I(strip.hi)-I(strip.lo))*distance/area;
            if(!wedge.valid())return false;
            Mid stripM0{};
            bool stripM0Ok=false;
#if FSIM_CONIC_HAS_AVX2
            if(canAvx2Clip) {
                stripM0Ok=fastMomentsDeg0DAvx2(strip.lo,strip.hi,column.pixelLow,column.pixelHigh,
                    signature.psfSigmaRad,nullptr,stripM0,&column.domPrims);
            }
#endif
            if(!stripM0Ok) {
                std::array<Mid,8> mass{};
                if(!fastMomentsMidV5(strip.lo,strip.hi,column.pixelLow,column.pixelHigh,signature.psfSigmaRad,column.anchor,0,nullptr,mass,work,&column.domPrims))
                    return false;
                stripM0=mass[0];
            }
            const Ball massBall(stripM0.value,stripM0.error);
            const Ball massOverArea=massBall/areaBall;
            if(!massOverArea.valid())return false;
            const double wedgeHi=nextUpPositiveD(static_cast<double>(wedge.hi));
            const Ball atBall=ball(I(at));
            const double atD=atBall.value;
            const double sigmaD=signature.psfSigmaRad,pitchD=signature.pixelPitchRad;
            const double gap12=12.0*sigmaD*(1.0+64.0*depsilon)+atBall.radius;
            const double q12Hi=fromBits(table::q12.high),d12Hi=fromBits(table::density12.high);
            const double vertFarErr=upperPositiveD<64>(sigmaD*(2.0*d12Hi+24.0*q12Hi+2.0*pitchD*q12Hi/sigmaD)+pitchD*64.0*depsilon);
            bool hasPrev=false;double prevHigh=0;Ball prevPrim;
            for(unsigned r=0;r<activeRowCount;++r) {
                const unsigned row=activeRows[r];
                const double rowLow=(row-.5*signature.height)*pitchD,rowHigh=rowLow+pitchD;
                Mid vertMid{};
                if(rowHigh<=atD-gap12) {
                    vertMid={pitchD,vertFarErr};hasPrev=false;
                } else if(rowLow>=atD+gap12) {
                    vertMid={0.0,vertFarErr};hasPrev=false;
                } else {
                    const Ball pa=(hasPrev&&rowLow==prevHigh)?prevPrim:fastGaussianPrimitive(divPosExact(atBall-Ball(rowLow),sigmaD),work);
                    const Ball pb=fastGaussianPrimitive(divPosExact(atBall-Ball(rowHigh),sigmaD),work);
                    hasPrev=true;prevHigh=rowHigh;prevPrim=pb;
                    vertMid=clampBallToMid(mulPosExact(pa-pb,sigmaD),0.0,pitchD);
                }
                if(!std::isfinite(vertMid.error))return false;
                Ball value=massOverArea*(Ball(vertMid.value,vertMid.error)-Ball(lower[row].value,lower[row].error));
                value.radius=radiusUpper(value.radius+wedgeHi);
                stripFields[row]=stripFields[row]+value;
            }
        }
        const bool hasGround=(groundBall.value!=0.0||groundBall.radius!=0.0);
        const Ball groundOverArea=hasGround?(groundBall/areaBall):Ball(0.0);
        if(hasGround&&!groundOverArea.valid())return false;
        const double normalizer=signature.pixelPitchRad*signature.pixelPitchRad;
        const double invNorm=1.0/normalizer;
        const auto evaluate=[&](unsigned degree)->bool {
            std::array<Ball,8> accum{};
            if(horizon)for(unsigned idx=0;idx<pieceCount;++idx)if(!pieces[idx].ground) {
                std::array<Mid,8> mass{};
                bool momOk=false;
#if FSIM_CONIC_HAS_AVX2
                if(canAvx2Clip) {
                    if(degree==3u)
                        momOk=fastMomentsDeg3Avx2(pieces[idx].domain.lo,pieces[idx].domain.hi,column.pixelLow,column.pixelHigh,
                            signature.psfSigmaRad,column.anchor,edgeCache,mass,&column.domPrims);
                    else if(degree==7u)
                        momOk=fastMomentsDeg7DAvx2(static_cast<double>(pieces[idx].domain.lo),static_cast<double>(pieces[idx].domain.hi),
                            column.pixelLow,column.pixelHigh,signature.psfSigmaRad,spB,column.offEdgeB,column.spanLim,edgeCache,mass,&column.domPrims);
                }
#endif
                if(!momOk&&!fastMomentsMidV5(pieces[idx].domain.lo,pieces[idx].domain.hi,column.pixelLow,column.pixelHigh,signature.psfSigmaRad,column.anchor,degree,edgeCache,mass,work,&column.domPrims))
                    return false;
                for(unsigned n=0;n<=degree;++n)accum[n]=accum[n]+Ball(mass[n].value,mass[n].error);
            }
            std::array<Mid,8> stored{};
            if(horizon)for(unsigned n=0;n<=degree;++n){
                if(!accum[n].valid())return false;
                stored[n]={accum[n].value,nextUpPositiveD(accum[n].radius)};
            }
            const bool fastDeg3=(horizon&&degree==3u&&column.deg3SoaReady&&column.slab!=nullptr);
            const bool fastDeg7=(horizon&&degree==7u&&column.deg7SoaReady&&column.slab!=nullptr&&column.slab7!=nullptr);
            const auto* slabPtr=(fastDeg3||fastDeg7)?column.slab:nullptr;
            const auto* slab7Ptr=fastDeg7?column.slab7.get():nullptr;
            const double m0v=stored[0].value,m0e=stored[0].error,absM0=std::abs(m0v);
            const double m1v=stored[1].value,m1e=stored[1].error,absM1=std::abs(m1v);
            const double m2v=stored[2].value,m2e=stored[2].error,absM2=std::abs(m2v);
            const double m3v=stored[3].value,m3e=stored[3].error,absM3=std::abs(m3v);
            const double m4v=stored[4].value,m4e=stored[4].error,absM4=std::abs(m4v);
            const double m5v=stored[5].value,m5e=stored[5].error,absM5=std::abs(m5v);
            const double m6v=stored[6].value,m6e=stored[6].error,absM6=std::abs(m6v);
            const double m7v=stored[7].value,m7e=stored[7].error,absM7=std::abs(m7v);
            constexpr double ops3=14.0,gamma3=ops3*depsilon/(1.0-ops3*depsilon);
            constexpr double ops7=22.0,gamma7=ops7*depsilon/(1.0-ops7*depsilon);
            for(unsigned r=0;r<activeRowCount;++r) {
                const unsigned row=activeRows[r];
                Ball value=hasGround?(groundOverArea*Ball(height[row].value,height[row].error)):Ball(0.0);
                if(stripCount>0u)value=value+stripFields[row];
                if(fastDeg3) {
                    const double lv=lower[row].value,le=lower[row].error;
                    const double c0v=slabPtr->c0v[row],c0e=slabPtr->c0e[row];
                    const double d0=c0v-lv;
                    const double d0e=upperPositiveD<8>(c0e+le+depsilon*(std::abs(c0v)+std::abs(lv))+dtiny);
                    const double c1v=slabPtr->c1v[row],c1e=slabPtr->c1e[row];
                    const double c2v=slabPtr->c2v[row],c2e=slabPtr->c2e[row];
                    const double c3v=slabPtr->c3v[row],c3e=slabPtr->c3e[row];
                    const double p0=d0*m0v,p1=c1v*m1v,p2=c2v*m2v,p3=c3v*m3v;
                    const double numer=p0+p1+p2+p3;
                    const double absS=std::abs(p0)+std::abs(p1)+std::abs(p2)+std::abs(p3);
                    const double errS=
                        (std::abs(d0)*m0e+absM0*d0e+d0e*m0e)+
                        (std::abs(c1v)*m1e+absM1*c1e+c1e*m1e)+
                        (std::abs(c2v)*m2e+absM2*c2e+c2e*m2e)+
                        (std::abs(c3v)*m3e+absM3*c3e+c3e*m3e)+
                        gamma3*absS+ops3*dtiny;
                    const double pv=numer*invNorm;
                    const double pe=upperPositiveD<128>(errS*invAreaHiD+depsilon*std::abs(pv)+dtiny+slabPtr->remainder4[row]+extraTailD);
                    if(!std::isfinite(pv)||!std::isfinite(pe))return false;
                    value=value+Ball(pv,pe);
                } else if(fastDeg7) {
                    const double lv=lower[row].value,le=lower[row].error;
                    const double c0v=slabPtr->c0v[row],c0e=slabPtr->c0e[row];
                    const double d0=c0v-lv;
                    const double d0e=upperPositiveD<8>(c0e+le+depsilon*(std::abs(c0v)+std::abs(lv))+dtiny);
                    const double c1v=slabPtr->c1v[row],c1e=slabPtr->c1e[row];
                    const double c2v=slabPtr->c2v[row],c2e=slabPtr->c2e[row];
                    const double c3v=slabPtr->c3v[row],c3e=slabPtr->c3e[row];
                    const double c4v=slab7Ptr->c4v[row],c4e=slab7Ptr->c4e[row];
                    const double c5v=slab7Ptr->c5v[row],c5e=slab7Ptr->c5e[row];
                    const double c6v=slab7Ptr->c6v[row],c6e=slab7Ptr->c6e[row];
                    const double c7v=slab7Ptr->c7v[row],c7e=slab7Ptr->c7e[row];
                    const double p0=d0*m0v,p1=c1v*m1v,p2=c2v*m2v,p3=c3v*m3v;
                    const double p4=c4v*m4v,p5=c5v*m5v,p6=c6v*m6v,p7=c7v*m7v;
                    const double numer=(p0+p1+p2+p3)+(p4+p5+p6+p7);
                    const double absS=std::abs(p0)+std::abs(p1)+std::abs(p2)+std::abs(p3)+
                                      std::abs(p4)+std::abs(p5)+std::abs(p6)+std::abs(p7);
                    const double errS=
                        (std::abs(d0)*m0e+absM0*d0e+d0e*m0e)+
                        (std::abs(c1v)*m1e+absM1*c1e+c1e*m1e)+
                        (std::abs(c2v)*m2e+absM2*c2e+c2e*m2e)+
                        (std::abs(c3v)*m3e+absM3*c3e+c3e*m3e)+
                        (std::abs(c4v)*m4e+absM4*c4e+c4e*m4e)+
                        (std::abs(c5v)*m5e+absM5*c5e+c5e*m5e)+
                        (std::abs(c6v)*m6e+absM6*c6e+c6e*m6e)+
                        (std::abs(c7v)*m7e+absM7*c7e+c7e*m7e)+
                        gamma7*absS+ops7*dtiny;
                    const double pv=numer*invNorm;
                    const double pe=upperPositiveD<256>(errS*invAreaHiD+depsilon*std::abs(pv)+dtiny+slab7Ptr->rem8[row]+extraTailD);
                    if(!std::isfinite(pv)||!std::isfinite(pe))return false;
                    value=value+Ball(pv,pe);
                } else if(horizon) {
                    double partVal=0,partErr=0;
                    if(!sumV5(row,col,degree,stored,lower[row],partVal,partErr))return false;
                    value=value+Ball(partVal,partErr);
                }
                if(!value.valid())return false;
                const double clamped=std::clamp(value.value,0.0,1.0);
                const double bound=upperPositiveD<128>(radiusUpper(value.radius+extraTailD)+std::abs(value.value-clamped));
                if(!std::isfinite(bound)||bound>fieldBudget)return false;
                colField[row]=clamped;
                colError[row]=bound;
            }
            return true;
        };
        bool skipDeg3=false;
        if(horizon&&activeRowCount>0u&&column.deg3SoaReady) {
            unsigned rMin=activeRows[0],rMax=activeRows[0];
            for(unsigned r=1u;r<activeRowCount;++r) {
                if(activeRows[r]<rMin)rMin=activeRows[r];
                if(activeRows[r]>rMax)rMax=activeRows[r];
            }
            skipDeg3=column.colDeg3MustFail(rMin,rMax+1u);
        }
        if(!skipDeg3&&evaluate(3))return true;
        if(tClip0)gDiagConicV5.clipDeg7.fetch_add(1u,std::memory_order_relaxed);
        if(horizon&&!ensure(col,7,work))return false;
        return evaluate(7);
    }

#if FSIM_CONIC_HAS_AVX2
    __attribute__((target("avx2,fma")))
    bool clippedFastColumnContractAvx2(unsigned col,L x0,L x1,L bottomEdge,L topEdge,
        I tanBottom,I tanTop,Ball tanBotB,Ball tanTopBLocal,
        const std::array<I,4>& strips,unsigned stripCount,
        unsigned rBegin,unsigned rEnd,
        const double* __restrict lowerV,const double* __restrict lowerE,
        const double* __restrict heightV,const double* __restrict heightE,
        const double* __restrict wPtr,double& dotAcc,double& maxErrorOut,
        ColumnEdgeCache* edgeCache) const noexcept {
#if FLT_EVAL_METHOD != 0
        (void)col;(void)x0;(void)x1;(void)bottomEdge;(void)topEdge;(void)tanBottom;(void)tanTop;
        (void)tanBotB;(void)tanTopBLocal;(void)strips;(void)stripCount;(void)rBegin;(void)rEnd;
        (void)lowerV;(void)lowerE;(void)heightV;(void)heightE;(void)wPtr;(void)dotAcc;(void)maxErrorOut;(void)edgeCache;
        return false;
#else
        const auto tClip0=diagOn()?diagNowUs():0ull;
        struct ClipGuard { std::uint64_t t0; ~ClipGuard(){ if(t0){ gDiagConicV5.clipCalls.fetch_add(1u,std::memory_order_relaxed); gDiagConicV5.clipUs.fetch_add(diagNowUs()-t0,std::memory_order_relaxed); } } } clipGuard{tClip0};
        const unsigned rCount=rEnd-rBegin;
        if(rCount==0u)return true;
        struct Piece {I domain;bool ground=false;};
        std::array<Piece,5> pieces{};unsigned pieceCount=0u;
        const double hLo=ballLoD(geomBall.h),hHi=ballHiD(geomBall.h);
        const auto append=[&](L a,L b) noexcept -> bool {
            if(!(b>a))return true;
            if(tanBotB.valid()&&tanTopBLocal.valid()) {
                const Ball xMidB=ballTan(ballFromL(.5L*a+.5L*b));
                if(xMidB.valid()) {
                    const Ball belowB=geomBall.level(xMidB,tanBotB);
                    const Ball aboveB=geomBall.level(xMidB,tanTopBLocal);
                    if(belowB.valid()&&aboveB.valid()) {
                        if(ballHiD(aboveB)<hLo){pieces[pieceCount++]={I(a,b),true};return true;}
                        if(ballLoD(belowB)>hHi){return true;}
                        if(ballHiD(belowB)<hLo&&ballLoD(aboveB)>hHi){pieces[pieceCount++]={I(a,b),false};return true;}
                    }
                }
            }
            const I x=tanPointV5(.5L*a+.5L*b);
            const I below=geometry.level(x,tanBottom),above=geometry.level(x,tanTop);
            if(!below.valid()||!above.valid())return false;
            if(above.hi<geometry.h.lo)pieces[pieceCount++]={I(a,b),true};
            else if(below.lo>geometry.h.hi){}
            else if(below.hi<geometry.h.lo&&above.lo>geometry.h.hi)pieces[pieceCount++]={I(a,b),false};
            else return false;
            return true;
        };
        L next=x0;
        for(unsigned idx=0u;idx<stripCount;++idx){if(!append(next,strips[idx].lo))return false;next=strips[idx].hi;}
        if(!append(next,x1))return false;

        const auto& column=columns[col];
        Ball groundBall(0.0);
        bool horizon=false;
        double horMinLoD=1e30,horMaxHiD=-1e30;
        for(unsigned idx=0u;idx<pieceCount;++idx) {
            if(pieces[idx].ground) {
                Mid m0{};
                if(!fastMomentsDeg0DAvx2(pieces[idx].domain.lo,pieces[idx].domain.hi,column.pixelLow,column.pixelHigh,
                    signature.psfSigmaRad,edgeCache,m0,&column.domPrims))return false;
                groundBall=groundBall+Ball(m0.value,m0.error);
            } else {
                horizon=true;
                const double loD=static_cast<double>(pieces[idx].domain.lo);
                const double hiD=static_cast<double>(pieces[idx].domain.hi);
                if(loD<horMinLoD)horMinLoD=loD;
                if(hiD>horMaxHiD)horMaxHiD=hiD;
            }
        }
        const Ball areaBall=ball(area);
        const bool hasGround=(groundBall.value!=0.0||groundBall.radius!=0.0);
        const Ball groundOverArea=hasGround?(groundBall/areaBall):Ball(0.0);
        if(hasGround&&!groundOverArea.valid())return false;

        alignas(32) double stripV[128],stripE[128];
        if(stripCount>0u) {
            for(unsigned row=rBegin;row<rEnd;++row){stripV[row]=0.0;stripE[row]=0.0;}
            const double sigmaD=signature.psfSigmaRad,pitchD=signature.pixelPitchRad;
            const double q12Hi=fromBits(table::q12.high),d12Hi=fromBits(table::density12.high);
            const double vertFarErr=upperPositiveD<64>(sigmaD*(2.0*d12Hi+24.0*q12Hi+2.0*pitchD*q12Hi/sigmaD)+pitchD*64.0*depsilon);
            for(unsigned idx=0u;idx<stripCount;++idx) {
                const I strip=strips[idx];
                I root=invalid();
                const Ball rootB=geomBall.horizon0Ball(ball(strip));
                if(rootB.valid())root=interval(rootB);
                if(!root.valid())root=geometry.horizon0V5(strip);
                if(!root.valid())return false;
                const L low=std::clamp(root.lo,bottomEdge,topEdge),high=std::clamp(root.hi,bottomEdge,topEdge);
                const L at=.5L*low+.5L*high;
                const I distance=I(std::max(magnitude(I(at)-I(low)),magnitude(I(high)-I(at))));
                const I wedge=(I(strip.hi)-I(strip.lo))*distance/area;
                if(!wedge.valid())return false;
                Mid stripM0{};
                if(!fastMomentsDeg0DAvx2(strip.lo,strip.hi,column.pixelLow,column.pixelHigh,
                    sigmaD,nullptr,stripM0,&column.domPrims))return false;
                const Ball massOverArea=Ball(stripM0.value,stripM0.error)/areaBall;
                if(!massOverArea.valid())return false;
                const double wedgeHi=nextUpPositiveDAvx2(static_cast<double>(wedge.hi));
                const Ball atBall=ball(I(at));
                const double atD=atBall.value;
                const double gap12=12.0*sigmaD*(1.0+64.0*depsilon)+atBall.radius;
                bool hasPrev=false;double prevHigh=0.0;Ball prevPrim;
                for(unsigned row=rBegin;row<rEnd;++row) {
                    const double rowLow=(static_cast<double>(row)-0.5*signature.height)*pitchD,rowHigh=rowLow+pitchD;
                    Mid vertMid{};
                    if(rowHigh<=atD-gap12){vertMid={pitchD,vertFarErr};hasPrev=false;}
                    else if(rowLow>=atD+gap12){vertMid={0.0,vertFarErr};hasPrev=false;}
                    else {
                        const Ball pa=(hasPrev&&rowLow==prevHigh)?prevPrim:fastGaussianPrimitiveAvx2((atBall-Ball(rowLow))*invSigmaB);
                        const Ball pb=fastGaussianPrimitiveAvx2((atBall-Ball(rowHigh))*invSigmaB);
                        hasPrev=true;prevHigh=rowHigh;prevPrim=pb;
                        vertMid=clampBallToMidAvx2(mulPosExact(pa-pb,sigmaD),0.0,pitchD);
                    }
                    if(!std::isfinite(vertMid.error))return false;
                    Ball val=massOverArea*(Ball(vertMid.value,vertMid.error)-Ball(lowerV[row],lowerE[row]));
                    val.radius=radiusUpper(val.radius+wedgeHi);
                    const Ball acc=Ball(stripV[row],stripE[row])+val;
                    if(!acc.valid())return false;
                    stripV[row]=acc.value;stripE[row]=acc.radius;
                }
            }
        }

        const double normalizer=signature.pixelPitchRad*signature.pixelPitchRad;
        const double invNorm=1.0/normalizer;
        const __m256d signMask=_mm256_set1_pd(-0.0);
        const __m256d vEps=_mm256_set1_pd(depsilon),vTiny=_mm256_set1_pd(dtiny);
        const __m256d vC0Scale=_mm256_set1_pd(1.0+32.0*depsilon);
        const __m256d vNorm=_mm256_set1_pd(normalizer),vInvArea=_mm256_set1_pd(invAreaHiD);
        const __m256d vExtraTail=_mm256_set1_pd(extraTailD);
        const __m256d vZero=_mm256_setzero_pd(),vOne=_mm256_set1_pd(1.0);
        const __m256d vBudget=_mm256_set1_pd(fieldBudget);
        const __m256i vOneI=_mm256_set1_epi64x(1);
        const Ball4Avx2 gOverA4{_mm256_set1_pd(groundOverArea.value),_mm256_set1_pd(groundOverArea.radius)};
        constexpr double bGamma128=128.0*depsilon/(1.0-128.0*depsilon);
        constexpr double bScale128=(1.0/(1.0-bGamma128))*(1.0+4.0*depsilon);
        const __m256d vBScale128=_mm256_set1_pd(bScale128),vBPad128=_mm256_set1_pd(256.0*dtiny);
        constexpr double bGamma256=256.0*depsilon/(1.0-256.0*depsilon);
        constexpr double bScale256=(1.0/(1.0-bGamma256))*(1.0+4.0*depsilon);
        const __m256d vBScale256=_mm256_set1_pd(bScale256),vBPad256=_mm256_set1_pd(512.0*dtiny);
        const __m256d vRadScale=_mm256_set1_pd(1.0+4.0*depsilon),vRadPad=_mm256_set1_pd(4.0*dtiny);

        const auto evalContract=[&](unsigned degree) noexcept __attribute__((target("avx2,fma"))) -> bool {
            std::array<Mid,8> stored{};
            double cutMom4Bound=std::numeric_limits<double>::infinity();
            if(horizon) {
                std::array<Ball,8> accum{};
                for(unsigned idx=0u;idx<pieceCount;++idx)if(!pieces[idx].ground) {
                    std::array<Mid,8> mass{};
                    bool momOk=false;
                    if(degree==3u)
                        momOk=fastMomentsDeg3Avx2(pieces[idx].domain.lo,pieces[idx].domain.hi,column.pixelLow,column.pixelHigh,
                            signature.psfSigmaRad,column.anchor,edgeCache,mass,&column.domPrims);
                    else
                        momOk=fastMomentsDeg7DAvx2(static_cast<double>(pieces[idx].domain.lo),static_cast<double>(pieces[idx].domain.hi),
                            column.pixelLow,column.pixelHigh,signature.psfSigmaRad,spB,column.offEdgeB,column.spanLim,edgeCache,mass,&column.domPrims);
                    if(!momOk)return false;
                    for(unsigned n=0u;n<=degree;++n)accum[n]=accum[n]+Ball(mass[n].value,mass[n].error);
                }
                for(unsigned n=0u;n<=degree;++n) {
                    if(!accum[n].valid())return false;
                    stored[n]={accum[n].value,nextUpPositiveDAvx2(accum[n].radius)};
                }
                if(degree==3u&&horMinLoD<=horMaxHiD) {
                    const double anc=column.anchorBall.value,aErr=column.anchorBall.radius;
                    const double dMax=upperPositiveD<16>(std::max(std::abs(horMinLoD-anc),std::abs(horMaxHiD-anc))+aErr);
                    const double d2=upperPositiveD<16>(dMax*dMax);
                    const double d4=upperPositiveD<16>(d2*d2);
                    const double m0Hi=upperPositiveD<8>(std::abs(stored[0].value)+stored[0].error);
                    const double m2Hi=upperPositiveD<8>(std::abs(stored[2].value)+stored[2].error);
                    cutMom4Bound=std::min(upperPositiveD<16>(d2*m2Hi),upperPositiveD<16>(d4*m0Hi));
                }
            }
            const bool isDeg3=(horizon&&degree==3u);
            const bool isDeg7=(horizon&&degree==7u);
            if((isDeg3&&(!column.deg3SoaReady||!column.slab))||(isDeg7&&(!column.deg7SoaReady||!column.slab||!column.slab7)))return false;
            const auto* slabPtr=horizon?column.slab:nullptr;
            const auto* slab7Ptr=isDeg7?column.slab7.get():nullptr;

            const __m256d m0v=_mm256_set1_pd(stored[0].value),m0e=_mm256_set1_pd(stored[0].error),am0=_mm256_set1_pd(std::abs(stored[0].value));
            const __m256d m1v=_mm256_set1_pd(stored[1].value),m1e=_mm256_set1_pd(stored[1].error),am1=_mm256_set1_pd(std::abs(stored[1].value));
            const __m256d m2v=_mm256_set1_pd(stored[2].value),m2e=_mm256_set1_pd(stored[2].error),am2=_mm256_set1_pd(std::abs(stored[2].value));
            const __m256d m3v=_mm256_set1_pd(stored[3].value),m3e=_mm256_set1_pd(stored[3].error),am3=_mm256_set1_pd(std::abs(stored[3].value));
            const __m256d m4v=_mm256_set1_pd(stored[4].value),m4e=_mm256_set1_pd(stored[4].error),am4=_mm256_set1_pd(std::abs(stored[4].value));
            const __m256d m5v=_mm256_set1_pd(stored[5].value),m5e=_mm256_set1_pd(stored[5].error),am5=_mm256_set1_pd(std::abs(stored[5].value));
            const __m256d m6v=_mm256_set1_pd(stored[6].value),m6e=_mm256_set1_pd(stored[6].error),am6=_mm256_set1_pd(std::abs(stored[6].value));
            const __m256d m7v=_mm256_set1_pd(stored[7].value),m7e=_mm256_set1_pd(stored[7].error),am7=_mm256_set1_pd(std::abs(stored[7].value));
            const __m256d vCutMom4=_mm256_set1_pd(cutMom4Bound);
            const __m256d vRemScale=_mm256_set1_pd(1.0+36.0*depsilon),vRemPad=_mm256_set1_pd(64.0*dtiny);
            constexpr double ops3=14.0,gamma3=ops3*depsilon/(1.0-ops3*depsilon);
            constexpr double ops7=22.0,gamma7=ops7*depsilon/(1.0-ops7*depsilon);
            const __m256d vG3=_mm256_set1_pd(gamma3),vOT3=_mm256_set1_pd(ops3*dtiny);
            const __m256d vG7=_mm256_set1_pd(gamma7),vOT7=_mm256_set1_pd(ops7*dtiny);

            __m256d vAcc=_mm256_setzero_pd(),vMaxErr=_mm256_set1_pd(maxErrorOut);
            unsigned i=0u;
            for(;i+4u<=rCount;i+=4u) {
                const unsigned row=rBegin+i;
                Ball4Avx2 val4{vZero,vZero};
                if(hasGround) {
                    val4=b4Mul(gOverA4,{_mm256_loadu_pd(heightV+row),_mm256_loadu_pd(heightE+row)});
                }
                if(stripCount>0u) {
                    val4=b4Add(val4,{_mm256_loadu_pd(stripV+row),_mm256_loadu_pd(stripE+row)});
                }
                if(horizon) {
                    const __m256d rawC0v=_mm256_loadu_pd(slabPtr->c0v+row),rawC0e=_mm256_loadu_pd(slabPtr->c0e+row);
                    const __m256d lv=_mm256_loadu_pd(lowerV+row),le=_mm256_loadu_pd(lowerE+row);
                    const __m256d d0v=_mm256_sub_pd(rawC0v,lv);
                    const __m256d d0e=_mm256_mul_pd(_mm256_add_pd(_mm256_add_pd(_mm256_add_pd(rawC0e,le),
                        _mm256_mul_pd(vEps,_mm256_add_pd(_mm256_andnot_pd(signMask,rawC0v),_mm256_andnot_pd(signMask,lv)))),vTiny),vC0Scale);
                    const __m256d c1v=_mm256_loadu_pd(slabPtr->c1v+row),c1e=_mm256_loadu_pd(slabPtr->c1e+row);
                    const __m256d c2v=_mm256_loadu_pd(slabPtr->c2v+row),c2e=_mm256_loadu_pd(slabPtr->c2e+row);
                    const __m256d c3v=_mm256_loadu_pd(slabPtr->c3v+row),c3e=_mm256_loadu_pd(slabPtr->c3e+row);
                    const __m256d p0=_mm256_mul_pd(d0v,m0v),p1=_mm256_mul_pd(c1v,m1v);
                    const __m256d p2=_mm256_mul_pd(c2v,m2v),p3=_mm256_mul_pd(c3v,m3v);
                    __m256d num=_mm256_add_pd(_mm256_add_pd(p0,p1),_mm256_add_pd(p2,p3));
                    __m256d absS=_mm256_add_pd(
                        _mm256_add_pd(_mm256_andnot_pd(signMask,p0),_mm256_andnot_pd(signMask,p1)),
                        _mm256_add_pd(_mm256_andnot_pd(signMask,p2),_mm256_andnot_pd(signMask,p3)));
                    __m256d err=_mm256_fmadd_pd(_mm256_andnot_pd(signMask,d0v),m0e,_mm256_fmadd_pd(am0,d0e,_mm256_mul_pd(d0e,m0e)));
                    err=_mm256_add_pd(err,_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c1v),m1e,_mm256_fmadd_pd(am1,c1e,_mm256_mul_pd(c1e,m1e))));
                    err=_mm256_add_pd(err,_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c2v),m2e,_mm256_fmadd_pd(am2,c2e,_mm256_mul_pd(c2e,m2e))));
                    err=_mm256_add_pd(err,_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c3v),m3e,_mm256_fmadd_pd(am3,c3e,_mm256_mul_pd(c3e,m3e))));
                    __m256d remV;
                    if(isDeg7) {
                        const __m256d c4v=_mm256_loadu_pd(slab7Ptr->c4v+row),c4e=_mm256_loadu_pd(slab7Ptr->c4e+row);
                        const __m256d c5v=_mm256_loadu_pd(slab7Ptr->c5v+row),c5e=_mm256_loadu_pd(slab7Ptr->c5e+row);
                        const __m256d c6v=_mm256_loadu_pd(slab7Ptr->c6v+row),c6e=_mm256_loadu_pd(slab7Ptr->c6e+row);
                        const __m256d c7v=_mm256_loadu_pd(slab7Ptr->c7v+row),c7e=_mm256_loadu_pd(slab7Ptr->c7e+row);
                        const __m256d p4=_mm256_mul_pd(c4v,m4v),p5=_mm256_mul_pd(c5v,m5v);
                        const __m256d p6=_mm256_mul_pd(c6v,m6v),p7=_mm256_mul_pd(c7v,m7v);
                        num=_mm256_add_pd(num,_mm256_add_pd(_mm256_add_pd(p4,p5),_mm256_add_pd(p6,p7)));
                        absS=_mm256_add_pd(absS,_mm256_add_pd(
                            _mm256_add_pd(_mm256_andnot_pd(signMask,p4),_mm256_andnot_pd(signMask,p5)),
                            _mm256_add_pd(_mm256_andnot_pd(signMask,p6),_mm256_andnot_pd(signMask,p7))));
                        err=_mm256_add_pd(err,_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c4v),m4e,_mm256_fmadd_pd(am4,c4e,_mm256_mul_pd(c4e,m4e))));
                        err=_mm256_add_pd(err,_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c5v),m5e,_mm256_fmadd_pd(am5,c5e,_mm256_mul_pd(c5e,m5e))));
                        err=_mm256_add_pd(err,_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c6v),m6e,_mm256_fmadd_pd(am6,c6e,_mm256_mul_pd(c6e,m6e))));
                        err=_mm256_add_pd(err,_mm256_fmadd_pd(_mm256_andnot_pd(signMask,c7v),m7e,_mm256_fmadd_pd(am7,c7e,_mm256_mul_pd(c7e,m7e))));
                        err=_mm256_add_pd(_mm256_fmadd_pd(vG7,absS,err),vOT7);
                        remV=_mm256_loadu_pd(slab7Ptr->rem8+row);
                    } else {
                        err=_mm256_add_pd(_mm256_fmadd_pd(vG3,absS,err),vOT3);
                        const __m256d rawRem=_mm256_loadu_pd(slabPtr->remainder4+row);
                        const __m256d rl4=_mm256_loadu_pd(slabPtr->rLast4+row);
                        const __m256d isHor=_mm256_cmp_pd(rl4,vZero,_CMP_GT_OQ);
                        const __m256d cutR=_mm256_fmadd_pd(_mm256_mul_pd(rl4,vCutMom4),vRemScale,vRemPad);
                        remV=_mm256_blendv_pd(rawRem,_mm256_min_pd(rawRem,cutR),isHor);
                    }
                    const __m256d pv=_mm256_div_pd(num,vNorm);
                    const __m256d aPv=_mm256_andnot_pd(signMask,pv);
                    const __m256d tot=_mm256_add_pd(_mm256_add_pd(_mm256_fmadd_pd(err,vInvArea,_mm256_fmadd_pd(vEps,aPv,vTiny)),remV),vExtraTail);
                    const __m256d peScaled=isDeg7?_mm256_fmadd_pd(tot,vBScale256,vBPad256):_mm256_fmadd_pd(tot,vBScale128,vBPad128);
                    const __m256d pe=_mm256_castsi256_pd(_mm256_add_epi64(_mm256_castpd_si256(peScaled),vOneI));
                    val4=b4Add(val4,{pv,pe});
                }
                const __m256d clamped=_mm256_min_pd(_mm256_max_pd(val4.v,vZero),vOne);
                const __m256d clampGap=_mm256_andnot_pd(signMask,_mm256_sub_pd(val4.v,clamped));
                const __m256d rPlusTail=_mm256_fmadd_pd(_mm256_add_pd(val4.r,vExtraTail),vRadScale,vRadPad);
                const __m256d bScaled=_mm256_fmadd_pd(_mm256_add_pd(rPlusTail,clampGap),vBScale128,vBPad128);
                const __m256d bound=_mm256_castsi256_pd(_mm256_add_epi64(_mm256_castpd_si256(bScaled),vOneI));
                const __m256d okB=_mm256_cmp_pd(bound,vBudget,_CMP_LE_OQ);
                const __m256d okV=_mm256_cmp_pd(val4.v,val4.v,_CMP_EQ_OQ);
                const __m256d okR=_mm256_cmp_pd(val4.r,vZero,_CMP_GE_OQ);
                if(_mm256_movemask_pd(_mm256_and_pd(_mm256_and_pd(okB,okV),okR))!=0xF)return false;
                vAcc=_mm256_fmadd_pd(clamped,_mm256_loadu_pd(wPtr+i),vAcc);
                vMaxErr=_mm256_max_pd(vMaxErr,bound);
            }
            alignas(32) double tmpA[4],tmpE[4];
            _mm256_store_pd(tmpA,vAcc);_mm256_store_pd(tmpE,vMaxErr);
            double localAcc=(tmpA[0]+tmpA[1])+(tmpA[2]+tmpA[3]);
            double localErr=std::max({tmpE[0],tmpE[1],tmpE[2],tmpE[3]});
            for(;i<rCount;++i) {
                const unsigned row=rBegin+i;
                Ball value=hasGround?(groundOverArea*Ball(heightV[row],heightE[row])):Ball(0.0);
                if(stripCount>0u)value=value+Ball(stripV[row],stripE[row]);
                if(horizon) {
                    const double lv=lowerV[row],le=lowerE[row];
                    const double c0v=slabPtr->c0v[row],c0e=slabPtr->c0e[row];
                    const double d0=c0v-lv;
                    const double d0e=upperPositiveD<8>(c0e+le+depsilon*(std::abs(c0v)+std::abs(lv))+dtiny);
                    const double c1v=slabPtr->c1v[row],c1e=slabPtr->c1e[row];
                    const double c2v=slabPtr->c2v[row],c2e=slabPtr->c2e[row];
                    const double c3v=slabPtr->c3v[row],c3e=slabPtr->c3e[row];
                    const double p0=d0*stored[0].value,p1=c1v*stored[1].value,p2=c2v*stored[2].value,p3=c3v*stored[3].value;
                    double numer=p0+p1+p2+p3;
                    double absS=std::abs(p0)+std::abs(p1)+std::abs(p2)+std::abs(p3);
                    double errS=
                        (std::abs(d0)*stored[0].error+std::abs(stored[0].value)*d0e+d0e*stored[0].error)+
                        (std::abs(c1v)*stored[1].error+std::abs(stored[1].value)*c1e+c1e*stored[1].error)+
                        (std::abs(c2v)*stored[2].error+std::abs(stored[2].value)*c2e+c2e*stored[2].error)+
                        (std::abs(c3v)*stored[3].error+std::abs(stored[3].value)*c3e+c3e*stored[3].error);
                    double remVal=0.0;
                    if(isDeg7) {
                        const double c4v=slab7Ptr->c4v[row],c4e=slab7Ptr->c4e[row];
                        const double c5v=slab7Ptr->c5v[row],c5e=slab7Ptr->c5e[row];
                        const double c6v=slab7Ptr->c6v[row],c6e=slab7Ptr->c6e[row];
                        const double c7v=slab7Ptr->c7v[row],c7e=slab7Ptr->c7e[row];
                        const double p4=c4v*stored[4].value,p5=c5v*stored[5].value,p6=c6v*stored[6].value,p7=c7v*stored[7].value;
                        numer+=p4+p5+p6+p7;
                        absS+=std::abs(p4)+std::abs(p5)+std::abs(p6)+std::abs(p7);
                        errS+=(std::abs(c4v)*stored[4].error+std::abs(stored[4].value)*c4e+c4e*stored[4].error)+
                              (std::abs(c5v)*stored[5].error+std::abs(stored[5].value)*c5e+c5e*stored[5].error)+
                              (std::abs(c6v)*stored[6].error+std::abs(stored[6].value)*c6e+c6e*stored[6].error)+
                              (std::abs(c7v)*stored[7].error+std::abs(stored[7].value)*c7e+c7e*stored[7].error)+
                              gamma7*absS+ops7*dtiny;
                        remVal=slab7Ptr->rem8[row];
                    } else {
                        errS+=gamma3*absS+ops3*dtiny;
                        const double rawR=slabPtr->remainder4[row];
                        const double rl4=slabPtr->rLast4[row];
                        remVal=(rl4>0.0)?std::min(rawR,upperPositiveD<32>(rl4*cutMom4Bound)):rawR;
                    }
                    const double pv=numer*invNorm;
                    const double pe=isDeg7
                        ?upperPositiveD<256>(errS*invAreaHiD+depsilon*std::abs(pv)+dtiny+remVal+extraTailD)
                        :upperPositiveD<128>(errS*invAreaHiD+depsilon*std::abs(pv)+dtiny+remVal+extraTailD);
                    if(!std::isfinite(pv)||!std::isfinite(pe))return false;
                    value=value+Ball(pv,pe);
                }
                if(!value.valid())return false;
                const double clamped=std::clamp(value.value,0.0,1.0);
                const double bound=upperPositiveD<128>(radiusUpper(value.radius+extraTailD)+std::abs(value.value-clamped));
                if(!std::isfinite(bound)||bound>fieldBudget)return false;
                localAcc+=clamped*wPtr[i];
                if(bound>localErr)localErr=bound;
            }
            dotAcc+=localAcc;
            if(localErr>maxErrorOut)maxErrorOut=localErr;
            return true;
        };

        const bool tryDeg3=!horizon||(horMinLoD<=horMaxHiD&&cutIntervalMayCertifyDeg3(column,horMinLoD,horMaxHiD,rBegin,rEnd));
        if(tryDeg3&&evalContract(3u))return true;
        if(tClip0)gDiagConicV5.clipDeg7.fetch_add(1u,std::memory_order_relaxed);
        if(horizon&&!ensureFast(col,7u,nullptr))return false;
        return evalContract(7u);
#endif
    }
#endif

    template<bool fastPadding=false>
    std::optional<std::pair<double,double>> finish(double value,L error) const {
        if(!std::isfinite(value)||!(error>=0)||!std::isfinite(error))return std::nullopt;
        const double clamped=std::clamp(value,0.,1.);
        error+=std::abs(static_cast<L>(value)-clamped);
        const double bound=upperPositive<fastPadding>(error,64);
        if(!std::isfinite(bound)||bound>fieldBudget)return std::nullopt;
        return std::make_pair(clamped,bound);
    }

    template<bool fastPadding=false>
    std::optional<std::pair<double,double>> sum(unsigned row,unsigned col,unsigned degree,
        const std::array<I,8>& integral,Mid lower,const std::array<Mid,8>* stored=nullptr) const {
        const auto& column=columns[col];
        const auto& slab=*column.slab;
        std::array<Mid,8> mass{};
        if(stored)mass=*stored;
        else for(unsigned n=0;n<=degree;++n){mass[n]=midpoint<fastPadding>(integral[n]);if(!std::isfinite(mass[n].error))return std::nullopt;}
        double numerator=0;L absolute=0,error=0;
        for(unsigned n=0;n<=degree;++n){
            auto coefficient=column.coeffAt(row,n);
            if(n==0){
                const double difference=coefficient.value-lower.value;
                coefficient.error=upperPositive<fastPadding>(static_cast<L>(coefficient.error)+lower.error+
                    depsilon*(std::abs(static_cast<L>(coefficient.value))+std::abs(static_cast<L>(lower.value)))+dtiny);
                coefficient.value=difference;
            }
            numerator+=coefficient.value*mass[n].value;
            absolute+=std::abs(static_cast<L>(coefficient.value)*mass[n].value);
            error+=std::abs(static_cast<L>(coefficient.value))*mass[n].error+
                std::abs(static_cast<L>(mass[n].value))*coefficient.error+
                static_cast<L>(coefficient.error)*mass[n].error;
        }
        const L operations=2*static_cast<L>(degree+1)+4,gamma=operations*depsilon/(1-operations*depsilon);
        error+=gamma*absolute+operations*dtiny;
        const double normalizer=signature.pixelPitchRad*signature.pixelPitchRad;
        const double value=numerator/normalizer;
        error=error/area.lo+depsilon*std::abs(static_cast<L>(value))+dtiny+
            (degree==3?slab.remainder4[row]:column.slab7->rem8[row])+extraTail;
        return finish<fastPadding>(value,upperPositive<fastPadding>(error,32*(degree+1)+64));
    }

    bool evaluateFastCoreV5(const std::array<double,4>& region,
        double* fieldOut,double* errorOut,double& maxErrorOut,
        unsigned* activeRowsOut,unsigned& activeRowCountOut,
        unsigned& colBeginOut,unsigned& colEndOut,Work* work) const {
        if(work)*work={};
        const auto refuse=[&](Refusal reason)->bool{if(work)work->refusal=reason;return false;};
        if(!arithmeticAvailable())return refuse(Refusal::ArithmeticEnvironment);
        if(!std::all_of(region.begin(),region.end(),[](double x){return std::isfinite(x)&&std::abs(x)<=1.55;})||
            !(region[1]>region[0])||!(region[3]>region[2]))return refuse(Refusal::Input);
        const auto& p=signature;
        const L regLeft=std::max(left,static_cast<L>(region[0])),regRight=std::min(right,static_cast<L>(region[1]));
        const L regBottom=std::max(bottom,static_cast<L>(region[2])),regTop=std::min(top,static_cast<L>(region[3]));
        const double defaultError=upperPositiveD<32>(extraTailD);
        maxErrorOut=defaultError;
        activeRowCountOut=0;
        colBeginOut=p.width;colEndOut=0;
        if(!(regRight>regLeft&&regTop>regBottom))return true;
        std::array<Mid,128> lower{},height{};
        std::array<unsigned,128> activeRows{};unsigned activeRowCount=0;
        std::array<double,128> omitted{};
        for(unsigned row=0;row<p.height;++row)omitted[row]=-1.0;
        GaussianCache* rowCache=activeGaussianCacheV5;
        GaussianKey rowKey;rowKey.kind=8;
        double storedBottom=0,storedTop=0;
        if(rowCache) {
            if(!samePointV5(I(regBottom),storedBottom)||!samePointV5(I(regTop),storedTop))rowCache=nullptr;
            else {rowKey.bits[0]=gaussianBitsV5(storedBottom);rowKey.bits[1]=gaussianBitsV5(storedTop);}
        }
        const auto saved=rowCache?rowCache->get(rowKey):GaussianCache::Entry{};
        if(saved.rows) {
            for(unsigned row=0;row<p.height;++row){lower[row]=saved.rows->lower[row];height[row]=saved.rows->height[row];omitted[row]=saved.rows->omitted[row];}
            activeRowCount=static_cast<unsigned>(saved.rows->active.size());
            for(unsigned r=0;r<activeRowCount;++r)activeRows[r]=saved.rows->active[r];
        } else {
            const double sigmaD=p.psfSigmaRad,pitchD=p.pixelPitchRad;
            const Ball bottomBall=ball(I(regBottom)),topBall=ball(I(regTop));
            const double q12Hi=fromBits(table::q12.high);
            const double gap12=12.0*sigmaD*(1.0+16.0*depsilon);
            const double regSpanHi=nextUpPositiveD(static_cast<double>(up(regTop-regBottom)));
            const double tail12Hi=(regSpanHi*q12Hi/pitchD)*(1.0+32.0*depsilon);
            const bool omitAt12=std::isfinite(tail12Hi)&&tail12Hi<=5e-19;
            const double omitted12Err=omitAt12?upperPositiveD<32>(tail12Hi+extraTailD):-1.0;
            if(omitAt12&&(!std::isfinite(omitted12Err)||omitted12Err>fieldBudget))return refuse(Refusal::ErrorBudget);
            const double regBottomD=static_cast<double>(regBottom),regTopD=static_cast<double>(regTop);
            unsigned scanBegin=0,scanEnd=p.height;
            if(omitAt12) {
                const int bRow=static_cast<int>(std::floor((regBottomD-gap12)/pitchD+0.5*p.height))-1;
                const int eRow=static_cast<int>(std::ceil((regTopD+gap12)/pitchD+0.5*p.height))+1;
                scanBegin=static_cast<unsigned>(std::clamp(bRow,0,static_cast<int>(p.height)));
                scanEnd=static_cast<unsigned>(std::clamp(eRow,0,static_cast<int>(p.height)));
                for(unsigned row=0;row<scanBegin;++row)omitted[row]=omitted12Err;
                for(unsigned row=scanEnd;row<p.height;++row)omitted[row]=omitted12Err;
            }
            const double gapCheckMin=7.5*sigmaD;
            bool hasPrev=false;double prevHigh=0;Ball prevBotPrim,prevTopPrim;
            for(unsigned row=scanBegin;row<scanEnd;++row){
                const double low=(row-.5*p.height)*pitchD,high=low+pitchD;
                if(omitAt12&&(low-regTopD>=gap12||regBottomD-high>=gap12)) {
                    omitted[row]=omitted12Err;
                    hasPrev=false;
                    continue;
                }
                if(low-regTopD>gapCheckMin||regBottomD-high>gapCheckMin) {
                    I gap;
                    if(regTop<low)gap=I(low)-I(regTop);
                    else if(regBottom>high)gap=I(regBottom)-I(high);
                    if(gap.lo>0) {
                        const Ball dist=divPosExact(ball(I(gap.lo)),sigmaD);
                        const Ball qTail=fastNormalAtMagnitude(dist,true,work);
                        const double qHi=qTail.value+qTail.radius;
                        const double tailHi=(regSpanHi*qHi/pitchD)*(1.0+32.0*depsilon);
                        if(qTail.valid()&&std::isfinite(tailHi)&&tailHi<=5e-19) {
                            const double error=upperPositiveD<32>(tailHi+extraTailD);
                            if(!std::isfinite(error)||error>fieldBudget)return refuse(Refusal::ErrorBudget);
                            omitted[row]=error;
                            hasPrev=false;
                            continue;
                        }
                    }
                }
                activeRows[activeRowCount++]=row;
                const Ball botA=(hasPrev&&row==activeRows[activeRowCount-2]+1&&low==prevHigh)
                    ?prevBotPrim:fastGaussianPrimitive(divPosExact(bottomBall-Ball(low),sigmaD),work);
                const Ball botB=fastGaussianPrimitive(divPosExact(bottomBall-Ball(high),sigmaD),work);
                const Ball topA=(hasPrev&&row==activeRows[activeRowCount-2]+1&&low==prevHigh)
                    ?prevTopPrim:fastGaussianPrimitive(divPosExact(topBall-Ball(low),sigmaD),work);
                const Ball topB=fastGaussianPrimitive(divPosExact(topBall-Ball(high),sigmaD),work);
                hasPrev=true;prevHigh=high;prevBotPrim=botB;prevTopPrim=topB;
                const Ball aBall=mulPosExact(botA-botB,sigmaD);
                const Ball bBall=mulPosExact(topA-topB,sigmaD);
                lower[row]=clampBallToMid(aBall,0.0,pitchD);
                height[row]=clampBallToMid(bBall-aBall,0.0,pitchD);
                if(!std::isfinite(lower[row].error)||!std::isfinite(height[row].error))return refuse(Refusal::Nonfinite);
            }
            if(rowCache) {
                GaussianRows cachedRows;
                cachedRows.lower.assign(lower.begin(),lower.begin()+p.height);
                cachedRows.height.assign(height.begin(),height.begin()+p.height);
                cachedRows.active.assign(activeRows.begin(),activeRows.begin()+activeRowCount);
                cachedRows.omitted.assign(omitted.begin(),omitted.begin()+p.height);
                GaussianCache::Entry value;
                value.charge=sizeof(value)+sizeof(rowKey)+sizeof(GaussianRows)+256+
                    2*p.height*sizeof(Mid)+cachedRows.active.size()*sizeof(unsigned)+p.height*sizeof(double);
                value.rows=std::make_shared<const GaussianRows>(std::move(cachedRows));
                rowCache->put(rowKey,std::move(value));
            }
        }
        for(unsigned row=0;row<p.height;++row)if(omitted[row]>=0) {
            if(omitted[row]>maxErrorOut)maxErrorOut=omitted[row];
            if(errorOut) {
                double* rowErr=errorOut+static_cast<std::size_t>(row)*p.width;
                for(unsigned col=0;col<p.width;++col)rowErr[col]=omitted[row];
            }
        }
        if(activeRowsOut) {
            for(unsigned r=0;r<activeRowCount;++r)activeRowsOut[r]=activeRows[r];
        }
        activeRowCountOut=activeRowCount;
        if(activeRowCount==0)return true;
        const bool rowsContiguous=(activeRows[activeRowCount-1]-activeRows[0]+1u==activeRowCount);
        const unsigned activeRow0=activeRows[0];
        std::array<double,128> lowerV{},lowerE{};
        for(unsigned r=0;r<activeRowCount;++r) {
            const unsigned row=activeRows[r];
            lowerV[row]=lower[row].value;lowerE[row]=lower[row].error;
        }
        const bool useAvx2Sum=conicHasAvx2Fma()&&rowsContiguous&&activeRowCount>=4u;

        bool edgesPrepared=false,edgesValid=false;
        I tanBottom,tanTop;
        std::array<I,4> regionStrips{};unsigned regionStripCount=0;
        const auto prepareEdges=[&]() {
            if(edgesPrepared)return;
            edgesPrepared=true;
            tanBottom=tanPointV5(regBottom);tanTop=tanPointV5(regTop);
            if(!tanBottom.valid()||!tanTop.valid())return;
            std::array<I,4> roots{};unsigned rootCount=0;
            if(!clippedRootsV5(tanBottom,regLeft,regRight,roots,rootCount)||
               !clippedRootsV5(tanTop,regLeft,regRight,roots,rootCount))return;
            for(unsigned i=1;i<rootCount;++i)for(unsigned j=i;j>0&&roots[j].lo<roots[j-1].lo;--j)std::swap(roots[j],roots[j-1]);
            regionStripCount=0;
            for(unsigned idx=0;idx<rootCount;++idx) {
                if(regionStripCount>0&&roots[idx].lo<=regionStrips[regionStripCount-1].hi)
                    regionStrips[regionStripCount-1].hi=std::max(regionStrips[regionStripCount-1].hi,roots[idx].hi);
                else regionStrips[regionStripCount++]=roots[idx];
            }
            edgesValid=true;
        };

        const double normalizer=p.pixelPitchRad*p.pixelPitchRad;
        std::array<double,128> colField{},colError{};
        ColumnEdgeCache edgeCache;
        for(unsigned col=0;col<p.width;++col){
            auto& column=columns[col];
            const L x0=std::max(regLeft,column.xDomain.lo),x1=std::min(regRight,column.xDomain.hi);
            if(!(x1>x0))continue;
            if(!ensure(col,3,work))return refuse(Refusal::Root);
            auto mask=column.mask;
            if(mask==Column::Mask::Horizon){
                const I range=column.horizonRange;
                if(regTop<=range.lo)mask=Column::Mask::Ground;
                else if(regBottom>=range.hi)mask=Column::Mask::Sky;
                else if(!(regBottom<range.lo&&regTop>range.hi)) {
                    bool resolvedTopology=false;
                    {
                        double mvtLo=0.0,mvtHi=0.0;
                        if(column.mvtHorizonBounds(x0,x1,mvtLo,mvtHi)) {
                            if(regTop<=static_cast<L>(mvtLo)){mask=Column::Mask::Ground;resolvedTopology=true;}
                            else if(regBottom>=static_cast<L>(mvtHi)){mask=Column::Mask::Sky;resolvedTopology=true;}
                            else if(regBottom<static_cast<L>(mvtLo)&&regTop>static_cast<L>(mvtHi)){resolvedTopology=true;}
                        }
                    }
                    std::array<I,4> colStrips{};unsigned colStripCount=0;
                    if(!resolvedTopology) {
                        prepareEdges();
                        if(edgesValid) {
                        for(unsigned idx=0;idx<regionStripCount;++idx) {
                            if(regionStrips[idx].hi>x0&&regionStrips[idx].lo<x1)
                                colStrips[colStripCount++]=intersect(regionStrips[idx],x0,x1);
                        }
                        if(colStripCount==0) {
                            const I xm=tanPointV5(.5L*x0+.5L*x1);
                            const I below=geometry.level(xm,tanBottom),above=geometry.level(xm,tanTop);
                            if(below.valid()&&above.valid()) {
                                if(above.hi<geometry.h.lo){mask=Column::Mask::Ground;resolvedTopology=true;}
                                else if(below.lo>geometry.h.hi){mask=Column::Mask::Sky;resolvedTopology=true;}
                                else if(below.hi<geometry.h.lo&&above.lo>geometry.h.hi){resolvedTopology=true;}
                            }
                        }
                        }
                    }
                    if(!resolvedTopology&&colStripCount==0) {
                        const I local=geometry.horizon0V5(I(x0,x1));
                        if(!local.valid())return refuse(Refusal::Root);
                        if(regTop<=local.lo){mask=Column::Mask::Ground;resolvedTopology=true;}
                        else if(regBottom>=local.hi){mask=Column::Mask::Sky;resolvedTopology=true;}
                        else if(regBottom<local.lo&&regTop>local.hi){resolvedTopology=true;}
                        else if(!edgesValid) {
                            if(!tanBottom.valid()||!tanTop.valid())return refuse(Refusal::Topology);
                            std::array<I,4> roots{};unsigned rootCount=0;
                            if(!clippedRootsV5(tanBottom,x0,x1,roots,rootCount)||
                               !clippedRootsV5(tanTop,x0,x1,roots,rootCount))return refuse(Refusal::Topology);
                            for(unsigned i=1;i<rootCount;++i)for(unsigned j=i;j>0&&roots[j].lo<roots[j-1].lo;--j)std::swap(roots[j],roots[j-1]);
                            for(unsigned idx=0;idx<rootCount;++idx) {
                                if(colStripCount>0&&roots[idx].lo<=colStrips[colStripCount-1].hi)
                                    colStrips[colStripCount-1].hi=std::max(colStrips[colStripCount-1].hi,roots[idx].hi);
                                else colStrips[colStripCount++]=roots[idx];
                            }
                        }
                    }
                    if(!resolvedTopology) {
                        if(!clippedFastColumnV5(col,x0,x1,regBottom,regTop,tanBottom,tanTop,colStrips,colStripCount,
                            activeRows.data(),activeRowCount,lower.data(),height.data(),colField.data(),colError.data(),&edgeCache,work,true))
                            return refuse(Refusal::Topology);
                        if(col<colBeginOut)colBeginOut=col;
                        if(col+1>colEndOut)colEndOut=col+1;
                        for(unsigned r=0;r<activeRowCount;++r) {
                            const unsigned row=activeRows[r];
                            const auto at=static_cast<std::size_t>(row)*p.width+col;
                            fieldOut[at]=colField[row];
                            if(errorOut)errorOut[at]=colError[row];
                            if(colError[row]>maxErrorOut)maxErrorOut=colError[row];
                        }
                        continue;
                    }
                }
            }
            if(mask==Column::Mask::Sky){if(work)++work->analyticColumns;continue;}
            const bool uncutColumn=!activeGaussianCacheV5&&!work&&x0==column.xDomain.lo&&x1==column.xDomain.hi;
            if(mask==Column::Mask::Ground){
                Mid horizontal{};
                if(uncutColumn&&column.uncut0Valid) {
                    horizontal=column.uncutMass0;
                } else {
                    std::array<Mid,8> integral{};
                    if(!fastMomentsMidV5(x0,x1,column.pixelLow,column.pixelHigh,p.psfSigmaRad,column.anchor,0,&edgeCache,integral,work,work?nullptr:&column.domPrims))
                        return refuse(Refusal::Moment);
                    horizontal=integral[0];
                }
                if(col<colBeginOut)colBeginOut=col;
                if(col+1>colEndOut)colEndOut=col+1;
                const double hv=horizontal.value,he=horizontal.error,absHv=std::abs(hv);
                for(unsigned r=0;r<activeRowCount;++r){
                    const unsigned row=activeRows[r];
                    const double yv=height[row].value,ye=height[row].error;
                    const double value=hv*yv/normalizer;
                    const double err=(absHv*ye+std::abs(yv)*he+he*ye+
                        4.0*depsilon*std::abs(hv*yv)+4.0*dtiny)*invAreaHiD+
                        extraTailD+depsilon*std::abs(value);
                    const double clamped=std::clamp(value,0.0,1.0);
                    const double bound=upperPositiveD<64>(err+std::abs(value-clamped));
                    if(!std::isfinite(value)||!std::isfinite(bound)||bound>fieldBudget)return refuse(Refusal::ErrorBudget);
                    const auto at=static_cast<std::size_t>(row)*p.width+col;
                    fieldOut[at]=clamped;
                    if(errorOut)errorOut[at]=bound;
                    if(bound>maxErrorOut)maxErrorOut=bound;
                }
                if(work)++work->analyticColumns;
                continue;
            }
            const auto evaluateDegree=[&](unsigned degree)->bool {
                if(uncutColumn&&(degree==3?column.uncut3Valid:column.uncut7Valid)) {
                    const auto& slab=*column.slab;
                    const auto* s7Ptr=(degree==3)?nullptr:column.slab7.get();
                    const double* remVec=degree==3?slab.remainder4:s7Ptr->rem8;
                    const Mid m0=degree==3?column.uncutMass3[0]:column.uncutMass7[0];
                    const double m0v=m0.value,m0e=m0.error,absM0=std::abs(m0v);
                    const double operations=2.0*static_cast<double>(degree+2)+4.0;
                    const double gamma=operations*depsilon/(1.0-operations*depsilon);
                    for(unsigned r=0;r<activeRowCount;++r) {
                        const unsigned row=activeRows[r];
                        const double pv=degree==3?slab.uncutVal3[row]:s7Ptr->uncutVal7[row];
                        const double pa=degree==3?slab.uncutAbs3[row]:s7Ptr->uncutAbs7[row];
                        const double pe=degree==3?slab.uncutErr3[row]:s7Ptr->uncutErr7[row];
                        const double lv=lower[row].value,le=lower[row].error;
                        const double subProd=lv*m0v;
                        const double numerator=pv-subProd;
                        const double absolute=pa+std::abs(subProd);
                        const double error=pe+std::abs(lv)*m0e+absM0*le+le*m0e+gamma*absolute+operations*dtiny;
                        const double value=numerator/normalizer;
                        const double totalErr=error*invAreaHiD+depsilon*std::abs(value)+dtiny+remVec[row]+extraTailD;
                        const double clamped=std::clamp(value,0.0,1.0);
                        const double bound=degree==3?upperPositiveD<256>(totalErr+std::abs(value-clamped)):
                            upperPositiveD<384>(totalErr+std::abs(value-clamped));
                        if(!std::isfinite(value)||!std::isfinite(bound)||bound>fieldBudget)return false;
                        colField[row]=clamped;colError[row]=bound;
                    }
                } else {
                    std::array<Mid,8> stored{};
                    if(!fastMomentsMidV5(x0,x1,column.pixelLow,column.pixelHigh,p.psfSigmaRad,column.anchor,degree,&edgeCache,stored,work,work?nullptr:&column.domPrims))
                        return false;
#if FSIM_CONIC_HAS_AVX2
                    if(degree==3u&&useAvx2Sum&&column.deg3SoaReady) {
                        if(!sumV5Batch3Avx2(col,activeRow0,activeRowCount,stored,lowerV.data(),lowerE.data(),colField.data(),colError.data()))
                            return false;
                    } else if(degree==7u&&useAvx2Sum&&column.deg7SoaReady) {
                        if(!sumV5Batch7Avx2(col,activeRow0,activeRowCount,stored,lowerV.data(),lowerE.data(),colField.data(),colError.data()))
                            return false;
                    } else
#endif
                    {
                        for(unsigned r=0;r<activeRowCount;++r){
                            const unsigned row=activeRows[r];
                            double val=0,err=0;
                            if(!sumV5(row,col,degree,stored,lower[row],val,err))return false;
                            colField[row]=val;colError[row]=err;
                        }
                    }
                }
                if(col<colBeginOut)colBeginOut=col;
                if(col+1>colEndOut)colEndOut=col+1;
                for(unsigned r=0;r<activeRowCount;++r){
                    const unsigned row=activeRows[r];
                    const auto at=static_cast<std::size_t>(row)*p.width+col;
                    fieldOut[at]=colField[row];
                    if(errorOut)errorOut[at]=colError[row];
                    if(colError[row]>maxErrorOut)maxErrorOut=colError[row];
                }
                return true;
            };
            const bool skipDeg3=(!work&&rowsContiguous&&column.deg3SoaReady&&column.colDeg3MustFail(activeRow0,activeRow0+activeRowCount));
            if(!skipDeg3&&evaluateDegree(3)){if(work)++work->degree3Columns;continue;}
            if(!ensure(col,7,work)||!evaluateDegree(7))return refuse(Refusal::ErrorBudget);
            if(work)++work->degree7Columns;
        }
        return true;
    }

    bool prepareRegionV5Impl(const std::array<double,4>& region,RegionMoments& out) const {
        out.valid=false;out.empty=false;out.region=region;
        if(!arithmeticAvailable())return false;
        if(!std::all_of(region.begin(),region.end(),[](double x){return std::isfinite(x)&&std::abs(x)<=1.55;})||
            !(region[1]>region[0])||!(region[3]>region[2]))return false;
        const auto& p=signature;
        out.width=p.width;out.height=p.height;
        const L regLeft=std::max(left,static_cast<L>(region[0])),regRight=std::min(right,static_cast<L>(region[1]));
        const L regBottom=std::max(bottom,static_cast<L>(region[2])),regTop=std::min(top,static_cast<L>(region[3]));
        const double defaultError=upperPositiveD<32>(extraTailD);
        out.maxOmittedError=defaultError;
        out.activeRowCount=0;out.colBegin=p.width;out.colEnd=0;
        if(!(regRight>regLeft&&regTop>regBottom)) {
            out.empty=true;out.valid=true;return true;
        }
        out.lower.assign(p.height,{});out.heightArr.assign(p.height,{});
        out.lowerV.assign(p.height,0.0);out.lowerE.assign(p.height,0.0);
        out.activeRows.clear();out.activeRows.reserve(p.height);
        const double sigmaD=p.psfSigmaRad,pitchD=p.pixelPitchRad;
        const Ball bottomBall=ball(I(regBottom)),topBall=ball(I(regTop));
        const double q12Hi=fromBits(table::q12.high);
        const double gap12=12.0*sigmaD*(1.0+16.0*depsilon);
        const double regSpanHi=nextUpPositiveD(static_cast<double>(up(regTop-regBottom)));
        const double tail12Hi=(regSpanHi*q12Hi/pitchD)*(1.0+32.0*depsilon);
        const bool omitAt12=std::isfinite(tail12Hi)&&tail12Hi<=5e-19;
        const double omitted12Err=omitAt12?upperPositiveD<32>(tail12Hi+extraTailD):-1.0;
        if(omitAt12&&(!std::isfinite(omitted12Err)||omitted12Err>fieldBudget))return false;
        const double regBottomD=static_cast<double>(regBottom),regTopD=static_cast<double>(regTop);
        unsigned scanBegin=0,scanEnd=p.height;
        if(omitAt12) {
            const int bRow=static_cast<int>(std::floor((regBottomD-gap12)/pitchD+0.5*p.height))-1;
            const int eRow=static_cast<int>(std::ceil((regTopD+gap12)/pitchD+0.5*p.height))+1;
            scanBegin=static_cast<unsigned>(std::clamp(bRow,0,static_cast<int>(p.height)));
            scanEnd=static_cast<unsigned>(std::clamp(eRow,0,static_cast<int>(p.height)));
            if(scanBegin>0||scanEnd<p.height) {
                if(omitted12Err>out.maxOmittedError)out.maxOmittedError=omitted12Err;
            }
        }
        const double gapCheckMin=7.5*sigmaD;
        bool hasPrev=false;double prevHigh=0;Ball prevBotPrim,prevTopPrim;
        for(unsigned row=scanBegin;row<scanEnd;++row) {
            const double low=(row-.5*p.height)*pitchD,high=low+pitchD;
            if(omitAt12&&(low-regTopD>=gap12||regBottomD-high>=gap12)) {
                if(omitted12Err>out.maxOmittedError)out.maxOmittedError=omitted12Err;
                hasPrev=false;continue;
            }
            if(low-regTopD>gapCheckMin||regBottomD-high>gapCheckMin) {
                I gap;
                if(regTop<low)gap=I(low)-I(regTop);
                else if(regBottom>high)gap=I(regBottom)-I(high);
                if(gap.lo>0) {
                    const Ball dist=divPosExact(ball(I(gap.lo)),sigmaD);
                    const Ball qTail=fastNormalAtMagnitude(dist,true,nullptr);
                    const double qHi=qTail.value+qTail.radius;
                    const double tailHi=(regSpanHi*qHi/pitchD)*(1.0+32.0*depsilon);
                    if(qTail.valid()&&std::isfinite(tailHi)&&tailHi<=5e-19) {
                        const double error=upperPositiveD<32>(tailHi+extraTailD);
                        if(!std::isfinite(error)||error>fieldBudget)return false;
                        if(error>out.maxOmittedError)out.maxOmittedError=error;
                        hasPrev=false;continue;
                    }
                }
            }
            const bool contiguousPrev=hasPrev&&!out.activeRows.empty()&&row==out.activeRows.back()+1u&&low==prevHigh;
            out.activeRows.push_back(row);
            const Ball botA=contiguousPrev?prevBotPrim:fastGaussianPrimitive(divPosExact(bottomBall-Ball(low),sigmaD),nullptr);
            const Ball botB=fastGaussianPrimitive(divPosExact(bottomBall-Ball(high),sigmaD),nullptr);
            const Ball topA=contiguousPrev?prevTopPrim:fastGaussianPrimitive(divPosExact(topBall-Ball(low),sigmaD),nullptr);
            const Ball topB=fastGaussianPrimitive(divPosExact(topBall-Ball(high),sigmaD),nullptr);
            hasPrev=true;prevHigh=high;prevBotPrim=botB;prevTopPrim=topB;
            const Ball aBall=mulPosExact(botA-botB,sigmaD);
            const Ball bBall=mulPosExact(topA-topB,sigmaD);
            const Mid lm=clampBallToMid(aBall,0.0,pitchD);
            const Mid hm=clampBallToMid(bBall-aBall,0.0,pitchD);
            if(!std::isfinite(lm.error)||!std::isfinite(hm.error))return false;
            out.lower[row]={lm.value,lm.error};
            out.heightArr[row]={hm.value,hm.error};
            out.lowerV[row]=lm.value;out.lowerE[row]=lm.error;
        }
        out.activeRowCount=static_cast<unsigned>(out.activeRows.size());
        if(out.activeRowCount==0) {
            out.empty=true;out.valid=true;return true;
        }
        out.activeRow0=out.activeRows[0];
        out.rowsContiguous=(out.activeRows[out.activeRowCount-1]-out.activeRow0+1u==out.activeRowCount);
        for(unsigned col=0;col<p.width;++col) {
            const auto& column=columns[col];
            const L x0=std::max(regLeft,column.xDomain.lo),x1=std::min(regRight,column.xDomain.hi);
            if(x1>x0) {
                if(col<out.colBegin)out.colBegin=col;
                out.colEnd=col+1u;
            }
        }
        if(out.colEnd<=out.colBegin) {
            out.empty=true;out.valid=true;return true;
        }
        const unsigned nCols=out.colEnd-out.colBegin;
        out.mass0.resize(nCols);out.mass3.resize(nCols);
        out.mass0Ok.assign(nCols,0u);out.mass3Ok.assign(nCols,0u);
        ColumnEdgeCache edge0,edge3;
        for(unsigned ci=0;ci<nCols;++ci) {
            const unsigned col=out.colBegin+ci;
            const auto& column=columns[col];
            const L x0=std::max(regLeft,column.xDomain.lo),x1=std::min(regRight,column.xDomain.hi);
            if(!(x1>x0))continue;
            std::array<Mid,8> m0{},m3{};
            if(fastMomentsMidUncachedV5(x0,x1,column.pixelLow,column.pixelHigh,sigmaD,column.anchor,0,&edge0,m0,nullptr)) {
                out.mass0[ci]={m0[0].value,m0[0].error};
                out.mass0Ok[ci]=1u;
            }
            if(fastMomentsMidUncachedV5(x0,x1,column.pixelLow,column.pixelHigh,sigmaD,column.anchor,3,&edge3,m3,nullptr)) {
                for(unsigned n=0;n<4u;++n)out.mass3[ci][n]={m3[n].value,m3[n].error};
                out.mass3Ok[ci]=1u;
            }
        }
        out.valid=true;
        return true;
    }

    bool evaluateFastPreparedCoreV5(const RegionMoments& pre,
        double* fieldOut,double& maxErrorOut,
        unsigned* activeRowsOut,unsigned& activeRowCountOut,
        unsigned& colBeginOut,unsigned& colEndOut) const {
        if(!arithmeticAvailable())return false;
        const auto& p=signature;
        maxErrorOut=pre.maxOmittedError;
        activeRowCountOut=0;colBeginOut=p.width;colEndOut=0;
        if(pre.empty)return true;
        const L regLeft=std::max(left,static_cast<L>(pre.region[0])),regRight=std::min(right,static_cast<L>(pre.region[1]));
        const L regBottom=std::max(bottom,static_cast<L>(pre.region[2])),regTop=std::min(top,static_cast<L>(pre.region[3]));
        const unsigned activeRowCount=pre.activeRowCount;
        const unsigned* activeRows=pre.activeRows.data();
        if(activeRowsOut) {
            for(unsigned r=0;r<activeRowCount;++r)activeRowsOut[r]=activeRows[r];
        }
        activeRowCountOut=activeRowCount;
        const bool useAvx2Sum=conicHasAvx2Fma()&&pre.rowsContiguous&&activeRowCount>=4u;
        const unsigned activeRow0=pre.activeRow0;
        const double* lowerV=pre.lowerV.data();
        const double* lowerE=pre.lowerE.data();
        const Mid* lowerPtr=reinterpret_cast<const Mid*>(pre.lower.data());
        const Mid* heightPtr=reinterpret_cast<const Mid*>(pre.heightArr.data());
        static_assert(sizeof(Mid)==sizeof(MidPair)&&offsetof(Mid,value)==offsetof(MidPair,value)&&offsetof(Mid,error)==offsetof(MidPair,error));

        bool edgesPrepared=false,edgesValid=false;
        I tanBottom,tanTop;
        std::array<I,4> regionStrips{};unsigned regionStripCount=0;
        const auto prepareEdges=[&]() {
            if(edgesPrepared)return;
            edgesPrepared=true;
            tanBottom=tanPointV5(regBottom);tanTop=tanPointV5(regTop);
            if(!tanBottom.valid()||!tanTop.valid())return;
            std::array<I,4> roots{};unsigned rootCount=0;
            if(!clippedRootsV5(tanBottom,regLeft,regRight,roots,rootCount)||
               !clippedRootsV5(tanTop,regLeft,regRight,roots,rootCount))return;
            for(unsigned i=1;i<rootCount;++i)for(unsigned j=i;j>0&&roots[j].lo<roots[j-1].lo;--j)std::swap(roots[j],roots[j-1]);
            regionStripCount=0;
            for(unsigned idx=0;idx<rootCount;++idx) {
                if(regionStripCount>0&&roots[idx].lo<=regionStrips[regionStripCount-1].hi)
                    regionStrips[regionStripCount-1].hi=std::max(regionStrips[regionStripCount-1].hi,roots[idx].hi);
                else regionStrips[regionStripCount++]=roots[idx];
            }
            edgesValid=true;
        };

        const double normalizer=p.pixelPitchRad*p.pixelPitchRad;
        std::array<double,128> colField{},colError{};
        ColumnEdgeCache edgeCache;
        for(unsigned col=pre.colBegin;col<pre.colEnd;++col) {
            auto& column=columns[col];
            const L x0=std::max(regLeft,column.xDomain.lo),x1=std::min(regRight,column.xDomain.hi);
            if(!(x1>x0))continue;
            if(!ensure(col,3,nullptr))return false;
            auto mask=column.mask;
            if(mask==Column::Mask::Horizon) {
                const I range=column.horizonRange;
                if(regTop<=range.lo)mask=Column::Mask::Ground;
                else if(regBottom>=range.hi)mask=Column::Mask::Sky;
                else if(!(regBottom<range.lo&&regTop>range.hi)) {
                    bool resolvedTopology=false;
                    {
                        double mvtLo=0.0,mvtHi=0.0;
                        if(column.mvtHorizonBounds(x0,x1,mvtLo,mvtHi)) {
                            if(regTop<=static_cast<L>(mvtLo)){mask=Column::Mask::Ground;resolvedTopology=true;}
                            else if(regBottom>=static_cast<L>(mvtHi)){mask=Column::Mask::Sky;resolvedTopology=true;}
                            else if(regBottom<static_cast<L>(mvtLo)&&regTop>static_cast<L>(mvtHi)){resolvedTopology=true;}
                        }
                    }
                    std::array<I,4> colStrips{};unsigned colStripCount=0;
                    if(!resolvedTopology) {
                        prepareEdges();
                        if(edgesValid) {
                        for(unsigned idx=0;idx<regionStripCount;++idx) {
                            if(regionStrips[idx].hi>x0&&regionStrips[idx].lo<x1)
                                colStrips[colStripCount++]=intersect(regionStrips[idx],x0,x1);
                        }
                        if(colStripCount==0) {
                            const I xm=tanPointV5(.5L*x0+.5L*x1);
                            const I below=geometry.level(xm,tanBottom),above=geometry.level(xm,tanTop);
                            if(below.valid()&&above.valid()) {
                                if(above.hi<geometry.h.lo){mask=Column::Mask::Ground;resolvedTopology=true;}
                                else if(below.lo>geometry.h.hi){mask=Column::Mask::Sky;resolvedTopology=true;}
                                else if(below.hi<geometry.h.lo&&above.lo>geometry.h.hi){resolvedTopology=true;}
                            }
                        }
                        }
                    }
                    if(!resolvedTopology&&colStripCount==0) {
                        const I local=geometry.horizon0V5(I(x0,x1));
                        if(!local.valid())return false;
                        if(regTop<=local.lo){mask=Column::Mask::Ground;resolvedTopology=true;}
                        else if(regBottom>=local.hi){mask=Column::Mask::Sky;resolvedTopology=true;}
                        else if(regBottom<local.lo&&regTop>local.hi){resolvedTopology=true;}
                        else if(!edgesValid) {
                            if(!tanBottom.valid()||!tanTop.valid())return false;
                            std::array<I,4> roots{};unsigned rootCount=0;
                            if(!clippedRootsV5(tanBottom,x0,x1,roots,rootCount)||
                               !clippedRootsV5(tanTop,x0,x1,roots,rootCount))return false;
                            for(unsigned i=1;i<rootCount;++i)for(unsigned j=i;j>0&&roots[j].lo<roots[j-1].lo;--j)std::swap(roots[j],roots[j-1]);
                            for(unsigned idx=0;idx<rootCount;++idx) {
                                if(colStripCount>0&&roots[idx].lo<=colStrips[colStripCount-1].hi)
                                    colStrips[colStripCount-1].hi=std::max(colStrips[colStripCount-1].hi,roots[idx].hi);
                                else colStrips[colStripCount++]=roots[idx];
                            }
                        }
                    }
                    if(!resolvedTopology) {
                        if(!clippedFastColumnV5(col,x0,x1,regBottom,regTop,tanBottom,tanTop,colStrips,colStripCount,
                            activeRows,activeRowCount,lowerPtr,heightPtr,colField.data(),colError.data(),&edgeCache,nullptr))
                            return false;
                        if(col<colBeginOut)colBeginOut=col;
                        if(col+1>colEndOut)colEndOut=col+1;
                        for(unsigned r=0;r<activeRowCount;++r) {
                            const unsigned row=activeRows[r];
                            fieldOut[static_cast<std::size_t>(row)*p.width+col]=colField[row];
                            if(colError[row]>maxErrorOut)maxErrorOut=colError[row];
                        }
                        continue;
                    }
                }
            }
            if(mask==Column::Mask::Sky)continue;
            const unsigned cIdx=col-pre.colBegin;
            const bool uncutColumn=!activeGaussianCacheV5&&x0==column.xDomain.lo&&x1==column.xDomain.hi;
            if(mask==Column::Mask::Ground) {
                Mid horizontal{};
                if(uncutColumn&&column.uncut0Valid) {
                    horizontal=column.uncutMass0;
                } else if(pre.mass0Ok[cIdx]) {
                    horizontal={pre.mass0[cIdx].value,pre.mass0[cIdx].error};
                } else {
                    std::array<Mid,8> integral{};
                    if(!fastMomentsMidV5(x0,x1,column.pixelLow,column.pixelHigh,p.psfSigmaRad,column.anchor,0,&edgeCache,integral,nullptr,&column.domPrims))
                        return false;
                    horizontal=integral[0];
                }
                if(col<colBeginOut)colBeginOut=col;
                if(col+1>colEndOut)colEndOut=col+1;
                const double hv=horizontal.value,he=horizontal.error,absHv=std::abs(hv);
                for(unsigned r=0;r<activeRowCount;++r) {
                    const unsigned row=activeRows[r];
                    const double yv=heightPtr[row].value,ye=heightPtr[row].error;
                    const double value=hv*yv/normalizer;
                    const double err=(absHv*ye+std::abs(yv)*he+he*ye+
                        4.0*depsilon*std::abs(hv*yv)+4.0*dtiny)*invAreaHiD+
                        extraTailD+depsilon*std::abs(value);
                    const double clamped=std::clamp(value,0.0,1.0);
                    const double bound=upperPositiveD<64>(err+std::abs(value-clamped));
                    if(!std::isfinite(value)||!std::isfinite(bound)||bound>fieldBudget)return false;
                    fieldOut[static_cast<std::size_t>(row)*p.width+col]=clamped;
                    if(bound>maxErrorOut)maxErrorOut=bound;
                }
                continue;
            }
            const auto evaluateDegree=[&](unsigned degree)->bool {
                if(uncutColumn&&(degree==3?column.uncut3Valid:column.uncut7Valid)) {
                    const auto& slab=*column.slab;
                    const auto* s7Ptr=(degree==3)?nullptr:column.slab7.get();
                    const double* remVec=degree==3?slab.remainder4:s7Ptr->rem8;
                    const Mid m0=degree==3?column.uncutMass3[0]:column.uncutMass7[0];
                    const double m0v=m0.value,m0e=m0.error,absM0=std::abs(m0v);
                    const double operations=2.0*static_cast<double>(degree+2)+4.0;
                    const double gamma=operations*depsilon/(1.0-operations*depsilon);
                    for(unsigned r=0;r<activeRowCount;++r) {
                        const unsigned row=activeRows[r];
                        const double pv=degree==3?slab.uncutVal3[row]:s7Ptr->uncutVal7[row];
                        const double pa=degree==3?slab.uncutAbs3[row]:s7Ptr->uncutAbs7[row];
                        const double pe=degree==3?slab.uncutErr3[row]:s7Ptr->uncutErr7[row];
                        const double lv=lowerPtr[row].value,le=lowerPtr[row].error;
                        const double subProd=lv*m0v;
                        const double numerator=pv-subProd;
                        const double absolute=pa+std::abs(subProd);
                        const double error=pe+std::abs(lv)*m0e+absM0*le+le*m0e+gamma*absolute+operations*dtiny;
                        const double value=numerator/normalizer;
                        const double totalErr=error*invAreaHiD+depsilon*std::abs(value)+dtiny+remVec[row]+extraTailD;
                        const double clamped=std::clamp(value,0.0,1.0);
                        const double bound=degree==3?upperPositiveD<256>(totalErr+std::abs(value-clamped)):
                            upperPositiveD<384>(totalErr+std::abs(value-clamped));
                        if(!std::isfinite(value)||!std::isfinite(bound)||bound>fieldBudget)return false;
                        colField[row]=clamped;colError[row]=bound;
                    }
                } else {
                    std::array<Mid,8> stored{};
                    if(degree==3u&&pre.mass3Ok[cIdx]) {
                        for(unsigned n=0;n<4u;++n)stored[n]={pre.mass3[cIdx][n].value,pre.mass3[cIdx][n].error};
                    } else if(!fastMomentsMidV5(x0,x1,column.pixelLow,column.pixelHigh,p.psfSigmaRad,column.anchor,degree,&edgeCache,stored,nullptr,&column.domPrims)) {
                        return false;
                    }
#if FSIM_CONIC_HAS_AVX2
                    if(degree==3u&&useAvx2Sum&&column.deg3SoaReady) {
                        if(!sumV5Batch3Avx2(col,activeRow0,activeRowCount,stored,lowerV,lowerE,colField.data(),colError.data()))
                            return false;
                    } else
#endif
                    {
                        for(unsigned r=0;r<activeRowCount;++r) {
                            const unsigned row=activeRows[r];
                            double val=0,err=0;
                            if(!sumV5(row,col,degree,stored,lowerPtr[row],val,err))return false;
                            colField[row]=val;colError[row]=err;
                        }
                    }
                }
                if(col<colBeginOut)colBeginOut=col;
                if(col+1>colEndOut)colEndOut=col+1;
                for(unsigned r=0;r<activeRowCount;++r) {
                    const unsigned row=activeRows[r];
                    fieldOut[static_cast<std::size_t>(row)*p.width+col]=colField[row];
                    if(colError[row]>maxErrorOut)maxErrorOut=colError[row];
                }
                return true;
            };
            if(evaluateDegree(3))continue;
            if(diagOn())gDiagConicV5.coreDeg7.fetch_add(1u,std::memory_order_relaxed);
            if(!ensure(col,7,nullptr)||!evaluateDegree(7))return false;
        }
        return true;
    }

    bool evaluateFastContractCoreV5(const std::array<double,4>& region,
        const ColumnWeightsView& weights,double& outDot,double& outMaxError) const {
        if(!arithmeticAvailable()||activeGaussianCacheV5)return false;
        const auto& p=signature;
        if(weights.width!=p.width||weights.height!=p.height||
           !weights.weights||!weights.colOffsets||!weights.rowBegin||!weights.rowEnd)return false;
        if(!std::all_of(region.begin(),region.end(),[](double x){return std::isfinite(x)&&std::abs(x)<=1.55;})||
           !(region[1]>region[0])||!(region[3]>region[2]))return false;
        const L regLeft=std::max(left,static_cast<L>(region[0])),regRight=std::min(right,static_cast<L>(region[1]));
        const L regBottom=std::max(bottom,static_cast<L>(region[2])),regTop=std::min(top,static_cast<L>(region[3]));
        double maxErr=upperPositiveD<32>(extraTailD);
        outDot=0.0;outMaxError=maxErr;
        if(!(regRight>regLeft&&regTop>regBottom))return true;

        const double sigmaD=p.psfSigmaRad,pitchD=p.pixelPitchRad;
        const double q12Hi=fromBits(table::q12.high);
        const double d12Hi=fromBits(table::density12.high);
        const double gap12=12.0*sigmaD*(1.0+16.0*depsilon);
        const double regSpanHi=nextUpPositiveD(static_cast<double>(up(regTop-regBottom)));
        const double tail12Hi=(regSpanHi*q12Hi/pitchD)*(1.0+32.0*depsilon);
        const bool omitAt12=std::isfinite(tail12Hi)&&tail12Hi<=5e-19;
        const double omitted12Err=omitAt12?upperPositiveD<32>(tail12Hi+extraTailD):-1.0;
        if(omitAt12&&(!std::isfinite(omitted12Err)||omitted12Err>fieldBudget))return false;

        const double regLeftD=static_cast<double>(regLeft),regRightD=static_cast<double>(regRight);
        const double regBottomD=static_cast<double>(regBottom),regTopD=static_cast<double>(regTop);
        const double margin9=9.0*sigmaD;
        const int cLoInt=static_cast<int>(std::floor((regLeftD-margin9)/pitchD+0.5*p.width))-1;
        const int cHiInt=static_cast<int>(std::ceil((regRightD+margin9)/pitchD+0.5*p.width))+1;
        unsigned colLo=static_cast<unsigned>(std::clamp(cLoInt,0,static_cast<int>(p.width)));
        unsigned colHi=static_cast<unsigned>(std::clamp(cHiInt,0,static_cast<int>(p.width)));
        unsigned wMinRow=p.height,wMaxRow=0u,effColLo=colHi,effColHi=colLo;
        for(unsigned col=colLo;col<colHi;++col) {
            const unsigned r0=weights.rowBegin[col],r1=weights.rowEnd[col];
            if(r0>=r1)continue;
            if(col<effColLo)effColLo=col;
            effColHi=col+1u;
            if(r0<wMinRow)wMinRow=r0;
            if(r1>wMaxRow)wMaxRow=r1;
        }
        if(effColLo>=effColHi||wMinRow>=wMaxRow){outMaxError=maxErr;return true;}
        colLo=effColLo;colHi=effColHi;

        unsigned activeRow0=0u,activeRowEnd=p.height;
        if(omitAt12) {
            const int bRow=static_cast<int>(std::floor((regBottomD-gap12)/pitchD+0.5*p.height))-1;
            const int eRow=static_cast<int>(std::ceil((regTopD+gap12)/pitchD+0.5*p.height))+1;
            activeRow0=static_cast<unsigned>(std::clamp(bRow,0,static_cast<int>(p.height)));
            activeRowEnd=static_cast<unsigned>(std::clamp(eRow,0,static_cast<int>(p.height)));
            while(activeRow0<activeRowEnd) {
                const double high=(static_cast<double>(activeRow0)-0.5*p.height+1.0)*pitchD;
                if(regBottomD-high>=gap12)++activeRow0;else break;
            }
            while(activeRowEnd>activeRow0) {
                const double low=(static_cast<double>(activeRowEnd-1u)-0.5*p.height)*pitchD;
                if(low-regTopD>=gap12)--activeRowEnd;else break;
            }
            if(activeRow0>0u||activeRowEnd<p.height) {
                if(omitted12Err>maxErr)maxErr=omitted12Err;
            }
        }
        activeRow0=std::max(activeRow0,wMinRow);
        activeRowEnd=std::min(activeRowEnd,wMaxRow);
        if(activeRow0>=activeRowEnd){outMaxError=maxErr;return true;}

        const double lowerZeroErr=upperPositiveD<32>(sigmaD*d12Hi+dtiny);
        const double lowerPitchErr=upperPositiveD<32>(sigmaD*d12Hi+4.0*depsilon*pitchD+dtiny);
        const bool lowerZeroCertified=std::isfinite(lowerZeroErr)&&lowerZeroErr<=1e-18;

        alignas(32) double lowerV[128],lowerE[128];
        Mid lowerMid[128];
        Ball botBallRow[128];
        const Ball bottomBall=ballFromL(regBottom);
        unsigned botActiveEnd=activeRow0;
        bool hasPrevBot=false;double prevBotHigh=0.0;Ball prevBotPrim;
        for(unsigned row=activeRow0;row<activeRowEnd;++row) {
            const double low=(static_cast<double>(row)-0.5*p.height)*pitchD,high=low+pitchD;
            if(high<=regBottomD-gap12) {
                lowerV[row]=pitchD;lowerE[row]=lowerPitchErr;
                lowerMid[row]={pitchD,lowerPitchErr};
                botBallRow[row]={pitchD,lowerPitchErr};
                botActiveEnd=row+1u;
                hasPrevBot=false;
            } else if(low>=regBottomD+gap12) {
                lowerV[row]=0.0;lowerE[row]=lowerZeroErr;
                lowerMid[row]={0.0,lowerZeroErr};
                botBallRow[row]={0.0,lowerZeroErr};
                hasPrevBot=false;
            } else {
                const Ball botA=(hasPrevBot&&low==prevBotHigh)
                    ?prevBotPrim:fastGaussianPrimitive(divPosExact(bottomBall-Ball(low),sigmaD),nullptr);
                const Ball botB=fastGaussianPrimitive(divPosExact(bottomBall-Ball(high),sigmaD),nullptr);
                hasPrevBot=true;prevBotHigh=high;prevBotPrim=botB;
                const Ball aBall=mulPosExact(botA-botB,sigmaD);
                botBallRow[row]=aBall;
                const Mid lm=clampBallToMid(aBall,0.0,pitchD);
                if(!std::isfinite(lm.error))return false;
                lowerMid[row]=lm;lowerV[row]=lm.value;lowerE[row]=lm.error;
                botActiveEnd=row+1u;
            }
        }

        // Compute height[row] (regTop) lazily only if a Ground or clipped column occurs.
        bool heightReady=false;
        Mid heightMid[128];
        alignas(32) double heightV[128],heightE[128];
        const auto ensureHeight=[&]() -> bool {
            if(heightReady)return true;
            const Ball topBall=ballFromL(regTop);
            bool hasPrevTop=false;double prevTopHigh=0.0;Ball prevTopPrim;
            for(unsigned row=activeRow0;row<activeRowEnd;++row) {
                const double low=(static_cast<double>(row)-0.5*p.height)*pitchD,high=low+pitchD;
                Ball bBall;
                if(high<=regTopD-gap12) {
                    bBall={pitchD,lowerPitchErr};hasPrevTop=false;
                } else if(low>=regTopD+gap12) {
                    bBall={0.0,lowerZeroErr};hasPrevTop=false;
                } else {
                    const Ball topA=(hasPrevTop&&low==prevTopHigh)
                        ?prevTopPrim:fastGaussianPrimitive(divPosExact(topBall-Ball(low),sigmaD),nullptr);
                    const Ball topB=fastGaussianPrimitive(divPosExact(topBall-Ball(high),sigmaD),nullptr);
                    hasPrevTop=true;prevTopHigh=high;prevTopPrim=topB;
                    bBall=mulPosExact(topA-topB,sigmaD);
                }
                const Mid hm=clampBallToMid(bBall-botBallRow[row],0.0,pitchD);
                if(!std::isfinite(hm.error))return false;
                heightMid[row]=hm;heightV[row]=hm.value;heightE[row]=hm.error;
            }
            heightReady=true;
            return true;
        };

        bool edgesPrepared=false,edgesValid=false;
        I tanBottom,tanTop;
        std::array<I,4> regionStrips{};unsigned regionStripCount=0;
        const auto prepareEdges=[&]() {
            if(edgesPrepared)return;
            edgesPrepared=true;
            tanBottom=tanPointV5(regBottom);tanTop=tanPointV5(regTop);
            if(!tanBottom.valid()||!tanTop.valid())return;
            std::array<I,4> roots{};unsigned rootCount=0;
            if(!clippedRootsV5(tanBottom,regLeft,regRight,roots,rootCount)||
               !clippedRootsV5(tanTop,regLeft,regRight,roots,rootCount))return;
            for(unsigned i=1;i<rootCount;++i)for(unsigned j=i;j>0&&roots[j].lo<roots[j-1].lo;--j)std::swap(roots[j],roots[j-1]);
            regionStripCount=0;
            for(unsigned idx=0;idx<rootCount;++idx) {
                if(regionStripCount>0&&roots[idx].lo<=regionStrips[regionStripCount-1].hi)
                    regionStrips[regionStripCount-1].hi=std::max(regionStrips[regionStripCount-1].hi,roots[idx].hi);
                else regionStrips[regionStripCount++]=roots[idx];
            }
            edgesValid=true;
        };

        const bool useAvx2=conicHasAvx2Fma();
        const double normalizer=pitchD*pitchD;
        double dotAcc=0.0;
        double colField[128],colError[128];
        unsigned clipRowList[128];
        ColumnEdgeCache edgeCache;

        for(unsigned col=colLo;col<colHi;++col) {
            const unsigned wR0=weights.rowBegin[col],wR1=weights.rowEnd[col];
            if(wR0>=wR1)continue;
            const unsigned rBegin=std::max(activeRow0,wR0),rEnd=std::min(activeRowEnd,wR1);
            if(rBegin>=rEnd)continue;
            auto& column=columns[col];
            const double x0D=std::max(regLeftD,column.xDomLoD),x1D=std::min(regRightD,column.xDomHiD);
            if(!(x1D>x0D))continue;
            const L x0=static_cast<L>(x0D),x1=static_cast<L>(x1D);
            if(!ensure(col,3,nullptr))return false;
            auto mask=column.mask;
            const double* colWBase=weights.weights+weights.colOffsets[col];
            if(mask==Column::Mask::Horizon) {
                if(regTopD<=column.horLoD)mask=Column::Mask::Ground;
                else if(regBottomD>=column.horHiD)mask=Column::Mask::Sky;
                else if(!(regBottomD<column.horLoD&&regTopD>column.horHiD)) {
                    bool resolvedTopology=false;
                    {
                        double mvtLo=0.0,mvtHi=0.0;
                        if(column.mvtHorizonBoundsD(x0D,x1D,mvtLo,mvtHi)) {
                            if(regTopD<=mvtLo){mask=Column::Mask::Ground;resolvedTopology=true;}
                            else if(regBottomD>=mvtHi){mask=Column::Mask::Sky;resolvedTopology=true;}
                            else if(regBottomD<mvtLo&&regTopD>mvtHi){resolvedTopology=true;}
                        }
                    }
                    if(!resolvedTopology&&!(x0D==column.xDomLoD&&x1D==column.xDomHiD)) {
                        const Ball locB=geomBall.horizon0Ball(ballFromBoundsD(x0D,x1D));
                        if(locB.valid()) {
                            const double locLo=ballLoD(locB),locHi=ballHiD(locB);
                            if(regTopD<=locLo){mask=Column::Mask::Ground;resolvedTopology=true;}
                            else if(regBottomD>=locHi){mask=Column::Mask::Sky;resolvedTopology=true;}
                            else if(regBottomD<locLo&&regTopD>locHi){resolvedTopology=true;}
                        }
                    }
                    std::array<I,4> colStrips{};unsigned colStripCount=0;
                    if(!resolvedTopology) {
                        prepareEdges();
                        if(edgesValid) {
                        for(unsigned idx=0;idx<regionStripCount;++idx) {
                            if(regionStrips[idx].hi>x0&&regionStrips[idx].lo<x1)
                                colStrips[colStripCount++]=intersect(regionStrips[idx],x0,x1);
                        }
                        if(colStripCount==0) {
                            const I xm=tanPointV5(.5L*x0+.5L*x1);
                            const I below=geometry.level(xm,tanBottom),above=geometry.level(xm,tanTop);
                            if(below.valid()&&above.valid()) {
                                if(above.hi<geometry.h.lo){mask=Column::Mask::Ground;resolvedTopology=true;}
                                else if(below.lo>geometry.h.hi){mask=Column::Mask::Sky;resolvedTopology=true;}
                                else if(below.hi<geometry.h.lo&&above.lo>geometry.h.hi){resolvedTopology=true;}
                            }
                        }
                        }
                    }
                    if(!resolvedTopology&&colStripCount==0) {
                        const I local=geometry.horizon0V5(I(x0,x1));
                        if(!local.valid())return false;
                        if(regTop<=local.lo){mask=Column::Mask::Ground;resolvedTopology=true;}
                        else if(regBottom>=local.hi){mask=Column::Mask::Sky;resolvedTopology=true;}
                        else if(regBottom<local.lo&&regTop>local.hi){resolvedTopology=true;}
                        else if(!edgesValid) {
                            if(!tanBottom.valid()||!tanTop.valid())return false;
                            std::array<I,4> roots{};unsigned rootCount=0;
                            if(!clippedRootsV5(tanBottom,x0,x1,roots,rootCount)||
                               !clippedRootsV5(tanTop,x0,x1,roots,rootCount))return false;
                            for(unsigned i=1;i<rootCount;++i)for(unsigned j=i;j>0&&roots[j].lo<roots[j-1].lo;--j)std::swap(roots[j],roots[j-1]);
                            for(unsigned idx=0;idx<rootCount;++idx) {
                                if(colStripCount>0&&roots[idx].lo<=colStrips[colStripCount-1].hi)
                                    colStrips[colStripCount-1].hi=std::max(colStrips[colStripCount-1].hi,roots[idx].hi);
                                else colStrips[colStripCount++]=roots[idx];
                            }
                        }
                    }
                    if(!resolvedTopology) {
                        if(!ensureHeight())return false;
                        const unsigned nClip=rEnd-rBegin;
                        for(unsigned r=0;r<nClip;++r)clipRowList[r]=rBegin+r;
                        if(!clippedFastColumnV5(col,x0,x1,regBottom,regTop,tanBottom,tanTop,colStrips,colStripCount,
                            clipRowList,nClip,lowerMid,heightMid,colField,colError,&edgeCache,nullptr))
                            return false;
                        const double* wPtr=colWBase+(rBegin-wR0);
                        for(unsigned r=0;r<nClip;++r) {
                            const unsigned row=rBegin+r;
                            dotAcc+=colField[row]*wPtr[r];
                            if(colError[row]>maxErr)maxErr=colError[row];
                        }
                        continue;
                    }
                }
            }
            if(mask==Column::Mask::Sky)continue;
            const bool uncutColumn=(x0D==column.xDomLoD&&x1D==column.xDomHiD);
            if(mask==Column::Mask::Ground) {
                if(!ensureHeight())return false;
                Mid horizontal{};
                if(uncutColumn&&column.uncut0Valid) {
                    horizontal=column.uncutMass0;
                } else {
                    std::array<Mid,8> integral{};
                    if(!fastMomentsMidUncachedV5(x0,x1,column.pixelLow,column.pixelHigh,sigmaD,column.anchor,0,&edgeCache,integral,nullptr,&column.domPrims))
                        return false;
                    horizontal=integral[0];
                }
                const double* wPtr=colWBase+(rBegin-wR0);
                const unsigned rCount=rEnd-rBegin;
#if FSIM_CONIC_HAS_AVX2
                if(useAvx2) {
                    if(!groundContractAvx2(horizontal.value,horizontal.error,rBegin,rCount,heightV,heightE,wPtr,dotAcc,maxErr))
                        return false;
                } else
#endif
                {
                    const double hv=horizontal.value,he=horizontal.error,absHv=std::abs(hv);
                    for(unsigned i=0;i<rCount;++i) {
                        const unsigned row=rBegin+i;
                        const double yv=heightV[row],ye=heightE[row];
                        const double value=hv*yv/normalizer;
                        const double err=(absHv*ye+std::abs(yv)*he+he*ye+4.0*depsilon*std::abs(hv*yv)+4.0*dtiny)*invAreaHiD+extraTailD+depsilon*std::abs(value);
                        const double clamped=std::clamp(value,0.0,1.0);
                        const double bound=upperPositiveD<64>(err+std::abs(value-clamped));
                        if(!std::isfinite(value)||!std::isfinite(bound)||bound>fieldBudget)return false;
                        dotAcc+=clamped*wPtr[i];
                        if(bound>maxErr)maxErr=bound;
                    }
                }
                continue;
            }
            const auto evaluateDegree=[&](unsigned degree)->bool {
                if(degree==3u) {
                    if(uncutColumn&&column.uncut3Valid) {
                        unsigned effEnd=rEnd;
                        const Mid m0=column.uncutMass3[0];
                        if(column.skyZeroOk&&lowerZeroCertified&&effEnd>column.skyRowBegin&&effEnd>botActiveEnd&&
                           std::abs(m0.value)<=pitchD+1e-6&&m0.error<=1e-6) {
                            effEnd=std::min(effEnd,std::max(botActiveEnd,column.skyRowBegin));
                            if(column.skyZeroBound>maxErr)maxErr=column.skyZeroBound;
                        }
                        if(rBegin>=effEnd)return true;
                        const unsigned split=(column.uncutZeroAllOk&&lowerZeroCertified)?std::clamp(botActiveEnd,rBegin,effEnd):effEnd;
                        if(split>rBegin) {
                            const unsigned n1=split-rBegin;
                            const double* wPtr1=colWBase+(rBegin-wR0);
#if FSIM_CONIC_HAS_AVX2
                            if(useAvx2&&column.deg3SoaReady) {
                                if(!uncut3ContractAvx2(col,rBegin,n1,lowerV,lowerE,wPtr1,dotAcc,maxErr))return false;
                            } else
#endif
                            {
                                const auto& slab=*column.slab;
                                const double m0v=m0.value,m0e=m0.error,absM0=std::abs(m0v);
                                constexpr double ops=14.0,gamma=ops*depsilon/(1.0-ops*depsilon);
                                for(unsigned i=0;i<n1;++i) {
                                    const unsigned row=rBegin+i;
                                    const double lv=lowerV[row],le=lowerE[row];
                                    const double subProd=lv*m0v;
                                    const double numerator=slab.uncutVal3[row]-subProd;
                                    const double absolute=slab.uncutAbs3[row]+std::abs(subProd);
                                    const double error=slab.uncutErr3[row]+std::abs(lv)*m0e+absM0*le+le*m0e+gamma*absolute+ops*dtiny;
                                    const double value=numerator/normalizer;
                                    const double totalErr=error*invAreaHiD+depsilon*std::abs(value)+dtiny+slab.remainder4[row]+extraTailD;
                                    const double clamped=std::clamp(value,0.0,1.0);
                                    const double bound=upperPositiveD<256>(totalErr+std::abs(value-clamped));
                                    if(!std::isfinite(value)||!std::isfinite(bound)||bound>fieldBudget)return false;
                                    dotAcc+=clamped*wPtr1[i];
                                    if(bound>maxErr)maxErr=bound;
                                }
                            }
                        }
                        if(effEnd>split) {
                            const unsigned n2=effEnd-split;
                            const double* zField=column.slab->uncutZeroField3+split;
                            const double* wPtr2=colWBase+(split-wR0);
#if FSIM_CONIC_HAS_AVX2
                            if(useAvx2)dotAcc+=dotProductAvx2(zField,wPtr2,n2);
                            else
#endif
                            {
                                double s=0.0;for(unsigned i=0;i<n2;++i)s+=zField[i]*wPtr2[i];dotAcc+=s;
                            }
                            if(column.uncutZeroMaxBound>maxErr)maxErr=column.uncutZeroMaxBound;
                        }
                        return true;
                    }
                    std::array<Mid,8> stored{};
                    if(!fastMomentsMidUncachedV5(x0,x1,column.pixelLow,column.pixelHigh,sigmaD,column.anchor,3,&edgeCache,stored,nullptr,&column.domPrims))
                        return false;
                    unsigned effEnd=rEnd;
                    if(column.skyZeroOk&&lowerZeroCertified&&effEnd>column.skyRowBegin&&effEnd>botActiveEnd&&
                       std::abs(stored[0].value)<=pitchD+1e-6&&stored[0].error<=1e-6) {
                        effEnd=std::min(effEnd,std::max(botActiveEnd,column.skyRowBegin));
                        if(column.skyZeroBound>maxErr)maxErr=column.skyZeroBound;
                    }
                    if(rBegin>=effEnd)return true;
                    const unsigned rCount=effEnd-rBegin;
                    const double* wPtr=colWBase+(rBegin-wR0);
#if FSIM_CONIC_HAS_AVX2
                    if(useAvx2&&column.deg3SoaReady) {
                        return sumV5Contract3Avx2(col,rBegin,rCount,stored,lowerV,lowerE,wPtr,dotAcc,maxErr);
                    }
#endif
                    for(unsigned i=0;i<rCount;++i) {
                        const unsigned row=rBegin+i;
                        double val=0,err=0;
                        if(!sumV5(row,col,3u,stored,lowerMid[row],val,err))return false;
                        dotAcc+=val*wPtr[i];
                        if(err>maxErr)maxErr=err;
                    }
                    return true;
                }
                // Degree 7 fallback
                const double* wPtr=colWBase+(rBegin-wR0);
                const unsigned rCount=rEnd-rBegin;
                if(uncutColumn&&column.uncut7Valid) {
                    const auto& s7Ref=*column.slab7;
                    const Mid m0=column.uncutMass7[0];
                    const double m0v=m0.value,m0e=m0.error,absM0=std::abs(m0v);
                    constexpr double ops=22.0,gamma=ops*depsilon/(1.0-ops*depsilon);
                    double localDot=0.0,localErr=maxErr;
                    for(unsigned i=0;i<rCount;++i) {
                        const unsigned row=rBegin+i;
                        const double lv=lowerV[row],le=lowerE[row];
                        const double subProd=lv*m0v;
                        const double numerator=s7Ref.uncutVal7[row]-subProd;
                        const double absolute=s7Ref.uncutAbs7[row]+std::abs(subProd);
                        const double error=s7Ref.uncutErr7[row]+std::abs(lv)*m0e+absM0*le+le*m0e+gamma*absolute+ops*dtiny;
                        const double value=numerator/normalizer;
                        const double totalErr=error*invAreaHiD+depsilon*std::abs(value)+dtiny+s7Ref.rem8[row]+extraTailD;
                        const double clamped=std::clamp(value,0.0,1.0);
                        const double bound=upperPositiveD<384>(totalErr+std::abs(value-clamped));
                        if(!std::isfinite(value)||!std::isfinite(bound)||bound>fieldBudget)return false;
                        localDot+=clamped*wPtr[i];
                        if(bound>localErr)localErr=bound;
                    }
                    dotAcc+=localDot;maxErr=localErr;
                    return true;
                }
                std::array<Mid,8> stored{};
                if(!fastMomentsMidUncachedV5(x0,x1,column.pixelLow,column.pixelHigh,sigmaD,column.anchor,7,&edgeCache,stored,nullptr,&column.domPrims))
                    return false;
                double localDot=0.0,localErr=maxErr;
                for(unsigned i=0;i<rCount;++i) {
                    const unsigned row=rBegin+i;
                    double val=0,err=0;
                    if(!sumV5(row,col,7u,stored,lowerMid[row],val,err))return false;
                    localDot+=val*wPtr[i];
                    if(err>localErr)localErr=err;
                }
                dotAcc+=localDot;maxErr=localErr;
                return true;
            };
            if(!column.colDeg3MustFail(rBegin,rEnd)&&evaluateDegree(3))continue;
            if(diagOn())gDiagConicV5.coreDeg7.fetch_add(1u,std::memory_order_relaxed);
            if(!ensure(col,7,nullptr)||!evaluateDegree(7))return false;
        }
        outDot=dotAcc;
        outMaxError=maxErr;
        return std::isfinite(dotAcc);
    }
#if FSIM_CONIC_HAS_AVX2
    __attribute__((target("avx2,fma")))
    bool evaluateFastContractCoreV5Avx2(const std::array<double,4>& region,
        const ColumnWeightsView& weights,double& outDot,double& outMaxError) const {
        if(!arithmeticAvailable()||activeGaussianCacheV5)return false;
        const auto& p=signature;
        if(weights.width!=p.width||weights.height!=p.height||
           !weights.weights||!weights.colOffsets||!weights.rowBegin||!weights.rowEnd)return false;
        if(!std::all_of(region.begin(),region.end(),[](double x){return std::isfinite(x)&&std::abs(x)<=1.55;})||
           !(region[1]>region[0])||!(region[3]>region[2]))return false;
        const L regLeft=std::max(left,static_cast<L>(region[0])),regRight=std::min(right,static_cast<L>(region[1]));
        const L regBottom=std::max(bottom,static_cast<L>(region[2])),regTop=std::min(top,static_cast<L>(region[3]));
        double maxErr=upperPositiveD<32>(extraTailD);
        outDot=0.0;outMaxError=maxErr;
        if(!(regRight>regLeft&&regTop>regBottom))return true;

        const double sigmaD=p.psfSigmaRad,pitchD=p.pixelPitchRad;
        const double q12Hi=fromBits(table::q12.high);
        const double d12Hi=fromBits(table::density12.high);
        const double gap12=12.0*sigmaD*(1.0+16.0*depsilon);
        const double regSpanHi=nextUpPositiveD(static_cast<double>(up(regTop-regBottom)));
        const double tail12Hi=(regSpanHi*q12Hi/pitchD)*(1.0+32.0*depsilon);
        const bool omitAt12=std::isfinite(tail12Hi)&&tail12Hi<=5e-19;
        const double omitted12Err=omitAt12?upperPositiveD<32>(tail12Hi+extraTailD):-1.0;
        if(omitAt12&&(!std::isfinite(omitted12Err)||omitted12Err>fieldBudget))return false;

        const double regLeftD=static_cast<double>(regLeft),regRightD=static_cast<double>(regRight);
        const double regBottomD=static_cast<double>(regBottom),regTopD=static_cast<double>(regTop);
        const double margin9=9.0*sigmaD;
        const int cLoInt=static_cast<int>(std::floor((regLeftD-margin9)/pitchD+0.5*p.width))-1;
        const int cHiInt=static_cast<int>(std::ceil((regRightD+margin9)/pitchD+0.5*p.width))+1;
        unsigned colLo=static_cast<unsigned>(std::clamp(cLoInt,0,static_cast<int>(p.width)));
        unsigned colHi=static_cast<unsigned>(std::clamp(cHiInt,0,static_cast<int>(p.width)));
        unsigned wMinRow=p.height,wMaxRow=0u,effColLo=colHi,effColHi=colLo;
        for(unsigned col=colLo;col<colHi;++col) {
            const unsigned r0=weights.rowBegin[col],r1=weights.rowEnd[col];
            if(r0>=r1)continue;
            if(col<effColLo)effColLo=col;
            effColHi=col+1u;
            if(r0<wMinRow)wMinRow=r0;
            if(r1>wMaxRow)wMaxRow=r1;
        }
        if(effColLo>=effColHi||wMinRow>=wMaxRow){outMaxError=maxErr;return true;}
        colLo=effColLo;colHi=effColHi;

        unsigned activeRow0=0u,activeRowEnd=p.height;
        if(omitAt12) {
            const int bRow=static_cast<int>(std::floor((regBottomD-gap12)/pitchD+0.5*p.height))-1;
            const int eRow=static_cast<int>(std::ceil((regTopD+gap12)/pitchD+0.5*p.height))+1;
            activeRow0=static_cast<unsigned>(std::clamp(bRow,0,static_cast<int>(p.height)));
            activeRowEnd=static_cast<unsigned>(std::clamp(eRow,0,static_cast<int>(p.height)));
            while(activeRow0<activeRowEnd) {
                const double high=(static_cast<double>(activeRow0)-0.5*p.height+1.0)*pitchD;
                if(regBottomD-high>=gap12)++activeRow0;else break;
            }
            while(activeRowEnd>activeRow0) {
                const double low=(static_cast<double>(activeRowEnd-1u)-0.5*p.height)*pitchD;
                if(low-regTopD>=gap12)--activeRowEnd;else break;
            }
            if(activeRow0>0u||activeRowEnd<p.height) {
                if(omitted12Err>maxErr)maxErr=omitted12Err;
            }
        }
        activeRow0=std::max(activeRow0,wMinRow);
        activeRowEnd=std::min(activeRowEnd,wMaxRow);
        if(activeRow0>=activeRowEnd){outMaxError=maxErr;return true;}

        const double lowerZeroErr=upperPositiveD<32>(sigmaD*d12Hi+dtiny);
        const double lowerPitchErr=upperPositiveD<32>(sigmaD*d12Hi+4.0*depsilon*pitchD+dtiny);
        const bool lowerZeroCertified=std::isfinite(lowerZeroErr)&&lowerZeroErr<=1e-18;

        alignas(32) double lowerV[128],lowerE[128];
        Mid lowerMid[128];
        Ball botBallRow[128];
        const Ball bottomBall=ballFromL(regBottom);
        unsigned botActiveEnd=activeRow0;
        double maxLowerV=0.0,maxLowerE=0.0;
        bool hasPrevBot=false;double prevBotHigh=0.0;Ball prevBotPrim;
        for(unsigned row=activeRow0;row<activeRowEnd;++row) {
            const double low=(static_cast<double>(row)-0.5*p.height)*pitchD,high=low+pitchD;
            if(high<=regBottomD-gap12) {
                lowerV[row]=pitchD;lowerE[row]=lowerPitchErr;
                lowerMid[row]={pitchD,lowerPitchErr};
                botBallRow[row]={pitchD,lowerPitchErr};
                if(pitchD>maxLowerV)maxLowerV=pitchD;
                if(lowerPitchErr>maxLowerE)maxLowerE=lowerPitchErr;
                botActiveEnd=row+1u;
                hasPrevBot=false;
            } else if(low>=regBottomD+gap12) {
                lowerV[row]=0.0;lowerE[row]=lowerZeroErr;
                lowerMid[row]={0.0,lowerZeroErr};
                botBallRow[row]={0.0,lowerZeroErr};
                if(lowerZeroErr>maxLowerE)maxLowerE=lowerZeroErr;
                hasPrevBot=false;
            } else {
                const Ball botA=(hasPrevBot&&low==prevBotHigh)
                    ?prevBotPrim:fastGaussianPrimitiveAvx2(divPosExact(bottomBall-Ball(low),sigmaD));
                const Ball botB=fastGaussianPrimitiveAvx2(divPosExact(bottomBall-Ball(high),sigmaD));
                hasPrevBot=true;prevBotHigh=high;prevBotPrim=botB;
                const Ball aBall=mulPosExact(botA-botB,sigmaD);
                botBallRow[row]=aBall;
                const Mid lm=clampBallToMid(aBall,0.0,pitchD);
                if(!std::isfinite(lm.error))return false;
                lowerMid[row]=lm;lowerV[row]=lm.value;lowerE[row]=lm.error;
                if(lm.value>maxLowerV)maxLowerV=lm.value;
                if(lm.error>maxLowerE)maxLowerE=lm.error;
                botActiveEnd=row+1u;
            }
        }

        bool heightReady=false;
        Mid heightMid[128];
        alignas(32) double heightV[128],heightE[128];
        const auto ensureHeight=[&]() -> bool {
            if(heightReady)return true;
            const Ball topBall=ballFromL(regTop);
            bool hasPrevTop=false;double prevTopHigh=0.0;Ball prevTopPrim;
            for(unsigned row=activeRow0;row<activeRowEnd;++row) {
                const double low=(static_cast<double>(row)-0.5*p.height)*pitchD,high=low+pitchD;
                Ball bBall;
                if(high<=regTopD-gap12) {
                    bBall={pitchD,lowerPitchErr};hasPrevTop=false;
                } else if(low>=regTopD+gap12) {
                    bBall={0.0,lowerZeroErr};hasPrevTop=false;
                } else {
                    const Ball topA=(hasPrevTop&&low==prevTopHigh)
                        ?prevTopPrim:fastGaussianPrimitiveAvx2(divPosExact(topBall-Ball(low),sigmaD));
                    const Ball topB=fastGaussianPrimitiveAvx2(divPosExact(topBall-Ball(high),sigmaD));
                    hasPrevTop=true;prevTopHigh=high;prevTopPrim=topB;
                    bBall=mulPosExact(topA-topB,sigmaD);
                }
                const Mid hm=clampBallToMid(bBall-botBallRow[row],0.0,pitchD);
                if(!std::isfinite(hm.error))return false;
                heightMid[row]=hm;heightV[row]=hm.value;heightE[row]=hm.error;
            }
            heightReady=true;
            return true;
        };

        bool edgesPrepared=false,edgesValid=false;
        I tanBottom,tanTop;
        std::array<I,4> regionStrips{};unsigned regionStripCount=0;
        const auto prepareEdges=[&]() {
            if(edgesPrepared)return;
            edgesPrepared=true;
            tanBottom=tanPointV5(regBottom);tanTop=tanPointV5(regTop);
            if(!tanBottom.valid()||!tanTop.valid())return;
            std::array<I,4> roots{};unsigned rootCount=0;
            if(!clippedRootsV5(tanBottom,regLeft,regRight,roots,rootCount)||
               !clippedRootsV5(tanTop,regLeft,regRight,roots,rootCount))return;
            for(unsigned i=1;i<rootCount;++i)for(unsigned j=i;j>0&&roots[j].lo<roots[j-1].lo;--j)std::swap(roots[j],roots[j-1]);
            regionStripCount=0;
            for(unsigned idx=0;idx<rootCount;++idx) {
                if(regionStripCount>0&&roots[idx].lo<=regionStrips[regionStripCount-1].hi)
                    regionStrips[regionStripCount-1].hi=std::max(regionStrips[regionStripCount-1].hi,roots[idx].hi);
                else regionStrips[regionStripCount++]=roots[idx];
            }
            edgesValid=true;
        };

        double dotAcc=0.0;
        double colField[128],colError[128];
        unsigned clipRowList[128];
        ColumnEdgeCache edgeCache;
        const double normalizer=pitchD*pitchD;

        for(unsigned col=colLo;col<colHi;++col) {
            const unsigned wR0=weights.rowBegin[col],wR1=weights.rowEnd[col];
            if(wR0>=wR1)continue;
            const unsigned rBegin=std::max(activeRow0,wR0),rEnd=std::min(activeRowEnd,wR1);
            if(rBegin>=rEnd)continue;
            auto& column=columns[col];
            const double x0D=std::max(regLeftD,column.xDomLoD),x1D=std::min(regRightD,column.xDomHiD);
            if(!(x1D>x0D))continue;
            const L x0=static_cast<L>(x0D),x1=static_cast<L>(x1D);
            if(!ensure(col,3,nullptr))return false;
            auto mask=column.mask;
            const double* colWBase=weights.weights+weights.colOffsets[col];
            if(mask==Column::Mask::Horizon) {
                if(regTopD<=column.horLoD)mask=Column::Mask::Ground;
                else if(regBottomD>=column.horHiD)mask=Column::Mask::Sky;
                else if(!(regBottomD<column.horLoD&&regTopD>column.horHiD)) {
                    bool resolvedTopology=false;
                    {
                        double mvtLo=0.0,mvtHi=0.0;
                        if(column.mvtHorizonBoundsD(x0D,x1D,mvtLo,mvtHi)) {
                            if(regTopD<=mvtLo){mask=Column::Mask::Ground;resolvedTopology=true;}
                            else if(regBottomD>=mvtHi){mask=Column::Mask::Sky;resolvedTopology=true;}
                            else if(regBottomD<mvtLo&&regTopD>mvtHi){resolvedTopology=true;}
                        }
                    }
                    if(!resolvedTopology&&!(x0D==column.xDomLoD&&x1D==column.xDomHiD)) {
                        const Ball locB=geomBall.horizon0Ball(ballFromBoundsD(x0D,x1D));
                        if(locB.valid()) {
                            const double locLo=ballLoD(locB),locHi=ballHiD(locB);
                            if(regTopD<=locLo){mask=Column::Mask::Ground;resolvedTopology=true;}
                            else if(regBottomD>=locHi){mask=Column::Mask::Sky;resolvedTopology=true;}
                            else if(regBottomD<locLo&&regTopD>locHi){resolvedTopology=true;}
                        }
                    }
                    std::array<I,4> colStrips{};unsigned colStripCount=0;
                    if(!resolvedTopology) {
                        prepareEdges();
                        if(edgesValid) {
                        for(unsigned idx=0;idx<regionStripCount;++idx) {
                            if(regionStrips[idx].hi>x0&&regionStrips[idx].lo<x1)
                                colStrips[colStripCount++]=intersect(regionStrips[idx],x0,x1);
                        }
                        if(colStripCount==0) {
                            const I xm=tanPointV5(.5L*x0+.5L*x1);
                            const I below=geometry.level(xm,tanBottom),above=geometry.level(xm,tanTop);
                            if(below.valid()&&above.valid()) {
                                if(above.hi<geometry.h.lo){mask=Column::Mask::Ground;resolvedTopology=true;}
                                else if(below.lo>geometry.h.hi){mask=Column::Mask::Sky;resolvedTopology=true;}
                                else if(below.hi<geometry.h.lo&&above.lo>geometry.h.hi){resolvedTopology=true;}
                            }
                        }
                        }
                    }
                    if(!resolvedTopology&&colStripCount==0) {
                        const I local=geometry.horizon0V5(I(x0,x1));
                        if(!local.valid())return false;
                        if(regTop<=local.lo){mask=Column::Mask::Ground;resolvedTopology=true;}
                        else if(regBottom>=local.hi){mask=Column::Mask::Sky;resolvedTopology=true;}
                        else if(regBottom<local.lo&&regTop>local.hi){resolvedTopology=true;}
                        else if(!edgesValid) {
                            if(!tanBottom.valid()||!tanTop.valid())return false;
                            std::array<I,4> roots{};unsigned rootCount=0;
                            if(!clippedRootsV5(tanBottom,x0,x1,roots,rootCount)||
                               !clippedRootsV5(tanTop,x0,x1,roots,rootCount))return false;
                            for(unsigned i=1;i<rootCount;++i)for(unsigned j=i;j>0&&roots[j].lo<roots[j-1].lo;--j)std::swap(roots[j],roots[j-1]);
                            for(unsigned idx=0;idx<rootCount;++idx) {
                                if(colStripCount>0&&roots[idx].lo<=colStrips[colStripCount-1].hi)
                                    colStrips[colStripCount-1].hi=std::max(colStrips[colStripCount-1].hi,roots[idx].hi);
                                else colStrips[colStripCount++]=roots[idx];
                            }
                        }
                    }
                    if(!resolvedTopology) {
                        if(!ensureHeight())return false;
                        const unsigned nClip=rEnd-rBegin;
                        for(unsigned r=0;r<nClip;++r)clipRowList[r]=rBegin+r;
                        if(!clippedFastColumnV5(col,x0,x1,regBottom,regTop,tanBottom,tanTop,colStrips,colStripCount,
                            clipRowList,nClip,lowerMid,heightMid,colField,colError,&edgeCache,nullptr))
                            return false;
                        const double* wPtr=colWBase+(rBegin-wR0);
                        for(unsigned r=0;r<nClip;++r) {
                            const unsigned row=rBegin+r;
                            dotAcc+=colField[row]*wPtr[r];
                            if(colError[row]>maxErr)maxErr=colError[row];
                        }
                        continue;
                    }
                }
            }
            if(mask==Column::Mask::Sky)continue;
            const bool uncutColumn=(x0D==column.xDomLoD&&x1D==column.xDomHiD);
            if(mask==Column::Mask::Ground) {
                if(!ensureHeight())return false;
                Mid horizontal{};
                if(uncutColumn&&column.uncut0Valid) {
                    horizontal=column.uncutMass0;
                } else {
                    std::array<Mid,8> integral{};
                    if(!fastMomentsMidUncachedV5(x0,x1,column.pixelLow,column.pixelHigh,sigmaD,column.anchor,0,&edgeCache,integral,nullptr,&column.domPrims))
                        return false;
                    horizontal=integral[0];
                }
                const double* wPtr=colWBase+(rBegin-wR0);
                const unsigned rCount=rEnd-rBegin;
                if(!groundContractAvx2(horizontal.value,horizontal.error,rBegin,rCount,heightV,heightE,wPtr,dotAcc,maxErr))
                    return false;
                continue;
            }
            const auto evaluateDegree=[&](unsigned degree)->bool {
                if(degree==3u) {
                    if(uncutColumn&&column.uncut3Valid) {
                        unsigned effEnd=rEnd;
                        const Mid m0=column.uncutMass3[0];
                        if(column.skyZeroOk&&lowerZeroCertified&&effEnd>column.skyRowBegin&&effEnd>botActiveEnd&&
                           std::abs(m0.value)<=pitchD+1e-6&&m0.error<=1e-6) {
                            effEnd=std::min(effEnd,std::max(botActiveEnd,column.skyRowBegin));
                            if(column.skyZeroBound>maxErr)maxErr=column.skyZeroBound;
                        }
                        if(rBegin>=effEnd)return true;
                        double uBound=0.0;
                        if(column.deg3SoaReady&&certifyUncut3FullScalar(column,maxLowerV,maxLowerE,uBound)) {
                            const auto& slab=*column.slab;
                            const double uValDot=dotProductAvx2(slab.uncutVal3+rBegin,colWBase+(rBegin-wR0),effEnd-rBegin);
                            const unsigned rBot=lowerZeroCertified?std::clamp(botActiveEnd,rBegin,effEnd):effEnd;
                            const double lw=(rBot>rBegin)?dotProductAvx2(lowerV+rBegin,colWBase+(rBegin-wR0),rBot-rBegin):0.0;
                            dotAcc+=(uValDot-m0.value*lw)/normalizer;
                            if(uBound>maxErr)maxErr=uBound;
                            return true;
                        }
                        const unsigned split=(column.uncutZeroAllOk&&lowerZeroCertified)?std::clamp(botActiveEnd,rBegin,effEnd):effEnd;
                        if(split>rBegin) {
                            const unsigned n1=split-rBegin;
                            const double* wPtr1=colWBase+(rBegin-wR0);
                            if(!uncut3ContractAvx2(col,rBegin,n1,lowerV,lowerE,wPtr1,dotAcc,maxErr))return false;
                        }
                        if(effEnd>split) {
                            const unsigned n2=effEnd-split;
                            dotAcc+=dotProductAvx2(column.slab->uncutZeroField3+split,colWBase+(split-wR0),n2);
                            if(column.uncutZeroMaxBound>maxErr)maxErr=column.uncutZeroMaxBound;
                        }
                        return true;
                    }
                    std::array<Mid,8> stored;
                    if(!fastMomentsDeg3DAvx2(x0D,x1D,column.pixelLow,column.pixelHigh,sigmaD,column.anchorBall,column.spanLim,&edgeCache,stored,&column.domPrims))
                        return false;
                    unsigned effEnd=rEnd;
                    if(column.skyZeroOk&&lowerZeroCertified&&effEnd>column.skyRowBegin&&effEnd>botActiveEnd&&
                       std::abs(stored[0].value)<=pitchD+1e-6&&stored[0].error<=1e-6) {
                        effEnd=std::min(effEnd,std::max(botActiveEnd,column.skyRowBegin));
                        if(column.skyZeroBound>maxErr)maxErr=column.skyZeroBound;
                    }
                    if(rBegin>=effEnd)return true;
                    double cFullBound=0.0;
                    if(column.deg3SoaReady&&certifyCut3FullScalar(column,stored,maxLowerV,maxLowerE,cFullBound)) {
                        const auto& slab=*column.slab;
                        double s0=0.0,s1=0.0,s2=0.0,s3=0.0;
                        const unsigned gEnd=std::min(effEnd,column.groundRowEnd);
                        if(gEnd>rBegin)s0=pitchD*sumWeightsAvx2(colWBase+(rBegin-wR0),gEnd-rBegin);
                        const unsigned hStart=std::max(rBegin,column.groundRowEnd);
                        const unsigned hEnd=std::min(effEnd,column.skyRowBegin);
                        if(hEnd>hStart) {
                            double h0=0.0,h1=0.0,h2=0.0,h3=0.0;
                            dot4MomentsAvx2(slab.c0v+hStart,slab.c1v+hStart,
                                slab.c2v+hStart,slab.c3v+hStart,
                                colWBase+(hStart-wR0),hEnd-hStart,h0,h1,h2,h3);
                            s0+=h0;s1+=h1;s2+=h2;s3+=h3;
                        }
                        const unsigned rBot=lowerZeroCertified?std::clamp(botActiveEnd,rBegin,effEnd):effEnd;
                        const double lw=(rBot>rBegin)?dotProductAvx2(lowerV+rBegin,colWBase+(rBegin-wR0),rBot-rBegin):0.0;
                        dotAcc+=(stored[0].value*(s0-lw)+stored[1].value*s1+stored[2].value*s2+stored[3].value*s3)/normalizer;
                        if(cFullBound>maxErr)maxErr=cFullBound;
                        return true;
                    }
                    const unsigned rBotEnd=lowerZeroCertified?std::clamp(botActiveEnd,rBegin,effEnd):effEnd;
                    double localDot=0.0,localErr=maxErr;
                    if(rBotEnd>rBegin) {
                        if(!sumV5Contract3Avx2(col,rBegin,rBotEnd-rBegin,stored,lowerV,lowerE,colWBase+(rBegin-wR0),localDot,localErr))
                            return false;
                    }
                    const unsigned gEnd=std::min(effEnd,column.groundRowEnd);
                    if(gEnd>rBotEnd) {
                        double gClamped=0.0,gBound=0.0;
                        if(certifyCut3GroundScalar(column,stored[0],lowerZeroErr,gClamped,gBound)) {
                            localDot+=gClamped*sumWeightsAvx2(colWBase+(rBotEnd-wR0),gEnd-rBotEnd);
                            if(gBound>localErr)localErr=gBound;
                        } else {
                            if(!sumV5Contract3Avx2(col,rBotEnd,gEnd-rBotEnd,stored,lowerV,lowerE,colWBase+(rBotEnd-wR0),localDot,localErr))
                                return false;
                        }
                    }
                    const unsigned hStart=std::max(rBotEnd,column.groundRowEnd);
                    if(effEnd>hStart) {
                        double hBound=0.0;
                        if(column.deg3SoaReady&&certifyCut3HorizonScalar(column,stored,lowerZeroErr,hBound)) {
                            const auto& slab=*column.slab;
                            double s0=0.0,s1=0.0,s2=0.0,s3=0.0;
                            dot4MomentsAvx2(slab.c0v+hStart,slab.c1v+hStart,
                                slab.c2v+hStart,slab.c3v+hStart,
                                colWBase+(hStart-wR0),effEnd-hStart,s0,s1,s2,s3);
                            localDot+=(stored[0].value*s0+stored[1].value*s1+stored[2].value*s2+stored[3].value*s3)/normalizer;
                            if(hBound>localErr)localErr=hBound;
                        } else {
                            if(!sumV5Contract3Avx2(col,hStart,effEnd-hStart,stored,lowerV,lowerE,colWBase+(hStart-wR0),localDot,localErr))
                                return false;
                        }
                    }
                    dotAcc+=localDot;
                    if(localErr>maxErr)maxErr=localErr;
                    return true;
                }
                const double* wPtr=colWBase+(rBegin-wR0);
                const unsigned rCount=rEnd-rBegin;
                const double invNorm=1.0/normalizer;
                if(uncutColumn&&column.uncut7Valid) {
                    if(column.deg7SoaReady) {
                        double u7Bound=0.0;
                        const Mid m0=column.uncutMass7[0];
                        if(certifyUncut7FullScalar(column,maxLowerV,maxLowerE,u7Bound)) {
                            const double uValDot=dotProductAvx2(column.slab7->uncutVal7+rBegin,wPtr,rCount);
                            const unsigned rBot=lowerZeroCertified?std::clamp(botActiveEnd,rBegin,rEnd):rEnd;
                            const double lw=(rBot>rBegin)?dotProductAvx2(lowerV+rBegin,wPtr,rBot-rBegin):0.0;
                            dotAcc+=(uValDot-m0.value*lw)*invNorm;
                            if(u7Bound>maxErr)maxErr=u7Bound;
                            return true;
                        }
                        const unsigned split=(column.uncutZeroAllOk7&&lowerZeroCertified)?std::clamp(botActiveEnd,rBegin,rEnd):rEnd;
                        if(split>rBegin) {
                            if(!uncut7ContractAvx2(col,rBegin,split-rBegin,lowerV,lowerE,wPtr,dotAcc,maxErr))return false;
                        }
                        if(rEnd>split) {
                            dotAcc+=dotProductAvx2(column.slab7->uncutZeroField7+split,colWBase+(split-wR0),rEnd-split);
                            if(column.uncutZeroMaxBound7>maxErr)maxErr=column.uncutZeroMaxBound7;
                        }
                        return true;
                    }
                    const auto& s7Ref=*column.slab7;
                    const Mid m0=column.uncutMass7[0];
                    const double m0v=m0.value,m0e=m0.error,absM0=std::abs(m0v);
                    constexpr double ops=22.0,gamma=ops*depsilon/(1.0-ops*depsilon);
                    double localDot=0.0,localErr=maxErr;
                    for(unsigned i=0;i<rCount;++i) {
                        const unsigned row=rBegin+i;
                        const double lv=lowerV[row],le=lowerE[row];
                        const double subProd=lv*m0v;
                        const double numerator=s7Ref.uncutVal7[row]-subProd;
                        const double absolute=s7Ref.uncutAbs7[row]+std::abs(subProd);
                        const double error=s7Ref.uncutErr7[row]+std::abs(lv)*m0e+absM0*le+le*m0e+gamma*absolute+ops*dtiny;
                        const double value=numerator/normalizer;
                        const double totalErr=error*invAreaHiD+depsilon*std::abs(value)+dtiny+s7Ref.rem8[row]+extraTailD;
                        const double clamped=std::clamp(value,0.0,1.0);
                        const double bound=upperPositiveD<384>(totalErr+std::abs(value-clamped));
                        if(!std::isfinite(value)||!std::isfinite(bound)||bound>fieldBudget)return false;
                        localDot+=clamped*wPtr[i];
                        if(bound>localErr)localErr=bound;
                    }
                    dotAcc+=localDot;maxErr=localErr;
                    return true;
                }
                std::array<Mid,8> stored{};
                if(!fastMomentsDeg7DAvx2(x0D,x1D,column.pixelLow,column.pixelHigh,sigmaD,spB,column.offEdgeB,column.spanLim,&edgeCache,stored,&column.domPrims))
                    return false;
                if(column.deg7SoaReady) {
                    double c7Bound=0.0;
                    if(certifyCut7FullScalar(column,stored,maxLowerV,maxLowerE,c7Bound)) {
                        const auto& slab=*column.slab;
                        const auto& slab7=*column.slab7;
                        double s0=0.0,s1=0.0,s2=0.0,s3=0.0,s4=0.0,s5=0.0,s6=0.0,s7=0.0;
                        const unsigned gEnd=std::min(rEnd,column.groundRowEnd);
                        if(gEnd>rBegin)s0=pitchD*sumWeightsAvx2(colWBase+(rBegin-wR0),gEnd-rBegin);
                        const unsigned hStart=std::max(rBegin,column.groundRowEnd);
                        const unsigned hEnd=std::min(rEnd,column.skyRowBegin);
                        if(hEnd>hStart) {
                            double h0=0.0,h1=0.0,h2=0.0,h3=0.0;
                            const double* hW=colWBase+(hStart-wR0);
                            const unsigned hN=hEnd-hStart;
                            dot4MomentsAvx2(slab.c0v+hStart,slab.c1v+hStart,slab.c2v+hStart,slab.c3v+hStart,hW,hN,h0,h1,h2,h3);
                            dot4MomentsAvx2(slab7.c4v+hStart,slab7.c5v+hStart,slab7.c6v+hStart,slab7.c7v+hStart,hW,hN,s4,s5,s6,s7);
                            s0+=h0;s1=h1;s2=h2;s3=h3;
                        }
                        const unsigned rBot=lowerZeroCertified?std::clamp(botActiveEnd,rBegin,rEnd):rEnd;
                        const double lw=(rBot>rBegin)?dotProductAvx2(lowerV+rBegin,wPtr,rBot-rBegin):0.0;
                        dotAcc+=(stored[0].value*(s0-lw)+stored[1].value*s1+stored[2].value*s2+stored[3].value*s3+
                                 stored[4].value*s4+stored[5].value*s5+stored[6].value*s6+stored[7].value*s7)*invNorm;
                        if(c7Bound>maxErr)maxErr=c7Bound;
                        return true;
                    }
                    return sumV5Contract7Avx2(col,rBegin,rCount,stored,lowerV,lowerE,wPtr,dotAcc,maxErr);
                }
                double localDot=0.0,localErr=maxErr;
                for(unsigned i=0;i<rCount;++i) {
                    const unsigned row=rBegin+i;
                    double val=0,err=0;
                    if(!sumV5(row,col,7u,stored,lowerMid[row],val,err))return false;
                    localDot+=val*wPtr[i];
                    if(err>localErr)localErr=err;
                }
                dotAcc+=localDot;maxErr=localErr;
                return true;
            };
            if(!column.colDeg3MustFail(rBegin,rEnd)&&evaluateDegree(3))continue;
            if(diagOn())gDiagConicV5.coreDeg7.fetch_add(1u,std::memory_order_relaxed);
            if(!ensure(col,7,nullptr)||!evaluateDegree(7))return false;
        }
        outDot=dotAcc;
        outMaxError=maxErr;
        return std::isfinite(dotAcc);
    }

    __attribute__((target("avx2,fma")))
    bool fillLowerSingleAvx2(double rbD,unsigned r0,unsigned r1,double gap12,
        double lowerPitchErr,double lowerZeroErr,
        double* __restrict outV,double* __restrict outE,
        double& maxLowerV,double& maxLowerE,unsigned& botActiveEnd) const noexcept {
        const double pitchD=signature.pixelPitchRad,sigmaD=signature.psfSigmaRad;
        const double halfH=0.5*static_cast<double>(signature.height);
        const auto& cellsTbl=decodedCellsV5();
        const __m256d vZero=_mm256_setzero_pd(),vSigma=_mm256_set1_pd(sigmaD);
        const Ball4Avx2 invSigmaB4{_mm256_set1_pd(invSigmaB.value),_mm256_set1_pd(invSigmaB.radius)};
        const Ball4Avx2 rbB4{_mm256_set1_pd(rbD),vZero};
        unsigned a0=r0;
        while(a0<r1) {
            const double low=(static_cast<double>(a0)-halfH)*pitchD,high=low+pitchD;
            if(!(high<=rbD-gap12))break;
            outV[a0]=pitchD;outE[a0]=lowerPitchErr;
            ++a0;
        }
        if(a0>r0) {
            if(pitchD>maxLowerV)maxLowerV=pitchD;
            if(lowerPitchErr>maxLowerE)maxLowerE=lowerPitchErr;
            botActiveEnd=a0;
        }
        unsigned a1=a0;
        while(a1<r1) {
            const double low=(static_cast<double>(a1)-halfH)*pitchD;
            if(low>=rbD+gap12)break;
            ++a1;
        }
        if(a1>a0) {
            const unsigned nRows=a1-a0,nEdges=nRows+1u;
            alignas(32) double edgeV[132],edgeR[132];
            for(unsigned e=0u;e<nEdges;e+=4u) {
                const unsigned gLen=std::min(4u,nEdges-e);
                alignas(32) double yArr[4];
                for(unsigned k=0u;k<gLen;++k)yArr[k]=(static_cast<double>(a0+e+k)-halfH)*pitchD;
                for(unsigned k=gLen;k<4u;++k)yArr[k]=yArr[0];
                const Ball4Avx2 z4=b4Mul(b4Sub(rbB4,{_mm256_load_pd(yArr),vZero}),invSigmaB4);
                alignas(32) double zv[4],zr[4],x4[4],r4[4],qv[4],qr[4],pv[4],pr[4];
                _mm256_store_pd(zv,z4.v);_mm256_store_pd(zr,z4.r);
                bool sameCell=(gLen>=2u);unsigned cell0=48u;
                if(sameCell) {
                    for(unsigned k=0u;k<gLen;++k) {
                        const double ax=std::abs(zv[k]);
                        if(!std::isfinite(zv[k])||!std::isfinite(zr[k])||!(zr[k]>=0.0)||ax>=12.0)sameCell=false;
                        else {
                            const unsigned cIdx=std::min(47u,static_cast<unsigned>(ax*4.0));
                            if(k==0u)cell0=cIdx;else if(cIdx!=cell0)sameCell=false;
                            x4[k]=ax;r4[k]=zr[k];
                        }
                    }
                }
                if(sameCell) {
                    for(unsigned k=gLen;k<4u;++k){x4[k]=x4[0];r4[k]=r4[0];}
                    evalNormalPair4SameCellAvx2(cellsTbl[cell0],x4,r4,qv,qr,pv,pr);
                } else {
                    for(unsigned k=0u;k<gLen;++k) {
                        Ball t,d;fastNormalPairAvx2({zv[k],zr[k]},t,d);
                        qv[k]=t.value;qr[k]=t.radius;pv[k]=d.value;pr[k]=d.radius;
                    }
                    for(unsigned k=gLen;k<4u;++k){qv[k]=qv[0];qr[k]=qr[0];pv[k]=pv[0];pr[k]=pr[0];}
                }
                const Ball4Avx2 tail4{_mm256_load_pd(qv),_mm256_load_pd(qr)};
                const Ball4Avx2 dens4{_mm256_load_pd(pv),_mm256_load_pd(pr)};
                const Ball4Avx2 zt4=b4Mul(z4,tail4);
                const Ball4Avx2 posP=b4Add(z4,b4Add(b4Neg(zt4),dens4));
                const Ball4Avx2 negP=b4Add(zt4,dens4);
                const __m256d maskGe0=_mm256_cmp_pd(z4.v,vZero,_CMP_GE_OQ);
                _mm256_storeu_pd(edgeV+e,_mm256_blendv_pd(negP.v,posP.v,maskGe0));
                _mm256_storeu_pd(edgeR+e,_mm256_blendv_pd(negP.r,posP.r,maskGe0));
            }
            unsigned r=0u;
            for(;r+4u<=nRows;r+=4u) {
                const Ball4Avx2 pA{_mm256_loadu_pd(edgeV+r),_mm256_loadu_pd(edgeR+r)};
                const Ball4Avx2 pB{_mm256_loadu_pd(edgeV+r+1u),_mm256_loadu_pd(edgeR+r+1u)};
                const Ball4Avx2 a4=b4MulPos(b4Sub(pA,pB),vSigma);
                alignas(32) double av[4],ar[4];
                _mm256_store_pd(av,a4.v);_mm256_store_pd(ar,a4.r);
                for(unsigned k=0u;k<4u;++k) {
                    const Mid lm=(ar[k]>=0.0&&av[k]-ar[k]>=0.0&&av[k]+ar[k]<=pitchD)
                        ?Mid{av[k],fastNextUpPositiveDAvx2(ar[k])}
                        :clampBallToMidAvx2({av[k],ar[k]},0.0,pitchD);
                    if(!std::isfinite(lm.error))return false;
                    outV[a0+r+k]=lm.value;outE[a0+r+k]=lm.error;
                    if(lm.value>maxLowerV)maxLowerV=lm.value;
                    if(lm.error>maxLowerE)maxLowerE=lm.error;
                }
            }
            for(;r<nRows;++r) {
                const Ball aBall=mulPosExact(Ball{edgeV[r],edgeR[r]}-Ball{edgeV[r+1u],edgeR[r+1u]},sigmaD);
                const Mid lm=clampBallToMidAvx2(aBall,0.0,pitchD);
                if(!std::isfinite(lm.error))return false;
                outV[a0+r]=lm.value;outE[a0+r]=lm.error;
                if(lm.value>maxLowerV)maxLowerV=lm.value;
                if(lm.error>maxLowerE)maxLowerE=lm.error;
            }
            botActiveEnd=a1;
        }
        if(a1<r1) {
            for(unsigned row=a1;row<r1;++row){outV[row]=0.0;outE[row]=lowerZeroErr;}
            if(lowerZeroErr>maxLowerE)maxLowerE=lowerZeroErr;
        }
        return true;
    }

    __attribute__((target("avx2,fma")))
    bool evaluateFastContractBatchPlusBanksV5Avx2(const std::array<double,4>* regions,unsigned count,
        const std::array<double,4>* baseRegion,
        const Bank* const* extraBanks,unsigned extraCount,
        const ColumnWeightsView& weights,double* outDots,double* outMaxErrors,
        double* outExtraDots,double* outExtraMaxErrors,bool* outExtraOk) const {
        if(count==0u&&extraCount==0u)return true;
        if(count==1u&&extraCount==0u)return evaluateFastContractCoreV5Avx2(regions[0],weights,outDots[0],outMaxErrors[0]);
        if(count>16u||(count>0u&&(!regions||!outDots||!outMaxErrors)))return false;
        if(extraCount>4u||(extraCount>0u&&(!baseRegion||!extraBanks||!outExtraDots||!outExtraMaxErrors||!outExtraOk)))return false;
        if(!arithmeticAvailable()||activeGaussianCacheV5)return false;
        const auto& p=signature;
        if(weights.width!=p.width||weights.height!=p.height||
           !weights.weights||!weights.colOffsets||!weights.rowBegin||!weights.rowEnd)return false;

        const double sigmaD=p.psfSigmaRad,pitchD=p.pixelPitchRad;
        const double q12Hi=fromBits(table::q12.high);
        const double d12Hi=fromBits(table::density12.high);
        const double gap12=12.0*sigmaD*(1.0+16.0*depsilon);
        const double margin9=9.0*sigmaD;
        const double normalizer=pitchD*pitchD;
        const double baseMaxErr=upperPositiveD<32>(extraTailD);
        const double lowerZeroErr=upperPositiveD<32>(sigmaD*d12Hi+dtiny);
        const double lowerPitchErr=upperPositiveD<32>(sigmaD*d12Hi+4.0*depsilon*pitchD+dtiny);
        const bool lowerZeroCertified=std::isfinite(lowerZeroErr)&&lowerZeroErr<=1e-18;
        const double leftD=static_cast<double>(left),rightD=static_cast<double>(right);
        const double bottomD=static_cast<double>(bottom),topD=static_cast<double>(top);

        const Impl* extraImpls[4]{};
        bool extraActive[4]{};
        bool extraSamePose[4]{};
        double extraDot[4]{},extraErr[4]{};
        bool anyExtra=false;
        if(extraCount>0u) {
            for(unsigned e=0u;e<extraCount;++e) {
                outExtraDots[e]=0.0;outExtraMaxErrors[e]=baseMaxErr;outExtraOk[e]=false;
            }
            const auto& br=*baseRegion;
            const bool baseValid=std::all_of(br.begin(),br.end(),[](double x){return std::isfinite(x)&&std::abs(x)<=1.55;})&&
                (br[1]>br[0])&&(br[3]>br[2]);
            if(baseValid) {
                const std::uint64_t pitchBits=gaussianBitsV5(p.pixelPitchRad);
                const std::uint64_t sigmaBits=gaussianBitsV5(p.psfSigmaRad);
                for(unsigned e=0u;e<extraCount;++e) {
                    if(!extraBanks[e]||!extraBanks[e]->implementation_)continue;
                    const Impl* ei=extraBanks[e]->implementation_.get();
                    if(ei->signature.width==p.width&&ei->signature.height==p.height&&
                       gaussianBitsV5(ei->signature.pixelPitchRad)==pitchBits&&
                       gaussianBitsV5(ei->signature.psfSigmaRad)==sigmaBits&&
                       ei->left==left&&ei->right==right&&ei->bottom==bottom&&ei->top==top) {
                        extraImpls[e]=ei;extraActive[e]=true;extraDot[e]=0.0;extraErr[e]=baseMaxErr;anyExtra=true;
                        extraSamePose[e]=(ei->signature.pointing==p.pointing&&ei->signature.up==p.up);
                    }
                }
            }
        }
        const unsigned totalSlots=count+(anyExtra?1u:0u);

        struct SlotMeta {
            bool active;
            L regLeft,regRight,regBottom,regTop;
            double regLeftD,regRightD,regBottomD,regTopD;
            unsigned colLo,colHi,activeRow0,activeRowEnd;
            unsigned lowerIdx,heightIdx;
            double dotAcc,maxErr;
            bool edgesPrepared,edgesValid;
            I tanBottom,tanTop;
            std::array<I,4> regionStrips;
            unsigned regionStripCount;
            ColumnEdgeCache edgeCache;
        };
        struct LowerBuf {
            double regBottomD;
            unsigned row0,rowEnd,botActiveEnd;
            double maxLowerV,maxLowerE;
            alignas(32) double lowerV[128];
            alignas(32) double lowerE[128];
        };
        struct HeightBuf {
            unsigned lowerIdx,row0,rowEnd;
            double regTopD;
            Mid heightMid[128];
            alignas(32) double heightV[128],heightE[128];
        };
        struct UncutWork {
            unsigned s;
            unsigned rBegin,effEnd,split,rBot;
            bool fullCert;
            double fullBound;
        };
        struct CutWork {
            unsigned s,uniqIdx;
            double x0D,x1D;
            unsigned rBegin,rEnd,effEnd,rBotEnd;
            bool fullCert,gndCert,horCert;
            double fullBound,gndClamped,gndBound,horBound;
        };
        struct alignas(64) BatchScratchV5 {
            SlotMeta slots[17];
            LowerBuf lowerBufs[17];
            HeightBuf heightBufs[17];
            UncutWork uncutList[16];
            UncutWork uncut7List[16];
            CutWork cutList[16];
            CutWork cut7List[16];
            std::array<Mid,4> uniqStored[17];
            std::array<Mid,8> uniqStored7[17];
            Mid clipLowerMid[128];
            double colField[128],colError[128];
            unsigned clipRowList[128];
        };
        thread_local BatchScratchV5 scratch;
        auto* slots=scratch.slots;
        auto* lowerBufs=scratch.lowerBufs;
        auto* heightBufs=scratch.heightBufs;
        auto* uncutList=scratch.uncutList;
        auto* uncut7List=scratch.uncut7List;
        auto* cutList=scratch.cutList;
        auto* cut7List=scratch.cut7List;
        auto* uniqStored=scratch.uniqStored;
        auto* uniqStored7=scratch.uniqStored7;
        auto* colField=scratch.colField;
        auto* colError=scratch.colError;
        auto* clipRowList=scratch.clipRowList;

        unsigned unionColLo=p.width,unionColHi=0u;
        double primMinBotD=1e30,primMaxBotD=-1e30,primMinTopD=1e30,primMaxTopD=-1e30;
        bool hasCachedWScan=false;
        unsigned cacheCLo=0u,cacheCHi=0u,cacheEffLo=0u,cacheEffHi=0u,cacheWMinR=0u,cacheWMaxR=0u;
        for(unsigned s=0u;s<totalSlots;++s) {
            const auto& reg=(s<count)?regions[s]:*baseRegion;
            if(s<count&&(!std::all_of(reg.begin(),reg.end(),[](double x){return std::isfinite(x)&&std::abs(x)<=1.55;})||
               !(reg[1]>reg[0])||!(reg[3]>reg[2])))return false;
            auto& sm=slots[s];
            sm.active=false;
            sm.heightIdx=0xFFFFFFFFu;
            sm.edgesPrepared=false;sm.edgesValid=false;sm.regionStripCount=0u;
            sm.edgeCache.s0.valid=false;sm.edgeCache.s1.valid=false;
            sm.regLeftD=std::max(leftD,reg[0]);
            sm.regRightD=std::min(rightD,reg[1]);
            sm.regBottomD=std::max(bottomD,reg[2]);
            sm.regTopD=std::min(topD,reg[3]);
            sm.regLeft=static_cast<L>(sm.regLeftD);
            sm.regRight=static_cast<L>(sm.regRightD);
            sm.regBottom=static_cast<L>(sm.regBottomD);
            sm.regTop=static_cast<L>(sm.regTopD);
            sm.maxErr=baseMaxErr;
            sm.dotAcc=0.0;
            if(!(sm.regRightD>sm.regLeftD&&sm.regTopD>sm.regBottomD))continue;
            const double regSpanHi=nextUpPositiveDAvx2(static_cast<double>(up(sm.regTop-sm.regBottom)));
            const double tail12Hi=(regSpanHi*q12Hi/pitchD)*(1.0+32.0*depsilon);
            const bool omitAt12=std::isfinite(tail12Hi)&&tail12Hi<=5e-19;
            const double omitted12Err=omitAt12?upperPositiveD<32>(tail12Hi+extraTailD):-1.0;
            if(omitAt12&&(!std::isfinite(omitted12Err)||omitted12Err>fieldBudget))return false;
            const int cLoInt=static_cast<int>(std::floor((sm.regLeftD-margin9)/pitchD+0.5*p.width))-1;
            const int cHiInt=static_cast<int>(std::ceil((sm.regRightD+margin9)/pitchD+0.5*p.width))+1;
            const unsigned cLo=static_cast<unsigned>(std::clamp(cLoInt,0,static_cast<int>(p.width)));
            const unsigned cHi=static_cast<unsigned>(std::clamp(cHiInt,0,static_cast<int>(p.width)));
            unsigned wMinRow=p.height,wMaxRow=0u,effColLo=cHi,effColHi=cLo;
            if(hasCachedWScan&&cLo==cacheCLo&&cHi==cacheCHi) {
                effColLo=cacheEffLo;effColHi=cacheEffHi;wMinRow=cacheWMinR;wMaxRow=cacheWMaxR;
            } else {
                for(unsigned col=cLo;col<cHi;++col) {
                    const unsigned r0=weights.rowBegin[col],r1=weights.rowEnd[col];
                    if(r0>=r1)continue;
                    if(col<effColLo)effColLo=col;
                    effColHi=col+1u;
                    if(r0<wMinRow)wMinRow=r0;
                    if(r1>wMaxRow)wMaxRow=r1;
                }
                hasCachedWScan=true;cacheCLo=cLo;cacheCHi=cHi;
                cacheEffLo=effColLo;cacheEffHi=effColHi;cacheWMinR=wMinRow;cacheWMaxR=wMaxRow;
            }
            if(effColLo>=effColHi||wMinRow>=wMaxRow)continue;
            sm.colLo=effColLo;sm.colHi=effColHi;
            unsigned r0=0u,r1=p.height;
            if(omitAt12) {
                const int bRow=static_cast<int>(std::floor((sm.regBottomD-gap12)/pitchD+0.5*p.height))-1;
                const int eRow=static_cast<int>(std::ceil((sm.regTopD+gap12)/pitchD+0.5*p.height))+1;
                r0=static_cast<unsigned>(std::clamp(bRow,0,static_cast<int>(p.height)));
                r1=static_cast<unsigned>(std::clamp(eRow,0,static_cast<int>(p.height)));
                while(r0<r1) {
                    const double high=(static_cast<double>(r0)-0.5*p.height+1.0)*pitchD;
                    if(sm.regBottomD-high>=gap12)++r0;else break;
                }
                while(r1>r0) {
                    const double low=(static_cast<double>(r1-1u)-0.5*p.height)*pitchD;
                    if(low-sm.regTopD>=gap12)--r1;else break;
                }
                if(r0>0u||r1<p.height) {
                    if(omitted12Err>sm.maxErr)sm.maxErr=omitted12Err;
                }
            }
            r0=std::max(r0,wMinRow);r1=std::min(r1,wMaxRow);
            if(r0>=r1)continue;
            sm.activeRow0=r0;sm.activeRowEnd=r1;
            sm.active=true;
            if(sm.colLo<unionColLo)unionColLo=sm.colLo;
            if(sm.colHi>unionColHi)unionColHi=sm.colHi;
            if(s<count) {
                if(sm.regBottomD<primMinBotD)primMinBotD=sm.regBottomD;
                if(sm.regBottomD>primMaxBotD)primMaxBotD=sm.regBottomD;
                if(sm.regTopD<primMinTopD)primMinTopD=sm.regTopD;
                if(sm.regTopD>primMaxTopD)primMaxTopD=sm.regTopD;
            }
        }
        if(anyExtra) {
            if(!slots[count].active) {
                for(unsigned e=0u;e<extraCount;++e) {
                    if(extraActive[e]){outExtraDots[e]=0.0;outExtraMaxErrors[e]=slots[count].maxErr;outExtraOk[e]=true;extraActive[e]=false;}
                }
                anyExtra=false;
            } else {
                for(unsigned e=0u;e<extraCount;++e)if(extraActive[e])extraErr[e]=slots[count].maxErr;
            }
        }
        if(unionColLo>=unionColHi) {
            for(unsigned s=0u;s<count;++s){outDots[s]=0.0;outMaxErrors[s]=slots[s].maxErr;}
            return true;
        }

        // Deduplicate lower profiles across slots (including baseRegion) sharing identical regBottomD,
        // then evaluate groups of up to 4 profiles simultaneously via 4-wide Ball4Avx2.
        unsigned lowerCount=0u;
        for(unsigned s=0u;s<totalSlots;++s) {
            auto& sm=slots[s];
            if(!sm.active)continue;
            bool reused=false;
            for(unsigned li=0u;li<lowerCount;++li) {
                if(lowerBufs[li].regBottomD==sm.regBottomD&&
                   lowerBufs[li].row0<=sm.activeRow0&&lowerBufs[li].rowEnd>=sm.activeRowEnd) {
                    sm.lowerIdx=li;reused=true;break;
                }
            }
            if(reused)continue;
            const unsigned li=lowerCount++;
            sm.lowerIdx=li;
            auto& lb=lowerBufs[li];
            lb.regBottomD=sm.regBottomD;
            unsigned r0=sm.activeRow0,r1=sm.activeRowEnd;
            for(unsigned s2=s+1u;s2<totalSlots;++s2) {
                if(slots[s2].active&&slots[s2].regBottomD==sm.regBottomD) {
                    if(slots[s2].activeRow0<r0)r0=slots[s2].activeRow0;
                    if(slots[s2].activeRowEnd>r1)r1=slots[s2].activeRowEnd;
                }
            }
            lb.row0=r0;lb.rowEnd=r1;lb.botActiveEnd=r0;
            lb.maxLowerV=0.0;lb.maxLowerE=0.0;
        }
        const auto& cellsTbl=decodedCellsV5();
        const __m256d vZero=_mm256_setzero_pd(),vSigma=_mm256_set1_pd(sigmaD);
        const Ball4Avx2 invSigmaB4{_mm256_set1_pd(invSigmaB.value),_mm256_set1_pd(invSigmaB.radius)};
        const Ball4Avx2 inv3B4{_mm256_set1_pd(inv3B.value),_mm256_set1_pd(inv3B.radius)};
        Ball4Avx2 invK4[8];
        for(unsigned k=0u;k<8u;++k)invK4[k]={_mm256_set1_pd(invK[k].value),_mm256_set1_pd(invK[k].radius)};
        const auto tBpLow0=diagOn()?diagNowUs():0ull;
        for(unsigned li=0u;li<lowerCount;) {
            const unsigned gLen=std::min(4u,lowerCount-li);
            unsigned r0=lowerBufs[li].row0,r1=lowerBufs[li].rowEnd;
            for(unsigned k=1u;k<gLen;++k) {
                if(lowerBufs[li+k].row0<r0)r0=lowerBufs[li+k].row0;
                if(lowerBufs[li+k].rowEnd>r1)r1=lowerBufs[li+k].rowEnd;
            }
            if(gLen>=2u) {
                alignas(32) double botD4[4];
                double minBotD=lowerBufs[li].regBottomD,maxBotD=minBotD;
                for(unsigned k=0u;k<gLen;++k) {
                    const double rb=lowerBufs[li+k].regBottomD;
                    botD4[k]=rb;
                    if(rb<minBotD)minBotD=rb;
                    if(rb>maxBotD)maxBotD=rb;
                }
                for(unsigned k=gLen;k<4u;++k)botD4[k]=botD4[0];
                const double invPitchD=1.0/pitchD,halfH=0.5*p.height;
                unsigned fullEnd=static_cast<unsigned>(std::clamp(static_cast<int>(std::floor((minBotD-gap12)*invPitchD+halfH))-1,static_cast<int>(r0),static_cast<int>(r1)));
                while(fullEnd<r1&&((static_cast<double>(fullEnd)-halfH+1.0)*pitchD<=minBotD-gap12))++fullEnd;
                unsigned actEnd=static_cast<unsigned>(std::clamp(static_cast<int>(std::ceil((maxBotD+gap12)*invPitchD+halfH))+1,static_cast<int>(fullEnd),static_cast<int>(r1)));
                while(actEnd>fullEnd&&((static_cast<double>(actEnd-1u)-halfH)*pitchD>=maxBotD+gap12))--actEnd;
                for(unsigned k=0u;k<gLen;++k) {
                    auto& lb=lowerBufs[li+k];
                    const unsigned fLo=std::max(r0,lb.row0),fHi=std::min(fullEnd,lb.rowEnd);
                    if(fLo<fHi) {
                        for(unsigned row=fLo;row<fHi;++row){lb.lowerV[row]=pitchD;lb.lowerE[row]=lowerPitchErr;}
                        if(pitchD>lb.maxLowerV)lb.maxLowerV=pitchD;
                        if(lowerPitchErr>lb.maxLowerE)lb.maxLowerE=lowerPitchErr;
                        lb.botActiveEnd=fHi;
                    }
                    const unsigned zLo=std::max(actEnd,lb.row0),zHi=std::min(r1,lb.rowEnd);
                    if(zLo<zHi) {
                        for(unsigned row=zLo;row<zHi;++row){lb.lowerV[row]=0.0;lb.lowerE[row]=lowerZeroErr;}
                        if(lowerZeroErr>lb.maxLowerE)lb.maxLowerE=lowerZeroErr;
                    }
                }
                const Ball4Avx2 botB4{_mm256_load_pd(botD4),vZero};
                bool allPrev=false;
                double prevHighShared=0.0;
                Ball4Avx2 prevPrim4{vZero,vZero};
                bool hasPrev[4]={false,false,false,false};
                double prevHigh[4]={0.0,0.0,0.0,0.0};
                Ball prevPrim[4];
                for(unsigned row=fullEnd;row<actEnd;++row) {
                    const double low=(static_cast<double>(row)-0.5*p.height)*pitchD,high=low+pitchD;
                    unsigned st[4];
                    bool allFull=true,allZero=true,allAct=true;
                    for(unsigned k=0u;k<gLen;++k) {
                        const double rbD=lowerBufs[li+k].regBottomD;
                        if(high<=rbD-gap12){st[k]=0u;allZero=false;allAct=false;}
                        else if(low>=rbD+gap12){st[k]=1u;allFull=false;allAct=false;}
                        else {st[k]=2u;allFull=false;allZero=false;}
                    }
                    if(allFull) {
                        for(unsigned k=0u;k<gLen;++k) {
                            auto& lb=lowerBufs[li+k];
                            hasPrev[k]=false;
                            if(row>=lb.row0&&row<lb.rowEnd) {
                                lb.lowerV[row]=pitchD;lb.lowerE[row]=lowerPitchErr;
                                if(pitchD>lb.maxLowerV)lb.maxLowerV=pitchD;
                                if(lowerPitchErr>lb.maxLowerE)lb.maxLowerE=lowerPitchErr;
                                lb.botActiveEnd=row+1u;
                            }
                        }
                        allPrev=false;
                        continue;
                    }
                    if(allZero) {
                        for(unsigned k=0u;k<gLen;++k) {
                            auto& lb=lowerBufs[li+k];
                            hasPrev[k]=false;
                            if(row>=lb.row0&&row<lb.rowEnd) {
                                lb.lowerV[row]=0.0;lb.lowerE[row]=lowerZeroErr;
                                if(lowerZeroErr>lb.maxLowerE)lb.maxLowerE=lowerZeroErr;
                            }
                        }
                        allPrev=false;
                        continue;
                    }
                    if(allAct) {
                        Ball4Avx2 botA4=prevPrim4,botB4Out{vZero,vZero};
                        const bool needA=!(allPrev&&low==prevHighShared);
                        for(unsigned edgeStep=needA?0u:1u;edgeStep<2u;++edgeStep) {
                            const double yEdge=edgeStep?high:low;
                            const Ball4Avx2 z4=b4Mul(b4Sub(botB4,{_mm256_set1_pd(yEdge),vZero}),invSigmaB4);
                            alignas(32) double zv[4],zr[4],x4[4],r4[4],qv[4],qr[4],pv[4],pr[4];
                            _mm256_store_pd(zv,z4.v);_mm256_store_pd(zr,z4.r);
                            bool sameCell=true;
                            unsigned cell0=48u;
                            for(unsigned k=0u;k<gLen;++k) {
                                const double ax=std::abs(zv[k]);
                                if(!std::isfinite(zv[k])||!std::isfinite(zr[k])||!(zr[k]>=0.0)||ax>=12.0){sameCell=false;}
                                else {
                                    const unsigned cIdx=std::min(47u,static_cast<unsigned>(ax*4.0));
                                    if(k==0u)cell0=cIdx;else if(cIdx!=cell0)sameCell=false;
                                    x4[k]=ax;r4[k]=zr[k];
                                }
                            }
                            if(sameCell) {
                                for(unsigned k=gLen;k<4u;++k){x4[k]=x4[0];r4[k]=r4[0];}
                                evalNormalPair4SameCellAvx2(cellsTbl[cell0],x4,r4,qv,qr,pv,pr);
                            } else {
                                for(unsigned k=0u;k<gLen;++k) {
                                    Ball t,d;
                                    fastNormalPairAvx2({zv[k],zr[k]},t,d);
                                    qv[k]=t.value;qr[k]=t.radius;pv[k]=d.value;pr[k]=d.radius;
                                }
                                for(unsigned k=gLen;k<4u;++k){qv[k]=qv[0];qr[k]=qr[0];pv[k]=pv[0];pr[k]=pr[0];}
                            }
                            const Ball4Avx2 tail4{_mm256_load_pd(qv),_mm256_load_pd(qr)};
                            const Ball4Avx2 dens4{_mm256_load_pd(pv),_mm256_load_pd(pr)};
                            const Ball4Avx2 zt4=b4Mul(z4,tail4);
                            const Ball4Avx2 posP=b4Add(z4,b4Add(b4Neg(zt4),dens4));
                            const Ball4Avx2 negP=b4Add(zt4,dens4);
                            const __m256d maskGe0=_mm256_cmp_pd(z4.v,vZero,_CMP_GE_OQ);
                            const Ball4Avx2 prim4{_mm256_blendv_pd(negP.v,posP.v,maskGe0),
                                                  _mm256_blendv_pd(negP.r,posP.r,maskGe0)};
                            if(edgeStep)botB4Out=prim4;else botA4=prim4;
                        }
                        const Ball4Avx2 a4=b4MulPos(b4Sub(botA4,botB4Out),vSigma);
                        alignas(32) double av[4],ar[4],bv[4],br[4];
                        _mm256_store_pd(av,a4.v);_mm256_store_pd(ar,a4.r);
                        _mm256_store_pd(bv,botB4Out.v);_mm256_store_pd(br,botB4Out.r);
                        prevPrim4=botB4Out;prevHighShared=high;allPrev=true;
                        for(unsigned k=0u;k<gLen;++k) {
                            auto& lb=lowerBufs[li+k];
                            hasPrev[k]=true;prevHigh[k]=high;prevPrim[k]={bv[k],br[k]};
                            if(row>=lb.row0&&row<lb.rowEnd) {
                                const Mid lm=(ar[k]>=0.0&&av[k]-ar[k]>=0.0&&av[k]+ar[k]<=pitchD)
                                    ?Mid{av[k],fastNextUpPositiveDAvx2(ar[k])}
                                    :clampBallToMidAvx2({av[k],ar[k]},0.0,pitchD);
                                if(!std::isfinite(lm.error))return false;
                                lb.lowerV[row]=lm.value;lb.lowerE[row]=lm.error;
                                if(lm.value>lb.maxLowerV)lb.maxLowerV=lm.value;
                                if(lm.error>lb.maxLowerE)lb.maxLowerE=lm.error;
                                lb.botActiveEnd=row+1u;
                            }
                        }
                        continue;
                    }
                    allPrev=false;
                    for(unsigned k=0u;k<gLen;++k) {
                        auto& lb=lowerBufs[li+k];
                        if(row<lb.row0||row>=lb.rowEnd){hasPrev[k]=false;continue;}
                        if(st[k]==0u) {
                            lb.lowerV[row]=pitchD;lb.lowerE[row]=lowerPitchErr;
                            if(pitchD>lb.maxLowerV)lb.maxLowerV=pitchD;
                            if(lowerPitchErr>lb.maxLowerE)lb.maxLowerE=lowerPitchErr;
                            lb.botActiveEnd=row+1u;hasPrev[k]=false;
                        } else if(st[k]==1u) {
                            lb.lowerV[row]=0.0;lb.lowerE[row]=lowerZeroErr;
                            if(lowerZeroErr>lb.maxLowerE)lb.maxLowerE=lowerZeroErr;
                            hasPrev[k]=false;
                        } else {
                            const Ball bB(lb.regBottomD);
                            const Ball botA=(hasPrev[k]&&low==prevHigh[k])
                                ?prevPrim[k]:fastGaussianPrimitiveAvx2((bB-Ball(low))*invSigmaB);
                            const Ball botB=fastGaussianPrimitiveAvx2((bB-Ball(high))*invSigmaB);
                            hasPrev[k]=true;prevHigh[k]=high;prevPrim[k]=botB;
                            const Ball aBall=mulPosExact(botA-botB,sigmaD);
                            const Mid lm=clampBallToMidAvx2(aBall,0.0,pitchD);
                            if(!std::isfinite(lm.error))return false;
                            lb.lowerV[row]=lm.value;lb.lowerE[row]=lm.error;
                            if(lm.value>lb.maxLowerV)lb.maxLowerV=lm.value;
                            if(lm.error>lb.maxLowerE)lb.maxLowerE=lm.error;
                            lb.botActiveEnd=row+1u;
                        }
                    }
                }
            } else {
                auto& lb=lowerBufs[li];
                if(!fillLowerSingleAvx2(lb.regBottomD,r0,r1,gap12,lowerPitchErr,lowerZeroErr,
                    lb.lowerV,lb.lowerE,lb.maxLowerV,lb.maxLowerE,lb.botActiveEnd))return false;
            }
            li+=gLen;
        }
        if(tBpLow0)gDiagConicV5.bpLowerUs.fetch_add(diagNowUs()-tBpLow0,std::memory_order_relaxed);
        double maxBatchLowerV=0.0,maxBatchLowerE=0.0;
        for(unsigned li=0u;li<lowerCount;++li) {
            if(lowerBufs[li].maxLowerV>maxBatchLowerV)maxBatchLowerV=lowerBufs[li].maxLowerV;
            if(lowerBufs[li].maxLowerE>maxBatchLowerE)maxBatchLowerE=lowerBufs[li].maxLowerE;
        }

        // Deduplicated lazy 4-wide AVX2 height cache across all slots (built once on first Ground/Clipped hit).
        unsigned heightCount=0u;
        bool allHeightsBuilt=false;
        const auto ensureAllHeights=[&]() __attribute__((target("avx2,fma"))) -> bool {
            if(allHeightsBuilt)return true;
            allHeightsBuilt=true;
            const auto tH0=diagOn()?diagNowUs():0ull;
            struct HG { std::uint64_t t; ~HG(){ if(t)gDiagConicV5.bpHeightUs.fetch_add(diagNowUs()-t,std::memory_order_relaxed); } } hg{tH0};
            for(unsigned s=0u;s<totalSlots;++s) {
                auto& sm=slots[s];
                if(!sm.active||sm.heightIdx!=0xFFFFFFFFu)continue;
                bool reused=false;
                for(unsigned hi=0u;hi<heightCount;++hi) {
                    if(heightBufs[hi].lowerIdx==sm.lowerIdx&&heightBufs[hi].regTopD==sm.regTopD&&
                       heightBufs[hi].row0<=sm.activeRow0&&heightBufs[hi].rowEnd>=sm.activeRowEnd) {
                        sm.heightIdx=hi;reused=true;break;
                    }
                }
                if(reused)continue;
                const unsigned hi=heightCount++;
                sm.heightIdx=hi;
                auto& hb=heightBufs[hi];
                hb.lowerIdx=sm.lowerIdx;hb.regTopD=sm.regTopD;
                unsigned r0=sm.activeRow0,r1=sm.activeRowEnd;
                for(unsigned s2=s+1u;s2<totalSlots;++s2) {
                    if(slots[s2].active&&slots[s2].lowerIdx==sm.lowerIdx&&slots[s2].regTopD==sm.regTopD) {
                        if(slots[s2].activeRow0<r0)r0=slots[s2].activeRow0;
                        if(slots[s2].activeRowEnd>r1)r1=slots[s2].activeRowEnd;
                    }
                }
                hb.row0=r0;hb.rowEnd=r1;
            }
            // Group unique regTopD values for 4-wide AVX2 Ball evaluation.
            double uniqTopD[17]{};
            unsigned uniqTopR0[17]{},uniqTopR1[17]{},hbTopIdx[17]{};
            unsigned nTop=0u;
            for(unsigned hi=0u;hi<heightCount;++hi) {
                const double rtD=heightBufs[hi].regTopD;
                unsigned found=nTop;
                for(unsigned ti=0u;ti<nTop;++ti)if(uniqTopD[ti]==rtD){found=ti;break;}
                if(found==nTop) {
                    uniqTopD[nTop]=rtD;uniqTopR0[nTop]=heightBufs[hi].row0;uniqTopR1[nTop]=heightBufs[hi].rowEnd;
                    ++nTop;
                } else {
                    if(heightBufs[hi].row0<uniqTopR0[found])uniqTopR0[found]=heightBufs[hi].row0;
                    if(heightBufs[hi].rowEnd>uniqTopR1[found])uniqTopR1[found]=heightBufs[hi].rowEnd;
                }
                hbTopIdx[hi]=found;
            }
            alignas(32) double topV[17][128];
            alignas(32) double topE[17][128];
            for(unsigned ti=0u;ti<nTop;) {
                const unsigned gLen=std::min(4u,nTop-ti);
                unsigned r0=uniqTopR0[ti],r1=uniqTopR1[ti];
                for(unsigned k=1u;k<gLen;++k) {
                    if(uniqTopR0[ti+k]<r0)r0=uniqTopR0[ti+k];
                    if(uniqTopR1[ti+k]>r1)r1=uniqTopR1[ti+k];
                }
                if(gLen>=2u) {
                    alignas(32) double topD4[4];
                    for(unsigned k=0u;k<gLen;++k)topD4[k]=uniqTopD[ti+k];
                    for(unsigned k=gLen;k<4u;++k)topD4[k]=topD4[0];
                    const Ball4Avx2 topB4{_mm256_load_pd(topD4),vZero};
                    bool allPrev=false;double prevHighShared=0.0;Ball4Avx2 prevPrim4{vZero,vZero};
                    bool hasPrev[4]={false,false,false,false};double prevHigh[4]={};Ball prevPrim[4];
                    for(unsigned row=r0;row<r1;++row) {
                        const double low=(static_cast<double>(row)-0.5*p.height)*pitchD,high=low+pitchD;
                        unsigned st[4];bool allFull=true,allZero=true,allAct=true;
                        for(unsigned k=0u;k<gLen;++k) {
                            const double rtD=uniqTopD[ti+k];
                            if(high<=rtD-gap12){st[k]=0u;allZero=false;allAct=false;}
                            else if(low>=rtD+gap12){st[k]=1u;allFull=false;allAct=false;}
                            else {st[k]=2u;allFull=false;allZero=false;}
                        }
                        if(allFull) {
                            for(unsigned k=0u;k<gLen;++k){hasPrev[k]=false;topV[ti+k][row]=pitchD;topE[ti+k][row]=lowerPitchErr;}
                            allPrev=false;continue;
                        }
                        if(allZero) {
                            for(unsigned k=0u;k<gLen;++k){hasPrev[k]=false;topV[ti+k][row]=0.0;topE[ti+k][row]=lowerZeroErr;}
                            allPrev=false;continue;
                        }
                        if(allAct) {
                            Ball4Avx2 topA4=prevPrim4,topB4Out{vZero,vZero};
                            const bool needA=!(allPrev&&low==prevHighShared);
                            for(unsigned edgeStep=needA?0u:1u;edgeStep<2u;++edgeStep) {
                                const double yEdge=edgeStep?high:low;
                                const Ball4Avx2 z4=b4Mul(b4Sub(topB4,{_mm256_set1_pd(yEdge),vZero}),invSigmaB4);
                                alignas(32) double zv[4],zr[4],x4[4],r4[4],qv[4],qr[4],pv[4],pr[4];
                                _mm256_store_pd(zv,z4.v);_mm256_store_pd(zr,z4.r);
                                bool sameCell=true;unsigned cell0=48u;
                                for(unsigned k=0u;k<gLen;++k) {
                                    const double ax=std::abs(zv[k]);
                                    if(!std::isfinite(zv[k])||!std::isfinite(zr[k])||!(zr[k]>=0.0)||ax>=12.0)sameCell=false;
                                    else {
                                        const unsigned cIdx=std::min(47u,static_cast<unsigned>(ax*4.0));
                                        if(k==0u)cell0=cIdx;else if(cIdx!=cell0)sameCell=false;
                                        x4[k]=ax;r4[k]=zr[k];
                                    }
                                }
                                if(sameCell) {
                                    for(unsigned k=gLen;k<4u;++k){x4[k]=x4[0];r4[k]=r4[0];}
                                    evalNormalPair4SameCellAvx2(cellsTbl[cell0],x4,r4,qv,qr,pv,pr);
                                } else {
                                    for(unsigned k=0u;k<gLen;++k) {
                                        Ball t,d;fastNormalPairAvx2({zv[k],zr[k]},t,d);
                                        qv[k]=t.value;qr[k]=t.radius;pv[k]=d.value;pr[k]=d.radius;
                                    }
                                    for(unsigned k=gLen;k<4u;++k){qv[k]=qv[0];qr[k]=qr[0];pv[k]=pv[0];pr[k]=pr[0];}
                                }
                                const Ball4Avx2 tail4{_mm256_load_pd(qv),_mm256_load_pd(qr)};
                                const Ball4Avx2 dens4{_mm256_load_pd(pv),_mm256_load_pd(pr)};
                                const Ball4Avx2 zt4=b4Mul(z4,tail4);
                                const Ball4Avx2 posP=b4Add(z4,b4Add(b4Neg(zt4),dens4));
                                const Ball4Avx2 negP=b4Add(zt4,dens4);
                                const __m256d maskGe0=_mm256_cmp_pd(z4.v,vZero,_CMP_GE_OQ);
                                const Ball4Avx2 prim4{_mm256_blendv_pd(negP.v,posP.v,maskGe0),_mm256_blendv_pd(negP.r,posP.r,maskGe0)};
                                if(edgeStep)topB4Out=prim4;else topA4=prim4;
                            }
                            const Ball4Avx2 b4=b4MulPos(b4Sub(topA4,topB4Out),vSigma);
                            alignas(32) double bv[4],br[4],pv4[4],pr4[4];
                            _mm256_store_pd(bv,b4.v);_mm256_store_pd(br,b4.r);
                            _mm256_store_pd(pv4,topB4Out.v);_mm256_store_pd(pr4,topB4Out.r);
                            prevPrim4=topB4Out;prevHighShared=high;allPrev=true;
                            for(unsigned k=0u;k<gLen;++k) {
                                hasPrev[k]=true;prevHigh[k]=high;prevPrim[k]={pv4[k],pr4[k]};
                                topV[ti+k][row]=bv[k];topE[ti+k][row]=br[k];
                            }
                            continue;
                        }
                        allPrev=false;
                        for(unsigned k=0u;k<gLen;++k) {
                            if(row<uniqTopR0[ti+k]||row>=uniqTopR1[ti+k]){hasPrev[k]=false;continue;}
                            if(st[k]==0u){topV[ti+k][row]=pitchD;topE[ti+k][row]=lowerPitchErr;hasPrev[k]=false;}
                            else if(st[k]==1u){topV[ti+k][row]=0.0;topE[ti+k][row]=lowerZeroErr;hasPrev[k]=false;}
                            else {
                                const Ball tB(uniqTopD[ti+k]);
                                const Ball topA=(hasPrev[k]&&low==prevHigh[k])?prevPrim[k]:fastGaussianPrimitiveAvx2((tB-Ball(low))*invSigmaB);
                                const Ball topB=fastGaussianPrimitiveAvx2((tB-Ball(high))*invSigmaB);
                                hasPrev[k]=true;prevHigh[k]=high;prevPrim[k]=topB;
                                const Ball bBall=mulPosExact(topA-topB,sigmaD);
                                topV[ti+k][row]=bBall.value;topE[ti+k][row]=bBall.radius;
                            }
                        }
                    }
                } else {
                    const double rtD=uniqTopD[ti];
                    const Ball topBall(rtD);
                    bool hasPrevTop=false;double prevTopHigh=0.0;Ball prevTopPrim;
                    for(unsigned row=r0;row<r1;++row) {
                        const double low=(static_cast<double>(row)-0.5*p.height)*pitchD,high=low+pitchD;
                        if(high<=rtD-gap12){topV[ti][row]=pitchD;topE[ti][row]=lowerPitchErr;hasPrevTop=false;}
                        else if(low>=rtD+gap12){topV[ti][row]=0.0;topE[ti][row]=lowerZeroErr;hasPrevTop=false;}
                        else {
                            const Ball topA=(hasPrevTop&&low==prevTopHigh)?prevTopPrim:fastGaussianPrimitiveAvx2((topBall-Ball(low))*invSigmaB);
                            const Ball topB=fastGaussianPrimitiveAvx2((topBall-Ball(high))*invSigmaB);
                            hasPrevTop=true;prevTopHigh=high;prevTopPrim=topB;
                            const Ball bBall=mulPosExact(topA-topB,sigmaD);
                            topV[ti][row]=bBall.value;topE[ti][row]=bBall.radius;
                        }
                    }
                }
                ti+=gLen;
            }
            for(unsigned hi=0u;hi<heightCount;++hi) {
                auto& hb=heightBufs[hi];
                const auto& lb=lowerBufs[hb.lowerIdx];
                const unsigned ti=hbTopIdx[hi];
                for(unsigned row=hb.row0;row<hb.rowEnd;++row) {
                    const Ball diff=Ball{topV[ti][row],topE[ti][row]}-Ball{lb.lowerV[row],lb.lowerE[row]};
                    const Mid hm=(diff.radius>=0.0&&diff.value-diff.radius>=0.0&&diff.value+diff.radius<=pitchD)
                        ?Mid{diff.value,fastNextUpPositiveDAvx2(diff.radius)}
                        :clampBallToMidAvx2(diff,0.0,pitchD);
                    if(!std::isfinite(hm.error))return false;
                    hb.heightMid[row]=hm;hb.heightV[row]=hm.value;hb.heightE[row]=hm.error;
                }
            }
            return true;
        };
        const auto ensureHeightFor=[&](unsigned s) -> bool {
            if(slots[s].heightIdx!=0xFFFFFFFFu)return true;
            return ensureAllHeights()&&slots[s].heightIdx!=0xFFFFFFFFu;
        };

        bool bpTopTanReady[17]{};
        I bpBotTanI[17]{},bpTopTanI[17]{};
        Ball bpBotTanB[17]{},bpTopTanB[17]{};
        bool bpBotTanReady[17]{};
        unsigned bpSlotTopIdx[17]{};
        double bpTopVal[17]{};
        unsigned bpTopCount=0u;
        for(unsigned s=0u;s<totalSlots;++s) {
            if(!slots[s].active)continue;
            const double rt=slots[s].regTopD;
            unsigned found=bpTopCount;
            for(unsigned ti=0u;ti<bpTopCount;++ti)if(bpTopVal[ti]==rt){found=ti;break;}
            if(found==bpTopCount)bpTopVal[bpTopCount++]=rt;
            bpSlotTopIdx[s]=found;
        }
        const auto ensureBpSlotTan=[&](unsigned s) noexcept -> bool {
            auto& sm=slots[s];
            const unsigned li=sm.lowerIdx,ti=bpSlotTopIdx[s];
            if(!bpBotTanReady[li]) {
                bpBotTanReady[li]=true;
                bpBotTanI[li]=tanPointV5(sm.regBottom);
                bpBotTanB[li]=bpBotTanI[li].valid()?ball(bpBotTanI[li]):badBall();
            }
            if(!bpTopTanReady[ti]) {
                bpTopTanReady[ti]=true;
                bpTopTanI[ti]=tanPointV5(sm.regTop);
                bpTopTanB[ti]=bpTopTanI[ti].valid()?ball(bpTopTanI[ti]):badBall();
            }
            sm.tanBottom=bpBotTanI[li];
            sm.tanTop=bpTopTanI[ti];
            return sm.tanBottom.valid()&&sm.tanTop.valid();
        };

        const auto prepareEdgesFor=[&](unsigned s) {
            auto& sm=slots[s];
            if(sm.edgesPrepared)return;
            sm.edgesPrepared=true;
            for(unsigned pSlot=0u;pSlot<totalSlots;++pSlot) {
                if(pSlot==s||!slots[pSlot].edgesPrepared)continue;
                const auto& pm=slots[pSlot];
                if(pm.regBottomD==sm.regBottomD&&pm.regTopD==sm.regTopD&&
                   pm.regLeftD==sm.regLeftD&&pm.regRightD==sm.regRightD) {
                    sm.tanBottom=pm.tanBottom;sm.tanTop=pm.tanTop;
                    sm.regionStrips=pm.regionStrips;sm.regionStripCount=pm.regionStripCount;
                    sm.edgesValid=pm.edgesValid;
                    return;
                }
            }
            if(!ensureBpSlotTan(s))return;
            const unsigned li=sm.lowerIdx,ti=bpSlotTopIdx[s];
            std::array<I,4> roots{};unsigned rootCount=0;
            bool okBot=clippedRootsBallV5(bpBotTanB[li],sm.regLeft,sm.regRight,roots,rootCount);
            if(!okBot){rootCount=0;okBot=clippedRootsV5(sm.tanBottom,sm.regLeft,sm.regRight,roots,rootCount);}
            if(!okBot)return;
            const unsigned afterBot=rootCount;
            bool okTop=clippedRootsBallV5(bpTopTanB[ti],sm.regLeft,sm.regRight,roots,rootCount);
            if(!okTop){rootCount=afterBot;okTop=clippedRootsV5(sm.tanTop,sm.regLeft,sm.regRight,roots,rootCount);}
            if(!okTop)return;
            for(unsigned i=1;i<rootCount;++i)for(unsigned j=i;j>0&&roots[j].lo<roots[j-1].lo;--j)std::swap(roots[j],roots[j-1]);
            sm.regionStripCount=0;
            for(unsigned idx=0;idx<rootCount;++idx) {
                if(sm.regionStripCount>0&&roots[idx].lo<=sm.regionStrips[sm.regionStripCount-1].hi)
                    sm.regionStrips[sm.regionStripCount-1].hi=std::max(sm.regionStrips[sm.regionStripCount-1].hi,roots[idx].hi);
                else sm.regionStrips[sm.regionStripCount++]=roots[idx];
            }
            sm.edgesValid=true;
        };

        struct BpPrevEdge7 {
            std::uint64_t pixBits=0u;
            unsigned count=0u;
            double bound[17]{};
            Ball prims[17][8]{};
        } bpPrevEdge7[2]{};

        for(unsigned col=unionColLo;col<unionColHi;++col) {
            const unsigned wR0=weights.rowBegin[col],wR1=weights.rowEnd[col];
            if(wR0>=wR1)continue;
            auto& column=columns[col];
            const double* colWBase=weights.weights+weights.colOffsets[col];
            const double xDomLoD=column.xDomLoD,xDomHiD=column.xDomHiD;

            // Lazy per-column cutoff-independent level(tanX, tanY) cache shared across
            // all primary slots and same-pose extraBanks (eliminates per-slot/bank horizon0Ball).
            double bpTanX0[17]{},bpTanX1[17]{};
            Ball bpTanXVal[17]{};
            unsigned bpTanXCount=0u;
            const auto getBpTanX=[&](double x0d,double x1d,bool isUncut) noexcept -> Ball {
                if(isUncut&&sharedGeom&&col<sharedGeom->cols.size())return sharedGeom->cols[col].xDomTanB;
                for(unsigned k=0u;k<bpTanXCount;++k)if(bpTanX0[k]==x0d&&bpTanX1[k]==x1d)return bpTanXVal[k];
                const Ball tb=ballTan(ballFromBoundsD(x0d,x1d));
                if(bpTanXCount<17u){bpTanX0[bpTanXCount]=x0d;bpTanX1[bpTanXCount]=x1d;bpTanXVal[bpTanXCount]=tb;++bpTanXCount;}
                return tb;
            };
            unsigned bpLvlBotKey[17]{},bpLvlTopKey[17]{};
            Ball bpLvlBotVal[17]{},bpLvlTopVal[17]{};
            unsigned bpLvlBotCnt=0u,bpLvlTopCnt=0u;
            const auto getBpSlotLevels=[&](unsigned s,double x0d,double x1d,bool isUncut,Ball& outBot,Ball& outTop) noexcept -> bool {
                if(!ensureBpSlotTan(s))return false;
                const unsigned li=slots[s].lowerIdx,ti=bpSlotTopIdx[s];
                unsigned xKey=17u;
                if(!isUncut) {
                    xKey=bpTanXCount;
                    for(unsigned k=0u;k<bpTanXCount;++k)if(bpTanX0[k]==x0d&&bpTanX1[k]==x1d){xKey=k;break;}
                }
                const Ball xB=getBpTanX(x0d,x1d,isUncut);
                if(!xB.valid())return false;
                const unsigned bKey=(xKey<<5u)|li;
                bool gotB=false;
                for(unsigned k=0u;k<bpLvlBotCnt;++k)if(bpLvlBotKey[k]==bKey){outBot=bpLvlBotVal[k];gotB=true;break;}
                if(!gotB) {
                    outBot=geomBall.level(xB,bpBotTanB[li]);
                    if(bpLvlBotCnt<17u){bpLvlBotKey[bpLvlBotCnt]=bKey;bpLvlBotVal[bpLvlBotCnt]=outBot;++bpLvlBotCnt;}
                }
                const unsigned tKey=(xKey<<5u)|ti;
                bool gotT=false;
                for(unsigned k=0u;k<bpLvlTopCnt;++k)if(bpLvlTopKey[k]==tKey){outTop=bpLvlTopVal[k];gotT=true;break;}
                if(!gotT) {
                    outTop=geomBall.level(xB,bpTopTanB[ti]);
                    if(bpLvlTopCnt<17u){bpLvlTopKey[bpLvlTopCnt]=tKey;bpLvlTopVal[bpLvlTopCnt]=outTop;++bpLvlTopCnt;}
                }
                return outBot.valid()&&outTop.valid();
            };

            bool ensuredCol=false;
            bool colAllHorizon=false,colAllGround=false;
            unsigned nUncut=0u,nCut=0u;
            const double primHLo=ballLoD(geomBall.h),primHHi=ballHiD(geomBall.h);
            const auto tBpTopo0=diagOn()?diagNowUs():0ull;
            for(unsigned s=0u;s<count;++s) {
                auto& sm=slots[s];
                if(!sm.active||col<sm.colLo||col>=sm.colHi)continue;
                const unsigned rBegin=std::max(sm.activeRow0,wR0),rEnd=std::min(sm.activeRowEnd,wR1);
                if(rBegin>=rEnd)continue;
                const double x0D=std::max(sm.regLeftD,xDomLoD),x1D=std::min(sm.regRightD,xDomHiD);
                if(!(x1D>x0D))continue;
                if(!ensuredCol) {
                    if(!ensureFast(col,3,nullptr))return false;
                    ensuredCol=true;
                    if(column.mask==Column::Mask::Sky) {
                        break;
                    } else if(column.mask==Column::Mask::Ground) {
                        colAllGround=true;
                    } else {
                        if(primMinBotD>=column.horHiD){break;}
                        else if(primMaxTopD<=column.horLoD)colAllGround=true;
                        else if(primMaxBotD<column.horLoD&&primMinTopD>column.horHiD)colAllHorizon=true;
                    }
                }
                if(colAllHorizon) {
                    if(x0D==xDomLoD&&x1D==xDomHiD&&column.uncut3Valid) {
                        const auto& lb=lowerBufs[sm.lowerIdx];
                        unsigned effEnd=rEnd;
                        const Mid m0=column.uncutMass3[0];
                        if(column.skyZeroOk&&lowerZeroCertified&&effEnd>column.skyRowBegin&&effEnd>lb.botActiveEnd&&
                           std::abs(m0.value)<=pitchD+1e-6&&m0.error<=1e-6) {
                            effEnd=std::min(effEnd,std::max(lb.botActiveEnd,column.skyRowBegin));
                            if(column.skyZeroBound>sm.maxErr)sm.maxErr=column.skyZeroBound;
                        }
                        if(rBegin>=effEnd)continue;
                        const unsigned rBot=lowerZeroCertified?std::clamp(lb.botActiveEnd,rBegin,effEnd):effEnd;
                        const unsigned split=(column.uncutZeroAllOk&&lowerZeroCertified)?rBot:effEnd;
                        uncutList[nUncut++]={s,rBegin,effEnd,split,rBot,false,0.0};
                    } else {
                        cutList[nCut++]={s,0u,x0D,x1D,rBegin,rEnd,rEnd,rEnd,false,false,false,0.0,0.0,0.0,0.0};
                    }
                    continue;
                }
                auto mask=colAllGround?Column::Mask::Ground:column.mask;
                const bool uncutColumn=(x0D==xDomLoD&&x1D==xDomHiD);
                if(mask==Column::Mask::Horizon) {
                    if(sm.regTopD<=column.horLoD)mask=Column::Mask::Ground;
                    else if(sm.regBottomD>=column.horHiD)mask=Column::Mask::Sky;
                    else if(!(sm.regBottomD<column.horLoD&&sm.regTopD>column.horHiD)) {
                        bool resolvedTopology=false;
                        {
                            double mvtLo=0.0,mvtHi=0.0;
                            if(column.mvtHorizonBoundsD(x0D,x1D,mvtLo,mvtHi)) {
                                if(sm.regTopD<=mvtLo){mask=Column::Mask::Ground;resolvedTopology=true;}
                                else if(sm.regBottomD>=mvtHi){mask=Column::Mask::Sky;resolvedTopology=true;}
                                else if(sm.regBottomD<mvtLo&&sm.regTopD>mvtHi){resolvedTopology=true;}
                            }
                        }
                        if(!resolvedTopology) {
                            Ball lBot,lTop;
                            if(getBpSlotLevels(s,x0D,x1D,uncutColumn,lBot,lTop)) {
                                if(ballHiD(lTop)<primHLo){mask=Column::Mask::Ground;resolvedTopology=true;}
                                else if(ballLoD(lBot)>primHHi){mask=Column::Mask::Sky;resolvedTopology=true;}
                                else if(ballHiD(lBot)<primHLo&&ballLoD(lTop)>primHHi){resolvedTopology=true;}
                            }
                        }
                        std::array<I,4> colStrips{};unsigned colStripCount=0;
                        const L x0=static_cast<L>(x0D),x1=static_cast<L>(x1D);
                        if(!resolvedTopology) {
                            prepareEdgesFor(s);
                            if(sm.edgesValid) {
                            for(unsigned idx=0;idx<sm.regionStripCount;++idx) {
                                if(sm.regionStrips[idx].hi>x0&&sm.regionStrips[idx].lo<x1)
                                    colStrips[colStripCount++]=intersect(sm.regionStrips[idx],x0,x1);
                            }
                            if(colStripCount==0) {
                                const unsigned li=sm.lowerIdx,ti=bpSlotTopIdx[s];
                                if(bpBotTanB[li].valid()&&bpTopTanB[ti].valid()) {
                                    const Ball xmB=ballTan(ballFromBoundsD(0.5*(x0D+x1D),0.5*(x0D+x1D)));
                                    if(xmB.valid()) {
                                        const Ball belowB=geomBall.level(xmB,bpBotTanB[li]);
                                        const Ball aboveB=geomBall.level(xmB,bpTopTanB[ti]);
                                        if(belowB.valid()&&aboveB.valid()) {
                                            if(ballHiD(aboveB)<primHLo){mask=Column::Mask::Ground;resolvedTopology=true;}
                                            else if(ballLoD(belowB)>primHHi){mask=Column::Mask::Sky;resolvedTopology=true;}
                                            else if(ballHiD(belowB)<primHLo&&ballLoD(aboveB)>primHHi){resolvedTopology=true;}
                                        }
                                    }
                                }
                                if(!resolvedTopology) {
                                    const I xm=tanPointV5(.5L*x0+.5L*x1);
                                    const I below=geometry.level(xm,sm.tanBottom),above=geometry.level(xm,sm.tanTop);
                                    if(below.valid()&&above.valid()) {
                                        if(above.hi<geometry.h.lo){mask=Column::Mask::Ground;resolvedTopology=true;}
                                        else if(below.lo>geometry.h.hi){mask=Column::Mask::Sky;resolvedTopology=true;}
                                        else if(below.hi<geometry.h.lo&&above.lo>geometry.h.hi){resolvedTopology=true;}
                                    }
                                }
                            }
                            }
                        }
                        if(!resolvedTopology&&colStripCount==0) {
                            const I local=geometry.horizon0V5(I(x0,x1));
                            if(!local.valid())return false;
                            if(sm.regTop<=local.lo){mask=Column::Mask::Ground;resolvedTopology=true;}
                            else if(sm.regBottom>=local.hi){mask=Column::Mask::Sky;resolvedTopology=true;}
                            else if(sm.regBottom<local.lo&&sm.regTop>local.hi){resolvedTopology=true;}
                            else if(!sm.edgesValid) {
                                if(!sm.tanBottom.valid()||!sm.tanTop.valid())return false;
                                std::array<I,4> roots{};unsigned rootCount=0;
                                if(!clippedRootsV5(sm.tanBottom,x0,x1,roots,rootCount)||
                                   !clippedRootsV5(sm.tanTop,x0,x1,roots,rootCount))return false;
                                for(unsigned i=1;i<rootCount;++i)for(unsigned j=i;j>0&&roots[j].lo<roots[j-1].lo;--j)std::swap(roots[j],roots[j-1]);
                                for(unsigned idx=0;idx<rootCount;++idx) {
                                    if(colStripCount>0&&roots[idx].lo<=colStrips[colStripCount-1].hi)
                                        colStrips[colStripCount-1].hi=std::max(colStrips[colStripCount-1].hi,roots[idx].hi);
                                    else colStrips[colStripCount++]=roots[idx];
                                }
                            }
                        }
                        if(!resolvedTopology) {
                            const auto tC0=diagOn()?diagNowUs():0ull;
                            if(!ensureHeightFor(s))return false;
                            const auto& lb=lowerBufs[sm.lowerIdx];
                            const auto& hb=heightBufs[sm.heightIdx];
                            const unsigned li=sm.lowerIdx,ti=bpSlotTopIdx[s];
                            if(!clippedFastColumnContractAvx2(col,x0,x1,sm.regBottom,sm.regTop,
                                sm.tanBottom,sm.tanTop,bpBotTanB[li],bpTopTanB[ti],
                                colStrips,colStripCount,rBegin,rEnd,
                                lb.lowerV,lb.lowerE,hb.heightV,hb.heightE,
                                colWBase+(rBegin-wR0),sm.dotAcc,sm.maxErr,&sm.edgeCache)) {
                                const unsigned nClip=rEnd-rBegin;
                                for(unsigned r=0;r<nClip;++r) {
                                    const unsigned row=rBegin+r;
                                    clipRowList[r]=row;
                                    scratch.clipLowerMid[row]={lb.lowerV[row],lb.lowerE[row]};
                                }
                                if(!clippedFastColumnV5(col,x0,x1,sm.regBottom,sm.regTop,sm.tanBottom,sm.tanTop,colStrips,colStripCount,
                                    clipRowList,nClip,scratch.clipLowerMid,hb.heightMid,colField,colError,&sm.edgeCache,nullptr))
                                    return false;
                                const double* wPtr=colWBase+(rBegin-wR0);
                                for(unsigned r=0;r<nClip;++r) {
                                    const unsigned row=rBegin+r;
                                    sm.dotAcc+=colField[row]*wPtr[r];
                                    if(colError[row]>sm.maxErr)sm.maxErr=colError[row];
                                }
                            }
                            if(tC0)gDiagConicV5.bpClipUs.fetch_add(diagNowUs()-tC0,std::memory_order_relaxed);
                            continue;
                        }
                    }
                }
                if(mask==Column::Mask::Sky)continue;
                if(mask==Column::Mask::Ground) {
                    const auto tG0=diagOn()?diagNowUs():0ull;
                    if(!ensureHeightFor(s))return false;
                    const auto& hb=heightBufs[sm.heightIdx];
                    Mid horizontal{};
                    if(uncutColumn&&column.uncut0Valid) {
                        horizontal=column.uncutMass0;
                    } else {
                        if(!fastMomentsDeg0DAvx2(static_cast<L>(x0D),static_cast<L>(x1D),column.pixelLow,column.pixelHigh,sigmaD,&sm.edgeCache,horizontal,&column.domPrims))
                            return false;
                    }
                    if(!groundContractAvx2(horizontal.value,horizontal.error,rBegin,rEnd-rBegin,
                        hb.heightV,hb.heightE,colWBase+(rBegin-wR0),sm.dotAcc,sm.maxErr))
                        return false;
                    if(tG0){gDiagConicV5.bpGnd.fetch_add(1u,std::memory_order_relaxed);gDiagConicV5.bpGndUs.fetch_add(diagNowUs()-tG0,std::memory_order_relaxed);}
                    continue;
                }
                if(uncutColumn&&column.uncut3Valid) {
                    const auto& lb=lowerBufs[sm.lowerIdx];
                    unsigned effEnd=rEnd;
                    const Mid m0=column.uncutMass3[0];
                    if(column.skyZeroOk&&lowerZeroCertified&&effEnd>column.skyRowBegin&&effEnd>lb.botActiveEnd&&
                       std::abs(m0.value)<=pitchD+1e-6&&m0.error<=1e-6) {
                        effEnd=std::min(effEnd,std::max(lb.botActiveEnd,column.skyRowBegin));
                        if(column.skyZeroBound>sm.maxErr)sm.maxErr=column.skyZeroBound;
                    }
                    if(rBegin>=effEnd)continue;
                    const unsigned rBot=lowerZeroCertified?std::clamp(lb.botActiveEnd,rBegin,effEnd):effEnd;
                    const unsigned split=(column.uncutZeroAllOk&&lowerZeroCertified)?rBot:effEnd;
                    uncutList[nUncut++]={s,rBegin,effEnd,split,rBot,false,0.0};
                } else {
                    cutList[nCut++]={s,0u,x0D,x1D,rBegin,rEnd,rEnd,rEnd,false,false,false,0.0,0.0,0.0,0.0};
                }
            }

            // Classify optional extraBanks (cutoff perturbations) on baseRegion for this column.
            // extraColKind: 0=skip, 1=ground, 2=uncut3, 3=cut3.
            unsigned char extraColKind[4]{};
            bool anyExtraOnCol=false,needBaseCutMoments=false;
            unsigned baseRBegin=0u,baseREnd=0u;
            double bx0D=0.0,bx1D=0.0;
            bool baseUncut=false;
            const ColumnDomPrims* extraDomPrims=nullptr;
            if(anyExtra&&col>=slots[count].colLo&&col<slots[count].colHi) {
                const auto& bm=slots[count];
                baseRBegin=std::max(bm.activeRow0,wR0);
                baseREnd=std::min(bm.activeRowEnd,wR1);
                bx0D=std::max(bm.regLeftD,xDomLoD);
                bx1D=std::min(bm.regRightD,xDomHiD);
                if(baseRBegin<baseREnd&&bx1D>bx0D) {
                    baseUncut=(bx0D==xDomLoD&&bx1D==xDomHiD);
                    bool baseLvlReady=false,baseLvlValid=false;
                    Ball baseLBot{},baseLTop{};
                    for(unsigned e=0u;e<extraCount;++e) {
                        if(!extraActive[e])continue;
                        const Impl* ei=extraImpls[e];
                        if(extraSamePose[e]&&baseLvlValid) {
                            const double ehLo=ballLoD(ei->geomBall.h),ehHi=ballHiD(ei->geomBall.h);
                            if(ballLoD(baseLBot)>ehHi)continue;
                            if(ballHiD(baseLTop)<ehLo) {
                                anyExtraOnCol=true;extraColKind[e]=1u;continue;
                            }
                            if(ballHiD(baseLBot)<ehLo&&ballLoD(baseLTop)>ehHi) {
                                if(!ei->ensureFast(col,3,nullptr)){extraActive[e]=false;continue;}
                                const auto& eCol=ei->columns[col];
                                if(!extraDomPrims&&eCol.domPrims.valid)extraDomPrims=&eCol.domPrims;
                                anyExtraOnCol=true;
                                if(baseUncut&&eCol.uncut3Valid)extraColKind[e]=2u;
                                else{extraColKind[e]=3u;needBaseCutMoments=true;}
                                continue;
                            }
                        }
                        if(!ei->ensureFast(col,3,nullptr)){extraActive[e]=false;continue;}
                        const auto& eCol=ei->columns[col];
                        if(!extraDomPrims&&eCol.domPrims.valid)extraDomPrims=&eCol.domPrims;
                        auto eMask=eCol.mask;
                        if(eMask==Column::Mask::Horizon) {
                            if(bm.regTopD<=eCol.horLoD)eMask=Column::Mask::Ground;
                            else if(bm.regBottomD>=eCol.horHiD)eMask=Column::Mask::Sky;
                            else if(!(bm.regBottomD<eCol.horLoD&&bm.regTopD>eCol.horHiD)) {
                                bool res=false;
                                double mvtLo=0.0,mvtHi=0.0;
                                if(eCol.mvtHorizonBoundsD(bx0D,bx1D,mvtLo,mvtHi)) {
                                    if(bm.regTopD<=mvtLo){eMask=Column::Mask::Ground;res=true;}
                                    else if(bm.regBottomD>=mvtHi){eMask=Column::Mask::Sky;res=true;}
                                    else if(bm.regBottomD<mvtLo&&bm.regTopD>mvtHi){res=true;}
                                }
                                if(!res&&extraSamePose[e]) {
                                    if(!baseLvlReady){baseLvlReady=true;baseLvlValid=getBpSlotLevels(count,bx0D,bx1D,baseUncut,baseLBot,baseLTop);}
                                    if(baseLvlValid) {
                                        const double ehLo=ballLoD(ei->geomBall.h),ehHi=ballHiD(ei->geomBall.h);
                                        if(ballLoD(baseLBot)>ehHi){eMask=Column::Mask::Sky;res=true;}
                                        else if(ballHiD(baseLTop)<ehLo){eMask=Column::Mask::Ground;res=true;}
                                        else if(ballHiD(baseLBot)<ehLo&&ballLoD(baseLTop)>ehHi){res=true;}
                                    }
                                }
                                if(!res&&!baseUncut&&!extraSamePose[e]) {
                                    const Ball locB=ei->geomBall.horizon0Ball(ballFromBoundsD(bx0D,bx1D));
                                    if(locB.valid()) {
                                        const double locLo=ballLoD(locB),locHi=ballHiD(locB);
                                        if(bm.regTopD<=locLo){eMask=Column::Mask::Ground;res=true;}
                                        else if(bm.regBottomD>=locHi){eMask=Column::Mask::Sky;res=true;}
                                        else if(bm.regBottomD<locLo&&bm.regTopD>locHi){res=true;}
                                    }
                                }
                                if(!res) {
                                    auto& bmMut=slots[count];
                                    bool clipHandled=false;
                                    if(ensureBpSlotTan(count)) {
                                        const unsigned li=bmMut.lowerIdx,ti=bpSlotTopIdx[count];
                                        const L bx0L=static_cast<L>(bx0D),bx1L=static_cast<L>(bx1D);
                                        std::array<I,4> eRoots{},eStrips{};
                                        unsigned eRootCount=0u,eStripCount=0u;
                                        bool okB=ei->clippedRootsBallV5(bpBotTanB[li],bx0L,bx1L,eRoots,eRootCount);
                                        if(!okB){eRootCount=0u;okB=ei->clippedRootsV5(bmMut.tanBottom,bx0L,bx1L,eRoots,eRootCount);}
                                        bool okT=false;
                                        if(okB) {
                                            const unsigned ab=eRootCount;
                                            okT=ei->clippedRootsBallV5(bpTopTanB[ti],bx0L,bx1L,eRoots,eRootCount);
                                            if(!okT){eRootCount=ab;okT=ei->clippedRootsV5(bmMut.tanTop,bx0L,bx1L,eRoots,eRootCount);}
                                        }
                                        if(okB&&okT) {
                                            for(unsigned i=1u;i<eRootCount;++i)for(unsigned j=i;j>0u&&eRoots[j].lo<eRoots[j-1u].lo;--j)std::swap(eRoots[j],eRoots[j-1u]);
                                            for(unsigned idx=0u;idx<eRootCount;++idx) {
                                                if(eStripCount>0u&&eRoots[idx].lo<=eStrips[eStripCount-1u].hi)
                                                    eStrips[eStripCount-1u].hi=std::max(eStrips[eStripCount-1u].hi,eRoots[idx].hi);
                                                else eStrips[eStripCount++]=eRoots[idx];
                                            }
                                            if(eStripCount==0u) {
                                                const Ball xmB=ballTan(ballFromBoundsD(0.5*(bx0D+bx1D),0.5*(bx0D+bx1D)));
                                                if(xmB.valid()&&bpBotTanB[li].valid()&&bpTopTanB[ti].valid()) {
                                                    const Ball belowB=ei->geomBall.level(xmB,bpBotTanB[li]);
                                                    const Ball aboveB=ei->geomBall.level(xmB,bpTopTanB[ti]);
                                                    if(belowB.valid()&&aboveB.valid()) {
                                                        const double ehLo=ballLoD(ei->geomBall.h),ehHi=ballHiD(ei->geomBall.h);
                                                        if(ballHiD(aboveB)<ehLo){eMask=Column::Mask::Ground;res=true;}
                                                        else if(ballLoD(belowB)>ehHi){eMask=Column::Mask::Sky;res=true;}
                                                        else if(ballHiD(belowB)<ehLo&&ballLoD(aboveB)>ehHi){res=true;}
                                                    }
                                                }
                                                if(!res) {
                                                    const I xm=tanPointV5(.5L*bx0L+.5L*bx1L);
                                                    const I below=ei->geometry.level(xm,bmMut.tanBottom),above=ei->geometry.level(xm,bmMut.tanTop);
                                                    if(below.valid()&&above.valid()) {
                                                        if(above.hi<ei->geometry.h.lo){eMask=Column::Mask::Ground;res=true;}
                                                        else if(below.lo>ei->geometry.h.hi){eMask=Column::Mask::Sky;res=true;}
                                                        else if(below.hi<ei->geometry.h.lo&&above.lo>ei->geometry.h.hi){res=true;}
                                                    }
                                                }
                                                if(!res) {
                                                    const I local=ei->geometry.horizon0V5(I(bx0L,bx1L));
                                                    if(local.valid()) {
                                                        if(bmMut.regTop<=local.lo){eMask=Column::Mask::Ground;res=true;}
                                                        else if(bmMut.regBottom>=local.hi){eMask=Column::Mask::Sky;res=true;}
                                                        else if(bmMut.regBottom<local.lo&&bmMut.regTop>local.hi){res=true;}
                                                    }
                                                }
                                            }
                                            if(!res&&ensureHeightFor(count)) {
                                                const auto& baseLbClip=lowerBufs[bmMut.lowerIdx];
                                                const auto& baseHbClip=heightBufs[bmMut.heightIdx];
                                                if(ei->clippedFastColumnContractAvx2(col,bx0L,bx1L,bmMut.regBottom,bmMut.regTop,
                                                    bmMut.tanBottom,bmMut.tanTop,bpBotTanB[li],bpTopTanB[ti],
                                                    eStrips,eStripCount,baseRBegin,baseREnd,
                                                    baseLbClip.lowerV,baseLbClip.lowerE,baseHbClip.heightV,baseHbClip.heightE,
                                                    colWBase+(baseRBegin-wR0),extraDot[e],extraErr[e],nullptr)) {
                                                    clipHandled=true;
                                                } else {
                                                    const unsigned nClip=baseREnd-baseRBegin;
                                                    for(unsigned r=0u;r<nClip;++r) {
                                                        const unsigned row=baseRBegin+r;
                                                        clipRowList[r]=row;
                                                        scratch.clipLowerMid[row]={baseLbClip.lowerV[row],baseLbClip.lowerE[row]};
                                                    }
                                                    if(ei->clippedFastColumnV5(col,bx0L,bx1L,bmMut.regBottom,bmMut.regTop,
                                                        bmMut.tanBottom,bmMut.tanTop,eStrips,eStripCount,clipRowList,nClip,
                                                        scratch.clipLowerMid,baseHbClip.heightMid,colField,colError,nullptr,nullptr)) {
                                                        extraDot[e]+=dotProductAvx2(colField+baseRBegin,colWBase+(baseRBegin-wR0),nClip);
                                                        for(unsigned r=0u;r<nClip;++r) {
                                                            const double ev=colError[baseRBegin+r];
                                                            if(ev>extraErr[e])extraErr[e]=ev;
                                                        }
                                                        clipHandled=true;
                                                    }
                                                }
                                            }
                                        }
                                    }
                                    if(clipHandled)continue;
                                    if(!res){if(diagOn())gDiagConicV5.mbExtTopoFail.fetch_add(1u,std::memory_order_relaxed);extraActive[e]=false;continue;}
                                }
                            }
                        }
                        if(eMask==Column::Mask::Sky)continue;
                        anyExtraOnCol=true;
                        if(eMask==Column::Mask::Ground) {
                            extraColKind[e]=1u;
                        } else if(baseUncut&&eCol.uncut3Valid) {
                            extraColKind[e]=2u;
                        } else {
                            extraColKind[e]=3u;
                            needBaseCutMoments=true;
                        }
                    }
                }
            }
            if(tBpTopo0)gDiagConicV5.bpTopoUs.fetch_add(diagNowUs()-tBpTopo0,std::memory_order_relaxed);
            if(nUncut==0u&&nCut==0u&&!anyExtraOnCol)continue;

            // O(1) per-column dot(lowerV, w) cache shared across uncut3, cut3 and extraBanks.
            std::uint32_t lwValidMask=0u;
            unsigned lwR0[17],lwR1[17];
            double lwVal[17];
            const auto getLw=[&](unsigned li,unsigned r0,unsigned r1) noexcept -> double {
                if(r0>=r1)return 0.0;
                const std::uint32_t bit=1u<<li;
                if((lwValidMask&bit)&&lwR0[li]==r0&&lwR1[li]==r1)return lwVal[li];
                const double v=dotProductAvx2(lowerBufs[li].lowerV+r0,colWBase+(r0-wR0),r1-r0);
                if(!(lwValidMask&bit)){lwValidMask|=bit;lwR0[li]=r0;lwR1[li]=r1;lwVal[li]=v;}
                return v;
            };

            // Helper for degree-7 fallback on a single primary slot & column (AVX2 SoA accelerated).
            const double invNorm=1.0/normalizer;
            const auto fallbackDeg7=[&](unsigned s,L x0,L x1,unsigned rBegin,unsigned rEnd,bool uncutColumn) __attribute__((target("avx2,fma"))) -> bool {
                if(diagOn())gDiagConicV5.bpDeg7.fetch_add(1u,std::memory_order_relaxed);
                if(!ensure(col,7,nullptr))return false;
                auto& sm=slots[s];
                const auto& lb=lowerBufs[sm.lowerIdx];
                const double* wPtr=colWBase+(rBegin-wR0);
                const unsigned rCount=rEnd-rBegin;
                if(uncutColumn&&column.uncut7Valid) {
                    if(column.deg7SoaReady) {
                        double u7Bound=0.0;
                        const Mid m0=column.uncutMass7[0];
                        if(certifyUncut7FullScalar(column,lb.maxLowerV,lb.maxLowerE,u7Bound)) {
                            const double uValDot=dotProductAvx2(column.slab7->uncutVal7+rBegin,wPtr,rCount);
                            const unsigned rBot=lowerZeroCertified?std::clamp(lb.botActiveEnd,rBegin,rEnd):rEnd;
                            const double lw=getLw(sm.lowerIdx,rBegin,rBot);
                            sm.dotAcc+=(uValDot-m0.value*lw)*invNorm;
                            if(u7Bound>sm.maxErr)sm.maxErr=u7Bound;
                            return true;
                        }
                        const unsigned split=(column.uncutZeroAllOk7&&lowerZeroCertified)?std::clamp(lb.botActiveEnd,rBegin,rEnd):rEnd;
                        double localDot=0.0,localErr=sm.maxErr;
                        if(split>rBegin) {
                            if(!uncut7ContractAvx2(col,rBegin,split-rBegin,lb.lowerV,lb.lowerE,wPtr,localDot,localErr))return false;
                        }
                        if(rEnd>split) {
                            localDot+=dotProductAvx2(column.slab7->uncutZeroField7+split,colWBase+(split-wR0),rEnd-split);
                            if(column.uncutZeroMaxBound7>localErr)localErr=column.uncutZeroMaxBound7;
                        }
                        sm.dotAcc+=localDot;sm.maxErr=localErr;
                        return true;
                    }
                    const auto& s7Ref=*column.slab7;
                    const Mid m0=column.uncutMass7[0];
                    const double m0v=m0.value,m0e=m0.error,absM0=std::abs(m0v);
                    constexpr double ops=22.0,gamma=ops*depsilon/(1.0-ops*depsilon);
                    double localDot=0.0,localErr=sm.maxErr;
                    for(unsigned i=0;i<rCount;++i) {
                        const unsigned row=rBegin+i;
                        const double lv=lb.lowerV[row],le=lb.lowerE[row];
                        const double subProd=lv*m0v;
                        const double numerator=s7Ref.uncutVal7[row]-subProd;
                        const double absolute=s7Ref.uncutAbs7[row]+std::abs(subProd);
                        const double error=s7Ref.uncutErr7[row]+std::abs(lv)*m0e+absM0*le+le*m0e+gamma*absolute+ops*dtiny;
                        const double value=numerator/normalizer;
                        const double totalErr=error*invAreaHiD+depsilon*std::abs(value)+dtiny+s7Ref.rem8[row]+extraTailD;
                        const double clamped=std::clamp(value,0.0,1.0);
                        const double bound=upperPositiveD<384>(totalErr+std::abs(value-clamped));
                        if(!std::isfinite(value)||!std::isfinite(bound)||bound>fieldBudget)return false;
                        localDot+=clamped*wPtr[i];
                        if(bound>localErr)localErr=bound;
                    }
                    sm.dotAcc+=localDot;sm.maxErr=localErr;
                    return true;
                }
                std::array<Mid,8> stored7{};
                if(!fastMomentsDeg7DAvx2(static_cast<double>(x0),static_cast<double>(x1),column.pixelLow,column.pixelHigh,sigmaD,spB,column.offEdgeB,column.spanLim,&sm.edgeCache,stored7,&column.domPrims))
                    return false;
                if(column.deg7SoaReady) {
                    double c7Bound=0.0;
                    if(certifyCut7FullScalar(column,stored7,lb.maxLowerV,lb.maxLowerE,c7Bound)) {
                        const auto& slab=*column.slab;
                        const auto& slab7=*column.slab7;
                        double s0=0.0,s1=0.0,s2=0.0,s3=0.0,s4=0.0,s5=0.0,s6=0.0,s7=0.0;
                        const unsigned gEnd=std::min(rEnd,column.groundRowEnd);
                        if(gEnd>rBegin)s0=pitchD*sumWeightsAvx2(colWBase+(rBegin-wR0),gEnd-rBegin);
                        const unsigned hStart=std::max(rBegin,column.groundRowEnd);
                        const unsigned hEnd=std::min(rEnd,column.skyRowBegin);
                        if(hEnd>hStart) {
                            double h0=0.0,h1=0.0,h2=0.0,h3=0.0;
                            const double* hW=colWBase+(hStart-wR0);
                            const unsigned hN=hEnd-hStart;
                            dot4MomentsAvx2(slab.c0v+hStart,slab.c1v+hStart,slab.c2v+hStart,slab.c3v+hStart,hW,hN,h0,h1,h2,h3);
                            dot4MomentsAvx2(slab7.c4v+hStart,slab7.c5v+hStart,slab7.c6v+hStart,slab7.c7v+hStart,hW,hN,s4,s5,s6,s7);
                            s0+=h0;s1=h1;s2=h2;s3=h3;
                        }
                        const unsigned rBot=lowerZeroCertified?std::clamp(lb.botActiveEnd,rBegin,rEnd):rEnd;
                        const double lw=getLw(sm.lowerIdx,rBegin,rBot);
                        sm.dotAcc+=(stored7[0].value*(s0-lw)+stored7[1].value*s1+stored7[2].value*s2+stored7[3].value*s3+
                                    stored7[4].value*s4+stored7[5].value*s5+stored7[6].value*s6+stored7[7].value*s7)*invNorm;
                        if(c7Bound>sm.maxErr)sm.maxErr=c7Bound;
                        return true;
                    }
                    return sumV5Contract7Avx2(col,rBegin,rCount,stored7,lb.lowerV,lb.lowerE,wPtr,sm.dotAcc,sm.maxErr);
                }
                double localDot=0.0,localErr=sm.maxErr;
                for(unsigned i=0;i<rCount;++i) {
                    const unsigned row=rBegin+i;
                    double val=0,err=0;
                    if(!sumV5(row,col,7u,stored7,Mid{lb.lowerV[row],lb.lowerE[row]},val,err))return false;
                    localDot+=val*wPtr[i];
                    if(err>localErr)localErr=err;
                }
                sm.dotAcc+=localDot;sm.maxErr=localErr;
                return true;
            };
            unsigned nUncut7=0u,nCut7=0u;

            // 1. Batched Uncut3 for primary slots.
            if(nUncut>0u) {
                const auto& slab=*column.slab;
                double colUncutBound=0.0;
                const bool colAllCert=column.deg3SoaReady&&
                    certifyUncut3FullScalar(column,maxBatchLowerV,maxBatchLowerE,colUncutBound);
                unsigned fullSharedR0=wR0,fullSharedR1=wR1;
                bool anyFullUncut=false,anyNonFullUncut=false;
                for(unsigned ui=0u;ui<nUncut;++ui) {
                    auto& uw=uncutList[ui];
                    if(colAllCert) {
                        uw.fullCert=true;uw.fullBound=colUncutBound;
                    } else if(column.colDeg3MustFail(uw.rBegin,uw.effEnd)) {
                        const unsigned rEndOrig=std::min(slots[uw.s].activeRowEnd,wR1);
                        uncut7List[nUncut7++]={uw.s,uw.rBegin,rEndOrig,rEndOrig,uw.rBot,false,0.0};
                        uw.effEnd=uw.rBegin;
                        continue;
                    } else if(column.deg3SoaReady) {
                        const auto& lb=lowerBufs[slots[uw.s].lowerIdx];
                        uw.fullCert=certifyUncut3FullScalar(column,lb.maxLowerV,lb.maxLowerE,uw.fullBound);
                    }
                    if(uw.fullCert) {
                        anyFullUncut=true;
                        if(uw.rBegin>fullSharedR0)fullSharedR0=uw.rBegin;
                        if(uw.effEnd<fullSharedR1)fullSharedR1=uw.effEnd;
                    } else {
                        anyNonFullUncut=true;
                    }
                }
                if(anyFullUncut) {
                    const bool hasSharedFull=(fullSharedR1>fullSharedR0);
                    const double sharedUncutValDot=hasSharedFull
                        ?dotProductAvx2(slab.uncutVal3+fullSharedR0,colWBase+(fullSharedR0-wR0),fullSharedR1-fullSharedR0)
                        :0.0;
                    const double m0v=column.uncutMass3[0].value;
                    bool hasPrevU=false;
                    unsigned prevLi=0u,prevR0=0u,prevEff=0u,prevRBot=0u;
                    double prevContrib=0.0;
                    for(unsigned ui=0u;ui<nUncut;++ui) {
                        const auto& uw=uncutList[ui];
                        if(uw.rBegin>=uw.effEnd||!uw.fullCert)continue;
                        auto& sm=slots[uw.s];
                        if(hasPrevU&&sm.lowerIdx==prevLi&&uw.rBegin==prevR0&&uw.effEnd==prevEff&&uw.rBot==prevRBot) {
                            sm.dotAcc+=prevContrib;
                            if(uw.fullBound>sm.maxErr)sm.maxErr=uw.fullBound;
                            continue;
                        }
                        double uValDot=0.0;
                        if(hasSharedFull) {
                            uValDot=sharedUncutValDot;
                            if(fullSharedR0>uw.rBegin)
                                uValDot+=dotProductAvx2(slab.uncutVal3+uw.rBegin,colWBase+(uw.rBegin-wR0),fullSharedR0-uw.rBegin);
                            if(uw.effEnd>fullSharedR1)
                                uValDot+=dotProductAvx2(slab.uncutVal3+fullSharedR1,colWBase+(fullSharedR1-wR0),uw.effEnd-fullSharedR1);
                        } else {
                            uValDot=dotProductAvx2(slab.uncutVal3+uw.rBegin,colWBase+(uw.rBegin-wR0),uw.effEnd-uw.rBegin);
                        }
                        const double lw=getLw(sm.lowerIdx,uw.rBegin,uw.rBot);
                        const double contrib=(uValDot-m0v*lw)*invNorm;
                        hasPrevU=true;prevLi=sm.lowerIdx;prevR0=uw.rBegin;prevEff=uw.effEnd;prevRBot=uw.rBot;prevContrib=contrib;
                        sm.dotAcc+=contrib;
                        if(uw.fullBound>sm.maxErr)sm.maxErr=uw.fullBound;
                    }
                }
                if(anyNonFullUncut) {
                    unsigned sharedSplit=wR0,sharedEffEnd=wR1;
                    for(unsigned ui=0u;ui<nUncut;++ui) {
                        if(uncutList[ui].fullCert)continue;
                        if(uncutList[ui].split>sharedSplit)sharedSplit=uncutList[ui].split;
                        if(uncutList[ui].effEnd<sharedEffEnd)sharedEffEnd=uncutList[ui].effEnd;
                    }
                    const bool hasSharedZero=(sharedEffEnd>sharedSplit);
                    const double sharedZeroDot=hasSharedZero
                        ?dotProductAvx2(slab.uncutZeroField3+sharedSplit,colWBase+(sharedSplit-wR0),sharedEffEnd-sharedSplit)
                        :0.0;
                    struct UncutBotCache {
                        bool valid=false;
                        unsigned lowerIdx=0,rBegin=0,split=0;
                        double dot=0.0,err=0.0;
                    };
                    std::array<UncutBotCache,16> botCache{};
                    unsigned botCacheCount=0u;
                    for(unsigned ui=0u;ui<nUncut;++ui) {
                        const auto& uw=uncutList[ui];
                        if(uw.rBegin>=uw.effEnd||uw.fullCert)continue;
                        auto& sm=slots[uw.s];
                        double colDot=0.0,colErr=sm.maxErr;
                        bool ok3=true;
                        if(uw.split>uw.rBegin) {
                            bool hit=false;
                            for(unsigned ci=0u;ci<botCacheCount;++ci) {
                                if(botCache[ci].lowerIdx==sm.lowerIdx&&botCache[ci].rBegin==uw.rBegin&&botCache[ci].split==uw.split) {
                                    colDot+=botCache[ci].dot;
                                    if(botCache[ci].err>colErr)colErr=botCache[ci].err;
                                    hit=true;break;
                                }
                            }
                            if(!hit) {
                                const auto& lb=lowerBufs[sm.lowerIdx];
                                double bDot=0.0,bErr=0.0;
                                ok3=uncut3ContractAvx2(col,uw.rBegin,uw.split-uw.rBegin,lb.lowerV,lb.lowerE,colWBase+(uw.rBegin-wR0),bDot,bErr);
                                if(ok3) {
                                    colDot+=bDot;
                                    if(bErr>colErr)colErr=bErr;
                                    botCache[botCacheCount++]={true,sm.lowerIdx,uw.rBegin,uw.split,bDot,bErr};
                                }
                            }
                        }
                        if(!ok3) {
                            const unsigned rEndOrig=std::min(sm.activeRowEnd,wR1);
                            uncut7List[nUncut7++]={uw.s,uw.rBegin,rEndOrig,rEndOrig,uw.rBot,false,0.0};
                            continue;
                        }
                        if(uw.effEnd>uw.split) {
                            if(hasSharedZero&&uw.split<=sharedSplit&&uw.effEnd>=sharedEffEnd) {
                                colDot+=sharedZeroDot;
                                if(sharedSplit>uw.split)
                                    colDot+=dotProductAvx2(slab.uncutZeroField3+uw.split,colWBase+(uw.split-wR0),sharedSplit-uw.split);
                                if(uw.effEnd>sharedEffEnd)
                                    colDot+=dotProductAvx2(slab.uncutZeroField3+sharedEffEnd,colWBase+(sharedEffEnd-wR0),uw.effEnd-sharedEffEnd);
                            } else {
                                colDot+=dotProductAvx2(slab.uncutZeroField3+uw.split,colWBase+(uw.split-wR0),uw.effEnd-uw.split);
                            }
                            if(column.uncutZeroMaxBound>colErr)colErr=column.uncutZeroMaxBound;
                        }
                        sm.dotAcc+=colDot;
                        if(colErr>sm.maxErr)sm.maxErr=colErr;
                    }
                }
            }

            // 2. Deduplicate Cut regions across primary + extraBanks, and provide lazy 4-wide deg3 & deg7 moments.
            unsigned baseCutUniqIdx=0xFFFFFFFFu;
            double uniqX0[17]{},uniqX1[17]{};
            unsigned uniqRepSlot[17]{};
            unsigned nUniq=0u;
            bool bpCut3Ready=false,bpCut7Ready=false;
            Mid bpMaxMass7[8]{};
            double bpUniqMom4[17]{};
            double bpMaxMom4=0.0;
            const ColumnDomPrims* sharedDomPtr=(sharedGeom&&col<sharedGeom->cols.size()&&sharedGeom->cols[col].domPrims.valid)
                ?&sharedGeom->cols[col].domPrims:nullptr;
            if(nCut>0u||needBaseCutMoments) {
                for(unsigned ki=0u;ki<nCut;++ki) {
                    const double x0d=cutList[ki].x0D,x1d=cutList[ki].x1D;
                    unsigned found=nUniq;
                    for(unsigned u=0u;u<nUniq;++u) {
                        if(uniqX0[u]==x0d&&uniqX1[u]==x1d){found=u;break;}
                    }
                    if(found==nUniq) {
                        uniqX0[nUniq]=x0d;uniqX1[nUniq]=x1d;uniqRepSlot[nUniq]=cutList[ki].s;
                        ++nUniq;
                    }
                    cutList[ki].uniqIdx=found;
                }
                if(needBaseCutMoments) {
                    unsigned found=nUniq;
                    for(unsigned u=0u;u<nUniq;++u) {
                        if(uniqX0[u]==bx0D&&uniqX1[u]==bx1D){found=u;break;}
                    }
                    if(found==nUniq) {
                        uniqX0[nUniq]=bx0D;uniqX1[nUniq]=bx1D;uniqRepSlot[nUniq]=count;
                        ++nUniq;
                    }
                    baseCutUniqIdx=found;
                }
            }
            const auto ensureBpCut3=[&]() __attribute__((target("avx2,fma"))) -> bool {
                if(bpCut3Ready)return true;
                if(nUniq==0u)return false;
                const std::uint64_t pixBits0=gaussianBitsV5(column.pixelLow);
                const std::uint64_t pixBits1=gaussianBitsV5(column.pixelHigh);
                const ColumnDomPrims* domPtr=sharedDomPtr?sharedDomPtr:((ensuredCol&&column.domPrims.valid)?&column.domPrims:extraDomPrims);
                const bool domValid=(domPtr!=nullptr);
                for(unsigned u0=0u;u0<nUniq;u0+=4u) {
                    const unsigned gLen=std::min(4u,nUniq-u0);
                    Ball4Avx2 loP[2][4],hiP[2][4];
                    for(unsigned side=0u;side<2u;++side) {
                        const double domEdgeD=side?xDomHiD:xDomLoD;
                        for(unsigned edge=0u;edge<2u;++edge) {
                            Ball4Avx2* outP=side?hiP[edge]:loP[edge];
                            const double pixelVal=edge?column.pixelHigh:column.pixelLow;
                            const std::uint64_t pBits=edge?pixBits1:pixBits0;
                            bool allDom=true,allCache=(edge==0u),allEval=true;
                            bool laneDom[4]{},laneCache[4]{};
                            alignas(32) double bArr[4];
                            for(unsigned k=0u;k<gLen;++k) {
                                const unsigned u=u0+k;
                                const double bv=side?uniqX1[u]:uniqX0[u];
                                bArr[k]=bv;
                                const bool isD=domValid&&(bv==domEdgeD);
                                laneDom[k]=isD;if(!isD)allDom=false;
                                bool isC=false;
                                if(edge==0u&&!isD) {
                                    const auto& cs=side?slots[uniqRepSlot[u]].edgeCache.s1:slots[uniqRepSlot[u]].edgeCache.s0;
                                    isC=cs.valid&&cs.degree>=3u&&cs.bound==bv&&cs.pixelBits==pBits;
                                }
                                laneCache[k]=isC;if(!isC)allCache=false;
                                if(isD||isC)allEval=false;
                            }
                            if(allDom) {
                                const Ball* dp=side?domPtr->hiPrims3[edge]:domPtr->loPrims3[edge];
                                for(unsigned m=0u;m<4u;++m)
                                    outP[m]={_mm256_set1_pd(dp[m].value),_mm256_set1_pd(dp[m].radius)};
                                continue;
                            }
                            if(allCache) {
                                alignas(32) double pv[4][4],pr[4][4];
                                for(unsigned k=0u;k<gLen;++k) {
                                    const auto& cs=side?slots[uniqRepSlot[u0+k]].edgeCache.s1:slots[uniqRepSlot[u0+k]].edgeCache.s0;
                                    for(unsigned m=0u;m<4u;++m){pv[m][k]=cs.prims[m].value;pr[m][k]=cs.prims[m].radius;}
                                }
                                for(unsigned k=gLen;k<4u;++k)
                                    for(unsigned m=0u;m<4u;++m){pv[m][k]=pv[m][0];pr[m][k]=pr[m][0];}
                                for(unsigned m=0u;m<4u;++m)
                                    outP[m]={_mm256_load_pd(pv[m]),_mm256_load_pd(pr[m])};
                                continue;
                            }
                            if(allEval) {
                                for(unsigned k=gLen;k<4u;++k)bArr[k]=bArr[0];
                                const Ball4Avx2 z4=b4Mul(b4Sub({_mm256_set1_pd(pixelVal),vZero},{_mm256_load_pd(bArr),vZero}),invSigmaB4);
                                alignas(32) double zv[4],zr[4],x4[4],r4[4],qv[4],qr[4],pv[4],pr[4];
                                _mm256_store_pd(zv,z4.v);_mm256_store_pd(zr,z4.r);
                                bool sameCell=(gLen>=2u);
                                unsigned cell0=48u;
                                if(sameCell) {
                                    for(unsigned k=0u;k<gLen;++k) {
                                        const double ax=std::abs(zv[k]);
                                        if(!std::isfinite(zv[k])||!std::isfinite(zr[k])||!(zr[k]>=0.0)||ax>=12.0){sameCell=false;}
                                        else {
                                            const unsigned cIdx=std::min(47u,static_cast<unsigned>(ax*4.0));
                                            if(k==0u)cell0=cIdx;else if(cIdx!=cell0)sameCell=false;
                                            x4[k]=ax;r4[k]=zr[k];
                                        }
                                    }
                                }
                                if(sameCell) {
                                    for(unsigned k=gLen;k<4u;++k){x4[k]=x4[0];r4[k]=r4[0];}
                                    evalNormalPair4SameCellAvx2(cellsTbl[cell0],x4,r4,qv,qr,pv,pr);
                                } else {
                                    for(unsigned k=0u;k<gLen;++k) {
                                        Ball t,d;
                                        fastNormalPairAvx2({zv[k],zr[k]},t,d);
                                        qv[k]=t.value;qr[k]=t.radius;pv[k]=d.value;pr[k]=d.radius;
                                    }
                                    for(unsigned k=gLen;k<4u;++k){qv[k]=qv[0];qr[k]=qr[0];pv[k]=pv[0];pr[k]=pr[0];}
                                }
                                prims3FromPair4Avx2(z4,{_mm256_load_pd(qv),_mm256_load_pd(qr)},
                                    {_mm256_load_pd(pv),_mm256_load_pd(pr)},inv3B4,outP[0],outP[1],outP[2],outP[3]);
                                if(edge==1u) {
                                    alignas(32) double sv[4][4],sr[4][4];
                                    for(unsigned m=0u;m<4u;++m){_mm256_store_pd(sv[m],outP[m].v);_mm256_store_pd(sr[m],outP[m].r);}
                                    for(unsigned k=0u;k<gLen;++k) {
                                        auto& cs=side?slots[uniqRepSlot[u0+k]].edgeCache.s1:slots[uniqRepSlot[u0+k]].edgeCache.s0;
                                        cs.valid=true;cs.bound=bArr[k];cs.pixelBits=pBits;cs.degree=3u;
                                        for(unsigned m=0u;m<4u;++m)cs.prims[m]={sv[m][k],sr[m][k]};
                                    }
                                }
                                continue;
                            }
                            alignas(32) double pv[4][4],pr[4][4];
                            const Ball* dp=domValid?(side?domPtr->hiPrims3[edge]:domPtr->loPrims3[edge]):nullptr;
                            unsigned evalIdx[4]{};unsigned evalCount=0u;
                            for(unsigned k=0u;k<gLen;++k) {
                                if(laneDom[k]) {
                                    for(unsigned m=0u;m<4u;++m){pv[m][k]=dp[m].value;pr[m][k]=dp[m].radius;}
                                } else if(laneCache[k]) {
                                    const auto& cs=side?slots[uniqRepSlot[u0+k]].edgeCache.s1:slots[uniqRepSlot[u0+k]].edgeCache.s0;
                                    for(unsigned m=0u;m<4u;++m){pv[m][k]=cs.prims[m].value;pr[m][k]=cs.prims[m].radius;}
                                } else {
                                    evalIdx[evalCount++]=k;
                                }
                            }
                            if(evalCount>=2u) {
                                alignas(32) double eArr[4];
                                for(unsigned j=0u;j<evalCount;++j)eArr[j]=bArr[evalIdx[j]];
                                for(unsigned j=evalCount;j<4u;++j)eArr[j]=eArr[0];
                                const Ball4Avx2 z4=b4Mul(b4Sub({_mm256_set1_pd(pixelVal),vZero},{_mm256_load_pd(eArr),vZero}),invSigmaB4);
                                alignas(32) double zv[4],zr[4],x4[4],r4[4],qv[4],qr[4],dv[4],dr[4];
                                _mm256_store_pd(zv,z4.v);_mm256_store_pd(zr,z4.r);
                                bool sameCell=true;unsigned cell0=48u;
                                for(unsigned j=0u;j<evalCount;++j) {
                                    const double ax=std::abs(zv[j]);
                                    if(!std::isfinite(zv[j])||!std::isfinite(zr[j])||!(zr[j]>=0.0)||ax>=12.0)sameCell=false;
                                    else {
                                        const unsigned cIdx=std::min(47u,static_cast<unsigned>(ax*4.0));
                                        if(j==0u)cell0=cIdx;else if(cIdx!=cell0)sameCell=false;
                                        x4[j]=ax;r4[j]=zr[j];
                                    }
                                }
                                if(sameCell) {
                                    for(unsigned j=evalCount;j<4u;++j){x4[j]=x4[0];r4[j]=r4[0];}
                                    evalNormalPair4SameCellAvx2(cellsTbl[cell0],x4,r4,qv,qr,dv,dr);
                                } else {
                                    for(unsigned j=0u;j<evalCount;++j) {
                                        Ball t,d;fastNormalPairAvx2({zv[j],zr[j]},t,d);
                                        qv[j]=t.value;qr[j]=t.radius;dv[j]=d.value;dr[j]=d.radius;
                                    }
                                    for(unsigned j=evalCount;j<4u;++j){qv[j]=qv[0];qr[j]=qr[0];dv[j]=dv[0];dr[j]=dr[0];}
                                }
                                Ball4Avx2 ep[4];
                                prims3FromPair4Avx2(z4,{_mm256_load_pd(qv),_mm256_load_pd(qr)},
                                    {_mm256_load_pd(dv),_mm256_load_pd(dr)},inv3B4,ep[0],ep[1],ep[2],ep[3]);
                                alignas(32) double sv[4][4],sr[4][4];
                                for(unsigned m=0u;m<4u;++m){_mm256_store_pd(sv[m],ep[m].v);_mm256_store_pd(sr[m],ep[m].r);}
                                for(unsigned j=0u;j<evalCount;++j) {
                                    const unsigned k=evalIdx[j];
                                    for(unsigned m=0u;m<4u;++m){pv[m][k]=sv[m][j];pr[m][k]=sr[m][j];}
                                    if(edge==1u) {
                                        auto& cs=side?slots[uniqRepSlot[u0+k]].edgeCache.s1:slots[uniqRepSlot[u0+k]].edgeCache.s0;
                                        cs.valid=true;cs.bound=bArr[k];cs.pixelBits=pBits;cs.degree=3u;
                                        for(unsigned m=0u;m<4u;++m)cs.prims[m]={sv[m][j],sr[m][j]};
                                    }
                                }
                            } else if(evalCount==1u) {
                                const unsigned k=evalIdx[0];
                                Ball tp[4];
                                evalMomentPrims3Avx2(pixelVal,Ball(bArr[k]),sigmaD,tp[0],tp[1],tp[2],tp[3]);
                                for(unsigned m=0u;m<4u;++m){pv[m][k]=tp[m].value;pr[m][k]=tp[m].radius;}
                                if(edge==1u) {
                                    auto& cs=side?slots[uniqRepSlot[u0+k]].edgeCache.s1:slots[uniqRepSlot[u0+k]].edgeCache.s0;
                                    cs.valid=true;cs.bound=bArr[k];cs.pixelBits=pBits;cs.degree=3u;
                                    for(unsigned m=0u;m<4u;++m)cs.prims[m]=tp[m];
                                }
                            }
                            for(unsigned k=gLen;k<4u;++k)
                                for(unsigned m=0u;m<4u;++m){pv[m][k]=pv[m][0];pr[m][k]=pr[m][0];}
                            for(unsigned m=0u;m<4u;++m)
                                outP[m]={_mm256_load_pd(pv[m]),_mm256_load_pd(pr[m])};
                        }
                    }
                    std::array<Mid,4>* outPtrs[4]{};
                    for(unsigned k=0u;k<gLen;++k)outPtrs[k]=&uniqStored[u0+k];
                    if(!combineMomentsDeg3_4Avx2(sigmaD,sp1B,sp2B,sp3B,
                        column.dxEdgeB,column.off2EdgeB,column.off3EdgeB,
                        column.spanLim,gLen,loP,hiP,outPtrs))
                        return false;
                }
                bpMaxMom4=0.0;
                for(unsigned u=0u;u<nUniq;++u) {
                    bpUniqMom4[u]=cutMom4Upper(column,uniqX0[u],uniqX1[u],uniqStored[u][0],uniqStored[u][2]);
                    if(bpUniqMom4[u]>bpMaxMom4)bpMaxMom4=bpUniqMom4[u];
                }
                bpCut3Ready=true;
                return true;
            };
            const auto ensureBpCut7=[&]() __attribute__((target("avx2,fma"))) -> bool {
                if(bpCut7Ready)return true;
                if(nUniq==0u)return false;
                const auto tMom0=diagOn()?diagNowUs():0ull;
                struct MomG { std::uint64_t t; ~MomG(){ if(t)gDiagConicV5.bpCutMomUs.fetch_add(diagNowUs()-t,std::memory_order_relaxed); } } momG{tMom0};
                const std::uint64_t pixBits0=gaussianBitsV5(column.pixelLow);
                const std::uint64_t pixBits1=gaussianBitsV5(column.pixelHigh);
                const ColumnDomPrims* domPtr=sharedDomPtr?sharedDomPtr:((ensuredCol&&column.domPrims.valid7)?&column.domPrims:extraDomPrims);
                const bool domValid7=(domPtr&&domPtr->valid7);
                BpPrevEdge7 nextEdge7[2]{};
                nextEdge7[0].pixBits=pixBits1;nextEdge7[1].pixBits=pixBits1;
                for(unsigned u0=0u;u0<nUniq;u0+=4u) {
                    const unsigned gLen=std::min(4u,nUniq-u0);
                    Ball4Avx2 loP[2][8],hiP[2][8];
                    for(unsigned side=0u;side<2u;++side) {
                        const double domEdgeD=side?xDomHiD:xDomLoD;
                        const auto& pCache=bpPrevEdge7[side];
                        const bool pCachePixOk=(pCache.count>0u&&pCache.pixBits==pixBits0);
                        auto& nCache=nextEdge7[side];
                        for(unsigned edge=0u;edge<2u;++edge) {
                            Ball4Avx2* outP=side?hiP[edge]:loP[edge];
                            const double pixelVal=edge?column.pixelHigh:column.pixelLow;
                            const std::uint64_t pBits=edge?pixBits1:pixBits0;
                            bool allDom=true,allCache=(edge==0u),allEval=true;
                            bool laneDom[4]{},laneCache[4]{};
                            const Ball* laneCachePtr[4]{};
                            alignas(32) double bArr[4];
                            for(unsigned k=0u;k<gLen;++k) {
                                const unsigned u=u0+k;
                                const double bv=side?uniqX1[u]:uniqX0[u];
                                bArr[k]=bv;
                                const bool isD=domValid7&&(bv==domEdgeD);
                                laneDom[k]=isD;if(!isD)allDom=false;
                                bool isC=false;
                                if(edge==0u&&!isD) {
                                    if(pCachePixOk) {
                                        for(unsigned ci=0u;ci<pCache.count;++ci) {
                                            if(pCache.bound[ci]==bv){isC=true;laneCachePtr[k]=pCache.prims[ci];break;}
                                        }
                                    }
                                    if(!isC) {
                                        const auto& cs=side?slots[uniqRepSlot[u]].edgeCache.s1:slots[uniqRepSlot[u]].edgeCache.s0;
                                        if(cs.valid&&cs.degree>=7u&&cs.bound==bv&&cs.pixelBits==pBits){isC=true;laneCachePtr[k]=cs.prims.data();}
                                    }
                                }
                                laneCache[k]=isC;if(!isC)allCache=false;
                                if(isD||isC)allEval=false;
                            }
                            if(allDom) {
                                const Ball* dp=side?domPtr->hiPrims7[edge]:domPtr->loPrims7[edge];
                                for(unsigned m=0u;m<8u;++m)
                                    outP[m]={_mm256_set1_pd(dp[m].value),_mm256_set1_pd(dp[m].radius)};
                                continue;
                            }
                            if(allCache) {
                                alignas(32) double pv[8][4],pr[8][4];
                                for(unsigned k=0u;k<gLen;++k) {
                                    const Ball* cp=laneCachePtr[k];
                                    for(unsigned m=0u;m<8u;++m){pv[m][k]=cp[m].value;pr[m][k]=cp[m].radius;}
                                }
                                for(unsigned k=gLen;k<4u;++k)
                                    for(unsigned m=0u;m<8u;++m){pv[m][k]=pv[m][0];pr[m][k]=pr[m][0];}
                                for(unsigned m=0u;m<8u;++m)
                                    outP[m]={_mm256_load_pd(pv[m]),_mm256_load_pd(pr[m])};
                                continue;
                            }
                            if(allEval) {
                                for(unsigned k=gLen;k<4u;++k)bArr[k]=bArr[0];
                                const Ball4Avx2 z4=b4Mul(b4Sub({_mm256_set1_pd(pixelVal),vZero},{_mm256_load_pd(bArr),vZero}),invSigmaB4);
                                alignas(32) double zv[4],zr[4],x4[4],r4[4],qv[4],qr[4],pv[4],pr[4];
                                _mm256_store_pd(zv,z4.v);_mm256_store_pd(zr,z4.r);
                                bool sameCell=(gLen>=2u);unsigned cell0=48u;
                                if(sameCell) {
                                    for(unsigned k=0u;k<gLen;++k) {
                                        const double ax=std::abs(zv[k]);
                                        if(!std::isfinite(zv[k])||!std::isfinite(zr[k])||!(zr[k]>=0.0)||ax>=12.0)sameCell=false;
                                        else {
                                            const unsigned cIdx=std::min(47u,static_cast<unsigned>(ax*4.0));
                                            if(k==0u)cell0=cIdx;else if(cIdx!=cell0)sameCell=false;
                                            x4[k]=ax;r4[k]=zr[k];
                                        }
                                    }
                                }
                                if(sameCell) {
                                    for(unsigned k=gLen;k<4u;++k){x4[k]=x4[0];r4[k]=r4[0];}
                                    evalNormalPair4SameCellAvx2(cellsTbl[cell0],x4,r4,qv,qr,pv,pr);
                                } else {
                                    for(unsigned k=0u;k<gLen;++k) {
                                        Ball t,d;fastNormalPairAvx2({zv[k],zr[k]},t,d);
                                        qv[k]=t.value;qr[k]=t.radius;pv[k]=d.value;pr[k]=d.radius;
                                    }
                                    for(unsigned k=gLen;k<4u;++k){qv[k]=qv[0];qr[k]=qr[0];pv[k]=pv[0];pr[k]=pr[0];}
                                }
                                prims7FromPair4Avx2(z4,{_mm256_load_pd(qv),_mm256_load_pd(qr)},
                                    {_mm256_load_pd(pv),_mm256_load_pd(pr)},invK4,outP);
                                if(edge==1u) {
                                    alignas(32) double sv[8][4],sr[8][4];
                                    for(unsigned m=0u;m<8u;++m){_mm256_store_pd(sv[m],outP[m].v);_mm256_store_pd(sr[m],outP[m].r);}
                                    for(unsigned k=0u;k<gLen;++k) {
                                        if(nCache.count<17u) {
                                            const unsigned ci=nCache.count++;
                                            nCache.bound[ci]=bArr[k];
                                            for(unsigned m=0u;m<8u;++m)nCache.prims[ci][m]={sv[m][k],sr[m][k]};
                                        }
                                        auto& cs=side?slots[uniqRepSlot[u0+k]].edgeCache.s1:slots[uniqRepSlot[u0+k]].edgeCache.s0;
                                        cs.valid=true;cs.bound=bArr[k];cs.pixelBits=pBits;cs.degree=7u;
                                        for(unsigned m=0u;m<8u;++m)cs.prims[m]={sv[m][k],sr[m][k]};
                                    }
                                }
                                continue;
                            }
                            alignas(32) double pv[8][4],pr[8][4];
                            const Ball* dp=domValid7?(side?domPtr->hiPrims7[edge]:domPtr->loPrims7[edge]):nullptr;
                            unsigned evalIdx[4]{};unsigned evalCount=0u;
                            for(unsigned k=0u;k<gLen;++k) {
                                if(laneDom[k]) {
                                    for(unsigned m=0u;m<8u;++m){pv[m][k]=dp[m].value;pr[m][k]=dp[m].radius;}
                                } else if(laneCache[k]) {
                                    const Ball* cp=laneCachePtr[k];
                                    for(unsigned m=0u;m<8u;++m){pv[m][k]=cp[m].value;pr[m][k]=cp[m].radius;}
                                } else {
                                    evalIdx[evalCount++]=k;
                                }
                            }
                            if(evalCount>=2u) {
                                alignas(32) double eArr[4];
                                for(unsigned j=0u;j<evalCount;++j)eArr[j]=bArr[evalIdx[j]];
                                for(unsigned j=evalCount;j<4u;++j)eArr[j]=eArr[0];
                                const Ball4Avx2 z4=b4Mul(b4Sub({_mm256_set1_pd(pixelVal),vZero},{_mm256_load_pd(eArr),vZero}),invSigmaB4);
                                alignas(32) double zv[4],zr[4],x4[4],r4[4],qv[4],qr[4],dv[4],dr[4];
                                _mm256_store_pd(zv,z4.v);_mm256_store_pd(zr,z4.r);
                                bool sameCell=true;unsigned cell0=48u;
                                for(unsigned j=0u;j<evalCount;++j) {
                                    const double ax=std::abs(zv[j]);
                                    if(!std::isfinite(zv[j])||!std::isfinite(zr[j])||!(zr[j]>=0.0)||ax>=12.0)sameCell=false;
                                    else {
                                        const unsigned cIdx=std::min(47u,static_cast<unsigned>(ax*4.0));
                                        if(j==0u)cell0=cIdx;else if(cIdx!=cell0)sameCell=false;
                                        x4[j]=ax;r4[j]=zr[j];
                                    }
                                }
                                if(sameCell) {
                                    for(unsigned j=evalCount;j<4u;++j){x4[j]=x4[0];r4[j]=r4[0];}
                                    evalNormalPair4SameCellAvx2(cellsTbl[cell0],x4,r4,qv,qr,dv,dr);
                                } else {
                                    for(unsigned j=0u;j<evalCount;++j) {
                                        Ball t,d;fastNormalPairAvx2({zv[j],zr[j]},t,d);
                                        qv[j]=t.value;qr[j]=t.radius;dv[j]=d.value;dr[j]=d.radius;
                                    }
                                    for(unsigned j=evalCount;j<4u;++j){qv[j]=qv[0];qr[j]=qr[0];dv[j]=dv[0];dr[j]=dr[0];}
                                }
                                Ball4Avx2 ep[8];
                                prims7FromPair4Avx2(z4,{_mm256_load_pd(qv),_mm256_load_pd(qr)},
                                    {_mm256_load_pd(dv),_mm256_load_pd(dr)},invK4,ep);
                                alignas(32) double sv[8][4],sr[8][4];
                                for(unsigned m=0u;m<8u;++m){_mm256_store_pd(sv[m],ep[m].v);_mm256_store_pd(sr[m],ep[m].r);}
                                for(unsigned j=0u;j<evalCount;++j) {
                                    const unsigned k=evalIdx[j];
                                    for(unsigned m=0u;m<8u;++m){pv[m][k]=sv[m][j];pr[m][k]=sr[m][j];}
                                    if(edge==1u) {
                                        if(nCache.count<17u) {
                                            const unsigned ci=nCache.count++;
                                            nCache.bound[ci]=bArr[k];
                                            for(unsigned m=0u;m<8u;++m)nCache.prims[ci][m]={sv[m][j],sr[m][j]};
                                        }
                                        auto& cs=side?slots[uniqRepSlot[u0+k]].edgeCache.s1:slots[uniqRepSlot[u0+k]].edgeCache.s0;
                                        cs.valid=true;cs.bound=bArr[k];cs.pixelBits=pBits;cs.degree=7u;
                                        for(unsigned m=0u;m<8u;++m)cs.prims[m]={sv[m][j],sr[m][j]};
                                    }
                                }
                            } else if(evalCount==1u) {
                                const unsigned k=evalIdx[0];
                                Ball tp[8];
                                evalMomentPrims7Avx2(pixelVal,Ball(bArr[k]),sigmaD,tp);
                                for(unsigned m=0u;m<8u;++m){pv[m][k]=tp[m].value;pr[m][k]=tp[m].radius;}
                                if(edge==1u) {
                                    if(nCache.count<17u) {
                                        const unsigned ci=nCache.count++;
                                        nCache.bound[ci]=bArr[k];
                                        for(unsigned m=0u;m<8u;++m)nCache.prims[ci][m]=tp[m];
                                    }
                                    auto& cs=side?slots[uniqRepSlot[u0+k]].edgeCache.s1:slots[uniqRepSlot[u0+k]].edgeCache.s0;
                                    cs.valid=true;cs.bound=bArr[k];cs.pixelBits=pBits;cs.degree=7u;
                                    for(unsigned m=0u;m<8u;++m)cs.prims[m]=tp[m];
                                }
                            }
                            for(unsigned k=gLen;k<4u;++k)
                                for(unsigned m=0u;m<8u;++m){pv[m][k]=pv[m][0];pr[m][k]=pr[m][0];}
                            for(unsigned m=0u;m<8u;++m)
                                outP[m]={_mm256_load_pd(pv[m]),_mm256_load_pd(pr[m])};
                        }
                    }
                    std::array<Mid,8>* outPtrs[4]{};
                    for(unsigned k=0u;k<gLen;++k)outPtrs[k]=&uniqStored7[u0+k];
                    if(!combineMomentsDeg7_4Avx2(sigmaD,spB,column.offEdgeB,column.spanLim,gLen,loP,hiP,outPtrs))
                        return false;
                }
                if(nextEdge7[0].count>0u)bpPrevEdge7[0]=nextEdge7[0];
                if(nextEdge7[1].count>0u)bpPrevEdge7[1]=nextEdge7[1];
                for(unsigned u=0u;u<nUniq;++u) {
                    for(unsigned m=0u;m<8u;++m) {
                        const double av=std::abs(uniqStored7[u][m].value);
                        if(av>bpMaxMass7[m].value)bpMaxMass7[m].value=av;
                        if(uniqStored7[u][m].error>bpMaxMass7[m].error)bpMaxMass7[m].error=uniqStored7[u][m].error;
                    }
                    if(!bpCut3Ready) {
                        for(unsigned m=0u;m<4u;++m)uniqStored[u][m]=uniqStored7[u][m];
                        bpUniqMom4[u]=cutMom4Upper(column,uniqX0[u],uniqX1[u],uniqStored[u][0],uniqStored[u][2]);
                        if(bpUniqMom4[u]>bpMaxMom4)bpMaxMom4=bpUniqMom4[u];
                    }
                }
                bpCut7Ready=true;
                bpCut3Ready=true;
                return true;
            };

            // 3. Primary Cut3 contraction (certifying narrow/far-tail cut intervals at deg-3 via cutRem4Upper).
            if(nCut>0u) {
                unsigned nCut3=0u;
                for(unsigned ki=0u;ki<nCut;++ki) {
                    auto& cw=cutList[ki];
                    if(!cutIntervalMayCertifyDeg3(column,cw.x0D,cw.x1D,cw.rBegin,cw.rEnd)) {
                        cut7List[nCut7++]=cw;
                    } else {
                        if(nCut3!=ki)cutList[nCut3]=cw;
                        ++nCut3;
                    }
                }
                nCut=nCut3;
            }
            if(nCut>0u) {
                const auto tBpC30=diagOn()?diagNowUs():0ull;
                struct C3G { std::uint64_t t; ~C3G(){ if(t)gDiagConicV5.bpCut3Us.fetch_add(diagNowUs()-t,std::memory_order_relaxed); } } c3g{tBpC30};
                bool preferBpDeg7=(nCut7>0u);
                if(!preferBpDeg7&&anyExtraOnCol) {
                    for(unsigned e=0u;e<extraCount;++e) {
                        if(extraColKind[e]==3u&&extraActive[e]&&!extraImpls[e]->cutIntervalMayCertifyDeg3(extraImpls[e]->columns[col],bx0D,bx1D,baseRBegin,baseREnd)) {
                            preferBpDeg7=true;break;
                        }
                    }
                }
                if(preferBpDeg7) {
                    if(!ensureBpCut7())return false;
                } else if(!ensureBpCut3())return false;
                {
                    const auto& slab=*column.slab;
                    double colCutBound=0.0;
                    bool colCutAllCert=false;
                    if(column.deg3SoaReady) {
                        Mid maxMass[4]{{0.0,0.0},{0.0,0.0},{0.0,0.0},{0.0,0.0}};
                        for(unsigned u=0u;u<nUniq;++u) {
                            for(unsigned m=0u;m<4u;++m) {
                                const double av=std::abs(uniqStored[u][m].value);
                                if(av>maxMass[m].value)maxMass[m].value=av;
                                if(uniqStored[u][m].error>maxMass[m].error)maxMass[m].error=uniqStored[u][m].error;
                            }
                        }
                        const double maxCutRem4=cutRem4FromMom4(column,bpMaxMom4);
                        colCutAllCert=certifyCut3FullScalarWithRem(column,maxMass,maxBatchLowerV,maxBatchLowerE,maxCutRem4,colCutBound);
                    }
                    unsigned fullSharedR0=wR0,fullSharedR1=wR1;
                    bool anyFullCut=false,anyFallbackCut=false;
                    unsigned sharedBot=wR0,sharedEffEnd=wR1;
                    bool anyHorCert=false;
                    for(unsigned ki=0u;ki<nCut;++ki) {
                        auto& cw=cutList[ki];
                        auto& sm=slots[cw.s];
                        const auto& st=uniqStored[cw.uniqIdx];
                        const auto& lb=lowerBufs[sm.lowerIdx];
                        unsigned effEnd=cw.rEnd;
                        if(column.skyZeroOk&&lowerZeroCertified&&effEnd>column.skyRowBegin&&effEnd>lb.botActiveEnd&&
                           std::abs(st[0].value)<=pitchD+1e-6&&st[0].error<=1e-6) {
                            effEnd=std::min(effEnd,std::max(lb.botActiveEnd,column.skyRowBegin));
                            if(column.skyZeroBound>sm.maxErr)sm.maxErr=column.skyZeroBound;
                        }
                        cw.effEnd=effEnd;
                        cw.rBotEnd=lowerZeroCertified?std::clamp(lb.botActiveEnd,cw.rBegin,effEnd):effEnd;
                        if(cw.rBegin<effEnd) {
                            if(colCutAllCert) {
                                cw.fullCert=true;cw.fullBound=colCutBound;
                            } else if(column.deg3SoaReady) {
                                const double r4=cutRem4FromMom4(column,bpUniqMom4[cw.uniqIdx]);
                                cw.fullCert=certifyCut3FullScalarWithRem(column,st.data(),lb.maxLowerV,lb.maxLowerE,r4,cw.fullBound);
                            }
                            if(cw.fullCert) {
                                anyFullCut=true;
                                if(cw.rBegin>fullSharedR0)fullSharedR0=cw.rBegin;
                                if(effEnd<fullSharedR1)fullSharedR1=effEnd;
                            } else if(column.colDeg3MustFail(cw.rBegin,effEnd)||(column.deg7SoaReady&&bpCut7Ready)) {
                                cut7List[nCut7++]=cw;
                                cw.effEnd=cw.rBegin;
                            } else {
                                anyFallbackCut=true;
                                if(cw.rBotEnd>sharedBot)sharedBot=cw.rBotEnd;
                                if(effEnd<sharedEffEnd)sharedEffEnd=effEnd;
                                if(std::min(effEnd,column.groundRowEnd)>cw.rBotEnd) {
                                    cw.gndCert=certifyCut3GroundScalar(column,st[0],lowerZeroErr,cw.gndClamped,cw.gndBound);
                                }
                                if(effEnd>std::max(cw.rBotEnd,column.groundRowEnd)&&column.deg3SoaReady) {
                                    cw.horCert=certifyCut3HorizonScalar(column,st.data(),lowerZeroErr,cw.horBound);
                                    if(cw.horCert)anyHorCert=true;
                                }
                            }
                        }
                    }
                    if(anyFullCut) {
                        const unsigned fullSharedGEnd=std::min(fullSharedR1,column.groundRowEnd);
                        const bool hasFullGnd=(fullSharedGEnd>fullSharedR0);
                        const double sharedFullGndW=hasFullGnd
                            ?sumWeightsAvx2(colWBase+(fullSharedR0-wR0),fullSharedGEnd-fullSharedR0):0.0;
                        const unsigned fullSharedHStart=std::max(fullSharedR0,column.groundRowEnd);
                        const unsigned fullSharedHEnd=std::min(fullSharedR1,column.skyRowBegin);
                        const bool hasFullHor=(fullSharedHEnd>fullSharedHStart);
                        double fullS0=0.0,fullS1=0.0,fullS2=0.0,fullS3=0.0;
                        if(hasFullHor) {
                            dot4MomentsAvx2(slab.c0v+fullSharedHStart,slab.c1v+fullSharedHStart,
                                slab.c2v+fullSharedHStart,slab.c3v+fullSharedHStart,
                                colWBase+(fullSharedHStart-wR0),fullSharedHEnd-fullSharedHStart,
                                fullS0,fullS1,fullS2,fullS3);
                        }
                        const double sharedFullS0=pitchD*sharedFullGndW+fullS0;
                        for(unsigned ki=0u;ki<nCut;++ki) {
                            const auto& cw=cutList[ki];
                            if(cw.rBegin>=cw.effEnd||!cw.fullCert)continue;
                            auto& sm=slots[cw.s];
                            const auto& st=uniqStored[cw.uniqIdx];
                            if(cw.rBegin==fullSharedR0&&cw.effEnd==fullSharedR1) {
                                const double lw=getLw(sm.lowerIdx,cw.rBegin,cw.rBotEnd);
                                sm.dotAcc+=(st[0].value*(sharedFullS0-lw)+st[1].value*fullS1+st[2].value*fullS2+st[3].value*fullS3)*invNorm;
                                if(cw.fullBound>sm.maxErr)sm.maxErr=cw.fullBound;
                                continue;
                            }
                            double s0=0.0,s1=0.0,s2=0.0,s3=0.0;
                            const unsigned gEnd=std::min(cw.effEnd,column.groundRowEnd);
                            if(gEnd>cw.rBegin) {
                                double gW=0.0;
                                if(hasFullGnd) {
                                    gW=sharedFullGndW;
                                    if(fullSharedR0>cw.rBegin)gW+=sumWeightsAvx2(colWBase+(cw.rBegin-wR0),fullSharedR0-cw.rBegin);
                                    if(gEnd>fullSharedGEnd)gW+=sumWeightsAvx2(colWBase+(fullSharedGEnd-wR0),gEnd-fullSharedGEnd);
                                } else {
                                    gW=sumWeightsAvx2(colWBase+(cw.rBegin-wR0),gEnd-cw.rBegin);
                                }
                                s0=pitchD*gW;
                            }
                            const unsigned hStart=std::max(cw.rBegin,column.groundRowEnd);
                            const unsigned hEnd=std::min(cw.effEnd,column.skyRowBegin);
                            if(hEnd>hStart) {
                                if(hasFullHor) {
                                    s0+=fullS0;s1=fullS1;s2=fullS2;s3=fullS3;
                                    if(fullSharedHStart>hStart) {
                                        double p0=0,p1=0,p2=0,p3=0;
                                        dot4MomentsAvx2(slab.c0v+hStart,slab.c1v+hStart,slab.c2v+hStart,slab.c3v+hStart,
                                            colWBase+(hStart-wR0),fullSharedHStart-hStart,p0,p1,p2,p3);
                                        s0+=p0;s1+=p1;s2+=p2;s3+=p3;
                                    }
                                    if(hEnd>fullSharedHEnd) {
                                        double p0=0,p1=0,p2=0,p3=0;
                                        dot4MomentsAvx2(slab.c0v+fullSharedHEnd,slab.c1v+fullSharedHEnd,slab.c2v+fullSharedHEnd,slab.c3v+fullSharedHEnd,
                                            colWBase+(fullSharedHEnd-wR0),hEnd-fullSharedHEnd,p0,p1,p2,p3);
                                        s0+=p0;s1+=p1;s2+=p2;s3+=p3;
                                    }
                                } else {
                                    double h0=0,h1=0,h2=0,h3=0;
                                    dot4MomentsAvx2(slab.c0v+hStart,slab.c1v+hStart,slab.c2v+hStart,slab.c3v+hStart,
                                        colWBase+(hStart-wR0),hEnd-hStart,h0,h1,h2,h3);
                                    s0+=h0;s1=h1;s2=h2;s3=h3;
                                }
                            }
                            const double lw=getLw(sm.lowerIdx,cw.rBegin,cw.rBotEnd);
                            sm.dotAcc+=(st[0].value*(s0-lw)+st[1].value*s1+st[2].value*s2+st[3].value*s3)*invNorm;
                            if(cw.fullBound>sm.maxErr)sm.maxErr=cw.fullBound;
                        }
                    }
                    if(anyFallbackCut) {
                        const unsigned sharedGEnd=std::min(sharedEffEnd,column.groundRowEnd);
                        const bool hasSharedGnd=(sharedGEnd>sharedBot);
                        const double sharedGroundW=hasSharedGnd
                            ?sumWeightsAvx2(colWBase+(sharedBot-wR0),sharedGEnd-sharedBot):0.0;
                        const unsigned sharedHStart=std::max(sharedBot,column.groundRowEnd);
                        const bool hasSharedHor=(anyHorCert&&sharedEffEnd>sharedHStart);
                        double sharedS0=0.0,sharedS1=0.0,sharedS2=0.0,sharedS3=0.0;
                        if(hasSharedHor) {
                            dot4MomentsAvx2(slab.c0v+sharedHStart,slab.c1v+sharedHStart,
                                slab.c2v+sharedHStart,slab.c3v+sharedHStart,
                                colWBase+(sharedHStart-wR0),sharedEffEnd-sharedHStart,
                                sharedS0,sharedS1,sharedS2,sharedS3);
                        }
                        for(unsigned ki=0u;ki<nCut;++ki) {
                            const auto& cw=cutList[ki];
                            if(cw.rBegin>=cw.effEnd||cw.fullCert)continue;
                            auto& sm=slots[cw.s];
                            const auto& lb=lowerBufs[sm.lowerIdx];
                            const auto& st4=uniqStored[cw.uniqIdx];
                            std::array<Mid,8> st8{};
                            for(unsigned m=0u;m<4u;++m)st8[m]=st4[m];
                            double colDot=0.0,colErr=sm.maxErr;
                            bool ok3=true;
                            if(cw.rBotEnd>cw.rBegin) {
                                ok3=sumV5Contract3Avx2(col,cw.rBegin,cw.rBotEnd-cw.rBegin,st8,lb.lowerV,lb.lowerE,colWBase+(cw.rBegin-wR0),colDot,colErr);
                            }
                            const unsigned gLocalEnd=std::min(cw.effEnd,column.groundRowEnd);
                            if(ok3&&gLocalEnd>cw.rBotEnd) {
                                if(cw.gndCert) {
                                    double wSum=0.0;
                                    if(hasSharedGnd&&cw.rBotEnd<=sharedBot&&gLocalEnd>=sharedGEnd) {
                                        wSum=sharedGroundW;
                                        if(sharedBot>cw.rBotEnd)wSum+=sumWeightsAvx2(colWBase+(cw.rBotEnd-wR0),sharedBot-cw.rBotEnd);
                                        if(gLocalEnd>sharedGEnd)wSum+=sumWeightsAvx2(colWBase+(sharedGEnd-wR0),gLocalEnd-sharedGEnd);
                                    } else {
                                        wSum=sumWeightsAvx2(colWBase+(cw.rBotEnd-wR0),gLocalEnd-cw.rBotEnd);
                                    }
                                    colDot+=cw.gndClamped*wSum;
                                    if(cw.gndBound>colErr)colErr=cw.gndBound;
                                } else {
                                    ok3=sumV5Contract3Avx2(col,cw.rBotEnd,gLocalEnd-cw.rBotEnd,st8,lb.lowerV,lb.lowerE,colWBase+(cw.rBotEnd-wR0),colDot,colErr);
                                }
                            }
                            const unsigned hLocalStart=std::max(cw.rBotEnd,column.groundRowEnd);
                            if(ok3&&cw.effEnd>hLocalStart) {
                                if(cw.horCert) {
                                    double s0=0.0,s1=0.0,s2=0.0,s3=0.0;
                                    if(hasSharedHor&&hLocalStart<=sharedHStart&&cw.effEnd>=sharedEffEnd) {
                                        s0=sharedS0;s1=sharedS1;s2=sharedS2;s3=sharedS3;
                                        if(sharedHStart>hLocalStart) {
                                            double p0=0,p1=0,p2=0,p3=0;
                                            dot4MomentsAvx2(slab.c0v+hLocalStart,slab.c1v+hLocalStart,
                                                slab.c2v+hLocalStart,slab.c3v+hLocalStart,
                                                colWBase+(hLocalStart-wR0),sharedHStart-hLocalStart,p0,p1,p2,p3);
                                            s0+=p0;s1+=p1;s2+=p2;s3+=p3;
                                        }
                                        if(cw.effEnd>sharedEffEnd) {
                                            double p0=0,p1=0,p2=0,p3=0;
                                            dot4MomentsAvx2(slab.c0v+sharedEffEnd,slab.c1v+sharedEffEnd,
                                                slab.c2v+sharedEffEnd,slab.c3v+sharedEffEnd,
                                                colWBase+(sharedEffEnd-wR0),cw.effEnd-sharedEffEnd,p0,p1,p2,p3);
                                            s0+=p0;s1+=p1;s2+=p2;s3+=p3;
                                        }
                                    } else {
                                        dot4MomentsAvx2(slab.c0v+hLocalStart,slab.c1v+hLocalStart,
                                            slab.c2v+hLocalStart,slab.c3v+hLocalStart,
                                            colWBase+(hLocalStart-wR0),cw.effEnd-hLocalStart,s0,s1,s2,s3);
                                    }
                                    colDot+=(st4[0].value*s0+st4[1].value*s1+st4[2].value*s2+st4[3].value*s3)*invNorm;
                                    if(cw.horBound>colErr)colErr=cw.horBound;
                                } else {
                                    ok3=sumV5Contract3Avx2(col,hLocalStart,cw.effEnd-hLocalStart,st8,lb.lowerV,lb.lowerE,colWBase+(hLocalStart-wR0),colDot,colErr);
                                }
                            }
                            if(!ok3) {
                                cut7List[nCut7++]=cw;
                                continue;
                            }
                            sm.dotAcc+=colDot;
                            if(colErr>sm.maxErr)sm.maxErr=colErr;
                        }
                    }
                }
            }

            // 3b. Batched Degree-7 for primary slots (shared moments + shared 2x dot4MomentsAvx2).
            if(nUncut7>0u||nCut7>0u) {
                const auto tBpD70=diagOn()?diagNowUs():0ull;
                if(!ensureFast(col,7,nullptr))return false;
                if(tBpD70)gDiagConicV5.bpDeg7PrepUs.fetch_add(diagNowUs()-tBpD70,std::memory_order_relaxed);
                if(nUncut7>0u) {
                    if(column.deg7SoaReady&&column.uncut7Valid) {
                        const auto& slab7=*column.slab7;
                        double colU7Bound=0.0;
                        const bool colU7Cert=certifyUncut7FullScalar(column,maxBatchLowerV,maxBatchLowerE,colU7Bound);
                        unsigned fullSharedR0=wR0,fullSharedR1=wR1;
                        bool anyFullU7=false,anyNonFullU7=false;
                        for(unsigned ui=0u;ui<nUncut7;++ui) {
                            auto& uw=uncut7List[ui];
                            const auto& lb=lowerBufs[slots[uw.s].lowerIdx];
                            uw.rBot=lowerZeroCertified?std::clamp(lb.botActiveEnd,uw.rBegin,uw.effEnd):uw.effEnd;
                            uw.split=(column.uncutZeroAllOk7&&lowerZeroCertified)?uw.rBot:uw.effEnd;
                            if(colU7Cert){uw.fullCert=true;uw.fullBound=colU7Bound;}
                            else uw.fullCert=certifyUncut7FullScalar(column,lb.maxLowerV,lb.maxLowerE,uw.fullBound);
                            if(uw.fullCert) {
                                anyFullU7=true;
                                if(uw.rBegin>fullSharedR0)fullSharedR0=uw.rBegin;
                                if(uw.effEnd<fullSharedR1)fullSharedR1=uw.effEnd;
                            } else anyNonFullU7=true;
                        }
                        if(anyFullU7) {
                            if(diagOn())gDiagConicV5.bpU7F.fetch_add(1u,std::memory_order_relaxed);
                            const bool hasSharedFull=(fullSharedR1>fullSharedR0);
                            const double sharedValDot=hasSharedFull
                                ?dotProductAvx2(slab7.uncutVal7+fullSharedR0,colWBase+(fullSharedR0-wR0),fullSharedR1-fullSharedR0):0.0;
                            const double m0v=column.uncutMass7[0].value;
                            for(unsigned ui=0u;ui<nUncut7;++ui) {
                                const auto& uw=uncut7List[ui];
                                if(!uw.fullCert)continue;
                                auto& sm=slots[uw.s];
                                double uValDot=0.0;
                                if(hasSharedFull) {
                                    uValDot=sharedValDot;
                                    if(fullSharedR0>uw.rBegin)
                                        uValDot+=dotProductAvx2(slab7.uncutVal7+uw.rBegin,colWBase+(uw.rBegin-wR0),fullSharedR0-uw.rBegin);
                                    if(uw.effEnd>fullSharedR1)
                                        uValDot+=dotProductAvx2(slab7.uncutVal7+fullSharedR1,colWBase+(fullSharedR1-wR0),uw.effEnd-fullSharedR1);
                                } else {
                                    uValDot=dotProductAvx2(slab7.uncutVal7+uw.rBegin,colWBase+(uw.rBegin-wR0),uw.effEnd-uw.rBegin);
                                }
                                const double lw=getLw(sm.lowerIdx,uw.rBegin,uw.rBot);
                                sm.dotAcc+=(uValDot-m0v*lw)*invNorm;
                                if(uw.fullBound>sm.maxErr)sm.maxErr=uw.fullBound;
                            }
                        }
                        if(anyNonFullU7) {
                            const auto t0=diagOn()?diagNowUs():0ull;
                            if(t0)gDiagConicV5.bpU7S.fetch_add(1u,std::memory_order_relaxed);
                            for(unsigned ui=0u;ui<nUncut7;++ui) {
                                const auto& uw=uncut7List[ui];
                                if(uw.fullCert)continue;
                                auto& sm=slots[uw.s];
                                const auto& lb=lowerBufs[sm.lowerIdx];
                                double colDot=0.0,colErr=sm.maxErr;
                                if(uw.split>uw.rBegin) {
                                    if(!uncut7ContractAvx2(col,uw.rBegin,uw.split-uw.rBegin,lb.lowerV,lb.lowerE,colWBase+(uw.rBegin-wR0),colDot,colErr))return false;
                                }
                                if(uw.effEnd>uw.split) {
                                    colDot+=dotProductAvx2(slab7.uncutZeroField7+uw.split,colWBase+(uw.split-wR0),uw.effEnd-uw.split);
                                    if(column.uncutZeroMaxBound7>colErr)colErr=column.uncutZeroMaxBound7;
                                }
                                sm.dotAcc+=colDot;if(colErr>sm.maxErr)sm.maxErr=colErr;
                            }
                            if(t0)gDiagConicV5.bpU7SUs.fetch_add(diagNowUs()-t0,std::memory_order_relaxed);
                        }
                    } else {
                        for(unsigned ui=0u;ui<nUncut7;++ui) {
                            const auto& uw=uncut7List[ui];
                            if(!fallbackDeg7(uw.s,column.xDomain.lo,column.xDomain.hi,uw.rBegin,uw.effEnd,true))return false;
                        }
                    }
                }
                if(nCut7>0u) {
                    if(column.deg7SoaReady) {
                        if(!ensureBpCut7())return false;
                        const auto& slab=*column.slab;
                        const auto& slab7=*column.slab7;
                        double colCut7Bound=0.0;
                        const bool colCut7AllCert=certifyCut7FullScalar(column,bpMaxMass7,maxBatchLowerV,maxBatchLowerE,colCut7Bound);
                        unsigned fullSharedR0=wR0,fullSharedR1=wR1;
                        bool anyFullCut7=false,anyFbCut7=false;
                        for(unsigned ki=0u;ki<nCut7;++ki) {
                            auto& cw=cut7List[ki];
                            const auto& sm=slots[cw.s];
                            const auto& st7=uniqStored7[cw.uniqIdx];
                            const auto& lb=lowerBufs[sm.lowerIdx];
                            cw.effEnd=cw.rEnd;
                            cw.rBotEnd=lowerZeroCertified?std::clamp(lb.botActiveEnd,cw.rBegin,cw.rEnd):cw.rEnd;
                            if(colCut7AllCert){cw.fullCert=true;cw.fullBound=colCut7Bound;}
                            else cw.fullCert=certifyCut7FullScalar(column,st7,lb.maxLowerV,lb.maxLowerE,cw.fullBound);
                            if(cw.fullCert) {
                                anyFullCut7=true;
                                if(cw.rBegin>fullSharedR0)fullSharedR0=cw.rBegin;
                                if(cw.effEnd<fullSharedR1)fullSharedR1=cw.effEnd;
                            } else anyFbCut7=true;
                        }
                        if(anyFullCut7) {
                            const auto t0=diagOn()?diagNowUs():0ull;
                            if(t0)gDiagConicV5.bpC7F.fetch_add(1u,std::memory_order_relaxed);
                            const unsigned fullSharedGEnd=std::min(fullSharedR1,column.groundRowEnd);
                            const bool hasFullGnd=(fullSharedGEnd>fullSharedR0);
                            const double sharedFullGndW=hasFullGnd
                                ?sumWeightsAvx2(colWBase+(fullSharedR0-wR0),fullSharedGEnd-fullSharedR0):0.0;
                            const unsigned fullSharedHStart=std::max(fullSharedR0,column.groundRowEnd);
                            const unsigned fullSharedHEnd=std::min(fullSharedR1,column.skyRowBegin);
                            const bool hasFullHor=(fullSharedHEnd>fullSharedHStart);
                            double fullS0=0.0,fullS1=0.0,fullS2=0.0,fullS3=0.0,fullS4=0.0,fullS5=0.0,fullS6=0.0,fullS7=0.0;
                            if(hasFullHor) {
                                const double* hW=colWBase+(fullSharedHStart-wR0);
                                const unsigned hN=fullSharedHEnd-fullSharedHStart;
                                dot8MomentsAvx2(slab.c0v+fullSharedHStart,slab.c1v+fullSharedHStart,
                                    slab.c2v+fullSharedHStart,slab.c3v+fullSharedHStart,
                                    slab7.c4v+fullSharedHStart,slab7.c5v+fullSharedHStart,
                                    slab7.c6v+fullSharedHStart,slab7.c7v+fullSharedHStart,
                                    hW,hN,fullS0,fullS1,fullS2,fullS3,fullS4,fullS5,fullS6,fullS7);
                            }
                            const double sharedFullS0=pitchD*sharedFullGndW+fullS0;
                            std::uint32_t uDotMask=0u;
                            double uDotCache[17]{};
                            for(unsigned ki=0u;ki<nCut7;++ki) {
                                const auto& cw=cut7List[ki];
                                if(cw.rBegin>=cw.effEnd||!cw.fullCert)continue;
                                auto& sm=slots[cw.s];
                                const auto& st7=uniqStored7[cw.uniqIdx];
                                if(cw.rBegin==fullSharedR0&&cw.effEnd==fullSharedR1) {
                                    const std::uint32_t uBit=1u<<cw.uniqIdx;
                                    double baseU=0.0;
                                    if(uDotMask&uBit) {
                                        baseU=uDotCache[cw.uniqIdx];
                                    } else {
                                        baseU=st7[0].value*sharedFullS0+st7[1].value*fullS1+st7[2].value*fullS2+st7[3].value*fullS3+
                                              st7[4].value*fullS4+st7[5].value*fullS5+st7[6].value*fullS6+st7[7].value*fullS7;
                                        uDotCache[cw.uniqIdx]=baseU;uDotMask|=uBit;
                                    }
                                    const double lw=getLw(sm.lowerIdx,cw.rBegin,cw.rBotEnd);
                                    sm.dotAcc+=(baseU-st7[0].value*lw)*invNorm;
                                    if(cw.fullBound>sm.maxErr)sm.maxErr=cw.fullBound;
                                    continue;
                                }
                                double s0=0.0,s1=0.0,s2=0.0,s3=0.0,s4=0.0,s5=0.0,s6=0.0,s7=0.0;
                                const unsigned gEnd=std::min(cw.effEnd,column.groundRowEnd);
                                if(gEnd>cw.rBegin)s0=pitchD*sumWeightsAvx2(colWBase+(cw.rBegin-wR0),gEnd-cw.rBegin);
                                const unsigned hStart=std::max(cw.rBegin,column.groundRowEnd);
                                const unsigned hEnd=std::min(cw.effEnd,column.skyRowBegin);
                                if(hEnd>hStart) {
                                    if(hasFullHor) {
                                        s0+=fullS0;s1=fullS1;s2=fullS2;s3=fullS3;s4=fullS4;s5=fullS5;s6=fullS6;s7=fullS7;
                                        if(fullSharedHStart>hStart) {
                                            double p0=0,p1=0,p2=0,p3=0,p4=0,p5=0,p6=0,p7=0;
                                            const double* hW=colWBase+(hStart-wR0);
                                            const unsigned hN=fullSharedHStart-hStart;
                                            dot8MomentsAvx2(slab.c0v+hStart,slab.c1v+hStart,slab.c2v+hStart,slab.c3v+hStart,
                                                slab7.c4v+hStart,slab7.c5v+hStart,slab7.c6v+hStart,slab7.c7v+hStart,
                                                hW,hN,p0,p1,p2,p3,p4,p5,p6,p7);
                                            s0+=p0;s1+=p1;s2+=p2;s3+=p3;s4+=p4;s5+=p5;s6+=p6;s7+=p7;
                                        }
                                        if(hEnd>fullSharedHEnd) {
                                            double p0=0,p1=0,p2=0,p3=0,p4=0,p5=0,p6=0,p7=0;
                                            const double* hW=colWBase+(fullSharedHEnd-wR0);
                                            const unsigned hN=hEnd-fullSharedHEnd;
                                            dot8MomentsAvx2(slab.c0v+fullSharedHEnd,slab.c1v+fullSharedHEnd,slab.c2v+fullSharedHEnd,slab.c3v+fullSharedHEnd,
                                                slab7.c4v+fullSharedHEnd,slab7.c5v+fullSharedHEnd,slab7.c6v+fullSharedHEnd,slab7.c7v+fullSharedHEnd,
                                                hW,hN,p0,p1,p2,p3,p4,p5,p6,p7);
                                            s0+=p0;s1+=p1;s2+=p2;s3+=p3;s4+=p4;s5+=p5;s6+=p6;s7+=p7;
                                        }
                                    } else {
                                        double h0=0,h1=0,h2=0,h3=0;
                                        const double* hW=colWBase+(hStart-wR0);
                                        const unsigned hN=hEnd-hStart;
                                        dot8MomentsAvx2(slab.c0v+hStart,slab.c1v+hStart,slab.c2v+hStart,slab.c3v+hStart,
                                            slab7.c4v+hStart,slab7.c5v+hStart,slab7.c6v+hStart,slab7.c7v+hStart,
                                            hW,hN,h0,h1,h2,h3,s4,s5,s6,s7);
                                        s0+=h0;s1=h1;s2=h2;s3=h3;
                                    }
                                }
                                const double lw=getLw(sm.lowerIdx,cw.rBegin,cw.rBotEnd);
                                sm.dotAcc+=(
                                    st7[0].value*(s0-lw)+st7[1].value*s1+st7[2].value*s2+st7[3].value*s3+
                                    st7[4].value*s4+st7[5].value*s5+st7[6].value*s6+st7[7].value*s7)*invNorm;
                                if(cw.fullBound>sm.maxErr)sm.maxErr=cw.fullBound;
                            }
                            if(t0)gDiagConicV5.bpC7FUs.fetch_add(diagNowUs()-t0,std::memory_order_relaxed);
                        }
                        if(anyFbCut7) {
                            const auto t0=diagOn()?diagNowUs():0ull;
                            if(t0)gDiagConicV5.bpC7S.fetch_add(1u,std::memory_order_relaxed);
                            for(unsigned ki=0u;ki<nCut7;++ki) {
                                const auto& cw=cut7List[ki];
                                if(cw.rBegin>=cw.effEnd||cw.fullCert)continue;
                                auto& sm=slots[cw.s];
                                const auto& lb=lowerBufs[sm.lowerIdx];
                                const auto& st7=uniqStored7[cw.uniqIdx];
                                if(!sumV5Contract7Avx2(col,cw.rBegin,cw.effEnd-cw.rBegin,st7,lb.lowerV,lb.lowerE,colWBase+(cw.rBegin-wR0),sm.dotAcc,sm.maxErr))
                                    return false;
                            }
                            if(t0)gDiagConicV5.bpC7SUs.fetch_add(diagNowUs()-t0,std::memory_order_relaxed);
                        }
                    } else {
                        for(unsigned ki=0u;ki<nCut7;++ki) {
                            const auto& cw=cut7List[ki];
                            if(!fallbackDeg7(cw.s,static_cast<L>(cw.x0D),static_cast<L>(cw.x1D),cw.rBegin,cw.rEnd,false))return false;
                        }
                    }
                }
            }

            // 4. Extra banks (cutoff perturbations) evaluated on baseRegion (deg3 + deg7) reusing
            //    baseLower, baseStored/baseStored7 moments and per-column lw cache.
            if(anyExtraOnCol) {
                const auto tE0=diagOn()?diagNowUs():0ull;
                struct EG { std::uint64_t t; ~EG(){ if(t)gDiagConicV5.bpExtUs.fetch_add(diagNowUs()-t,std::memory_order_relaxed); } } eg{tE0};
                auto& bm=slots[count];
                const auto& baseLb=lowerBufs[bm.lowerIdx];
                bool hasBaseGndH=false;
                Mid baseGndH{};
                for(unsigned e=0u;e<extraCount;++e) {
                    const unsigned char kind=extraColKind[e];
                    if(kind==0u||!extraActive[e])continue;
                    const Impl* ei=extraImpls[e];
                    const auto& eCol=ei->columns[col];
                    if(kind==1u) {
                        if(!ensureHeightFor(count)){extraActive[e]=false;continue;}
                        if(!hasBaseGndH) {
                            if(baseUncut&&sharedGeom&&col<sharedGeom->cols.size()&&sharedGeom->cols[col].uncut0Valid) {
                                baseGndH=sharedGeom->cols[col].uncutMass0;
                                hasBaseGndH=true;
                            } else if(baseUncut&&eCol.uncut0Valid) {
                                baseGndH=eCol.uncutMass0;
                                hasBaseGndH=true;
                            } else if(baseCutUniqIdx!=0xFFFFFFFFu&&ensureBpCut3()) {
                                baseGndH=uniqStored[baseCutUniqIdx][0];
                                hasBaseGndH=true;
                            } else {
                                const ColumnDomPrims* dp=sharedDomPtr?sharedDomPtr:((ensuredCol&&column.domPrims.valid)?&column.domPrims:(eCol.domPrims.valid?&eCol.domPrims:nullptr));
                                if(fastMomentsDeg0DAvx2(static_cast<L>(bx0D),static_cast<L>(bx1D),
                                    column.pixelLow,column.pixelHigh,sigmaD,&bm.edgeCache,baseGndH,dp)) {
                                    hasBaseGndH=true;
                                }
                            }
                        }
                        if(!hasBaseGndH) { extraActive[e]=false; continue; }
                        const auto& baseHb=heightBufs[bm.heightIdx];
                        if(!ei->groundContractAvx2(baseGndH.value,baseGndH.error,baseRBegin,baseREnd-baseRBegin,
                            baseHb.heightV,baseHb.heightE,colWBase+(baseRBegin-wR0),extraDot[e],extraErr[e])) {
                            extraActive[e]=false;
                        }
                    } else if(kind==2u) {
                        bool doneU=false;
                        if(!eCol.colDeg3MustFail(baseRBegin,baseREnd)) {
                            unsigned eEffEnd=baseREnd;
                            const Mid m0=eCol.uncutMass3[0];
                            if(eCol.skyZeroOk&&lowerZeroCertified&&eEffEnd>eCol.skyRowBegin&&eEffEnd>baseLb.botActiveEnd&&
                               std::abs(m0.value)<=pitchD+1e-6&&m0.error<=1e-6) {
                                eEffEnd=std::min(eEffEnd,std::max(baseLb.botActiveEnd,eCol.skyRowBegin));
                                if(eCol.skyZeroBound>extraErr[e])extraErr[e]=eCol.skyZeroBound;
                            }
                            if(baseRBegin>=eEffEnd){doneU=true;}
                            else {
                                double eBound=0.0;
                                if(eCol.deg3SoaReady&&ei->certifyUncut3FullScalar(eCol,baseLb.maxLowerV,baseLb.maxLowerE,eBound)) {
                                    const double uValDot=dotProductAvx2(eCol.slab->uncutVal3+baseRBegin,colWBase+(baseRBegin-wR0),eEffEnd-baseRBegin);
                                    const unsigned eRBot=lowerZeroCertified?std::clamp(baseLb.botActiveEnd,baseRBegin,eEffEnd):eEffEnd;
                                    const double lw=getLw(bm.lowerIdx,baseRBegin,eRBot);
                                    extraDot[e]+=(uValDot-m0.value*lw)*invNorm;
                                    if(eBound>extraErr[e])extraErr[e]=eBound;
                                    doneU=true;
                                } else {
                                    double eDot=0.0,eErr=extraErr[e];
                                    if(ei->uncut3ContractAvx2(col,baseRBegin,eEffEnd-baseRBegin,baseLb.lowerV,baseLb.lowerE,colWBase+(baseRBegin-wR0),eDot,eErr)) {
                                        extraDot[e]+=eDot;if(eErr>extraErr[e])extraErr[e]=eErr;
                                        doneU=true;
                                    }
                                }
                            }
                        }
                        if(!doneU) {
                            if(!ei->ensureFast(col,7,nullptr)||!eCol.deg7SoaReady||!eCol.uncut7Valid){extraActive[e]=false;continue;}
                            double eBound=0.0;
                            if(ei->certifyUncut7FullScalar(eCol,baseLb.maxLowerV,baseLb.maxLowerE,eBound)) {
                                const double uValDot=dotProductAvx2(eCol.slab7->uncutVal7+baseRBegin,colWBase+(baseRBegin-wR0),baseREnd-baseRBegin);
                                const unsigned eRBot=lowerZeroCertified?std::clamp(baseLb.botActiveEnd,baseRBegin,baseREnd):baseREnd;
                                const double lw=getLw(bm.lowerIdx,baseRBegin,eRBot);
                                extraDot[e]+=(uValDot-eCol.uncutMass7[0].value*lw)*invNorm;
                                if(eBound>extraErr[e])extraErr[e]=eBound;
                            } else {
                                double eDot=0.0,eErr=extraErr[e];
                                if(!ei->uncut7ContractAvx2(col,baseRBegin,baseREnd-baseRBegin,baseLb.lowerV,baseLb.lowerE,colWBase+(baseRBegin-wR0),eDot,eErr)) {
                                    extraActive[e]=false;continue;
                                }
                                extraDot[e]+=eDot;if(eErr>extraErr[e])extraErr[e]=eErr;
                            }
                        }
                    } else {
                        bool doneC=false;
                        if(ei->cutIntervalMayCertifyDeg3(eCol,bx0D,bx1D,baseRBegin,baseREnd)&&ensureBpCut3()) {
                            const auto& bStored=uniqStored[baseCutUniqIdx];
                            unsigned eEffEnd=baseREnd;
                            if(eCol.skyZeroOk&&lowerZeroCertified&&eEffEnd>eCol.skyRowBegin&&eEffEnd>baseLb.botActiveEnd&&
                               std::abs(bStored[0].value)<=pitchD+1e-6&&bStored[0].error<=1e-6) {
                                eEffEnd=std::min(eEffEnd,std::max(baseLb.botActiveEnd,eCol.skyRowBegin));
                                if(eCol.skyZeroBound>extraErr[e])extraErr[e]=eCol.skyZeroBound;
                            }
                            if(baseRBegin>=eEffEnd){doneC=true;}
                            else {
                                double eBound=0.0;
                                const double eCutRem4=ei->cutRem4FromMom4(eCol,bpUniqMom4[baseCutUniqIdx]);
                                if(eCol.deg3SoaReady&&ei->certifyCut3FullScalarWithRem(eCol,bStored.data(),baseLb.maxLowerV,baseLb.maxLowerE,eCutRem4,eBound)) {
                                    const auto& eSlab=*eCol.slab;
                                    double es0=0.0,es1=0.0,es2=0.0,es3=0.0;
                                    const unsigned gEnd=std::min(eEffEnd,eCol.groundRowEnd);
                                    if(gEnd>baseRBegin)es0=pitchD*sumWeightsAvx2(colWBase+(baseRBegin-wR0),gEnd-baseRBegin);
                                    const unsigned hStart=std::max(baseRBegin,eCol.groundRowEnd);
                                    const unsigned hEnd=std::min(eEffEnd,eCol.skyRowBegin);
                                    if(hEnd>hStart) {
                                        double h0=0.0,h1=0.0,h2=0.0,h3=0.0;
                                        dot4MomentsAvx2(eSlab.c0v+hStart,eSlab.c1v+hStart,eSlab.c2v+hStart,eSlab.c3v+hStart,
                                            colWBase+(hStart-wR0),hEnd-hStart,h0,h1,h2,h3);
                                        es0+=h0;es1=h1;es2=h2;es3=h3;
                                    }
                                    const unsigned eRBot=lowerZeroCertified?std::clamp(baseLb.botActiveEnd,baseRBegin,eEffEnd):eEffEnd;
                                    const double lw=getLw(bm.lowerIdx,baseRBegin,eRBot);
                                    extraDot[e]+=(bStored[0].value*(es0-lw)+bStored[1].value*es1+bStored[2].value*es2+bStored[3].value*es3)*invNorm;
                                    if(eBound>extraErr[e])extraErr[e]=eBound;
                                    doneC=true;
                                } else if(!(eCol.deg7SoaReady&&bpCut7Ready)) {
                                    std::array<Mid,8> st8{};
                                    for(unsigned m=0u;m<4u;++m)st8[m]=bStored[m];
                                    double eDot=0.0,eErr=extraErr[e];
                                    if(ei->sumV5Contract3Avx2(col,baseRBegin,eEffEnd-baseRBegin,st8,baseLb.lowerV,baseLb.lowerE,colWBase+(baseRBegin-wR0),eDot,eErr)) {
                                        extraDot[e]+=eDot;if(eErr>extraErr[e])extraErr[e]=eErr;
                                        doneC=true;
                                    }
                                }
                            }
                        }
                        if(!doneC) {
                            if(!ei->ensureFast(col,7,nullptr)||!eCol.deg7SoaReady||!ensureBpCut7()) {
                                extraActive[e]=false;continue;
                            }
                            const auto& bStored7=uniqStored7[baseCutUniqIdx];
                            double eBound=0.0;
                            if(ei->certifyCut7FullScalar(eCol,bStored7,baseLb.maxLowerV,baseLb.maxLowerE,eBound)) {
                                const auto& eSlab=*eCol.slab;
                                const auto& eSlab7=*eCol.slab7;
                                double es0=0.0,es1=0.0,es2=0.0,es3=0.0,es4=0.0,es5=0.0,es6=0.0,es7=0.0;
                                const unsigned gEnd=std::min(baseREnd,eCol.groundRowEnd);
                                if(gEnd>baseRBegin)es0=pitchD*sumWeightsAvx2(colWBase+(baseRBegin-wR0),gEnd-baseRBegin);
                                const unsigned hStart=std::max(baseRBegin,eCol.groundRowEnd);
                                const unsigned hEnd=std::min(baseREnd,eCol.skyRowBegin);
                                if(hEnd>hStart) {
                                    double h0=0.0,h1=0.0,h2=0.0,h3=0.0;
                                    const double* hW=colWBase+(hStart-wR0);
                                    const unsigned hN=hEnd-hStart;
                                    dot8MomentsAvx2(eSlab.c0v+hStart,eSlab.c1v+hStart,eSlab.c2v+hStart,eSlab.c3v+hStart,
                                        eSlab7.c4v+hStart,eSlab7.c5v+hStart,eSlab7.c6v+hStart,eSlab7.c7v+hStart,
                                        hW,hN,h0,h1,h2,h3,es4,es5,es6,es7);
                                    es0+=h0;es1=h1;es2=h2;es3=h3;
                                }
                                const unsigned eRBot=lowerZeroCertified?std::clamp(baseLb.botActiveEnd,baseRBegin,baseREnd):baseREnd;
                                const double lw=getLw(bm.lowerIdx,baseRBegin,eRBot);
                                extraDot[e]+=(
                                    bStored7[0].value*(es0-lw)+bStored7[1].value*es1+bStored7[2].value*es2+bStored7[3].value*es3+
                                    bStored7[4].value*es4+bStored7[5].value*es5+bStored7[6].value*es6+bStored7[7].value*es7)*invNorm;
                                if(eBound>extraErr[e])extraErr[e]=eBound;
                            } else {
                                double eDot=0.0,eErr=extraErr[e];
                                if(!ei->sumV5Contract7Avx2(col,baseRBegin,baseREnd-baseRBegin,bStored7,baseLb.lowerV,baseLb.lowerE,colWBase+(baseRBegin-wR0),eDot,eErr)) {
                                    if(diagOn())gDiagConicV5.mbExtCertFail.fetch_add(1u,std::memory_order_relaxed);
                                    extraActive[e]=false;continue;
                                }
                                extraDot[e]+=eDot;if(eErr>extraErr[e])extraErr[e]=eErr;
                            }
                        }
                    }
                }
            }
        }

        for(unsigned s=0u;s<count;++s) {
            if(!std::isfinite(slots[s].dotAcc))return false;
            outDots[s]=slots[s].dotAcc;
            outMaxErrors[s]=slots[s].maxErr;
        }
        if(anyExtra) {
            for(unsigned e=0u;e<extraCount;++e) {
                if(extraActive[e]&&std::isfinite(extraDot[e])) {
                    outExtraDots[e]=extraDot[e];
                    outExtraMaxErrors[e]=extraErr[e];
                    outExtraOk[e]=true;
                }
            }
        }
        return true;
    }

    __attribute__((target("avx2,fma")))
    bool evaluateFastContractMultiWeightsV5Avx2(const std::array<double,4>* regions,
        const ColumnWeightsView* weightsArr,unsigned count,
        double* outDots,double* outMaxErrors) const {
        if(count==0u)return true;
        if(count==1u)return evaluateFastContractCoreV5Avx2(regions[0],weightsArr[0],outDots[0],outMaxErrors[0]);
        if(count>4u||!regions||!weightsArr||!outDots||!outMaxErrors)return false;
        if(!arithmeticAvailable()||activeGaussianCacheV5)return false;
        const auto& p=signature;
        for(unsigned s=0u;s<count;++s) {
            const auto& w=weightsArr[s];
            if(w.width!=p.width||w.height!=p.height||!w.weights||!w.colOffsets||!w.rowBegin||!w.rowEnd)return false;
            const auto& reg=regions[s];
            if(!std::all_of(reg.begin(),reg.end(),[](double x){return std::isfinite(x)&&std::abs(x)<=1.55;})||
               !(reg[1]>reg[0])||!(reg[3]>reg[2]))return false;
        }
        const double sigmaD=p.psfSigmaRad,pitchD=p.pixelPitchRad;
        const double q12Hi=fromBits(table::q12.high);
        const double d12Hi=fromBits(table::density12.high);
        const double gap12=12.0*sigmaD*(1.0+16.0*depsilon);
        const double margin9=9.0*sigmaD;
        const double normalizer=pitchD*pitchD;
        const double invNorm=1.0/normalizer;
        const double baseMaxErr=upperPositiveD<32>(extraTailD);
        const double lowerZeroErr=upperPositiveD<32>(sigmaD*d12Hi+dtiny);
        const double lowerPitchErr=upperPositiveD<32>(sigmaD*d12Hi+4.0*depsilon*pitchD+dtiny);
        const bool lowerZeroCertified=std::isfinite(lowerZeroErr)&&lowerZeroErr<=1e-18;
        const double leftD=static_cast<double>(left),rightD=static_cast<double>(right);
        const double bottomD=static_cast<double>(bottom),topD=static_cast<double>(top);

        struct MwSlot {
            bool active;
            L regLeft,regRight,regBottom,regTop;
            double regLeftD,regRightD,regBottomD,regTopD;
            unsigned colLo,colHi,activeRow0,activeRowEnd,botActiveEnd;
            double dotAcc,maxErr,maxLowerV,maxLowerE;
            alignas(32) double lowerV[128],lowerE[128];
            bool heightReady,edgesPrepared,edgesValid;
            Mid heightMid[128];
            alignas(32) double heightV[128],heightE[128];
            I tanBottom,tanTop;
            std::array<I,4> regionStrips;
            unsigned regionStripCount;
            ColumnEdgeCache edgeCache;
        };
        struct alignas(64) MwScratch {
            MwSlot slots[4];
            Mid clipLowerMid[128];
            double colField[128],colError[128];
            unsigned clipRowList[128];
        };
        thread_local MwScratch mw;
        auto* slots=mw.slots;

        unsigned unionColLo=p.width,unionColHi=0u;
        unsigned actSlots[4];
        unsigned nActSlots=0u;
        double primMinBotD=1e30,primMaxBotD=-1e30,primMinTopD=1e30,primMaxTopD=-1e30;
        for(unsigned s=0u;s<count;++s) {
            const auto& reg=regions[s];
            const auto& w=weightsArr[s];
            auto& sm=slots[s];
            sm.active=false;sm.heightReady=false;sm.edgesPrepared=false;sm.edgesValid=false;sm.regionStripCount=0u;
            sm.edgeCache.s0.valid=false;sm.edgeCache.s1.valid=false;
            sm.regLeftD=std::max(leftD,reg[0]);sm.regRightD=std::min(rightD,reg[1]);
            sm.regBottomD=std::max(bottomD,reg[2]);sm.regTopD=std::min(topD,reg[3]);
            sm.regLeft=static_cast<L>(sm.regLeftD);sm.regRight=static_cast<L>(sm.regRightD);
            sm.regBottom=static_cast<L>(sm.regBottomD);sm.regTop=static_cast<L>(sm.regTopD);
            sm.dotAcc=0.0;sm.maxErr=baseMaxErr;sm.maxLowerV=0.0;sm.maxLowerE=0.0;
            if(!(sm.regRightD>sm.regLeftD&&sm.regTopD>sm.regBottomD))continue;
            const double regSpanHi=nextUpPositiveDAvx2(static_cast<double>(up(sm.regTop-sm.regBottom)));
            const double tail12Hi=(regSpanHi*q12Hi/pitchD)*(1.0+32.0*depsilon);
            const bool omitAt12=std::isfinite(tail12Hi)&&tail12Hi<=5e-19;
            const double omitted12Err=omitAt12?upperPositiveD<32>(tail12Hi+extraTailD):-1.0;
            if(omitAt12&&(!std::isfinite(omitted12Err)||omitted12Err>fieldBudget))return false;
            const int cLoInt=static_cast<int>(std::floor((sm.regLeftD-margin9)/pitchD+0.5*p.width))-1;
            const int cHiInt=static_cast<int>(std::ceil((sm.regRightD+margin9)/pitchD+0.5*p.width))+1;
            const unsigned cLo=static_cast<unsigned>(std::clamp(cLoInt,0,static_cast<int>(p.width)));
            const unsigned cHi=static_cast<unsigned>(std::clamp(cHiInt,0,static_cast<int>(p.width)));
            unsigned wMinRow=p.height,wMaxRow=0u,effColLo=cHi,effColHi=cLo;
            for(unsigned col=cLo;col<cHi;++col) {
                const unsigned r0=w.rowBegin[col],r1=w.rowEnd[col];
                if(r0>=r1)continue;
                if(col<effColLo)effColLo=col;
                effColHi=col+1u;
                if(r0<wMinRow)wMinRow=r0;
                if(r1>wMaxRow)wMaxRow=r1;
            }
            if(effColLo>=effColHi||wMinRow>=wMaxRow)continue;
            sm.colLo=effColLo;sm.colHi=effColHi;
            unsigned r0=0u,r1=p.height;
            if(omitAt12) {
                const int bRow=static_cast<int>(std::floor((sm.regBottomD-gap12)/pitchD+0.5*p.height))-1;
                const int eRow=static_cast<int>(std::ceil((sm.regTopD+gap12)/pitchD+0.5*p.height))+1;
                r0=static_cast<unsigned>(std::clamp(bRow,0,static_cast<int>(p.height)));
                r1=static_cast<unsigned>(std::clamp(eRow,0,static_cast<int>(p.height)));
                while(r0<r1) {
                    const double high=(static_cast<double>(r0)-0.5*p.height+1.0)*pitchD;
                    if(sm.regBottomD-high>=gap12)++r0;else break;
                }
                while(r1>r0) {
                    const double low=(static_cast<double>(r1-1u)-0.5*p.height)*pitchD;
                    if(low-sm.regTopD>=gap12)--r1;else break;
                }
                if(r0>0u||r1<p.height)if(omitted12Err>sm.maxErr)sm.maxErr=omitted12Err;
            }
            r0=std::max(r0,wMinRow);r1=std::min(r1,wMaxRow);
            if(r0>=r1)continue;
            sm.activeRow0=r0;sm.activeRowEnd=r1;sm.botActiveEnd=r0;sm.active=true;
            actSlots[nActSlots++]=s;
            if(sm.colLo<unionColLo)unionColLo=sm.colLo;
            if(sm.colHi>unionColHi)unionColHi=sm.colHi;
            if(sm.regBottomD<primMinBotD)primMinBotD=sm.regBottomD;
            if(sm.regBottomD>primMaxBotD)primMaxBotD=sm.regBottomD;
            if(sm.regTopD<primMinTopD)primMinTopD=sm.regTopD;
            if(sm.regTopD>primMaxTopD)primMaxTopD=sm.regTopD;
        }
        if(nActSlots==0u||unionColLo>=unionColHi) {
            for(unsigned s=0u;s<count;++s){outDots[s]=0.0;outMaxErrors[s]=slots[s].maxErr;}
            return true;
        }
        const auto& cellsTbl=decodedCellsV5();
        const __m256d vZero=_mm256_setzero_pd(),vSigma=_mm256_set1_pd(sigmaD);
        const Ball4Avx2 invSigmaB4{_mm256_set1_pd(invSigmaB.value),_mm256_set1_pd(invSigmaB.radius)};
        const Ball4Avx2 inv3B4{_mm256_set1_pd(inv3B.value),_mm256_set1_pd(inv3B.radius)};
        Ball4Avx2 invK4[8];
        for(unsigned k=0u;k<8u;++k)invK4[k]={_mm256_set1_pd(invK[k].value),_mm256_set1_pd(invK[k].radius)};

        // Compute all active slots' lower profiles simultaneously in one 4-wide Ball4Avx2 pass.
        {
            unsigned uR0=slots[actSlots[0]].activeRow0,uR1=slots[actSlots[0]].activeRowEnd;
            alignas(32) double botD4[4];
            for(unsigned k=0u;k<nActSlots;++k) {
                const auto& sm=slots[actSlots[k]];
                if(sm.activeRow0<uR0)uR0=sm.activeRow0;
                if(sm.activeRowEnd>uR1)uR1=sm.activeRowEnd;
                botD4[k]=sm.regBottomD;
            }
            for(unsigned k=nActSlots;k<4u;++k)botD4[k]=botD4[0];
            const Ball4Avx2 botB4{_mm256_load_pd(botD4),vZero};
            bool allPrev=false;double prevHighShared=0.0;Ball4Avx2 prevPrim4{vZero,vZero};
            bool hasPrev[4]={false,false,false,false};
            double prevHigh[4]={0.0,0.0,0.0,0.0};
            Ball prevPrim[4];
            for(unsigned row=uR0;row<uR1;++row) {
                const double low=(static_cast<double>(row)-0.5*p.height)*pitchD,high=low+pitchD;
                unsigned st[4];
                bool allFull=true,allZero=true,allAct=(nActSlots>=2u);
                for(unsigned k=0u;k<nActSlots;++k) {
                    const double rbD=slots[actSlots[k]].regBottomD;
                    if(high<=rbD-gap12){st[k]=0u;allZero=false;allAct=false;}
                    else if(low>=rbD+gap12){st[k]=1u;allFull=false;allAct=false;}
                    else {st[k]=2u;allFull=false;allZero=false;}
                }
                if(allFull) {
                    for(unsigned k=0u;k<nActSlots;++k) {
                        auto& sm=slots[actSlots[k]];hasPrev[k]=false;
                        if(row>=sm.activeRow0&&row<sm.activeRowEnd) {
                            sm.lowerV[row]=pitchD;sm.lowerE[row]=lowerPitchErr;
                            if(pitchD>sm.maxLowerV)sm.maxLowerV=pitchD;
                            if(lowerPitchErr>sm.maxLowerE)sm.maxLowerE=lowerPitchErr;
                            sm.botActiveEnd=row+1u;
                        }
                    }
                    allPrev=false;continue;
                }
                if(allZero) {
                    for(unsigned k=0u;k<nActSlots;++k) {
                        auto& sm=slots[actSlots[k]];hasPrev[k]=false;
                        if(row>=sm.activeRow0&&row<sm.activeRowEnd) {
                            sm.lowerV[row]=0.0;sm.lowerE[row]=lowerZeroErr;
                            if(lowerZeroErr>sm.maxLowerE)sm.maxLowerE=lowerZeroErr;
                        }
                    }
                    allPrev=false;continue;
                }
                if(allAct) {
                    Ball4Avx2 botA4=prevPrim4,botB4Out{vZero,vZero};
                    const bool needA=!(allPrev&&low==prevHighShared);
                    for(unsigned edgeStep=needA?0u:1u;edgeStep<2u;++edgeStep) {
                        const double yEdge=edgeStep?high:low;
                        const Ball4Avx2 z4=b4Mul(b4Sub(botB4,{_mm256_set1_pd(yEdge),vZero}),invSigmaB4);
                        alignas(32) double zv[4],zr[4],x4[4],r4[4],qv[4],qr[4],pv[4],pr[4];
                        _mm256_store_pd(zv,z4.v);_mm256_store_pd(zr,z4.r);
                        bool sameCell=true;unsigned cell0=48u;
                        for(unsigned k=0u;k<nActSlots;++k) {
                            const double ax=std::abs(zv[k]);
                            if(!std::isfinite(zv[k])||!std::isfinite(zr[k])||!(zr[k]>=0.0)||ax>=12.0){sameCell=false;}
                            else {
                                const unsigned cIdx=std::min(47u,static_cast<unsigned>(ax*4.0));
                                if(k==0u)cell0=cIdx;else if(cIdx!=cell0)sameCell=false;
                                x4[k]=ax;r4[k]=zr[k];
                            }
                        }
                        if(sameCell) {
                            for(unsigned k=nActSlots;k<4u;++k){x4[k]=x4[0];r4[k]=r4[0];}
                            evalNormalPair4SameCellAvx2(cellsTbl[cell0],x4,r4,qv,qr,pv,pr);
                        } else {
                            for(unsigned k=0u;k<nActSlots;++k) {
                                Ball t,d;fastNormalPairAvx2({zv[k],zr[k]},t,d);
                                qv[k]=t.value;qr[k]=t.radius;pv[k]=d.value;pr[k]=d.radius;
                            }
                            for(unsigned k=nActSlots;k<4u;++k){qv[k]=qv[0];qr[k]=qr[0];pv[k]=pv[0];pr[k]=pr[0];}
                        }
                        const Ball4Avx2 tail4{_mm256_load_pd(qv),_mm256_load_pd(qr)};
                        const Ball4Avx2 dens4{_mm256_load_pd(pv),_mm256_load_pd(pr)};
                        const Ball4Avx2 zt4=b4Mul(z4,tail4);
                        const Ball4Avx2 posP=b4Add(z4,b4Add(b4Neg(zt4),dens4));
                        const Ball4Avx2 negP=b4Add(zt4,dens4);
                        const __m256d maskGe0=_mm256_cmp_pd(z4.v,vZero,_CMP_GE_OQ);
                        const Ball4Avx2 prim4{_mm256_blendv_pd(negP.v,posP.v,maskGe0),
                                              _mm256_blendv_pd(negP.r,posP.r,maskGe0)};
                        if(edgeStep)botB4Out=prim4;else botA4=prim4;
                    }
                    const Ball4Avx2 a4=b4MulPos(b4Sub(botA4,botB4Out),vSigma);
                    alignas(32) double av[4],ar[4],bv[4],br[4];
                    _mm256_store_pd(av,a4.v);_mm256_store_pd(ar,a4.r);
                    _mm256_store_pd(bv,botB4Out.v);_mm256_store_pd(br,botB4Out.r);
                    prevPrim4=botB4Out;prevHighShared=high;allPrev=true;
                    for(unsigned k=0u;k<nActSlots;++k) {
                        auto& sm=slots[actSlots[k]];
                        hasPrev[k]=true;prevHigh[k]=high;prevPrim[k]={bv[k],br[k]};
                        if(row>=sm.activeRow0&&row<sm.activeRowEnd) {
                            const Mid lm=(ar[k]>=0.0&&av[k]-ar[k]>=0.0&&av[k]+ar[k]<=pitchD)
                                ?Mid{av[k],fastNextUpPositiveDAvx2(ar[k])}
                                :clampBallToMidAvx2({av[k],ar[k]},0.0,pitchD);
                            if(!std::isfinite(lm.error))return false;
                            sm.lowerV[row]=lm.value;sm.lowerE[row]=lm.error;
                            if(lm.value>sm.maxLowerV)sm.maxLowerV=lm.value;
                            if(lm.error>sm.maxLowerE)sm.maxLowerE=lm.error;
                            sm.botActiveEnd=row+1u;
                        }
                    }
                    continue;
                }
                allPrev=false;
                for(unsigned k=0u;k<nActSlots;++k) {
                    auto& sm=slots[actSlots[k]];
                    if(row<sm.activeRow0||row>=sm.activeRowEnd){hasPrev[k]=false;continue;}
                    if(st[k]==0u) {
                        sm.lowerV[row]=pitchD;sm.lowerE[row]=lowerPitchErr;
                        if(pitchD>sm.maxLowerV)sm.maxLowerV=pitchD;
                        if(lowerPitchErr>sm.maxLowerE)sm.maxLowerE=lowerPitchErr;
                        sm.botActiveEnd=row+1u;hasPrev[k]=false;
                    } else if(st[k]==1u) {
                        sm.lowerV[row]=0.0;sm.lowerE[row]=lowerZeroErr;
                        if(lowerZeroErr>sm.maxLowerE)sm.maxLowerE=lowerZeroErr;
                        hasPrev[k]=false;
                    } else {
                        const Ball bB(sm.regBottomD);
                        const Ball botA=(hasPrev[k]&&low==prevHigh[k])
                            ?prevPrim[k]:fastGaussianPrimitiveAvx2((bB-Ball(low))*invSigmaB);
                        const Ball botB=fastGaussianPrimitiveAvx2((bB-Ball(high))*invSigmaB);
                        hasPrev[k]=true;prevHigh[k]=high;prevPrim[k]=botB;
                        const Mid lm=clampBallToMidAvx2(mulPosExact(botA-botB,sigmaD),0.0,pitchD);
                        if(!std::isfinite(lm.error))return false;
                        sm.lowerV[row]=lm.value;sm.lowerE[row]=lm.error;
                        if(lm.value>sm.maxLowerV)sm.maxLowerV=lm.value;
                        if(lm.error>sm.maxLowerE)sm.maxLowerE=lm.error;
                        sm.botActiveEnd=row+1u;
                    }
                }
            }
        }
        double maxBatchLowerV=0.0,maxBatchLowerE=0.0;
        for(unsigned k=0u;k<nActSlots;++k) {
            const auto& sm=slots[actSlots[k]];
            if(sm.maxLowerV>maxBatchLowerV)maxBatchLowerV=sm.maxLowerV;
            if(sm.maxLowerE>maxBatchLowerE)maxBatchLowerE=sm.maxLowerE;
        }

        const auto ensureHeightFor=[&](unsigned s) -> bool {
            auto& sm=slots[s];
            if(sm.heightReady)return true;
            const Ball topBall(sm.regTopD);
            bool hasPrevTop=false;double prevTopHigh=0.0;Ball prevTopPrim;
            for(unsigned row=sm.activeRow0;row<sm.activeRowEnd;++row) {
                const double low=(static_cast<double>(row)-0.5*p.height)*pitchD,high=low+pitchD;
                Ball bBall;
                if(high<=sm.regTopD-gap12){bBall={pitchD,lowerPitchErr};hasPrevTop=false;}
                else if(low>=sm.regTopD+gap12){bBall={0.0,lowerZeroErr};hasPrevTop=false;}
                else {
                    const Ball topA=(hasPrevTop&&low==prevTopHigh)
                        ?prevTopPrim:fastGaussianPrimitiveAvx2((topBall-Ball(low))*invSigmaB);
                    const Ball topB=fastGaussianPrimitiveAvx2((topBall-Ball(high))*invSigmaB);
                    hasPrevTop=true;prevTopHigh=high;prevTopPrim=topB;
                    bBall=mulPosExact(topA-topB,sigmaD);
                }
                const Mid hm=clampBallToMidAvx2(bBall-Ball{sm.lowerV[row],sm.lowerE[row]},0.0,pitchD);
                if(!std::isfinite(hm.error))return false;
                sm.heightMid[row]=hm;sm.heightV[row]=hm.value;sm.heightE[row]=hm.error;
            }
            sm.heightReady=true;
            return true;
        };
        const auto prepareEdgesFor=[&](unsigned s) {
            auto& sm=slots[s];
            if(sm.edgesPrepared)return;
            sm.edgesPrepared=true;
            sm.tanBottom=tanPointV5(sm.regBottom);sm.tanTop=tanPointV5(sm.regTop);
            if(!sm.tanBottom.valid()||!sm.tanTop.valid())return;
            std::array<I,4> roots{};unsigned rootCount=0u;
            if(!clippedRootsV5(sm.tanBottom,sm.regLeft,sm.regRight,roots,rootCount)||
               !clippedRootsV5(sm.tanTop,sm.regLeft,sm.regRight,roots,rootCount))return;
            for(unsigned i=1u;i<rootCount;++i)for(unsigned j=i;j>0u&&roots[j].lo<roots[j-1u].lo;--j)std::swap(roots[j],roots[j-1u]);
            sm.regionStripCount=0u;
            for(unsigned idx=0u;idx<rootCount;++idx) {
                if(sm.regionStripCount>0u&&roots[idx].lo<=sm.regionStrips[sm.regionStripCount-1u].hi)
                    sm.regionStrips[sm.regionStripCount-1u].hi=std::max(sm.regionStrips[sm.regionStripCount-1u].hi,roots[idx].hi);
                else sm.regionStrips[sm.regionStripCount++]=roots[idx];
            }
            sm.edgesValid=true;
        };

        struct MwUncut {unsigned s,rBegin,effEnd,wR0;const double* wBase;};
        struct MwCut {unsigned s,rBegin,rEnd,wR0;double x0D,x1D;const double* wBase;};
        MwUncut uncutList[4];
        MwCut cutList[4];
        std::array<Mid,4> cutStored[4];

        for(unsigned col=unionColLo;col<unionColHi;++col) {
            auto& column=columns[col];
            const double xDomLoD=column.xDomLoD,xDomHiD=column.xDomHiD;
            bool ensuredCol=false,colAllHorizon=false,colAllGround=false;
            unsigned nUncut=0u,nCut=0u;
            for(unsigned ai=0u;ai<nActSlots;++ai) {
                const unsigned s=actSlots[ai];
                auto& sm=slots[s];
                if(col<sm.colLo||col>=sm.colHi)continue;
                const auto& w=weightsArr[s];
                const unsigned wR0=w.rowBegin[col],wR1=w.rowEnd[col];
                if(wR0>=wR1)continue;
                const unsigned rBegin=std::max(sm.activeRow0,wR0),rEnd=std::min(sm.activeRowEnd,wR1);
                if(rBegin>=rEnd)continue;
                const double x0D=std::max(sm.regLeftD,xDomLoD),x1D=std::min(sm.regRightD,xDomHiD);
                if(!(x1D>x0D))continue;
                if(!ensuredCol) {
                    if(!ensure(col,3,nullptr))return false;
                    ensuredCol=true;
                    if(column.mask==Column::Mask::Sky)break;
                    else if(column.mask==Column::Mask::Ground)colAllGround=true;
                    else {
                        if(primMinBotD>=column.horHiD)break;
                        else if(primMaxTopD<=column.horLoD)colAllGround=true;
                        else if(primMaxBotD<column.horLoD&&primMinTopD>column.horHiD)colAllHorizon=true;
                    }
                }
                const double* colWBase=w.weights+w.colOffsets[col];
                if(colAllHorizon) {
                    if(x0D==xDomLoD&&x1D==xDomHiD&&column.uncut3Valid) {
                        unsigned effEnd=rEnd;
                        const Mid m0=column.uncutMass3[0];
                        if(column.skyZeroOk&&lowerZeroCertified&&effEnd>column.skyRowBegin&&effEnd>sm.botActiveEnd&&
                           std::abs(m0.value)<=pitchD+1e-6&&m0.error<=1e-6) {
                            effEnd=std::min(effEnd,std::max(sm.botActiveEnd,column.skyRowBegin));
                            if(column.skyZeroBound>sm.maxErr)sm.maxErr=column.skyZeroBound;
                        }
                        if(rBegin<effEnd)uncutList[nUncut++]={s,rBegin,effEnd,wR0,colWBase};
                    } else {
                        cutList[nCut++]={s,rBegin,rEnd,wR0,x0D,x1D,colWBase};
                    }
                    continue;
                }
                auto mask=colAllGround?Column::Mask::Ground:column.mask;
                const bool uncutColumn=(x0D==xDomLoD&&x1D==xDomHiD);
                if(mask==Column::Mask::Horizon) {
                    if(sm.regTopD<=column.horLoD)mask=Column::Mask::Ground;
                    else if(sm.regBottomD>=column.horHiD)mask=Column::Mask::Sky;
                    else if(!(sm.regBottomD<column.horLoD&&sm.regTopD>column.horHiD)) {
                        bool resolved=false;
                        double mvtLo=0.0,mvtHi=0.0;
                        if(column.mvtHorizonBoundsD(x0D,x1D,mvtLo,mvtHi)) {
                            if(sm.regTopD<=mvtLo){mask=Column::Mask::Ground;resolved=true;}
                            else if(sm.regBottomD>=mvtHi){mask=Column::Mask::Sky;resolved=true;}
                            else if(sm.regBottomD<mvtLo&&sm.regTopD>mvtHi){resolved=true;}
                        }
                        if(!resolved&&!uncutColumn) {
                            const Ball locB=geomBall.horizon0Ball(ballFromBoundsD(x0D,x1D));
                            if(locB.valid()) {
                                const double locLo=ballLoD(locB),locHi=ballHiD(locB);
                                if(sm.regTopD<=locLo){mask=Column::Mask::Ground;resolved=true;}
                                else if(sm.regBottomD>=locHi){mask=Column::Mask::Sky;resolved=true;}
                                else if(sm.regBottomD<locLo&&sm.regTopD>locHi){resolved=true;}
                            }
                        }
                        std::array<I,4> colStrips{};unsigned colStripCount=0u;
                        const L x0=static_cast<L>(x0D),x1=static_cast<L>(x1D);
                        if(!resolved) {
                            prepareEdgesFor(s);
                            if(sm.edgesValid) {
                                for(unsigned idx=0u;idx<sm.regionStripCount;++idx) {
                                    if(sm.regionStrips[idx].hi>x0&&sm.regionStrips[idx].lo<x1)
                                        colStrips[colStripCount++]=intersect(sm.regionStrips[idx],x0,x1);
                                }
                                if(colStripCount==0u) {
                                    const I xm=tanPointV5(.5L*x0+.5L*x1);
                                    const I below=geometry.level(xm,sm.tanBottom),above=geometry.level(xm,sm.tanTop);
                                    if(below.valid()&&above.valid()) {
                                        if(above.hi<geometry.h.lo){mask=Column::Mask::Ground;resolved=true;}
                                        else if(below.lo>geometry.h.hi){mask=Column::Mask::Sky;resolved=true;}
                                        else if(below.hi<geometry.h.lo&&above.lo>geometry.h.hi){resolved=true;}
                                    }
                                }
                            }
                        }
                        if(!resolved&&colStripCount==0u) {
                            const I local=geometry.horizon0V5(I(x0,x1));
                            if(!local.valid())return false;
                            if(sm.regTop<=local.lo){mask=Column::Mask::Ground;resolved=true;}
                            else if(sm.regBottom>=local.hi){mask=Column::Mask::Sky;resolved=true;}
                            else if(sm.regBottom<local.lo&&sm.regTop>local.hi){resolved=true;}
                            else if(!sm.edgesValid) {
                                if(!sm.tanBottom.valid()||!sm.tanTop.valid())return false;
                                std::array<I,4> roots{};unsigned rootCount=0u;
                                if(!clippedRootsV5(sm.tanBottom,x0,x1,roots,rootCount)||
                                   !clippedRootsV5(sm.tanTop,x0,x1,roots,rootCount))return false;
                                for(unsigned i=1u;i<rootCount;++i)for(unsigned j=i;j>0u&&roots[j].lo<roots[j-1u].lo;--j)std::swap(roots[j],roots[j-1u]);
                                for(unsigned idx=0u;idx<rootCount;++idx) {
                                    if(colStripCount>0u&&roots[idx].lo<=colStrips[colStripCount-1u].hi)
                                        colStrips[colStripCount-1u].hi=std::max(colStrips[colStripCount-1u].hi,roots[idx].hi);
                                    else colStrips[colStripCount++]=roots[idx];
                                }
                            }
                        }
                        if(!resolved) {
                            if(!ensureHeightFor(s))return false;
                            const unsigned nClip=rEnd-rBegin;
                            for(unsigned r=0u;r<nClip;++r) {
                                const unsigned row=rBegin+r;
                                mw.clipRowList[r]=row;
                                mw.clipLowerMid[row]={sm.lowerV[row],sm.lowerE[row]};
                            }
                            if(!clippedFastColumnV5(col,x0,x1,sm.regBottom,sm.regTop,sm.tanBottom,sm.tanTop,colStrips,colStripCount,
                                mw.clipRowList,nClip,mw.clipLowerMid,sm.heightMid,mw.colField,mw.colError,&sm.edgeCache,nullptr))
                                return false;
                            const double* wPtr=colWBase+(rBegin-wR0);
                            for(unsigned r=0u;r<nClip;++r) {
                                const unsigned row=rBegin+r;
                                sm.dotAcc+=mw.colField[row]*wPtr[r];
                                if(mw.colError[row]>sm.maxErr)sm.maxErr=mw.colError[row];
                            }
                            continue;
                        }
                    }
                }
                if(mask==Column::Mask::Sky)continue;
                if(mask==Column::Mask::Ground) {
                    if(!ensureHeightFor(s))return false;
                    Mid horizontal{};
                    if(uncutColumn&&column.uncut0Valid) {
                        horizontal=column.uncutMass0;
                    } else {
                        std::array<Mid,8> integral{};
                        if(!fastMomentsMidUncachedV5(static_cast<L>(x0D),static_cast<L>(x1D),column.pixelLow,column.pixelHigh,sigmaD,column.anchor,0,&sm.edgeCache,integral,nullptr,&column.domPrims))
                            return false;
                        horizontal=integral[0];
                    }
                    if(!groundContractAvx2(horizontal.value,horizontal.error,rBegin,rEnd-rBegin,
                        sm.heightV,sm.heightE,colWBase+(rBegin-wR0),sm.dotAcc,sm.maxErr))
                        return false;
                    continue;
                }
                if(uncutColumn&&column.uncut3Valid) {
                    unsigned effEnd=rEnd;
                    const Mid m0=column.uncutMass3[0];
                    if(column.skyZeroOk&&lowerZeroCertified&&effEnd>column.skyRowBegin&&effEnd>sm.botActiveEnd&&
                       std::abs(m0.value)<=pitchD+1e-6&&m0.error<=1e-6) {
                        effEnd=std::min(effEnd,std::max(sm.botActiveEnd,column.skyRowBegin));
                        if(column.skyZeroBound>sm.maxErr)sm.maxErr=column.skyZeroBound;
                    }
                    if(rBegin<effEnd)uncutList[nUncut++]={s,rBegin,effEnd,wR0,colWBase};
                } else {
                    cutList[nCut++]={s,rBegin,rEnd,wR0,x0D,x1D,colWBase};
                }
            }
            if(nUncut==0u&&nCut==0u)continue;

            const auto fallbackDeg7=[&](unsigned s,L x0,L x1,unsigned rBegin,unsigned rEnd,unsigned wR0,const double* colWBase,bool uncutColumn) __attribute__((target("avx2,fma"))) -> bool {
                (void)invK4;
                if(!ensure(col,7,nullptr))return false;
                auto& sm=slots[s];
                const double* wPtr=colWBase+(rBegin-wR0);
                const unsigned rCount=rEnd-rBegin;
                if(uncutColumn&&column.uncut7Valid) {
                    if(column.deg7SoaReady) {
                        double u7Bound=0.0;
                        const Mid m0=column.uncutMass7[0];
                        if(certifyUncut7FullScalar(column,sm.maxLowerV,sm.maxLowerE,u7Bound)) {
                            const double uValDot=dotProductAvx2(column.slab7->uncutVal7+rBegin,wPtr,rCount);
                            const unsigned rBot=lowerZeroCertified?std::clamp(sm.botActiveEnd,rBegin,rEnd):rEnd;
                            const double lw=(rBot>rBegin)?dotProductAvx2(sm.lowerV+rBegin,wPtr,rBot-rBegin):0.0;
                            sm.dotAcc+=(uValDot-m0.value*lw)*invNorm;
                            if(u7Bound>sm.maxErr)sm.maxErr=u7Bound;
                            return true;
                        }
                        const unsigned split=(column.uncutZeroAllOk7&&lowerZeroCertified)?std::clamp(sm.botActiveEnd,rBegin,rEnd):rEnd;
                        double localDot=0.0,localErr=sm.maxErr;
                        if(split>rBegin) {
                            if(!uncut7ContractAvx2(col,rBegin,split-rBegin,sm.lowerV,sm.lowerE,wPtr,localDot,localErr))return false;
                        }
                        if(rEnd>split) {
                            localDot+=dotProductAvx2(column.slab7->uncutZeroField7+split,colWBase+(split-wR0),rEnd-split);
                            if(column.uncutZeroMaxBound7>localErr)localErr=column.uncutZeroMaxBound7;
                        }
                        sm.dotAcc+=localDot;sm.maxErr=localErr;
                        return true;
                    }
                    const auto& s7Ref=*column.slab7;
                    const Mid m0=column.uncutMass7[0];
                    const double m0v=m0.value,m0e=m0.error,absM0=std::abs(m0v);
                    constexpr double ops=22.0,gamma=ops*depsilon/(1.0-ops*depsilon);
                    double localDot=0.0,localErr=sm.maxErr;
                    for(unsigned i=0u;i<rCount;++i) {
                        const unsigned row=rBegin+i;
                        const double lv=sm.lowerV[row],le=sm.lowerE[row];
                        const double subProd=lv*m0v;
                        const double numerator=s7Ref.uncutVal7[row]-subProd;
                        const double absolute=s7Ref.uncutAbs7[row]+std::abs(subProd);
                        const double error=s7Ref.uncutErr7[row]+std::abs(lv)*m0e+absM0*le+le*m0e+gamma*absolute+ops*dtiny;
                        const double value=numerator/normalizer;
                        const double totalErr=error*invAreaHiD+depsilon*std::abs(value)+dtiny+s7Ref.rem8[row]+extraTailD;
                        const double clamped=std::clamp(value,0.0,1.0);
                        const double bound=upperPositiveD<384>(totalErr+std::abs(value-clamped));
                        if(!std::isfinite(value)||!std::isfinite(bound)||bound>fieldBudget)return false;
                        localDot+=clamped*wPtr[i];
                        if(bound>localErr)localErr=bound;
                    }
                    sm.dotAcc+=localDot;sm.maxErr=localErr;
                    return true;
                }
                std::array<Mid,8> stored7{};
                if(!fastMomentsDeg7DAvx2(static_cast<double>(x0),static_cast<double>(x1),column.pixelLow,column.pixelHigh,sigmaD,spB,column.offEdgeB,column.spanLim,&sm.edgeCache,stored7,&column.domPrims))
                    return false;
                if(column.deg7SoaReady) {
                    double c7Bound=0.0;
                    if(certifyCut7FullScalar(column,stored7,sm.maxLowerV,sm.maxLowerE,c7Bound)) {
                        const auto& slab=*column.slab;
                        const auto& slab7=*column.slab7;
                        double s0=0.0,s1=0.0,s2=0.0,s3=0.0,s4=0.0,s5=0.0,s6=0.0,s7=0.0;
                        const unsigned gEnd=std::min(rEnd,column.groundRowEnd);
                        if(gEnd>rBegin)s0=pitchD*sumWeightsAvx2(colWBase+(rBegin-wR0),gEnd-rBegin);
                        const unsigned hStart=std::max(rBegin,column.groundRowEnd);
                        const unsigned hEnd=std::min(rEnd,column.skyRowBegin);
                        if(hEnd>hStart) {
                            double h0=0.0,h1=0.0,h2=0.0,h3=0.0;
                            const double* hW=colWBase+(hStart-wR0);
                            const unsigned hN=hEnd-hStart;
                            dot4MomentsAvx2(slab.c0v+hStart,slab.c1v+hStart,slab.c2v+hStart,slab.c3v+hStart,hW,hN,h0,h1,h2,h3);
                            dot4MomentsAvx2(slab7.c4v+hStart,slab7.c5v+hStart,slab7.c6v+hStart,slab7.c7v+hStart,hW,hN,s4,s5,s6,s7);
                            s0+=h0;s1=h1;s2=h2;s3=h3;
                        }
                        const unsigned rBot=lowerZeroCertified?std::clamp(sm.botActiveEnd,rBegin,rEnd):rEnd;
                        const double lw=(rBot>rBegin)?dotProductAvx2(sm.lowerV+rBegin,wPtr,rBot-rBegin):0.0;
                        sm.dotAcc+=(stored7[0].value*(s0-lw)+stored7[1].value*s1+stored7[2].value*s2+stored7[3].value*s3+
                                    stored7[4].value*s4+stored7[5].value*s5+stored7[6].value*s6+stored7[7].value*s7)*invNorm;
                        if(c7Bound>sm.maxErr)sm.maxErr=c7Bound;
                        return true;
                    }
                    return sumV5Contract7Avx2(col,rBegin,rCount,stored7,sm.lowerV,sm.lowerE,wPtr,sm.dotAcc,sm.maxErr);
                }
                double localDot=0.0,localErr=sm.maxErr;
                for(unsigned i=0u;i<rCount;++i) {
                    const unsigned row=rBegin+i;
                    double val=0.0,err=0.0;
                    if(!sumV5(row,col,7u,stored7,Mid{sm.lowerV[row],sm.lowerE[row]},val,err))return false;
                    localDot+=val*wPtr[i];
                    if(err>localErr)localErr=err;
                }
                sm.dotAcc+=localDot;sm.maxErr=localErr;
                return true;
            };

            // 1. Uncut3 slots on this column.
            if(nUncut>0u) {
                const auto& slab=*column.slab;
                const double m0v=column.uncutMass3[0].value;
                double colUBound=0.0;
                const bool colUCert=column.deg3SoaReady&&
                    certifyUncut3FullScalar(column,maxBatchLowerV,maxBatchLowerE,colUBound);
                for(unsigned ui=0u;ui<nUncut;++ui) {
                    const auto& uw=uncutList[ui];
                    auto& sm=slots[uw.s];
                    double uBound=colUBound;
                    const bool okCert=colUCert||(column.deg3SoaReady&&certifyUncut3FullScalar(column,sm.maxLowerV,sm.maxLowerE,uBound));
                    if(okCert) {
                        const double uValDot=dotProductAvx2(slab.uncutVal3+uw.rBegin,uw.wBase+(uw.rBegin-uw.wR0),uw.effEnd-uw.rBegin);
                        const unsigned rBot=lowerZeroCertified?std::clamp(sm.botActiveEnd,uw.rBegin,uw.effEnd):uw.effEnd;
                        const double lw=(rBot>uw.rBegin)?dotProductAvx2(sm.lowerV+uw.rBegin,uw.wBase+(uw.rBegin-uw.wR0),rBot-uw.rBegin):0.0;
                        sm.dotAcc+=(uValDot-m0v*lw)*invNorm;
                        if(uBound>sm.maxErr)sm.maxErr=uBound;
                    } else {
                        const unsigned split=(column.uncutZeroAllOk&&lowerZeroCertified)?std::clamp(sm.botActiveEnd,uw.rBegin,uw.effEnd):uw.effEnd;
                        bool ok3=true;
                        double localDot=0.0,localErr=sm.maxErr;
                        if(split>uw.rBegin)ok3=uncut3ContractAvx2(col,uw.rBegin,split-uw.rBegin,sm.lowerV,sm.lowerE,uw.wBase+(uw.rBegin-uw.wR0),localDot,localErr);
                        if(ok3&&uw.effEnd>split) {
                            localDot+=dotProductAvx2(slab.uncutZeroField3+split,uw.wBase+(split-uw.wR0),uw.effEnd-split);
                            if(column.uncutZeroMaxBound>localErr)localErr=column.uncutZeroMaxBound;
                        }
                        if(!ok3) {
                            if(!fallbackDeg7(uw.s,column.xDomain.lo,column.xDomain.hi,uw.rBegin,uw.effEnd,uw.wR0,uw.wBase,true))return false;
                        } else {
                            sm.dotAcc+=localDot;if(localErr>sm.maxErr)sm.maxErr=localErr;
                        }
                    }
                }
            }

            // 2. Cut3 slots (<= 4) in one direct register-resident 4-wide Ball4Avx2 pass.
            if(nCut>0u) {
                const std::uint64_t pixBits0=gaussianBitsV5(column.pixelLow);
                const std::uint64_t pixBits1=gaussianBitsV5(column.pixelHigh);
                const bool domValid=column.domPrims.valid;
                const ColumnDomPrims* domPtr=domValid?&column.domPrims:nullptr;
                Ball4Avx2 loP[2][4],hiP[2][4];
                for(unsigned side=0u;side<2u;++side) {
                    const double domEdgeD=side?xDomHiD:xDomLoD;
                    for(unsigned edge=0u;edge<2u;++edge) {
                        Ball4Avx2* outP=side?hiP[edge]:loP[edge];
                        const double pixelVal=edge?column.pixelHigh:column.pixelLow;
                        const std::uint64_t pBits=edge?pixBits1:pixBits0;
                        bool allDom=true,allCache=(edge==0u),allEval=true;
                        bool laneDom[4]{},laneCache[4]{};
                        alignas(32) double bArr[4];
                        for(unsigned k=0u;k<nCut;++k) {
                            const double bv=side?cutList[k].x1D:cutList[k].x0D;
                            bArr[k]=bv;
                            const bool isD=domValid&&(bv==domEdgeD);
                            laneDom[k]=isD;
                            if(!isD)allDom=false;
                            bool isC=false;
                            if(edge==0u&&!isD) {
                                const auto& cs=side?slots[cutList[k].s].edgeCache.s1:slots[cutList[k].s].edgeCache.s0;
                                isC=cs.valid&&cs.degree>=3u&&cs.bound==bv&&cs.pixelBits==pBits;
                            }
                            laneCache[k]=isC;
                            if(!isC)allCache=false;
                            if(isD||isC)allEval=false;
                        }
                        if(allDom) {
                            const Ball* dp=side?domPtr->hiPrims3[edge]:domPtr->loPrims3[edge];
                            for(unsigned m=0u;m<4u;++m)
                                outP[m]={_mm256_set1_pd(dp[m].value),_mm256_set1_pd(dp[m].radius)};
                            continue;
                        }
                        if(allCache) {
                            alignas(32) double pv[4][4],pr[4][4];
                            for(unsigned k=0u;k<nCut;++k) {
                                const auto& cs=side?slots[cutList[k].s].edgeCache.s1:slots[cutList[k].s].edgeCache.s0;
                                for(unsigned m=0u;m<4u;++m){pv[m][k]=cs.prims[m].value;pr[m][k]=cs.prims[m].radius;}
                            }
                            for(unsigned k=nCut;k<4u;++k)
                                for(unsigned m=0u;m<4u;++m){pv[m][k]=pv[m][0];pr[m][k]=pr[m][0];}
                            for(unsigned m=0u;m<4u;++m)
                                outP[m]={_mm256_load_pd(pv[m]),_mm256_load_pd(pr[m])};
                            continue;
                        }
                        if(allEval) {
                            for(unsigned k=nCut;k<4u;++k)bArr[k]=bArr[0];
                            const Ball4Avx2 z4=b4Mul(b4Sub({_mm256_set1_pd(pixelVal),vZero},{_mm256_load_pd(bArr),vZero}),invSigmaB4);
                            alignas(32) double zv[4],zr[4],x4[4],r4[4],qv[4],qr[4],pv[4],pr[4];
                            _mm256_store_pd(zv,z4.v);_mm256_store_pd(zr,z4.r);
                            bool sameCell=(nCut>=2u);unsigned cell0=48u;
                            if(sameCell) {
                                for(unsigned k=0u;k<nCut;++k) {
                                    const double ax=std::abs(zv[k]);
                                    if(!std::isfinite(zv[k])||!std::isfinite(zr[k])||!(zr[k]>=0.0)||ax>=12.0)sameCell=false;
                                    else {
                                        const unsigned cIdx=std::min(47u,static_cast<unsigned>(ax*4.0));
                                        if(k==0u)cell0=cIdx;else if(cIdx!=cell0)sameCell=false;
                                        x4[k]=ax;r4[k]=zr[k];
                                    }
                                }
                            }
                            if(sameCell) {
                                for(unsigned k=nCut;k<4u;++k){x4[k]=x4[0];r4[k]=r4[0];}
                                evalNormalPair4SameCellAvx2(cellsTbl[cell0],x4,r4,qv,qr,pv,pr);
                            } else {
                                for(unsigned k=0u;k<nCut;++k) {
                                    Ball t,d;fastNormalPairAvx2({zv[k],zr[k]},t,d);
                                    qv[k]=t.value;qr[k]=t.radius;pv[k]=d.value;pr[k]=d.radius;
                                }
                                for(unsigned k=nCut;k<4u;++k){qv[k]=qv[0];qr[k]=qr[0];pv[k]=pv[0];pr[k]=pr[0];}
                            }
                            prims3FromPair4Avx2(z4,{_mm256_load_pd(qv),_mm256_load_pd(qr)},
                                {_mm256_load_pd(pv),_mm256_load_pd(pr)},inv3B4,outP[0],outP[1],outP[2],outP[3]);
                            if(edge==1u) {
                                alignas(32) double sv[4][4],sr[4][4];
                                for(unsigned m=0u;m<4u;++m){_mm256_store_pd(sv[m],outP[m].v);_mm256_store_pd(sr[m],outP[m].r);}
                                for(unsigned k=0u;k<nCut;++k) {
                                    auto& cs=side?slots[cutList[k].s].edgeCache.s1:slots[cutList[k].s].edgeCache.s0;
                                    cs.valid=true;cs.bound=bArr[k];cs.pixelBits=pBits;cs.degree=3u;
                                    for(unsigned m=0u;m<4u;++m)cs.prims[m]={sv[m][k],sr[m][k]};
                                }
                            }
                            continue;
                        }
                        alignas(32) double pv[4][4],pr[4][4];
                        const Ball* dp=domValid?(side?domPtr->hiPrims3[edge]:domPtr->loPrims3[edge]):nullptr;
                        for(unsigned k=0u;k<nCut;++k) {
                            if(laneDom[k]) {
                                for(unsigned m=0u;m<4u;++m){pv[m][k]=dp[m].value;pr[m][k]=dp[m].radius;}
                            } else if(laneCache[k]) {
                                const auto& cs=side?slots[cutList[k].s].edgeCache.s1:slots[cutList[k].s].edgeCache.s0;
                                for(unsigned m=0u;m<4u;++m){pv[m][k]=cs.prims[m].value;pr[m][k]=cs.prims[m].radius;}
                            } else {
                                Ball tp[4];
                                evalMomentPrims3Avx2(pixelVal,Ball(bArr[k]),sigmaD,tp[0],tp[1],tp[2],tp[3]);
                                for(unsigned m=0u;m<4u;++m){pv[m][k]=tp[m].value;pr[m][k]=tp[m].radius;}
                                if(edge==1u) {
                                    auto& cs=side?slots[cutList[k].s].edgeCache.s1:slots[cutList[k].s].edgeCache.s0;
                                    cs.valid=true;cs.bound=bArr[k];cs.pixelBits=pBits;cs.degree=3u;
                                    for(unsigned m=0u;m<4u;++m)cs.prims[m]=tp[m];
                                }
                            }
                        }
                        for(unsigned k=nCut;k<4u;++k)
                            for(unsigned m=0u;m<4u;++m){pv[m][k]=pv[m][0];pr[m][k]=pr[m][0];}
                        for(unsigned m=0u;m<4u;++m)
                            outP[m]={_mm256_load_pd(pv[m]),_mm256_load_pd(pr[m])};
                    }
                }
                std::array<Mid,4>* outPtrs[4]{&cutStored[0],&cutStored[1],&cutStored[2],&cutStored[3]};
                if(!combineMomentsDeg3_4Avx2(sigmaD,sp1B,sp2B,sp3B,
                    column.dxEdgeB,column.off2EdgeB,column.off3EdgeB,
                    column.spanLim,nCut,loP,hiP,outPtrs))
                    return false;

                const auto& slab=*column.slab;
                double colCBound=0.0;
                bool colCCert=false;
                if(column.deg3SoaReady) {
                    Mid maxMass[4]{{0.0,0.0},{0.0,0.0},{0.0,0.0},{0.0,0.0}};
                    for(unsigned ki=0u;ki<nCut;++ki) {
                        for(unsigned m=0u;m<4u;++m) {
                            const double av=std::abs(cutStored[ki][m].value);
                            if(av>maxMass[m].value)maxMass[m].value=av;
                            if(cutStored[ki][m].error>maxMass[m].error)maxMass[m].error=cutStored[ki][m].error;
                        }
                    }
                    colCCert=certifyCut3FullScalar(column,maxMass,maxBatchLowerV,maxBatchLowerE,colCBound);
                }
                for(unsigned ki=0u;ki<nCut;++ki) {
                    const auto& cw=cutList[ki];
                    auto& sm=slots[cw.s];
                    const auto& st=cutStored[ki];
                    unsigned effEnd=cw.rEnd;
                    if(column.skyZeroOk&&lowerZeroCertified&&effEnd>column.skyRowBegin&&effEnd>sm.botActiveEnd&&
                       std::abs(st[0].value)<=pitchD+1e-6&&st[0].error<=1e-6) {
                        effEnd=std::min(effEnd,std::max(sm.botActiveEnd,column.skyRowBegin));
                        if(column.skyZeroBound>sm.maxErr)sm.maxErr=column.skyZeroBound;
                    }
                    if(cw.rBegin>=effEnd)continue;
                    double cBound=colCBound;
                    const bool okCert=colCCert||(column.deg3SoaReady&&certifyCut3FullScalar(column,st,sm.maxLowerV,sm.maxLowerE,cBound));
                    if(okCert) {
                        double s0=0.0,s1=0.0,s2=0.0,s3=0.0;
                        const unsigned gEnd=std::min(effEnd,column.groundRowEnd);
                        if(gEnd>cw.rBegin)s0=pitchD*sumWeightsAvx2(cw.wBase+(cw.rBegin-cw.wR0),gEnd-cw.rBegin);
                        const unsigned hStart=std::max(cw.rBegin,column.groundRowEnd);
                        const unsigned hEnd=std::min(effEnd,column.skyRowBegin);
                        if(hEnd>hStart) {
                            double h0=0.0,h1=0.0,h2=0.0,h3=0.0;
                            dot4MomentsAvx2(slab.c0v+hStart,slab.c1v+hStart,slab.c2v+hStart,slab.c3v+hStart,
                                cw.wBase+(hStart-cw.wR0),hEnd-hStart,h0,h1,h2,h3);
                            s0+=h0;s1=h1;s2=h2;s3=h3;
                        }
                        const unsigned rBot=lowerZeroCertified?std::clamp(sm.botActiveEnd,cw.rBegin,effEnd):effEnd;
                        const double lw=(rBot>cw.rBegin)?dotProductAvx2(sm.lowerV+cw.rBegin,cw.wBase+(cw.rBegin-cw.wR0),rBot-cw.rBegin):0.0;
                        sm.dotAcc+=(st[0].value*(s0-lw)+st[1].value*s1+st[2].value*s2+st[3].value*s3)*invNorm;
                        if(cBound>sm.maxErr)sm.maxErr=cBound;
                    } else {
                        std::array<Mid,8> st8{};
                        for(unsigned m=0u;m<4u;++m)st8[m]=st[m];
                        double localDot=0.0,localErr=sm.maxErr;
                        if(!sumV5Contract3Avx2(col,cw.rBegin,effEnd-cw.rBegin,st8,sm.lowerV,sm.lowerE,cw.wBase+(cw.rBegin-cw.wR0),localDot,localErr)) {
                            if(!fallbackDeg7(cw.s,static_cast<L>(cw.x0D),static_cast<L>(cw.x1D),cw.rBegin,cw.rEnd,cw.wR0,cw.wBase,false))return false;
                        } else {
                            sm.dotAcc+=localDot;if(localErr>sm.maxErr)sm.maxErr=localErr;
                        }
                    }
                }
            }
        }
        for(unsigned s=0u;s<count;++s) {
            if(!std::isfinite(slots[s].dotAcc))return false;
            outDots[s]=slots[s].dotAcc;
            outMaxErrors[s]=slots[s].maxErr;
        }
        return true;
    }

    __attribute__((target("avx2,fma")))
    bool evaluateFastContractBatchMultiBanksV5Avx2(
        const std::array<double,4>* regions,unsigned count,
        const Bank* const* banks,const std::uint16_t* bankSlotMask,unsigned bankCount,
        const std::array<double,4>* baseRegion,
        const Bank* const* extraBanks,unsigned extraCount,
        const ColumnWeightsView& weights,
        double* outDots,double* outMaxErrors,unsigned char* outOk,
        double* outExtraDots,double* outExtraMaxErrors,unsigned char* outExtraOk) const {
        constexpr unsigned kMaxSlots=16u;
        constexpr unsigned kMaxBanks=128u;
        constexpr unsigned kMaxExtra=256u;
        if(count>kMaxSlots||bankCount>kMaxBanks||extraCount>kMaxExtra)return false;
        if(!arithmeticAvailable()||activeGaussianCacheV5)return false;
        const auto& sig=signature;
        if(weights.width!=sig.width||weights.height!=sig.height||
           !weights.weights||!weights.colOffsets||!weights.rowBegin||!weights.rowEnd)return false;
        if(count>0u&&bankCount>0u&&(!regions||!banks||!outDots||!outMaxErrors||!outOk))return false;
        if(extraCount>0u&&(!baseRegion||!extraBanks||!outExtraDots||!outExtraMaxErrors||!outExtraOk))return false;

        const double sigmaD=sig.psfSigmaRad,pitchD=sig.pixelPitchRad;
        const double q12Hi=fromBits(table::q12.high);
        const double d12Hi=fromBits(table::density12.high);
        const double gap12=12.0*sigmaD*(1.0+16.0*depsilon);
        const double margin9=9.0*sigmaD;
        const double normalizer=pitchD*pitchD;
        const double invNorm=1.0/normalizer;
        const double baseMaxErr=upperPositiveD<32>(extraTailD);
        const double lowerZeroErr=upperPositiveD<32>(sigmaD*d12Hi+dtiny);
        const double lowerPitchErr=upperPositiveD<32>(sigmaD*d12Hi+4.0*depsilon*pitchD+dtiny);
        const bool lowerZeroCertified=std::isfinite(lowerZeroErr)&&lowerZeroErr<=1e-18;
        const double leftD=static_cast<double>(left),rightD=static_cast<double>(right);
        const double bottomD=static_cast<double>(bottom),topD=static_cast<double>(top);
        const std::uint64_t pitchBits=gaussianBitsV5(sig.pixelPitchRad);
        const std::uint64_t sigmaBits=gaussianBitsV5(sig.psfSigmaRad);

        const auto bankCompatible=[&](const Impl* other) noexcept -> bool {
            return other&&other->signature.width==sig.width&&other->signature.height==sig.height&&
                gaussianBitsV5(other->signature.pixelPitchRad)==pitchBits&&
                gaussianBitsV5(other->signature.psfSigmaRad)==sigmaBits&&
                other->left==left&&other->right==right&&other->bottom==bottom&&other->top==top;
        };

        const std::uint16_t fullSlotMask=(count==0u)?0u:static_cast<std::uint16_t>((1u<<count)-1u);
        const Impl* bankImpls[kMaxBanks]{};
        bool bankSamePose[kMaxBanks]{};
        std::uint16_t pairMask[kMaxBanks]{};
        std::uint16_t unionMask=0u;
        bool anyPrimary=false;
        for(unsigned b=0u;b<bankCount;++b) {
            for(unsigned s=0u;s<count;++s) {
                const std::size_t idx=static_cast<std::size_t>(b)*count+s;
                outDots[idx]=0.0;outMaxErrors[idx]=baseMaxErr;outOk[idx]=0u;
            }
            const Impl* bi=(banks&&banks[b])?banks[b]->implementation_.get():nullptr;
            const std::uint16_t m=static_cast<std::uint16_t>((bankSlotMask?bankSlotMask[b]:fullSlotMask)&fullSlotMask);
            if(m!=0u&&bankCompatible(bi)) {
                bankImpls[b]=bi;
                bankSamePose[b]=(bi->signature.pointing==sig.pointing&&bi->signature.up==sig.up);
                pairMask[b]=m;
                unionMask=static_cast<std::uint16_t>(unionMask|m);
                anyPrimary=true;
            }
        }

        const Impl* extraImpls[kMaxExtra]{};
        bool extraActive[kMaxExtra]{};
        bool extraSamePose[kMaxExtra]{};
        bool anyExtra=false;
        if(extraCount>0u) {
            for(unsigned e=0u;e<extraCount;++e) {
                outExtraDots[e]=0.0;outExtraMaxErrors[e]=baseMaxErr;outExtraOk[e]=0u;
            }
            const auto& br=*baseRegion;
            const bool baseValid=std::all_of(br.begin(),br.end(),[](double x){return std::isfinite(x)&&std::abs(x)<=1.55;})&&
                (br[1]>br[0])&&(br[3]>br[2]);
            if(baseValid) {
                for(unsigned e=0u;e<extraCount;++e) {
                    const Impl* ei=(extraBanks&&extraBanks[e])?extraBanks[e]->implementation_.get():nullptr;
                    if(bankCompatible(ei)) {
                        extraImpls[e]=ei;extraActive[e]=true;anyExtra=true;
                        extraSamePose[e]=(ei->signature.pointing==sig.pointing&&ei->signature.up==sig.up);
                    }
                }
            }
        }
        if(!anyPrimary&&!anyExtra)return true;

        struct MbSlotMeta {
            bool active,empty,validRegion,tanReady;
            double regLeftD,regRightD,regBottomD,regTopD;
            L regLeft,regRight,regBottom,regTop;
            I tanBottom,tanTop;
            unsigned colLo,colHi,activeRow0,activeRowEnd;
            unsigned lowerIdx,topIdx,heightIdx;
            double baseErr;
            ColumnEdgeCache edgeCache;
        };
        struct MbEdgeRootCache {
            std::uint32_t gen=0u;
            unsigned char count=0u;
            unsigned char valid=0u;
            std::array<I,2> roots{};
        };
        struct MbLowerBuf {
            double regBottomD;
            unsigned row0,rowEnd,botActiveEnd;
            double maxLowerV,maxLowerE;
            alignas(32) double lowerV[128];
            alignas(32) double lowerE[128];
        };
        struct MbHeightBuf {
            unsigned lowerIdx,row0,rowEnd;
            double regTopD;
            Mid heightMid[128];
            alignas(32) double heightV[128],heightE[128];
        };
        struct MbUncutWork {
            unsigned s;
            unsigned rBegin,effEnd,split,rBot;
            bool fullCert;
            double fullBound;
        };
        struct MbCutWork {
            unsigned s,uniqIdx;
            double x0D,x1D;
            unsigned rBegin,rEnd,effEnd,rBotEnd;
            bool fullCert,gndCert,horCert;
            double fullBound,gndClamped,gndBound,horBound;
        };
        struct alignas(64) MultiBankScratchV5 {
            MbSlotMeta slots[17];
            MbLowerBuf lowerBufs[17];
            MbHeightBuf heightBufs[17];
            MbUncutWork uncutList[16];
            MbUncutWork uncut7List[16];
            MbCutWork cutList[16];
            MbCutWork cut7List[16];
            std::array<Mid,4> uniqStored[17];
            std::array<Mid,8> uniqStored7[17];
            double pairDot[kMaxBanks][kMaxSlots];
            double pairErr[kMaxBanks][kMaxSlots];
            double extraDot[kMaxExtra];
            double extraErr[kMaxExtra];
            Mid clipLowerMid[128];
            double colField[128];
            double colError[128];
            unsigned clipRowList[128];
            std::uint32_t rootGen=0u;
            MbEdgeRootCache botRootCache[kMaxBanks+kMaxExtra][17];
            MbEdgeRootCache topRootCache[kMaxBanks+kMaxExtra][17];
        };
        thread_local MultiBankScratchV5 mbScratch;
        if(++mbScratch.rootGen==0u) {
            for(unsigned bi=0u;bi<kMaxBanks+kMaxExtra;++bi) {
                for(unsigned ei=0u;ei<17u;++ei) {
                    mbScratch.botRootCache[bi][ei].gen=0u;
                    mbScratch.topRootCache[bi][ei].gen=0u;
                }
            }
            mbScratch.rootGen=1u;
        }
        const std::uint32_t curRootGen=mbScratch.rootGen;
        auto* slots=mbScratch.slots;
        auto* lowerBufs=mbScratch.lowerBufs;
        auto* heightBufs=mbScratch.heightBufs;
        auto* uncutList=mbScratch.uncutList;
        auto* uncut7List=mbScratch.uncut7List;
        auto* cutList=mbScratch.cutList;
        auto* cut7List=mbScratch.cut7List;
        auto* uniqStored=mbScratch.uniqStored;
        auto* uniqStored7=mbScratch.uniqStored7;

        const unsigned totalSlots=count+(anyExtra?1u:0u);
        unsigned unionColLo=sig.width,unionColHi=0u;
        double primMinBotD=1e30,primMaxBotD=-1e30,primMinTopD=1e30,primMaxTopD=-1e30;
        bool hasCachedWScan=false;
        unsigned cacheCLo=0u,cacheCHi=0u,cacheEffLo=0u,cacheEffHi=0u,cacheWMinR=0u,cacheWMaxR=0u;
        std::uint16_t validSlotMask=0u,emptySlotMask=0u;

        for(unsigned s=0u;s<totalSlots;++s) {
            auto& sm=slots[s];
            sm.active=false;sm.empty=false;sm.validRegion=false;sm.tanReady=false;
            sm.tanBottom=invalid();sm.tanTop=invalid();
            sm.heightIdx=0xFFFFFFFFu;
            sm.edgeCache.s0.valid=false;sm.edgeCache.s1.valid=false;
            sm.baseErr=baseMaxErr;
            if(s<count&&(unionMask&static_cast<std::uint16_t>(1u<<s))==0u)continue;
            const auto& reg=(s<count)?regions[s]:*baseRegion;
            if(s<count&&(!std::all_of(reg.begin(),reg.end(),[](double x){return std::isfinite(x)&&std::abs(x)<=1.55;})||
               !(reg[1]>reg[0])||!(reg[3]>reg[2])))continue;
            sm.validRegion=true;
            if(s<count)validSlotMask=static_cast<std::uint16_t>(validSlotMask|(1u<<s));
            sm.regLeftD=std::max(leftD,reg[0]);
            sm.regRightD=std::min(rightD,reg[1]);
            sm.regBottomD=std::max(bottomD,reg[2]);
            sm.regTopD=std::min(topD,reg[3]);
            sm.regLeft=static_cast<L>(sm.regLeftD);
            sm.regRight=static_cast<L>(sm.regRightD);
            sm.regBottom=static_cast<L>(sm.regBottomD);
            sm.regTop=static_cast<L>(sm.regTopD);
            if(!(sm.regRightD>sm.regLeftD&&sm.regTopD>sm.regBottomD)) {
                sm.empty=true;
                if(s<count)emptySlotMask=static_cast<std::uint16_t>(emptySlotMask|(1u<<s));
                continue;
            }
            const double regSpanHi=nextUpPositiveDAvx2(static_cast<double>(up(static_cast<L>(sm.regTopD)-static_cast<L>(sm.regBottomD))));
            const double tail12Hi=(regSpanHi*q12Hi/pitchD)*(1.0+32.0*depsilon);
            const bool omitAt12=std::isfinite(tail12Hi)&&tail12Hi<=5e-19;
            const double omitted12Err=omitAt12?upperPositiveD<32>(tail12Hi+extraTailD):-1.0;
            if(omitAt12&&(!std::isfinite(omitted12Err)||omitted12Err>fieldBudget)) {
                sm.validRegion=false;
                if(s<count)validSlotMask=static_cast<std::uint16_t>(validSlotMask&~(1u<<s));
                continue;
            }
            const int cLoInt=static_cast<int>(std::floor((sm.regLeftD-margin9)/pitchD+0.5*sig.width))-1;
            const int cHiInt=static_cast<int>(std::ceil((sm.regRightD+margin9)/pitchD+0.5*sig.width))+1;
            const unsigned cLo=static_cast<unsigned>(std::clamp(cLoInt,0,static_cast<int>(sig.width)));
            const unsigned cHi=static_cast<unsigned>(std::clamp(cHiInt,0,static_cast<int>(sig.width)));
            unsigned wMinRow=sig.height,wMaxRow=0u,effColLo=cHi,effColHi=cLo;
            if(hasCachedWScan&&cLo==cacheCLo&&cHi==cacheCHi) {
                effColLo=cacheEffLo;effColHi=cacheEffHi;wMinRow=cacheWMinR;wMaxRow=cacheWMaxR;
            } else {
                for(unsigned col=cLo;col<cHi;++col) {
                    const unsigned r0=weights.rowBegin[col],r1=weights.rowEnd[col];
                    if(r0>=r1)continue;
                    if(col<effColLo)effColLo=col;
                    effColHi=col+1u;
                    if(r0<wMinRow)wMinRow=r0;
                    if(r1>wMaxRow)wMaxRow=r1;
                }
                hasCachedWScan=true;cacheCLo=cLo;cacheCHi=cHi;
                cacheEffLo=effColLo;cacheEffHi=effColHi;cacheWMinR=wMinRow;cacheWMaxR=wMaxRow;
            }
            if(effColLo>=effColHi||wMinRow>=wMaxRow) {
                sm.empty=true;
                if(s<count)emptySlotMask=static_cast<std::uint16_t>(emptySlotMask|(1u<<s));
                continue;
            }
            sm.colLo=effColLo;sm.colHi=effColHi;
            unsigned r0=0u,r1=sig.height;
            if(omitAt12) {
                const int bRow=static_cast<int>(std::floor((sm.regBottomD-gap12)/pitchD+0.5*sig.height))-1;
                const int eRow=static_cast<int>(std::ceil((sm.regTopD+gap12)/pitchD+0.5*sig.height))+1;
                r0=static_cast<unsigned>(std::clamp(bRow,0,static_cast<int>(sig.height)));
                r1=static_cast<unsigned>(std::clamp(eRow,0,static_cast<int>(sig.height)));
                while(r0<r1) {
                    const double highEdge=(static_cast<double>(r0)-0.5*sig.height+1.0)*pitchD;
                    if(sm.regBottomD-highEdge>=gap12)++r0;else break;
                }
                while(r1>r0) {
                    const double lowEdge=(static_cast<double>(r1-1u)-0.5*sig.height)*pitchD;
                    if(lowEdge-sm.regTopD>=gap12)--r1;else break;
                }
                if(r0>0u||r1<sig.height) {
                    if(omitted12Err>sm.baseErr)sm.baseErr=omitted12Err;
                }
            }
            r0=std::max(r0,wMinRow);r1=std::min(r1,wMaxRow);
            if(r0>=r1) {
                sm.empty=true;
                if(s<count)emptySlotMask=static_cast<std::uint16_t>(emptySlotMask|(1u<<s));
                continue;
            }
            sm.activeRow0=r0;sm.activeRowEnd=r1;
            sm.active=true;
            if(sm.colLo<unionColLo)unionColLo=sm.colLo;
            if(sm.colHi>unionColHi)unionColHi=sm.colHi;
            if(s<count) {
                if(sm.regBottomD<primMinBotD)primMinBotD=sm.regBottomD;
                if(sm.regBottomD>primMaxBotD)primMaxBotD=sm.regBottomD;
                if(sm.regTopD<primMinTopD)primMinTopD=sm.regTopD;
                if(sm.regTopD>primMaxTopD)primMaxTopD=sm.regTopD;
            }
        }

        // Handle empty/invalid slots cleanly up front.
        for(unsigned b=0u;b<bankCount;++b) {
            if(!bankImpls[b])continue;
            const std::uint16_t emptyBits=static_cast<std::uint16_t>(pairMask[b]&emptySlotMask);
            for(unsigned s=0u;s<count;++s) {
                const std::uint16_t bit=static_cast<std::uint16_t>(1u<<s);
                if((emptyBits&bit)!=0u) {
                    const std::size_t idx=static_cast<std::size_t>(b)*count+s;
                    outDots[idx]=0.0;outMaxErrors[idx]=slots[s].baseErr;outOk[idx]=1u;
                }
            }
            pairMask[b]=static_cast<std::uint16_t>(pairMask[b]&validSlotMask&static_cast<std::uint16_t>(~emptySlotMask));
            std::uint16_t rem=pairMask[b];
            while(rem!=0u) {
                const unsigned s=static_cast<unsigned>(__builtin_ctz(rem));
                rem=static_cast<std::uint16_t>(rem&(rem-1u));
                mbScratch.pairDot[b][s]=0.0;
                mbScratch.pairErr[b][s]=slots[s].baseErr;
            }
        }
        if(anyExtra) {
            if(!slots[count].validRegion) {
                for(unsigned e=0u;e<extraCount;++e)extraActive[e]=false;
                anyExtra=false;
            } else if(slots[count].empty) {
                for(unsigned e=0u;e<extraCount;++e) {
                    if(extraActive[e]) {
                        outExtraDots[e]=0.0;outExtraMaxErrors[e]=slots[count].baseErr;outExtraOk[e]=1u;
                        extraActive[e]=false;
                    }
                }
                anyExtra=false;
            } else {
                for(unsigned e=0u;e<extraCount;++e) {
                    if(extraActive[e]) {
                        mbScratch.extraDot[e]=0.0;
                        mbScratch.extraErr[e]=slots[count].baseErr;
                    }
                }
            }
        }
        if(unionColLo>=unionColHi)return true;

        // Deduplicate cutoff-independent lower Gaussian profiles and unique top edges.
        unsigned lowerCount=0u,topEdgeCount=0u;
        double topEdgeValD[17]{};
        L unionRegLeft=right,unionRegRight=left;
        for(unsigned s=0u;s<totalSlots;++s) {
            auto& sm=slots[s];
            if(!sm.active)continue;
            if(sm.regLeft<unionRegLeft)unionRegLeft=sm.regLeft;
            if(sm.regRight>unionRegRight)unionRegRight=sm.regRight;
            unsigned foundTop=topEdgeCount;
            for(unsigned ti=0u;ti<topEdgeCount;++ti)if(topEdgeValD[ti]==sm.regTopD){foundTop=ti;break;}
            if(foundTop==topEdgeCount){topEdgeValD[topEdgeCount]=sm.regTopD;++topEdgeCount;}
            sm.topIdx=foundTop;
            bool reused=false;
            for(unsigned li=0u;li<lowerCount;++li) {
                if(lowerBufs[li].regBottomD==sm.regBottomD&&
                   lowerBufs[li].row0<=sm.activeRow0&&lowerBufs[li].rowEnd>=sm.activeRowEnd) {
                    sm.lowerIdx=li;reused=true;break;
                }
            }
            if(reused)continue;
            const unsigned li=lowerCount++;
            sm.lowerIdx=li;
            auto& lb=lowerBufs[li];
            lb.regBottomD=sm.regBottomD;
            unsigned r0=sm.activeRow0,r1=sm.activeRowEnd;
            for(unsigned s2=s+1u;s2<totalSlots;++s2) {
                if(slots[s2].active&&slots[s2].regBottomD==sm.regBottomD) {
                    if(slots[s2].activeRow0<r0)r0=slots[s2].activeRow0;
                    if(slots[s2].activeRowEnd>r1)r1=slots[s2].activeRowEnd;
                }
            }
            lb.row0=r0;lb.rowEnd=r1;lb.botActiveEnd=r0;
            lb.maxLowerV=0.0;lb.maxLowerE=0.0;
        }
        bool botTanReady[17]{},topTanReady[17]{};
        I botTanI[17]{},topTanI[17]{};
        Ball botTanB[17]{},topTanB[17]{};
        const auto& cellsTbl=decodedCellsV5();
        const __m256d vZero=_mm256_setzero_pd(),vSigma=_mm256_set1_pd(sigmaD);
        const Ball4Avx2 invSigmaB4{_mm256_set1_pd(invSigmaB.value),_mm256_set1_pd(invSigmaB.radius)};
        const Ball4Avx2 inv3B4{_mm256_set1_pd(inv3B.value),_mm256_set1_pd(inv3B.radius)};
        Ball4Avx2 invK4[8];
        for(unsigned k=0u;k<8u;++k)invK4[k]={_mm256_set1_pd(invK[k].value),_mm256_set1_pd(invK[k].radius)};
        const auto tMbLow0=diagOn()?diagNowUs():0ull;
        for(unsigned li=0u;li<lowerCount;) {
            const unsigned gLen=std::min(4u,lowerCount-li);
            unsigned r0=lowerBufs[li].row0,r1=lowerBufs[li].rowEnd;
            for(unsigned k=1u;k<gLen;++k) {
                if(lowerBufs[li+k].row0<r0)r0=lowerBufs[li+k].row0;
                if(lowerBufs[li+k].rowEnd>r1)r1=lowerBufs[li+k].rowEnd;
            }
            if(gLen>=2u) {
                alignas(32) double botD4[4];
                double minBotD=lowerBufs[li].regBottomD,maxBotD=minBotD;
                for(unsigned k=0u;k<gLen;++k) {
                    const double rb=lowerBufs[li+k].regBottomD;
                    botD4[k]=rb;
                    if(rb<minBotD)minBotD=rb;
                    if(rb>maxBotD)maxBotD=rb;
                }
                for(unsigned k=gLen;k<4u;++k)botD4[k]=botD4[0];
                const double invPitchD=1.0/pitchD,halfH=0.5*sig.height;
                unsigned fullEnd=static_cast<unsigned>(std::clamp(static_cast<int>(std::floor((minBotD-gap12)*invPitchD+halfH))-1,static_cast<int>(r0),static_cast<int>(r1)));
                while(fullEnd<r1&&((static_cast<double>(fullEnd)-halfH+1.0)*pitchD<=minBotD-gap12))++fullEnd;
                unsigned actEnd=static_cast<unsigned>(std::clamp(static_cast<int>(std::ceil((maxBotD+gap12)*invPitchD+halfH))+1,static_cast<int>(fullEnd),static_cast<int>(r1)));
                while(actEnd>fullEnd&&((static_cast<double>(actEnd-1u)-halfH)*pitchD>=maxBotD+gap12))--actEnd;
                for(unsigned k=0u;k<gLen;++k) {
                    auto& lb=lowerBufs[li+k];
                    const unsigned fLo=std::max(r0,lb.row0),fHi=std::min(fullEnd,lb.rowEnd);
                    if(fLo<fHi) {
                        for(unsigned row=fLo;row<fHi;++row){lb.lowerV[row]=pitchD;lb.lowerE[row]=lowerPitchErr;}
                        if(pitchD>lb.maxLowerV)lb.maxLowerV=pitchD;
                        if(lowerPitchErr>lb.maxLowerE)lb.maxLowerE=lowerPitchErr;
                        lb.botActiveEnd=fHi;
                    }
                    const unsigned zLo=std::max(actEnd,lb.row0),zHi=std::min(r1,lb.rowEnd);
                    if(zLo<zHi) {
                        for(unsigned row=zLo;row<zHi;++row){lb.lowerV[row]=0.0;lb.lowerE[row]=lowerZeroErr;}
                        if(lowerZeroErr>lb.maxLowerE)lb.maxLowerE=lowerZeroErr;
                    }
                }
                const Ball4Avx2 botB4{_mm256_load_pd(botD4),vZero};
                bool allPrev=false;
                double prevHighShared=0.0;
                Ball4Avx2 prevPrim4{vZero,vZero};
                bool hasPrev[4]={false,false,false,false};
                double prevHigh[4]={0.0,0.0,0.0,0.0};
                Ball prevPrim[4];
                for(unsigned row=fullEnd;row<actEnd;++row) {
                    const double lowEdge=(static_cast<double>(row)-0.5*sig.height)*pitchD,highEdge=lowEdge+pitchD;
                    unsigned st[4];
                    bool allFull=true,allZero=true,allAct=true;
                    for(unsigned k=0u;k<gLen;++k) {
                        const double rbD=lowerBufs[li+k].regBottomD;
                        if(highEdge<=rbD-gap12){st[k]=0u;allZero=false;allAct=false;}
                        else if(lowEdge>=rbD+gap12){st[k]=1u;allFull=false;allAct=false;}
                        else {st[k]=2u;allFull=false;allZero=false;}
                    }
                    if(allFull) {
                        for(unsigned k=0u;k<gLen;++k) {
                            auto& lb=lowerBufs[li+k];
                            hasPrev[k]=false;
                            if(row>=lb.row0&&row<lb.rowEnd) {
                                lb.lowerV[row]=pitchD;lb.lowerE[row]=lowerPitchErr;
                                if(pitchD>lb.maxLowerV)lb.maxLowerV=pitchD;
                                if(lowerPitchErr>lb.maxLowerE)lb.maxLowerE=lowerPitchErr;
                                lb.botActiveEnd=row+1u;
                            }
                        }
                        allPrev=false;continue;
                    }
                    if(allZero) {
                        for(unsigned k=0u;k<gLen;++k) {
                            auto& lb=lowerBufs[li+k];
                            hasPrev[k]=false;
                            if(row>=lb.row0&&row<lb.rowEnd) {
                                lb.lowerV[row]=0.0;lb.lowerE[row]=lowerZeroErr;
                                if(lowerZeroErr>lb.maxLowerE)lb.maxLowerE=lowerZeroErr;
                            }
                        }
                        allPrev=false;continue;
                    }
                    if(allAct) {
                        Ball4Avx2 botA4=prevPrim4,botB4Out{vZero,vZero};
                        const bool needA=!(allPrev&&lowEdge==prevHighShared);
                        for(unsigned edgeStep=needA?0u:1u;edgeStep<2u;++edgeStep) {
                            const double yEdge=edgeStep?highEdge:lowEdge;
                            const Ball4Avx2 z4=b4Mul(b4Sub(botB4,{_mm256_set1_pd(yEdge),vZero}),invSigmaB4);
                            alignas(32) double zv[4],zr[4],x4[4],r4[4],qv[4],qr[4],pv[4],pr[4];
                            _mm256_store_pd(zv,z4.v);_mm256_store_pd(zr,z4.r);
                            bool sameCell=true;
                            unsigned cell0=48u;
                            for(unsigned k=0u;k<gLen;++k) {
                                const double ax=std::abs(zv[k]);
                                if(!std::isfinite(zv[k])||!std::isfinite(zr[k])||!(zr[k]>=0.0)||ax>=12.0){sameCell=false;}
                                else {
                                    const unsigned cIdx=std::min(47u,static_cast<unsigned>(ax*4.0));
                                    if(k==0u)cell0=cIdx;else if(cIdx!=cell0)sameCell=false;
                                    x4[k]=ax;r4[k]=zr[k];
                                }
                            }
                            if(sameCell) {
                                for(unsigned k=gLen;k<4u;++k){x4[k]=x4[0];r4[k]=r4[0];}
                                evalNormalPair4SameCellAvx2(cellsTbl[cell0],x4,r4,qv,qr,pv,pr);
                            } else {
                                for(unsigned k=0u;k<gLen;++k) {
                                    Ball t,d;
                                    fastNormalPairAvx2({zv[k],zr[k]},t,d);
                                    qv[k]=t.value;qr[k]=t.radius;pv[k]=d.value;pr[k]=d.radius;
                                }
                                for(unsigned k=gLen;k<4u;++k){qv[k]=qv[0];qr[k]=qr[0];pv[k]=pv[0];pr[k]=pr[0];}
                            }
                            const Ball4Avx2 tail4{_mm256_load_pd(qv),_mm256_load_pd(qr)};
                            const Ball4Avx2 dens4{_mm256_load_pd(pv),_mm256_load_pd(pr)};
                            const Ball4Avx2 zt4=b4Mul(z4,tail4);
                            const Ball4Avx2 posP=b4Add(z4,b4Add(b4Neg(zt4),dens4));
                            const Ball4Avx2 negP=b4Add(zt4,dens4);
                            const __m256d maskGe0=_mm256_cmp_pd(z4.v,vZero,_CMP_GE_OQ);
                            const Ball4Avx2 prim4{_mm256_blendv_pd(negP.v,posP.v,maskGe0),
                                                  _mm256_blendv_pd(negP.r,posP.r,maskGe0)};
                            if(edgeStep)botB4Out=prim4;else botA4=prim4;
                        }
                        const Ball4Avx2 a4=b4MulPos(b4Sub(botA4,botB4Out),vSigma);
                        alignas(32) double av[4],ar[4],bv[4],br[4];
                        _mm256_store_pd(av,a4.v);_mm256_store_pd(ar,a4.r);
                        _mm256_store_pd(bv,botB4Out.v);_mm256_store_pd(br,botB4Out.r);
                        prevPrim4=botB4Out;prevHighShared=highEdge;allPrev=true;
                        for(unsigned k=0u;k<gLen;++k) {
                            auto& lb=lowerBufs[li+k];
                            hasPrev[k]=true;prevHigh[k]=highEdge;prevPrim[k]={bv[k],br[k]};
                            if(row>=lb.row0&&row<lb.rowEnd) {
                                const Mid lm=(ar[k]>=0.0&&av[k]-ar[k]>=0.0&&av[k]+ar[k]<=pitchD)
                                    ?Mid{av[k],fastNextUpPositiveDAvx2(ar[k])}
                                    :clampBallToMidAvx2({av[k],ar[k]},0.0,pitchD);
                                if(!std::isfinite(lm.error))return false;
                                lb.lowerV[row]=lm.value;lb.lowerE[row]=lm.error;
                                if(lm.value>lb.maxLowerV)lb.maxLowerV=lm.value;
                                if(lm.error>lb.maxLowerE)lb.maxLowerE=lm.error;
                                lb.botActiveEnd=row+1u;
                            }
                        }
                        continue;
                    }
                    allPrev=false;
                    for(unsigned k=0u;k<gLen;++k) {
                        auto& lb=lowerBufs[li+k];
                        if(row<lb.row0||row>=lb.rowEnd){hasPrev[k]=false;continue;}
                        if(st[k]==0u) {
                            lb.lowerV[row]=pitchD;lb.lowerE[row]=lowerPitchErr;
                            if(pitchD>lb.maxLowerV)lb.maxLowerV=pitchD;
                            if(lowerPitchErr>lb.maxLowerE)lb.maxLowerE=lowerPitchErr;
                            lb.botActiveEnd=row+1u;hasPrev[k]=false;
                        } else if(st[k]==1u) {
                            lb.lowerV[row]=0.0;lb.lowerE[row]=lowerZeroErr;
                            if(lowerZeroErr>lb.maxLowerE)lb.maxLowerE=lowerZeroErr;
                            hasPrev[k]=false;
                        } else {
                            const Ball bB(lb.regBottomD);
                            const Ball botA=(hasPrev[k]&&lowEdge==prevHigh[k])
                                ?prevPrim[k]:fastGaussianPrimitiveAvx2((bB-Ball(lowEdge))*invSigmaB);
                            const Ball botB=fastGaussianPrimitiveAvx2((bB-Ball(highEdge))*invSigmaB);
                            hasPrev[k]=true;prevHigh[k]=highEdge;prevPrim[k]=botB;
                            const Ball aBall=mulPosExact(botA-botB,sigmaD);
                            const Mid lm=clampBallToMidAvx2(aBall,0.0,pitchD);
                            if(!std::isfinite(lm.error))return false;
                            lb.lowerV[row]=lm.value;lb.lowerE[row]=lm.error;
                            if(lm.value>lb.maxLowerV)lb.maxLowerV=lm.value;
                            if(lm.error>lb.maxLowerE)lb.maxLowerE=lm.error;
                            lb.botActiveEnd=row+1u;
                        }
                    }
                }
            } else {
                auto& lb=lowerBufs[li];
                if(!fillLowerSingleAvx2(lb.regBottomD,r0,r1,gap12,lowerPitchErr,lowerZeroErr,
                    lb.lowerV,lb.lowerE,lb.maxLowerV,lb.maxLowerE,lb.botActiveEnd))return false;
            }
            li+=gLen;
        }
        if(tMbLow0)gDiagConicV5.mbLowerUs.fetch_add(diagNowUs()-tMbLow0,std::memory_order_relaxed);
        double maxBatchLowerV=0.0,maxBatchLowerE=0.0;
        for(unsigned li=0u;li<lowerCount;++li) {
            if(lowerBufs[li].maxLowerV>maxBatchLowerV)maxBatchLowerV=lowerBufs[li].maxLowerV;
            if(lowerBufs[li].maxLowerE>maxBatchLowerE)maxBatchLowerE=lowerBufs[li].maxLowerE;
        }

        unsigned heightCount=0u;
        bool allHeightsComputed=false;
        const auto ensureAllHeights=[&]() __attribute__((target("avx2,fma"))) -> bool {
            if(allHeightsComputed)return true;
            allHeightsComputed=true;
            const auto tH0=diagOn()?diagNowUs():0ull;
            struct HG { std::uint64_t t; ~HG(){ if(t)gDiagConicV5.mbHeightUs.fetch_add(diagNowUs()-t,std::memory_order_relaxed); } } hg{tH0};
            for(unsigned s=0u;s<totalSlots;++s) {
                auto& sm=slots[s];
                if(!sm.active||sm.heightIdx!=0xFFFFFFFFu)continue;
                bool reused=false;
                for(unsigned hi=0u;hi<heightCount;++hi) {
                    if(heightBufs[hi].lowerIdx==sm.lowerIdx&&heightBufs[hi].regTopD==sm.regTopD&&
                       heightBufs[hi].row0<=sm.activeRow0&&heightBufs[hi].rowEnd>=sm.activeRowEnd) {
                        sm.heightIdx=hi;reused=true;break;
                    }
                }
                if(reused)continue;
                const unsigned hi=heightCount++;
                sm.heightIdx=hi;
                auto& hb=heightBufs[hi];
                hb.lowerIdx=sm.lowerIdx;hb.regTopD=sm.regTopD;
                unsigned r0=sm.activeRow0,r1=sm.activeRowEnd;
                for(unsigned s2=s+1u;s2<totalSlots;++s2) {
                    if(slots[s2].active&&slots[s2].lowerIdx==sm.lowerIdx&&slots[s2].regTopD==sm.regTopD) {
                        if(slots[s2].activeRow0<r0)r0=slots[s2].activeRow0;
                        if(slots[s2].activeRowEnd>r1)r1=slots[s2].activeRowEnd;
                    }
                }
                hb.row0=r0;hb.rowEnd=r1;
            }
            double uniqTopD[17]{};
            unsigned uniqTopR0[17]{},uniqTopR1[17]{},hbTopIdx[17]{};
            unsigned nTop=0u;
            for(unsigned hi=0u;hi<heightCount;++hi) {
                const double rtD=heightBufs[hi].regTopD;
                unsigned found=nTop;
                for(unsigned ti=0u;ti<nTop;++ti)if(uniqTopD[ti]==rtD){found=ti;break;}
                if(found==nTop) {
                    uniqTopD[nTop]=rtD;uniqTopR0[nTop]=heightBufs[hi].row0;uniqTopR1[nTop]=heightBufs[hi].rowEnd;
                    ++nTop;
                } else {
                    if(heightBufs[hi].row0<uniqTopR0[found])uniqTopR0[found]=heightBufs[hi].row0;
                    if(heightBufs[hi].rowEnd>uniqTopR1[found])uniqTopR1[found]=heightBufs[hi].rowEnd;
                }
                hbTopIdx[hi]=found;
            }
            alignas(32) double topV[17][128];
            alignas(32) double topE[17][128];
            for(unsigned ti=0u;ti<nTop;) {
                const unsigned gLen=std::min(4u,nTop-ti);
                unsigned r0=uniqTopR0[ti],r1=uniqTopR1[ti];
                for(unsigned k=1u;k<gLen;++k) {
                    if(uniqTopR0[ti+k]<r0)r0=uniqTopR0[ti+k];
                    if(uniqTopR1[ti+k]>r1)r1=uniqTopR1[ti+k];
                }
                if(gLen>=2u) {
                    alignas(32) double topD4[4];
                    for(unsigned k=0u;k<gLen;++k)topD4[k]=uniqTopD[ti+k];
                    for(unsigned k=gLen;k<4u;++k)topD4[k]=topD4[0];
                    const Ball4Avx2 topB4{_mm256_load_pd(topD4),vZero};
                    bool allPrev=false;double prevHighShared=0.0;Ball4Avx2 prevPrim4{vZero,vZero};
                    bool hasPrev[4]={false,false,false,false};double prevHigh[4]={};Ball prevPrim[4];
                    for(unsigned row=r0;row<r1;++row) {
                        const double lowEdge=(static_cast<double>(row)-0.5*sig.height)*pitchD,highEdge=lowEdge+pitchD;
                        unsigned st[4];bool allFull=true,allZero=true,allAct=true;
                        for(unsigned k=0u;k<gLen;++k) {
                            const double rtD=uniqTopD[ti+k];
                            if(highEdge<=rtD-gap12){st[k]=0u;allZero=false;allAct=false;}
                            else if(lowEdge>=rtD+gap12){st[k]=1u;allFull=false;allAct=false;}
                            else {st[k]=2u;allFull=false;allZero=false;}
                        }
                        if(allFull) {
                            for(unsigned k=0u;k<gLen;++k){hasPrev[k]=false;topV[ti+k][row]=pitchD;topE[ti+k][row]=lowerPitchErr;}
                            allPrev=false;continue;
                        }
                        if(allZero) {
                            for(unsigned k=0u;k<gLen;++k){hasPrev[k]=false;topV[ti+k][row]=0.0;topE[ti+k][row]=lowerZeroErr;}
                            allPrev=false;continue;
                        }
                        if(allAct) {
                            Ball4Avx2 topA4=prevPrim4,topB4Out{vZero,vZero};
                            const bool needA=!(allPrev&&lowEdge==prevHighShared);
                            for(unsigned edgeStep=needA?0u:1u;edgeStep<2u;++edgeStep) {
                                const double yEdge=edgeStep?highEdge:lowEdge;
                                const Ball4Avx2 z4=b4Mul(b4Sub(topB4,{_mm256_set1_pd(yEdge),vZero}),invSigmaB4);
                                alignas(32) double zv[4],zr[4],x4[4],r4[4],qv[4],qr[4],pv[4],pr[4];
                                _mm256_store_pd(zv,z4.v);_mm256_store_pd(zr,z4.r);
                                bool sameCell=true;unsigned cell0=48u;
                                for(unsigned k=0u;k<gLen;++k) {
                                    const double ax=std::abs(zv[k]);
                                    if(!std::isfinite(zv[k])||!std::isfinite(zr[k])||!(zr[k]>=0.0)||ax>=12.0)sameCell=false;
                                    else {
                                        const unsigned cIdx=std::min(47u,static_cast<unsigned>(ax*4.0));
                                        if(k==0u)cell0=cIdx;else if(cIdx!=cell0)sameCell=false;
                                        x4[k]=ax;r4[k]=zr[k];
                                    }
                                }
                                if(sameCell) {
                                    for(unsigned k=gLen;k<4u;++k){x4[k]=x4[0];r4[k]=r4[0];}
                                    evalNormalPair4SameCellAvx2(cellsTbl[cell0],x4,r4,qv,qr,pv,pr);
                                } else {
                                    for(unsigned k=0u;k<gLen;++k) {
                                        Ball t,d;fastNormalPairAvx2({zv[k],zr[k]},t,d);
                                        qv[k]=t.value;qr[k]=t.radius;pv[k]=d.value;pr[k]=d.radius;
                                    }
                                    for(unsigned k=gLen;k<4u;++k){qv[k]=qv[0];qr[k]=qr[0];pv[k]=pv[0];pr[k]=pr[0];}
                                }
                                const Ball4Avx2 tail4{_mm256_load_pd(qv),_mm256_load_pd(qr)};
                                const Ball4Avx2 dens4{_mm256_load_pd(pv),_mm256_load_pd(pr)};
                                const Ball4Avx2 zt4=b4Mul(z4,tail4);
                                const Ball4Avx2 posP=b4Add(z4,b4Add(b4Neg(zt4),dens4));
                                const Ball4Avx2 negP=b4Add(zt4,dens4);
                                const __m256d maskGe0=_mm256_cmp_pd(z4.v,vZero,_CMP_GE_OQ);
                                const Ball4Avx2 prim4{_mm256_blendv_pd(negP.v,posP.v,maskGe0),_mm256_blendv_pd(negP.r,posP.r,maskGe0)};
                                if(edgeStep)topB4Out=prim4;else topA4=prim4;
                            }
                            const Ball4Avx2 b4=b4MulPos(b4Sub(topA4,topB4Out),vSigma);
                            alignas(32) double bv[4],br[4],pv4[4],pr4[4];
                            _mm256_store_pd(bv,b4.v);_mm256_store_pd(br,b4.r);
                            _mm256_store_pd(pv4,topB4Out.v);_mm256_store_pd(pr4,topB4Out.r);
                            prevPrim4=topB4Out;prevHighShared=highEdge;allPrev=true;
                            for(unsigned k=0u;k<gLen;++k) {
                                hasPrev[k]=true;prevHigh[k]=highEdge;prevPrim[k]={pv4[k],pr4[k]};
                                topV[ti+k][row]=bv[k];topE[ti+k][row]=br[k];
                            }
                            continue;
                        }
                        allPrev=false;
                        for(unsigned k=0u;k<gLen;++k) {
                            if(row<uniqTopR0[ti+k]||row>=uniqTopR1[ti+k]){hasPrev[k]=false;continue;}
                            if(st[k]==0u){topV[ti+k][row]=pitchD;topE[ti+k][row]=lowerPitchErr;hasPrev[k]=false;}
                            else if(st[k]==1u){topV[ti+k][row]=0.0;topE[ti+k][row]=lowerZeroErr;hasPrev[k]=false;}
                            else {
                                const Ball tB(uniqTopD[ti+k]);
                                const Ball topA=(hasPrev[k]&&lowEdge==prevHigh[k])?prevPrim[k]:fastGaussianPrimitiveAvx2((tB-Ball(lowEdge))*invSigmaB);
                                const Ball topB=fastGaussianPrimitiveAvx2((tB-Ball(highEdge))*invSigmaB);
                                hasPrev[k]=true;prevHigh[k]=highEdge;prevPrim[k]=topB;
                                const Ball bBall=mulPosExact(topA-topB,sigmaD);
                                topV[ti+k][row]=bBall.value;topE[ti+k][row]=bBall.radius;
                            }
                        }
                    }
                } else {
                    const double rtD=uniqTopD[ti];
                    const Ball topBall(rtD);
                    bool hasPrevTop=false;double prevTopHigh=0.0;Ball prevTopPrim;
                    for(unsigned row=r0;row<r1;++row) {
                        const double lowEdge=(static_cast<double>(row)-0.5*sig.height)*pitchD,highEdge=lowEdge+pitchD;
                        if(highEdge<=rtD-gap12){topV[ti][row]=pitchD;topE[ti][row]=lowerPitchErr;hasPrevTop=false;}
                        else if(lowEdge>=rtD+gap12){topV[ti][row]=0.0;topE[ti][row]=lowerZeroErr;hasPrevTop=false;}
                        else {
                            const Ball topA=(hasPrevTop&&lowEdge==prevTopHigh)?prevTopPrim:fastGaussianPrimitiveAvx2((topBall-Ball(lowEdge))*invSigmaB);
                            const Ball topB=fastGaussianPrimitiveAvx2((topBall-Ball(highEdge))*invSigmaB);
                            hasPrevTop=true;prevTopHigh=highEdge;prevTopPrim=topB;
                            const Ball bBall=mulPosExact(topA-topB,sigmaD);
                            topV[ti][row]=bBall.value;topE[ti][row]=bBall.radius;
                        }
                    }
                }
                ti+=gLen;
            }
            for(unsigned hi=0u;hi<heightCount;++hi) {
                auto& hb=heightBufs[hi];
                const auto& lb=lowerBufs[hb.lowerIdx];
                const unsigned ti=hbTopIdx[hi];
                for(unsigned row=hb.row0;row<hb.rowEnd;++row) {
                    const Ball diff=Ball{topV[ti][row],topE[ti][row]}-Ball{lb.lowerV[row],lb.lowerE[row]};
                    const Mid hm=(diff.radius>=0.0&&diff.value-diff.radius>=0.0&&diff.value+diff.radius<=pitchD)
                        ?Mid{diff.value,fastNextUpPositiveDAvx2(diff.radius)}
                        :clampBallToMidAvx2(diff,0.0,pitchD);
                    if(!std::isfinite(hm.error))return false;
                    hb.heightMid[row]=hm;hb.heightV[row]=hm.value;hb.heightE[row]=hm.error;
                }
            }
            return true;
        };
        const auto ensureHeightFor=[&](unsigned s) -> bool {
            if(slots[s].heightIdx!=0xFFFFFFFFu)return true;
            return ensureAllHeights()&&slots[s].heightIdx!=0xFFFFFFFFu;
        };
        const auto ensureSlotTan=[&](unsigned s) -> bool {
            auto& sm=slots[s];
            if(sm.tanReady)return sm.tanBottom.valid()&&sm.tanTop.valid();
            sm.tanReady=true;
            const unsigned li=sm.lowerIdx,ti=sm.topIdx;
            if(!botTanReady[li]) {
                botTanReady[li]=true;
                botTanI[li]=tanPointV5(sm.regBottom);
                botTanB[li]=botTanI[li].valid()?ball(botTanI[li]):badBall();
            }
            if(!topTanReady[ti]) {
                topTanReady[ti]=true;
                topTanI[ti]=tanPointV5(sm.regTop);
                topTanB[ti]=topTanI[ti].valid()?ball(topTanI[ti]):badBall();
            }
            sm.tanBottom=botTanI[li];
            sm.tanTop=topTanI[ti];
            return sm.tanBottom.valid()&&sm.tanTop.valid();
        };

        struct MbPrevEdge7 {
            std::uint64_t pixBits=0u;
            unsigned count=0u;
            double bound[17]{};
            Ball prims[17][8]{};
        } mbPrevEdge7[2]{};

        for(unsigned col=unionColLo;col<unionColHi;++col) {
            const unsigned wR0=weights.rowBegin[col],wR1=weights.rowEnd[col];
            if(wR0>=wR1)continue;
            const auto& refCol=columns[col];
            const double* colWBase=weights.weights+weights.colOffsets[col];
            const double xDomLoD=refCol.xDomLoD,xDomHiD=refCol.xDomHiD;

            // Prefix sum of non-negative column weights for O(1) ground-row sums from wR0.
            double wPref[129];
            const unsigned wLen=wR1-wR0;
            wPref[0]=0.0;
            for(unsigned i=0u;i<wLen;++i)wPref[i+1u]=wPref[i]+colWBase[i];
            const auto sumW=[&](unsigned r0,unsigned r1) noexcept -> double {
                if(r0>=r1)return 0.0;
                if(r0==wR0)return wPref[r1-wR0];
                return sumWeightsAvx2(colWBase+(r0-wR0),r1-r0);
            };

            // Precompute per-slot column bounds and deduplicated cut (x0D, x1D) table ONCE per column.
            std::uint16_t colActiveMask=0u;
            unsigned slotRBegin[17]{},slotREnd[17]{};
            double slotX0D[17]{},slotX1D[17]{};
            bool slotUncut[17]{};
            unsigned slotUniqIdx[17]{};
            double uniqX0[17]{},uniqX1[17]{};
            unsigned uniqRepSlot[17]{};
            unsigned nUniq=0u;

            for(unsigned s=0u;s<totalSlots;++s) {
                const auto& sm=slots[s];
                if(!sm.active||col<sm.colLo||col>=sm.colHi)continue;
                const unsigned rBegin=std::max(sm.activeRow0,wR0),rEnd=std::min(sm.activeRowEnd,wR1);
                if(rBegin>=rEnd)continue;
                const double x0D=std::max(sm.regLeftD,xDomLoD),x1D=std::min(sm.regRightD,xDomHiD);
                if(!(x1D>x0D))continue;
                slotRBegin[s]=rBegin;slotREnd[s]=rEnd;
                slotX0D[s]=x0D;slotX1D[s]=x1D;
                slotUncut[s]=(x0D==xDomLoD&&x1D==xDomHiD);
                if(s<count)colActiveMask=static_cast<std::uint16_t>(colActiveMask|(1u<<s));
                if(!slotUncut[s]) {
                    unsigned found=nUniq;
                    for(unsigned u=0u;u<nUniq;++u) {
                        if(uniqX0[u]==x0D&&uniqX1[u]==x1D){found=u;break;}
                    }
                    if(found==nUniq) {
                        uniqX0[nUniq]=x0D;uniqX1[nUniq]=x1D;uniqRepSlot[nUniq]=s;
                        ++nUniq;
                    }
                    slotUniqIdx[s]=found;
                } else {
                    slotUniqIdx[s]=0xFFFFFFFFu;
                }
            }
            const bool baseColActive=anyExtra&&slots[count].active&&col>=slots[count].colLo&&col<slots[count].colHi&&
                slotREnd[count]>slotRBegin[count]&&slotX1D[count]>slotX0D[count];
            if(colActiveMask==0u&&!baseColActive)continue;

            // Pre-scan deg-7 demand across active banks on this column so we never compute
            // deg-3 cut moments (and downgrade edgeCache) when any bank will need deg-7.
            bool preferDeg7CutOnCol=false;
            if(nUniq>0u) {
                bool anyWideCentralCut=false;
                for(unsigned u=0u;u<nUniq;++u) {
                    const double x0d=uniqX0[u],x1d=uniqX1[u];
                    if(!(x1d<refCol.pixelLow-7.2*sigmaD||x0d>refCol.pixelHigh+7.2*sigmaD)) {
                        anyWideCentralCut=true;break;
                    }
                }
                if(anyWideCentralCut) {
                    if(colActiveMask!=0u) {
                        for(unsigned b=0u;b<bankCount;++b) {
                            if((pairMask[b]&colActiveMask)!=0u&&bankImpls[b]->colHasDeg3FailHint(col)) {
                                preferDeg7CutOnCol=true;break;
                            }
                        }
                    }
                    if(!preferDeg7CutOnCol&&baseColActive) {
                        for(unsigned e=0u;e<extraCount;++e) {
                            if(extraActive[e]&&extraImpls[e]->colHasDeg3FailHint(col)) {
                                preferDeg7CutOnCol=true;break;
                            }
                        }
                    }
                }
            }

            // Lazy 4-wide cut3 horizontal moments computed AT MOST ONCE per column across ALL banks.
            bool cutMomentsReady=false,cutMomentsFailed=false;
            Mid colMaxMass[4]{{0.0,0.0},{0.0,0.0},{0.0,0.0},{0.0,0.0}};
            double uniqMom4[17]{};
            double colMaxMom4=0.0;
            const ColumnDomPrims* sharedDomPtr=(sharedGeom&&col<sharedGeom->cols.size()&&sharedGeom->cols[col].domPrims.valid)
                ?&sharedGeom->cols[col].domPrims:nullptr;
            const auto ensureCutMoments3Only=[&](const ColumnDomPrims* fallbackDom) __attribute__((target("avx2,fma"))) -> bool {
                if(cutMomentsReady)return true;
                if(cutMomentsFailed||nUniq==0u)return false;
                const auto tMom0=diagOn()?diagNowUs():0ull;
                struct MomG { std::uint64_t t; ~MomG(){ if(t)gDiagConicV5.mbCutMomUs.fetch_add(diagNowUs()-t,std::memory_order_relaxed); } } momG{tMom0};
                const ColumnDomPrims* domPtr=sharedDomPtr?sharedDomPtr:fallbackDom;
                const bool domValid=(domPtr&&domPtr->valid);
                const std::uint64_t pixBits0=gaussianBitsV5(refCol.pixelLow);
                const std::uint64_t pixBits1=gaussianBitsV5(refCol.pixelHigh);
                for(unsigned u0=0u;u0<nUniq;u0+=4u) {
                    const unsigned gLen=std::min(4u,nUniq-u0);
                    Ball4Avx2 loP[2][4],hiP[2][4];
                    for(unsigned side=0u;side<2u;++side) {
                        const double domEdgeD=side?xDomHiD:xDomLoD;
                        for(unsigned edge=0u;edge<2u;++edge) {
                            Ball4Avx2* outP=side?hiP[edge]:loP[edge];
                            const double pixelVal=edge?refCol.pixelHigh:refCol.pixelLow;
                            const std::uint64_t pBits=edge?pixBits1:pixBits0;
                            bool allDom=true,allCache=(edge==0u),allEval=true;
                            bool laneDom[4]{},laneCache[4]{};
                            alignas(32) double bArr[4];
                            for(unsigned k=0u;k<gLen;++k) {
                                const unsigned u=u0+k;
                                const double bv=side?uniqX1[u]:uniqX0[u];
                                bArr[k]=bv;
                                const bool isD=domValid&&(bv==domEdgeD);
                                laneDom[k]=isD;if(!isD)allDom=false;
                                bool isC=false;
                                if(edge==0u&&!isD) {
                                    const auto& cs=side?slots[uniqRepSlot[u]].edgeCache.s1:slots[uniqRepSlot[u]].edgeCache.s0;
                                    isC=cs.valid&&cs.degree>=3u&&cs.bound==bv&&cs.pixelBits==pBits;
                                }
                                laneCache[k]=isC;if(!isC)allCache=false;
                                if(isD||isC)allEval=false;
                            }
                            if(allDom) {
                                const Ball* dp=side?domPtr->hiPrims3[edge]:domPtr->loPrims3[edge];
                                for(unsigned m=0u;m<4u;++m)
                                    outP[m]={_mm256_set1_pd(dp[m].value),_mm256_set1_pd(dp[m].radius)};
                                continue;
                            }
                            if(allCache) {
                                alignas(32) double pv[4][4],pr[4][4];
                                for(unsigned k=0u;k<gLen;++k) {
                                    const auto& cs=side?slots[uniqRepSlot[u0+k]].edgeCache.s1:slots[uniqRepSlot[u0+k]].edgeCache.s0;
                                    for(unsigned m=0u;m<4u;++m){pv[m][k]=cs.prims[m].value;pr[m][k]=cs.prims[m].radius;}
                                }
                                for(unsigned k=gLen;k<4u;++k)
                                    for(unsigned m=0u;m<4u;++m){pv[m][k]=pv[m][0];pr[m][k]=pr[m][0];}
                                for(unsigned m=0u;m<4u;++m)
                                    outP[m]={_mm256_load_pd(pv[m]),_mm256_load_pd(pr[m])};
                                continue;
                            }
                            if(allEval) {
                                for(unsigned k=gLen;k<4u;++k)bArr[k]=bArr[0];
                                const Ball4Avx2 z4=b4Mul(b4Sub({_mm256_set1_pd(pixelVal),vZero},{_mm256_load_pd(bArr),vZero}),invSigmaB4);
                                alignas(32) double zv[4],zr[4],x4[4],r4[4],qv[4],qr[4],pv[4],pr[4];
                                _mm256_store_pd(zv,z4.v);_mm256_store_pd(zr,z4.r);
                                bool sameCell=(gLen>=2u);
                                unsigned cell0=48u;
                                if(sameCell) {
                                    for(unsigned k=0u;k<gLen;++k) {
                                        const double ax=std::abs(zv[k]);
                                        if(!std::isfinite(zv[k])||!std::isfinite(zr[k])||!(zr[k]>=0.0)||ax>=12.0){sameCell=false;}
                                        else {
                                            const unsigned cIdx=std::min(47u,static_cast<unsigned>(ax*4.0));
                                            if(k==0u)cell0=cIdx;else if(cIdx!=cell0)sameCell=false;
                                            x4[k]=ax;r4[k]=zr[k];
                                        }
                                    }
                                }
                                if(sameCell) {
                                    for(unsigned k=gLen;k<4u;++k){x4[k]=x4[0];r4[k]=r4[0];}
                                    evalNormalPair4SameCellAvx2(cellsTbl[cell0],x4,r4,qv,qr,pv,pr);
                                } else {
                                    for(unsigned k=0u;k<gLen;++k) {
                                        Ball t,d;
                                        fastNormalPairAvx2({zv[k],zr[k]},t,d);
                                        qv[k]=t.value;qr[k]=t.radius;pv[k]=d.value;pr[k]=d.radius;
                                    }
                                    for(unsigned k=gLen;k<4u;++k){qv[k]=qv[0];qr[k]=qr[0];pv[k]=pv[0];pr[k]=pr[0];}
                                }
                                prims3FromPair4Avx2(z4,{_mm256_load_pd(qv),_mm256_load_pd(qr)},
                                    {_mm256_load_pd(pv),_mm256_load_pd(pr)},inv3B4,outP[0],outP[1],outP[2],outP[3]);
                                if(edge==1u) {
                                    alignas(32) double sv[4][4],sr[4][4];
                                    for(unsigned m=0u;m<4u;++m){_mm256_store_pd(sv[m],outP[m].v);_mm256_store_pd(sr[m],outP[m].r);}
                                    for(unsigned k=0u;k<gLen;++k) {
                                        auto& cs=side?slots[uniqRepSlot[u0+k]].edgeCache.s1:slots[uniqRepSlot[u0+k]].edgeCache.s0;
                                        cs.valid=true;cs.bound=bArr[k];cs.pixelBits=pBits;cs.degree=3u;
                                        for(unsigned m=0u;m<4u;++m)cs.prims[m]={sv[m][k],sr[m][k]};
                                    }
                                }
                                continue;
                            }
                            alignas(32) double pv[4][4],pr[4][4];
                            const Ball* dp=domValid?(side?domPtr->hiPrims3[edge]:domPtr->loPrims3[edge]):nullptr;
                            unsigned evalIdx[4]{};unsigned evalCount=0u;
                            for(unsigned k=0u;k<gLen;++k) {
                                if(laneDom[k]) {
                                    for(unsigned m=0u;m<4u;++m){pv[m][k]=dp[m].value;pr[m][k]=dp[m].radius;}
                                } else if(laneCache[k]) {
                                    const auto& cs=side?slots[uniqRepSlot[u0+k]].edgeCache.s1:slots[uniqRepSlot[u0+k]].edgeCache.s0;
                                    for(unsigned m=0u;m<4u;++m){pv[m][k]=cs.prims[m].value;pr[m][k]=cs.prims[m].radius;}
                                } else {
                                    evalIdx[evalCount++]=k;
                                }
                            }
                            if(evalCount>=2u) {
                                alignas(32) double eArr[4];
                                for(unsigned j=0u;j<evalCount;++j)eArr[j]=bArr[evalIdx[j]];
                                for(unsigned j=evalCount;j<4u;++j)eArr[j]=eArr[0];
                                const Ball4Avx2 z4=b4Mul(b4Sub({_mm256_set1_pd(pixelVal),vZero},{_mm256_load_pd(eArr),vZero}),invSigmaB4);
                                alignas(32) double zv[4],zr[4],x4[4],r4[4],qv[4],qr[4],dv[4],dr[4];
                                _mm256_store_pd(zv,z4.v);_mm256_store_pd(zr,z4.r);
                                bool sameCell=true;unsigned cell0=48u;
                                for(unsigned j=0u;j<evalCount;++j) {
                                    const double ax=std::abs(zv[j]);
                                    if(!std::isfinite(zv[j])||!std::isfinite(zr[j])||!(zr[j]>=0.0)||ax>=12.0)sameCell=false;
                                    else {
                                        const unsigned cIdx=std::min(47u,static_cast<unsigned>(ax*4.0));
                                        if(j==0u)cell0=cIdx;else if(cIdx!=cell0)sameCell=false;
                                        x4[j]=ax;r4[j]=zr[j];
                                    }
                                }
                                if(sameCell) {
                                    for(unsigned j=evalCount;j<4u;++j){x4[j]=x4[0];r4[j]=r4[0];}
                                    evalNormalPair4SameCellAvx2(cellsTbl[cell0],x4,r4,qv,qr,dv,dr);
                                } else {
                                    for(unsigned j=0u;j<evalCount;++j) {
                                        Ball t,d;fastNormalPairAvx2({zv[j],zr[j]},t,d);
                                        qv[j]=t.value;qr[j]=t.radius;dv[j]=d.value;dr[j]=d.radius;
                                    }
                                    for(unsigned j=evalCount;j<4u;++j){qv[j]=qv[0];qr[j]=qr[0];dv[j]=dv[0];dr[j]=dr[0];}
                                }
                                Ball4Avx2 ep[4];
                                prims3FromPair4Avx2(z4,{_mm256_load_pd(qv),_mm256_load_pd(qr)},
                                    {_mm256_load_pd(dv),_mm256_load_pd(dr)},inv3B4,ep[0],ep[1],ep[2],ep[3]);
                                alignas(32) double sv[4][4],sr[4][4];
                                for(unsigned m=0u;m<4u;++m){_mm256_store_pd(sv[m],ep[m].v);_mm256_store_pd(sr[m],ep[m].r);}
                                for(unsigned j=0u;j<evalCount;++j) {
                                    const unsigned k=evalIdx[j];
                                    for(unsigned m=0u;m<4u;++m){pv[m][k]=sv[m][j];pr[m][k]=sr[m][j];}
                                    if(edge==1u) {
                                        auto& cs=side?slots[uniqRepSlot[u0+k]].edgeCache.s1:slots[uniqRepSlot[u0+k]].edgeCache.s0;
                                        cs.valid=true;cs.bound=bArr[k];cs.pixelBits=pBits;cs.degree=3u;
                                        for(unsigned m=0u;m<4u;++m)cs.prims[m]={sv[m][j],sr[m][j]};
                                    }
                                }
                            } else if(evalCount==1u) {
                                const unsigned k=evalIdx[0];
                                Ball tp[4];
                                evalMomentPrims3Avx2(pixelVal,Ball(bArr[k]),sigmaD,tp[0],tp[1],tp[2],tp[3]);
                                for(unsigned m=0u;m<4u;++m){pv[m][k]=tp[m].value;pr[m][k]=tp[m].radius;}
                                if(edge==1u) {
                                    auto& cs=side?slots[uniqRepSlot[u0+k]].edgeCache.s1:slots[uniqRepSlot[u0+k]].edgeCache.s0;
                                    cs.valid=true;cs.bound=bArr[k];cs.pixelBits=pBits;cs.degree=3u;
                                    for(unsigned m=0u;m<4u;++m)cs.prims[m]=tp[m];
                                }
                            }
                            for(unsigned k=gLen;k<4u;++k)
                                for(unsigned m=0u;m<4u;++m){pv[m][k]=pv[m][0];pr[m][k]=pr[m][0];}
                            for(unsigned m=0u;m<4u;++m)
                                outP[m]={_mm256_load_pd(pv[m]),_mm256_load_pd(pr[m])};
                        }
                    }
                    std::array<Mid,4>* outPtrs[4]{};
                    for(unsigned k=0u;k<gLen;++k)outPtrs[k]=&uniqStored[u0+k];
                    if(!combineMomentsDeg3_4Avx2(sigmaD,sp1B,sp2B,sp3B,
                        refCol.dxEdgeB,refCol.off2EdgeB,refCol.off3EdgeB,
                        refCol.spanLim,gLen,loP,hiP,outPtrs)) {
                        cutMomentsFailed=true;
                        return false;
                    }
                }
                colMaxMom4=0.0;
                for(unsigned u=0u;u<nUniq;++u) {
                    for(unsigned m=0u;m<4u;++m) {
                        const double av=std::abs(uniqStored[u][m].value);
                        if(av>colMaxMass[m].value)colMaxMass[m].value=av;
                        if(uniqStored[u][m].error>colMaxMass[m].error)colMaxMass[m].error=uniqStored[u][m].error;
                    }
                    uniqMom4[u]=cutMom4Upper(refCol,uniqX0[u],uniqX1[u],uniqStored[u][0],uniqStored[u][2]);
                    if(uniqMom4[u]>colMaxMom4)colMaxMom4=uniqMom4[u];
                }
                cutMomentsReady=true;
                return true;
            };

            // Lazy 4-wide cut7 horizontal moments computed AT MOST ONCE per column across ALL banks.
            bool cutMoments7Ready=false,cutMoments7Failed=false;
            Mid colMaxMass7[8]{};
            const auto ensureCutMoments7=[&](const ColumnDomPrims* fallbackDom) __attribute__((target("avx2,fma"))) -> bool {
                if(cutMoments7Ready)return true;
                if(cutMoments7Failed||nUniq==0u)return false;
                const auto tMom0=diagOn()?diagNowUs():0ull;
                struct MomG { std::uint64_t t; ~MomG(){ if(t)gDiagConicV5.mbCutMomUs.fetch_add(diagNowUs()-t,std::memory_order_relaxed); } } momG{tMom0};
                const ColumnDomPrims* domPtr=sharedDomPtr?sharedDomPtr:fallbackDom;
                const bool domValid7=(domPtr&&domPtr->valid7);
                const std::uint64_t pixBits0=gaussianBitsV5(refCol.pixelLow);
                const std::uint64_t pixBits1=gaussianBitsV5(refCol.pixelHigh);
                MbPrevEdge7 nextEdge7[2]{};
                nextEdge7[0].pixBits=pixBits1;nextEdge7[1].pixBits=pixBits1;
                for(unsigned u0=0u;u0<nUniq;u0+=4u) {
                    const unsigned gLen=std::min(4u,nUniq-u0);
                    Ball4Avx2 loP[2][8],hiP[2][8];
                    for(unsigned side=0u;side<2u;++side) {
                        const double domEdgeD=side?xDomHiD:xDomLoD;
                        const auto& pCache=mbPrevEdge7[side];
                        const bool pCachePixOk=(pCache.count>0u&&pCache.pixBits==pixBits0);
                        auto& nCache=nextEdge7[side];
                        for(unsigned edge=0u;edge<2u;++edge) {
                            Ball4Avx2* outP=side?hiP[edge]:loP[edge];
                            const double pixelVal=edge?refCol.pixelHigh:refCol.pixelLow;
                            const std::uint64_t pBits=edge?pixBits1:pixBits0;
                            bool allDom=true,allCache=(edge==0u),allEval=true;
                            bool laneDom[4]{},laneCache[4]{};
                            const Ball* laneCachePtr[4]{};
                            alignas(32) double bArr[4];
                            for(unsigned k=0u;k<gLen;++k) {
                                const unsigned u=u0+k;
                                const double bv=side?uniqX1[u]:uniqX0[u];
                                bArr[k]=bv;
                                const bool isD=domValid7&&(bv==domEdgeD);
                                laneDom[k]=isD;if(!isD)allDom=false;
                                bool isC=false;
                                if(edge==0u&&!isD) {
                                    if(pCachePixOk) {
                                        for(unsigned ci=0u;ci<pCache.count;++ci) {
                                            if(pCache.bound[ci]==bv){isC=true;laneCachePtr[k]=pCache.prims[ci];break;}
                                        }
                                    }
                                    if(!isC) {
                                        const auto& cs=side?slots[uniqRepSlot[u]].edgeCache.s1:slots[uniqRepSlot[u]].edgeCache.s0;
                                        if(cs.valid&&cs.degree>=7u&&cs.bound==bv&&cs.pixelBits==pBits){isC=true;laneCachePtr[k]=cs.prims.data();}
                                    }
                                }
                                laneCache[k]=isC;if(!isC)allCache=false;
                                if(isD||isC)allEval=false;
                            }
                            if(allDom) {
                                const Ball* dp=side?domPtr->hiPrims7[edge]:domPtr->loPrims7[edge];
                                for(unsigned m=0u;m<8u;++m)
                                    outP[m]={_mm256_set1_pd(dp[m].value),_mm256_set1_pd(dp[m].radius)};
                                continue;
                            }
                            if(allCache) {
                                alignas(32) double pv[8][4],pr[8][4];
                                for(unsigned k=0u;k<gLen;++k) {
                                    const Ball* cp=laneCachePtr[k];
                                    for(unsigned m=0u;m<8u;++m){pv[m][k]=cp[m].value;pr[m][k]=cp[m].radius;}
                                }
                                for(unsigned k=gLen;k<4u;++k)
                                    for(unsigned m=0u;m<8u;++m){pv[m][k]=pv[m][0];pr[m][k]=pr[m][0];}
                                for(unsigned m=0u;m<8u;++m)
                                    outP[m]={_mm256_load_pd(pv[m]),_mm256_load_pd(pr[m])};
                                continue;
                            }
                            if(allEval) {
                                for(unsigned k=gLen;k<4u;++k)bArr[k]=bArr[0];
                                const Ball4Avx2 z4=b4Mul(b4Sub({_mm256_set1_pd(pixelVal),vZero},{_mm256_load_pd(bArr),vZero}),invSigmaB4);
                                alignas(32) double zv[4],zr[4],x4[4],r4[4],qv[4],qr[4],pv[4],pr[4];
                                _mm256_store_pd(zv,z4.v);_mm256_store_pd(zr,z4.r);
                                bool sameCell=(gLen>=2u);
                                unsigned cell0=48u;
                                if(sameCell) {
                                    for(unsigned k=0u;k<gLen;++k) {
                                        const double ax=std::abs(zv[k]);
                                        if(!std::isfinite(zv[k])||!std::isfinite(zr[k])||!(zr[k]>=0.0)||ax>=12.0){sameCell=false;}
                                        else {
                                            const unsigned cIdx=std::min(47u,static_cast<unsigned>(ax*4.0));
                                            if(k==0u)cell0=cIdx;else if(cIdx!=cell0)sameCell=false;
                                            x4[k]=ax;r4[k]=zr[k];
                                        }
                                    }
                                }
                                if(sameCell) {
                                    for(unsigned k=gLen;k<4u;++k){x4[k]=x4[0];r4[k]=r4[0];}
                                    evalNormalPair4SameCellAvx2(cellsTbl[cell0],x4,r4,qv,qr,pv,pr);
                                } else {
                                    for(unsigned k=0u;k<gLen;++k) {
                                        Ball t,d;
                                        fastNormalPairAvx2({zv[k],zr[k]},t,d);
                                        qv[k]=t.value;qr[k]=t.radius;pv[k]=d.value;pr[k]=d.radius;
                                    }
                                    for(unsigned k=gLen;k<4u;++k){qv[k]=qv[0];qr[k]=qr[0];pv[k]=pv[0];pr[k]=pr[0];}
                                }
                                prims7FromPair4Avx2(z4,{_mm256_load_pd(qv),_mm256_load_pd(qr)},
                                    {_mm256_load_pd(pv),_mm256_load_pd(pr)},invK4,outP);
                                if(edge==1u) {
                                    alignas(32) double sv[8][4],sr[8][4];
                                    for(unsigned m=0u;m<8u;++m){_mm256_store_pd(sv[m],outP[m].v);_mm256_store_pd(sr[m],outP[m].r);}
                                    for(unsigned k=0u;k<gLen;++k) {
                                        if(nCache.count<17u) {
                                            const unsigned ci=nCache.count++;
                                            nCache.bound[ci]=bArr[k];
                                            for(unsigned m=0u;m<8u;++m)nCache.prims[ci][m]={sv[m][k],sr[m][k]};
                                        }
                                        auto& cs=side?slots[uniqRepSlot[u0+k]].edgeCache.s1:slots[uniqRepSlot[u0+k]].edgeCache.s0;
                                        cs.valid=true;cs.bound=bArr[k];cs.pixelBits=pBits;cs.degree=7u;
                                        for(unsigned m=0u;m<8u;++m)cs.prims[m]={sv[m][k],sr[m][k]};
                                    }
                                }
                                continue;
                            }
                            alignas(32) double pv[8][4],pr[8][4];
                            const Ball* dp=domValid7?(side?domPtr->hiPrims7[edge]:domPtr->loPrims7[edge]):nullptr;
                            unsigned evalIdx[4]{};unsigned evalCount=0u;
                            for(unsigned k=0u;k<gLen;++k) {
                                if(laneDom[k]) {
                                    for(unsigned m=0u;m<8u;++m){pv[m][k]=dp[m].value;pr[m][k]=dp[m].radius;}
                                } else if(laneCache[k]) {
                                    const Ball* cp=laneCachePtr[k];
                                    for(unsigned m=0u;m<8u;++m){pv[m][k]=cp[m].value;pr[m][k]=cp[m].radius;}
                                } else {
                                    evalIdx[evalCount++]=k;
                                }
                            }
                            if(evalCount>=2u) {
                                alignas(32) double eArr[4];
                                for(unsigned j=0u;j<evalCount;++j)eArr[j]=bArr[evalIdx[j]];
                                for(unsigned j=evalCount;j<4u;++j)eArr[j]=eArr[0];
                                const Ball4Avx2 z4=b4Mul(b4Sub({_mm256_set1_pd(pixelVal),vZero},{_mm256_load_pd(eArr),vZero}),invSigmaB4);
                                alignas(32) double zv[4],zr[4],x4[4],r4[4],qv[4],qr[4],dv[4],dr[4];
                                _mm256_store_pd(zv,z4.v);_mm256_store_pd(zr,z4.r);
                                bool sameCell=true;unsigned cell0=48u;
                                for(unsigned j=0u;j<evalCount;++j) {
                                    const double ax=std::abs(zv[j]);
                                    if(!std::isfinite(zv[j])||!std::isfinite(zr[j])||!(zr[j]>=0.0)||ax>=12.0)sameCell=false;
                                    else {
                                        const unsigned cIdx=std::min(47u,static_cast<unsigned>(ax*4.0));
                                        if(j==0u)cell0=cIdx;else if(cIdx!=cell0)sameCell=false;
                                        x4[j]=ax;r4[j]=zr[j];
                                    }
                                }
                                if(sameCell) {
                                    for(unsigned j=evalCount;j<4u;++j){x4[j]=x4[0];r4[j]=r4[0];}
                                    evalNormalPair4SameCellAvx2(cellsTbl[cell0],x4,r4,qv,qr,dv,dr);
                                } else {
                                    for(unsigned j=0u;j<evalCount;++j) {
                                        Ball t,d;fastNormalPairAvx2({zv[j],zr[j]},t,d);
                                        qv[j]=t.value;qr[j]=t.radius;dv[j]=d.value;dr[j]=d.radius;
                                    }
                                    for(unsigned j=evalCount;j<4u;++j){qv[j]=qv[0];qr[j]=qr[0];dv[j]=dv[0];dr[j]=dr[0];}
                                }
                                Ball4Avx2 ep[8];
                                prims7FromPair4Avx2(z4,{_mm256_load_pd(qv),_mm256_load_pd(qr)},
                                    {_mm256_load_pd(dv),_mm256_load_pd(dr)},invK4,ep);
                                alignas(32) double sv[8][4],sr[8][4];
                                for(unsigned m=0u;m<8u;++m){_mm256_store_pd(sv[m],ep[m].v);_mm256_store_pd(sr[m],ep[m].r);}
                                for(unsigned j=0u;j<evalCount;++j) {
                                    const unsigned k=evalIdx[j];
                                    for(unsigned m=0u;m<8u;++m){pv[m][k]=sv[m][j];pr[m][k]=sr[m][j];}
                                    if(edge==1u) {
                                        if(nCache.count<17u) {
                                            const unsigned ci=nCache.count++;
                                            nCache.bound[ci]=bArr[k];
                                            for(unsigned m=0u;m<8u;++m)nCache.prims[ci][m]={sv[m][j],sr[m][j]};
                                        }
                                        auto& cs=side?slots[uniqRepSlot[u0+k]].edgeCache.s1:slots[uniqRepSlot[u0+k]].edgeCache.s0;
                                        cs.valid=true;cs.bound=bArr[k];cs.pixelBits=pBits;cs.degree=7u;
                                        for(unsigned m=0u;m<8u;++m)cs.prims[m]={sv[m][j],sr[m][j]};
                                    }
                                }
                            } else if(evalCount==1u) {
                                const unsigned k=evalIdx[0];
                                Ball tp[8];
                                evalMomentPrims7Avx2(pixelVal,Ball(bArr[k]),sigmaD,tp);
                                for(unsigned m=0u;m<8u;++m){pv[m][k]=tp[m].value;pr[m][k]=tp[m].radius;}
                                if(edge==1u) {
                                    if(nCache.count<17u) {
                                        const unsigned ci=nCache.count++;
                                        nCache.bound[ci]=bArr[k];
                                        for(unsigned m=0u;m<8u;++m)nCache.prims[ci][m]=tp[m];
                                    }
                                    auto& cs=side?slots[uniqRepSlot[u0+k]].edgeCache.s1:slots[uniqRepSlot[u0+k]].edgeCache.s0;
                                    cs.valid=true;cs.bound=bArr[k];cs.pixelBits=pBits;cs.degree=7u;
                                    for(unsigned m=0u;m<8u;++m)cs.prims[m]=tp[m];
                                }
                            }
                            for(unsigned k=gLen;k<4u;++k)
                                for(unsigned m=0u;m<8u;++m){pv[m][k]=pv[m][0];pr[m][k]=pr[m][0];}
                            for(unsigned m=0u;m<8u;++m)
                                outP[m]={_mm256_load_pd(pv[m]),_mm256_load_pd(pr[m])};
                        }
                    }
                    std::array<Mid,8>* outPtrs[4]{};
                    for(unsigned k=0u;k<gLen;++k)outPtrs[k]=&uniqStored7[u0+k];
                    if(!combineMomentsDeg7_4Avx2(sigmaD,spB,refCol.offEdgeB,refCol.spanLim,gLen,loP,hiP,outPtrs)) {
                        cutMoments7Failed=true;
                        return false;
                    }
                }
                if(nextEdge7[0].count>0u)mbPrevEdge7[0]=nextEdge7[0];
                if(nextEdge7[1].count>0u)mbPrevEdge7[1]=nextEdge7[1];
                for(unsigned u=0u;u<nUniq;++u) {
                    for(unsigned m=0u;m<8u;++m) {
                        const double av=std::abs(uniqStored7[u][m].value);
                        if(av>colMaxMass7[m].value)colMaxMass7[m].value=av;
                        if(uniqStored7[u][m].error>colMaxMass7[m].error)colMaxMass7[m].error=uniqStored7[u][m].error;
                    }
                    if(!cutMomentsReady) {
                        for(unsigned m=0u;m<4u;++m) {
                            uniqStored[u][m]=uniqStored7[u][m];
                            const double av=std::abs(uniqStored[u][m].value);
                            if(av>colMaxMass[m].value)colMaxMass[m].value=av;
                            if(uniqStored[u][m].error>colMaxMass[m].error)colMaxMass[m].error=uniqStored[u][m].error;
                        }
                        uniqMom4[u]=cutMom4Upper(refCol,uniqX0[u],uniqX1[u],uniqStored[u][0],uniqStored[u][2]);
                        if(uniqMom4[u]>colMaxMom4)colMaxMom4=uniqMom4[u];
                    }
                }
                cutMoments7Ready=true;
                cutMomentsReady=true;
                return true;
            };
            const auto ensureCutMoments=[&](const ColumnDomPrims* fallbackDom) __attribute__((target("avx2,fma"))) -> bool {
                if(cutMomentsReady)return true;
                if(preferDeg7CutOnCol)return ensureCutMoments7(fallbackDom);
                return ensureCutMoments3Only(fallbackDom);
            };

            // O(1) per-column dot(lowerV, colW) cache shared across ALL primary & extra banks.
            std::uint32_t lwValidMask=0u;
            unsigned lwR0[17],lwR1[17];
            double lwVal[17];
            const auto getLw=[&](unsigned li,unsigned r0,unsigned r1) noexcept -> double {
                if(r0>=r1)return 0.0;
                const std::uint32_t bit=1u<<li;
                if((lwValidMask&bit)&&lwR0[li]==r0&&lwR1[li]==r1)return lwVal[li];
                const double v=dotProductAvx2(lowerBufs[li].lowerV+r0,colWBase+(r0-wR0),r1-r0);
                if(!(lwValidMask&bit)){lwValidMask|=bit;lwR0[li]=r0;lwR1[li]=r1;lwVal[li]=v;}
                return v;
            };

            // Bank-independent Ground contraction cache shared across ALL primary & extra banks.
            unsigned char slotGndState[17]{};
            double slotGndDot[17]{},slotGndErr[17]{};
            bool uniqH0Ready[17]{};
            Mid uniqH0[17]{};
            const auto evalSlotGround=[&](unsigned s,const Impl* anyBank,const Column& anyCol) __attribute__((target("avx2,fma"))) -> bool {
                if(slotGndState[s]!=0u)return slotGndState[s]==1u;
                const auto tG0=diagOn()?diagNowUs():0ull;
                struct GG { std::uint64_t t; ~GG(){ if(t){gDiagConicV5.mbGnd.fetch_add(1u,std::memory_order_relaxed);gDiagConicV5.mbGndUs.fetch_add(diagNowUs()-t,std::memory_order_relaxed);} } } gg{tG0};
                if(!ensureHeightFor(s)){slotGndState[s]=2u;return false;}
                const auto& sm=slots[s];
                const unsigned rBegin=slotRBegin[s],rEnd=slotREnd[s];
                const bool uCol=slotUncut[s];
                const unsigned uIdx=slotUniqIdx[s];
                for(unsigned s2=0u;s2<totalSlots;++s2) {
                    if(slotGndState[s2]==1u&&slotUncut[s2]==uCol&&(uCol||slotUniqIdx[s2]==uIdx)&&
                       slots[s2].heightIdx==sm.heightIdx&&slotRBegin[s2]==rBegin&&slotREnd[s2]==rEnd) {
                        slotGndDot[s]=slotGndDot[s2];slotGndErr[s]=slotGndErr[s2];
                        slotGndState[s]=1u;return true;
                    }
                }
                Mid horizontal{};
                bool haveH=false;
                if(uCol&&sharedGeom&&col<sharedGeom->cols.size()&&sharedGeom->cols[col].uncut0Valid) {
                    horizontal=sharedGeom->cols[col].uncutMass0;haveH=true;
                } else if(uCol&&anyCol.uncut0Valid) {
                    horizontal=anyCol.uncutMass0;haveH=true;
                } else if(!uCol&&cutMoments7Ready) {
                    horizontal=uniqStored7[uIdx][0];haveH=true;
                } else if(!uCol&&cutMomentsReady) {
                    horizontal=uniqStored[uIdx][0];haveH=true;
                } else if(!uCol&&uniqH0Ready[uIdx]) {
                    horizontal=uniqH0[uIdx];haveH=true;
                } else {
                    const ColumnDomPrims* dp=sharedDomPtr?sharedDomPtr:(anyCol.domPrims.valid?&anyCol.domPrims:nullptr);
                    if(fastMomentsDeg0DAvx2(static_cast<L>(slotX0D[s]),static_cast<L>(slotX1D[s]),
                        refCol.pixelLow,refCol.pixelHigh,sigmaD,nullptr,horizontal,dp)) {
                        haveH=true;
                        if(!uCol){uniqH0[uIdx]=horizontal;uniqH0Ready[uIdx]=true;}
                    }
                }
                double gDot=0.0,gErr=0.0;
                if(!haveH||!anyBank->groundContractAvx2(horizontal.value,horizontal.error,rBegin,rEnd-rBegin,
                    heightBufs[sm.heightIdx].heightV,heightBufs[sm.heightIdx].heightE,
                    colWBase+(rBegin-wR0),gDot,gErr)) {
                    slotGndState[s]=2u;return false;
                }
                slotGndDot[s]=gDot;slotGndErr[s]=gErr;slotGndState[s]=1u;
                return true;
            };
            const auto resolveOrClipMulti=[&](const Impl* bank,unsigned bankCacheIdx,unsigned s,Column::Mask& maskOut,double& dotAcc,double& errAcc) __attribute__((target("avx2,fma"))) -> int {
                const auto tC0=diagOn()?diagNowUs():0ull;
                struct CG { std::uint64_t t; ~CG(){ if(t)gDiagConicV5.mbClipUs.fetch_add(diagNowUs()-t,std::memory_order_relaxed); } } cg{tC0};
                const auto& sm=slots[s];
                const L x0=static_cast<L>(slotX0D[s]),x1=static_cast<L>(slotX1D[s]);
                if(!ensureSlotTan(s))return -1;
                const unsigned li=sm.lowerIdx,ti=sm.topIdx;
                auto& bCache=mbScratch.botRootCache[bankCacheIdx][li];
                if(bCache.gen!=curRootGen) {
                    bCache.gen=curRootGen;bCache.count=0u;bCache.valid=0u;
                    std::array<I,4> tmpR{};unsigned rCnt=0u;
                    bool rOk=bank->clippedRootsBallV5(botTanB[li],unionRegLeft,unionRegRight,tmpR,rCnt);
                    if(!rOk){rCnt=0u;rOk=bank->clippedRootsV5(botTanI[li],unionRegLeft,unionRegRight,tmpR,rCnt);}
                    if(rOk&&rCnt<=2u) {
                        bCache.valid=1u;bCache.count=static_cast<unsigned char>(rCnt);
                        for(unsigned k=0u;k<rCnt;++k)bCache.roots[k]=tmpR[k];
                    }
                }
                auto& tCache=mbScratch.topRootCache[bankCacheIdx][ti];
                if(tCache.gen!=curRootGen) {
                    tCache.gen=curRootGen;tCache.count=0u;tCache.valid=0u;
                    std::array<I,4> tmpR{};unsigned rCnt=0u;
                    bool rOk=bank->clippedRootsBallV5(topTanB[ti],unionRegLeft,unionRegRight,tmpR,rCnt);
                    if(!rOk){rCnt=0u;rOk=bank->clippedRootsV5(topTanI[ti],unionRegLeft,unionRegRight,tmpR,rCnt);}
                    if(rOk&&rCnt<=2u) {
                        tCache.valid=1u;tCache.count=static_cast<unsigned char>(rCnt);
                        for(unsigned k=0u;k<rCnt;++k)tCache.roots[k]=tmpR[k];
                    }
                }
                std::array<I,4> roots{},colStrips{};
                unsigned rootCount=0u,colStripCount=0u;
                if(bCache.valid&&tCache.valid) {
                    for(unsigned k=0u;k<bCache.count;++k) {
                        if(bCache.roots[k].hi>x0&&bCache.roots[k].lo<x1)
                            roots[rootCount++]=intersect(bCache.roots[k],x0,x1);
                    }
                    for(unsigned k=0u;k<tCache.count;++k) {
                        if(tCache.roots[k].hi>x0&&tCache.roots[k].lo<x1)
                            roots[rootCount++]=intersect(tCache.roots[k],x0,x1);
                    }
                } else {
                    if(!bank->clippedRootsV5(sm.tanBottom,x0,x1,roots,rootCount)||
                       !bank->clippedRootsV5(sm.tanTop,x0,x1,roots,rootCount))return -1;
                }
                for(unsigned i=1u;i<rootCount;++i)for(unsigned j=i;j>0u&&roots[j].lo<roots[j-1u].lo;--j)std::swap(roots[j],roots[j-1u]);
                for(unsigned idx=0u;idx<rootCount;++idx) {
                    if(colStripCount>0u&&roots[idx].lo<=colStrips[colStripCount-1u].hi)
                        colStrips[colStripCount-1u].hi=std::max(colStrips[colStripCount-1u].hi,roots[idx].hi);
                    else colStrips[colStripCount++]=roots[idx];
                }
                if(colStripCount==0u) {
                    if(botTanB[li].valid()&&topTanB[ti].valid()) {
                        const Ball xmB=ballTan(ballFromBoundsD(0.5*(slotX0D[s]+slotX1D[s]),0.5*(slotX0D[s]+slotX1D[s])));
                        if(xmB.valid()) {
                            const Ball belowB=bank->geomBall.level(xmB,botTanB[li]);
                            const Ball aboveB=bank->geomBall.level(xmB,topTanB[ti]);
                            if(belowB.valid()&&aboveB.valid()) {
                                const double hLo=ballLoD(bank->geomBall.h),hHi=ballHiD(bank->geomBall.h);
                                if(ballHiD(aboveB)<hLo){maskOut=Column::Mask::Ground;return 0;}
                                if(ballLoD(belowB)>hHi){maskOut=Column::Mask::Sky;return 0;}
                                if(ballHiD(belowB)<hLo&&ballLoD(aboveB)>hHi){maskOut=Column::Mask::Horizon;return 0;}
                            }
                        }
                    }
                    const I xm=tanPointV5(.5L*x0+.5L*x1);
                    const I below=bank->geometry.level(xm,sm.tanBottom),above=bank->geometry.level(xm,sm.tanTop);
                    if(below.valid()&&above.valid()) {
                        if(above.hi<bank->geometry.h.lo){maskOut=Column::Mask::Ground;return 0;}
                        if(below.lo>bank->geometry.h.hi){maskOut=Column::Mask::Sky;return 0;}
                        if(below.hi<bank->geometry.h.lo&&above.lo>bank->geometry.h.hi){maskOut=Column::Mask::Horizon;return 0;}
                    }
                    const I local=bank->geometry.horizon0V5(I(x0,x1));
                    if(!local.valid())return -1;
                    if(sm.regTop<=local.lo){maskOut=Column::Mask::Ground;return 0;}
                    if(sm.regBottom>=local.hi){maskOut=Column::Mask::Sky;return 0;}
                    if(sm.regBottom<local.lo&&sm.regTop>local.hi){maskOut=Column::Mask::Horizon;return 0;}
                }
                if(!ensureHeightFor(s))return -1;
                const unsigned rBegin=slotRBegin[s],rEnd=slotREnd[s],rCount=rEnd-rBegin;
                const auto& lb=lowerBufs[sm.lowerIdx];
                const auto& hb=heightBufs[sm.heightIdx];
                if(bank->clippedFastColumnContractAvx2(col,x0,x1,sm.regBottom,sm.regTop,
                    sm.tanBottom,sm.tanTop,botTanB[li],topTanB[ti],
                    colStrips,colStripCount,rBegin,rEnd,
                    lb.lowerV,lb.lowerE,hb.heightV,hb.heightE,
                    colWBase+(rBegin-wR0),dotAcc,errAcc,nullptr)) {
                    return 1;
                }
                for(unsigned i=0u;i<rCount;++i) {
                    const unsigned row=rBegin+i;
                    mbScratch.clipRowList[i]=row;
                    mbScratch.clipLowerMid[row]={lb.lowerV[row],lb.lowerE[row]};
                }
                if(!bank->clippedFastColumnV5(col,x0,x1,sm.regBottom,sm.regTop,sm.tanBottom,sm.tanTop,
                    colStrips,colStripCount,mbScratch.clipRowList,rCount,mbScratch.clipLowerMid,
                    hb.heightMid,mbScratch.colField,mbScratch.colError,nullptr,nullptr))
                    return -1;
                dotAcc+=dotProductAvx2(mbScratch.colField+rBegin,colWBase+(rBegin-wR0),rCount);
                for(unsigned i=0u;i<rCount;++i) {
                    const double eVal=mbScratch.colError[rBegin+i];
                    if(eVal>errAcc)errAcc=eVal;
                }
                return 1;
            };

            // Cutoff-independent level(tanX, tanY) bounds computed ONCE per column across ALL same-pose banks.
            bool colLevelsReady=false,colLevelsValid=false;
            bool slotLvlValid[17]{};
            double slotLvlBotLo[17]{},slotLvlBotHi[17]{},slotLvlTopLo[17]{},slotLvlTopHi[17]{};
            double colMinBotLo=1e30,colMaxBotHi=-1e30,colMinTopLo=1e30,colMaxTopHi=-1e30;
            const auto ensureColLevels=[&]() noexcept -> bool {
                if(colLevelsReady)return colLevelsValid;
                colLevelsReady=true;
                if(diagOn())gDiagConicV5.mbLvlCalls.fetch_add(1u,std::memory_order_relaxed);
                Ball uniqTanX[17]{};
                bool uniqTanXOk[17]{};
                for(unsigned u=0u;u<nUniq;++u) {
                    uniqTanX[u]=ballTan(ballFromBoundsD(uniqX0[u],uniqX1[u]));
                    uniqTanXOk[u]=uniqTanX[u].valid();
                }
                const Ball uncutTanX=(sharedGeom&&col<sharedGeom->cols.size())?sharedGeom->cols[col].xDomTanB:ballTan(refCol.xDomBall);
                const bool uncutTanXOk=uncutTanX.valid();
                unsigned lvlBotKey[17]{},lvlTopKey[17]{};
                Ball lvlBotVal[17]{},lvlTopVal[17]{};
                unsigned lvlBotCnt=0u,lvlTopCnt=0u;
                bool allPrimOk=true;
                for(unsigned s=0u;s<totalSlots;++s) {
                    if(s<count&&(colActiveMask&(1u<<s))==0u)continue;
                    if(s==count&&!baseColActive)continue;
                    if(!ensureSlotTan(s)){if(s<count)allPrimOk=false;continue;}
                    const bool isU=slotUncut[s];
                    const unsigned xKey=isU?17u:slotUniqIdx[s];
                    const bool xOk=isU?uncutTanXOk:uniqTanXOk[xKey];
                    if(!xOk){if(s<count)allPrimOk=false;continue;}
                    const Ball& xB=isU?uncutTanX:uniqTanX[xKey];
                    const unsigned li=slots[s].lowerIdx,ti=slots[s].topIdx;
                    const unsigned bKey=(xKey<<5u)|li;
                    Ball lBot;bool gotB=false;
                    for(unsigned k=0u;k<lvlBotCnt;++k)if(lvlBotKey[k]==bKey){lBot=lvlBotVal[k];gotB=true;break;}
                    if(!gotB){lBot=geomBall.level(xB,botTanB[li]);if(lvlBotCnt<17u){lvlBotKey[lvlBotCnt]=bKey;lvlBotVal[lvlBotCnt]=lBot;++lvlBotCnt;}}
                    const unsigned tKey=(xKey<<5u)|ti;
                    Ball lTop;bool gotT=false;
                    for(unsigned k=0u;k<lvlTopCnt;++k)if(lvlTopKey[k]==tKey){lTop=lvlTopVal[k];gotT=true;break;}
                    if(!gotT){lTop=geomBall.level(xB,topTanB[ti]);if(lvlTopCnt<17u){lvlTopKey[lvlTopCnt]=tKey;lvlTopVal[lvlTopCnt]=lTop;++lvlTopCnt;}}
                    if(lBot.valid()&&lTop.valid()) {
                        const double bLo=ballLoD(lBot),bHi=ballHiD(lBot),tLo=ballLoD(lTop),tHi=ballHiD(lTop);
                        slotLvlValid[s]=true;
                        slotLvlBotLo[s]=bLo;slotLvlBotHi[s]=bHi;slotLvlTopLo[s]=tLo;slotLvlTopHi[s]=tHi;
                        if(s<count) {
                            if(bLo<colMinBotLo)colMinBotLo=bLo;
                            if(bHi>colMaxBotHi)colMaxBotHi=bHi;
                            if(tLo<colMinTopLo)colMinTopLo=tLo;
                            if(tHi>colMaxTopHi)colMaxTopHi=tHi;
                        }
                    } else if(s<count) {
                        allPrimOk=false;
                    }
                }
                colLevelsValid=allPrimOk&&(colActiveMask==0u||colMinBotLo<=colMaxTopHi);
                return colLevelsValid;
            };

            // Evaluate all primary banks on this column.
            if(colActiveMask!=0u) {
                for(unsigned b=0u;b<bankCount;++b) {
                    const std::uint16_t activeForBank=static_cast<std::uint16_t>(pairMask[b]&colActiveMask);
                    if(activeForBank==0u)continue;
                    const auto tMbTopo0=diagOn()?diagNowUs():0ull;
                    const Impl* bi=bankImpls[b];
                    const double bHLo=ballLoD(bi->geomBall.h),bHHi=ballHiD(bi->geomBall.h);
                    if(bankSamePose[b]&&colLevelsValid) {
                        if(colMinBotLo>bHHi)continue; // Pure Sky for all active slots without touching bi->ensure
                        if(colMaxTopHi<bHLo) { // Pure Ground for all active slots without touching bi->ensure
                            std::uint16_t remG=activeForBank;
                            while(remG!=0u) {
                                const unsigned s=static_cast<unsigned>(__builtin_ctz(remG));
                                remG=static_cast<std::uint16_t>(remG&(remG-1u));
                                if(!evalSlotGround(s,this,refCol)) {
                                    pairMask[b]=static_cast<std::uint16_t>(pairMask[b]&~(1u<<s));
                                } else {
                                    mbScratch.pairDot[b][s]+=slotGndDot[s];
                                    if(slotGndErr[s]>mbScratch.pairErr[b][s])mbScratch.pairErr[b][s]=slotGndErr[s];
                                }
                            }
                            continue;
                        }
                    }
                    if(!bi->ensureFast(col,3,nullptr)){pairMask[b]=0u;continue;}
                    const auto& bCol=bi->columns[col];
                    if(bCol.mask==Column::Mask::Sky)continue;
                    bool bColAllHorizon=false,bColAllGround=false;
                    if(bankSamePose[b]&&colLevelsValid&&colMaxBotHi<bHLo&&colMinTopLo>bHHi) {
                        bColAllHorizon=true;
                    } else if(bCol.mask==Column::Mask::Ground) {
                        bColAllGround=true;
                    } else {
                        if(primMinBotD>=bCol.horHiD)continue;
                        else if(primMaxTopD<=bCol.horLoD)bColAllGround=true;
                        else if(primMaxBotD<bCol.horLoD&&primMinTopD>bCol.horHiD)bColAllHorizon=true;
                    }

                    unsigned nUncut=0u,nCut=0u,nUncut7=0u,nCut7=0u;
                    std::uint16_t rem=activeForBank;
                    while(rem!=0u) {
                        const unsigned s=static_cast<unsigned>(__builtin_ctz(rem));
                        rem=static_cast<std::uint16_t>(rem&(rem-1u));
                        const auto& sm=slots[s];
                        const unsigned rBegin=slotRBegin[s],rEnd=slotREnd[s];
                        const double x0D=slotX0D[s],x1D=slotX1D[s];
                        const bool uncutCol=slotUncut[s];
                        if(bColAllHorizon) {
                            if(uncutCol&&bCol.uncut3Valid) {
                                const auto& lb=lowerBufs[sm.lowerIdx];
                                unsigned effEnd=rEnd;
                                const Mid m0=bCol.uncutMass3[0];
                                if(bCol.skyZeroOk&&lowerZeroCertified&&effEnd>bCol.skyRowBegin&&effEnd>lb.botActiveEnd&&
                                   std::abs(m0.value)<=pitchD+1e-6&&m0.error<=1e-6) {
                                    effEnd=std::min(effEnd,std::max(lb.botActiveEnd,bCol.skyRowBegin));
                                    if(bCol.skyZeroBound>mbScratch.pairErr[b][s])mbScratch.pairErr[b][s]=bCol.skyZeroBound;
                                }
                                if(rBegin>=effEnd)continue;
                                const unsigned rBot=lowerZeroCertified?std::clamp(lb.botActiveEnd,rBegin,effEnd):effEnd;
                                const unsigned split=(bCol.uncutZeroAllOk&&lowerZeroCertified)?rBot:effEnd;
                                uncutList[nUncut++]={s,rBegin,effEnd,split,rBot,false,0.0};
                            } else {
                                cutList[nCut++]={s,slotUniqIdx[s],x0D,x1D,rBegin,rEnd,rEnd,rEnd,false,false,false,0.0,0.0,0.0,0.0};
                            }
                            continue;
                        }
                        auto mask=bColAllGround?Column::Mask::Ground:bCol.mask;
                        if(mask==Column::Mask::Horizon) {
                            if(bankSamePose[b]&&slotLvlValid[s]) {
                                if(slotLvlTopHi[s]<bHLo)mask=Column::Mask::Ground;
                                else if(slotLvlBotLo[s]>bHHi)mask=Column::Mask::Sky;
                                else if(!(slotLvlBotHi[s]<bHLo&&slotLvlTopLo[s]>bHHi)) {
                                    bool resolvedTopology=false;
                                    double mvtLo=0.0,mvtHi=0.0;
                                    if(bCol.mvtHorizonBoundsD(x0D,x1D,mvtLo,mvtHi)) {
                                        if(sm.regTopD<=mvtLo){mask=Column::Mask::Ground;resolvedTopology=true;}
                                        else if(sm.regBottomD>=mvtHi){mask=Column::Mask::Sky;resolvedTopology=true;}
                                        else if(sm.regBottomD<mvtLo&&sm.regTopD>mvtHi){resolvedTopology=true;}
                                    }
                                    if(!resolvedTopology) {
                                        const int rc=resolveOrClipMulti(bi,b,s,mask,mbScratch.pairDot[b][s],mbScratch.pairErr[b][s]);
                                        if(rc>0)continue;
                                        if(rc<0) {
                                            if(diagOn())gDiagConicV5.mbTopoFail.fetch_add(1u,std::memory_order_relaxed);
                                            pairMask[b]=static_cast<std::uint16_t>(pairMask[b]&~(1u<<s));
                                            continue;
                                        }
                                    }
                                }
                            } else if(sm.regTopD<=bCol.horLoD)mask=Column::Mask::Ground;
                            else if(sm.regBottomD>=bCol.horHiD)mask=Column::Mask::Sky;
                            else if(!(sm.regBottomD<bCol.horLoD&&sm.regTopD>bCol.horHiD)) {
                                bool resolvedTopology=false;
                                double mvtLo=0.0,mvtHi=0.0;
                                if(bCol.mvtHorizonBoundsD(x0D,x1D,mvtLo,mvtHi)) {
                                    if(sm.regTopD<=mvtLo){mask=Column::Mask::Ground;resolvedTopology=true;}
                                    else if(sm.regBottomD>=mvtHi){mask=Column::Mask::Sky;resolvedTopology=true;}
                                    else if(sm.regBottomD<mvtLo&&sm.regTopD>mvtHi){resolvedTopology=true;}
                                }
                                if(!resolvedTopology&&bankSamePose[b]) {
                                    (void)ensureColLevels();
                                    if(slotLvlValid[s]) {
                                        if(slotLvlTopHi[s]<bHLo){mask=Column::Mask::Ground;resolvedTopology=true;}
                                        else if(slotLvlBotLo[s]>bHHi){mask=Column::Mask::Sky;resolvedTopology=true;}
                                        else if(slotLvlBotHi[s]<bHLo&&slotLvlTopLo[s]>bHHi){resolvedTopology=true;}
                                    }
                                }
                                if(!resolvedTopology&&!uncutCol&&!bankSamePose[b]) {
                                    const Ball locB=bi->geomBall.horizon0Ball(ballFromBoundsD(x0D,x1D));
                                    if(locB.valid()) {
                                        const double locLo=ballLoD(locB),locHi=ballHiD(locB);
                                        if(sm.regTopD<=locLo){mask=Column::Mask::Ground;resolvedTopology=true;}
                                        else if(sm.regBottomD>=locHi){mask=Column::Mask::Sky;resolvedTopology=true;}
                                        else if(sm.regBottomD<locLo&&sm.regTopD>locHi){resolvedTopology=true;}
                                    }
                                }
                                if(!resolvedTopology) {
                                    const int rc=resolveOrClipMulti(bi,b,s,mask,mbScratch.pairDot[b][s],mbScratch.pairErr[b][s]);
                                    if(rc>0)continue;
                                    if(rc<0) {
                                        if(diagOn())gDiagConicV5.mbTopoFail.fetch_add(1u,std::memory_order_relaxed);
                                        pairMask[b]=static_cast<std::uint16_t>(pairMask[b]&~(1u<<s));
                                        continue;
                                    }
                                }
                            }
                        }
                        if(mask==Column::Mask::Sky)continue;
                        if(mask==Column::Mask::Ground) {
                            if(!evalSlotGround(s,bi,bCol)) {
                                pairMask[b]=static_cast<std::uint16_t>(pairMask[b]&~(1u<<s));
                            } else {
                                mbScratch.pairDot[b][s]+=slotGndDot[s];
                                if(slotGndErr[s]>mbScratch.pairErr[b][s])mbScratch.pairErr[b][s]=slotGndErr[s];
                            }
                            continue;
                        }
                        if(uncutCol&&bCol.uncut3Valid) {
                            const auto& lb=lowerBufs[sm.lowerIdx];
                            unsigned effEnd=rEnd;
                            const Mid m0=bCol.uncutMass3[0];
                            if(bCol.skyZeroOk&&lowerZeroCertified&&effEnd>bCol.skyRowBegin&&effEnd>lb.botActiveEnd&&
                               std::abs(m0.value)<=pitchD+1e-6&&m0.error<=1e-6) {
                                effEnd=std::min(effEnd,std::max(lb.botActiveEnd,bCol.skyRowBegin));
                                if(bCol.skyZeroBound>mbScratch.pairErr[b][s])mbScratch.pairErr[b][s]=bCol.skyZeroBound;
                            }
                            if(rBegin>=effEnd)continue;
                            const unsigned rBot=lowerZeroCertified?std::clamp(lb.botActiveEnd,rBegin,effEnd):effEnd;
                            const unsigned split=(bCol.uncutZeroAllOk&&lowerZeroCertified)?rBot:effEnd;
                            uncutList[nUncut++]={s,rBegin,effEnd,split,rBot,false,0.0};
                        } else {
                            cutList[nCut++]={s,slotUniqIdx[s],x0D,x1D,rBegin,rEnd,rEnd,rEnd,false,false,false,0.0,0.0,0.0,0.0};
                        }
                    }
                    if(tMbTopo0)gDiagConicV5.mbTopoUs.fetch_add(diagNowUs()-tMbTopo0,std::memory_order_relaxed);

                    // Uncut3 for primary bank b (route deg3-must-fail directly to uncut7List).
                    if(nUncut>0u) {
                        const auto& slab=*bCol.slab;
                        double colUncutBound=0.0;
                        const bool colAllCert=bCol.deg3SoaReady&&
                            bi->certifyUncut3FullScalar(bCol,maxBatchLowerV,maxBatchLowerE,colUncutBound);
                        unsigned fullSharedR0=wR0,fullSharedR1=wR1;
                        bool anyFullUncut=false,anyNonFullUncut=false;
                        for(unsigned ui=0u;ui<nUncut;++ui) {
                            auto& uw=uncutList[ui];
                            if(colAllCert){uw.fullCert=true;uw.fullBound=colUncutBound;}
                            else if(bCol.colDeg3MustFail(uw.rBegin,uw.effEnd)) {
                                uncut7List[nUncut7++]={uw.s,uw.rBegin,slotREnd[uw.s],slotREnd[uw.s],uw.rBot,false,0.0};
                                uw.effEnd=uw.rBegin;
                                continue;
                            } else if(bCol.deg3SoaReady) {
                                const auto& lb=lowerBufs[slots[uw.s].lowerIdx];
                                uw.fullCert=bi->certifyUncut3FullScalar(bCol,lb.maxLowerV,lb.maxLowerE,uw.fullBound);
                            }
                            if(uw.fullCert) {
                                anyFullUncut=true;
                                if(uw.rBegin>fullSharedR0)fullSharedR0=uw.rBegin;
                                if(uw.effEnd<fullSharedR1)fullSharedR1=uw.effEnd;
                            } else anyNonFullUncut=true;
                        }
                        if(anyFullUncut) {
                            const bool hasSharedFull=(fullSharedR1>fullSharedR0);
                            const double sharedUncutValDot=hasSharedFull
                                ?dotProductAvx2(slab.uncutVal3+fullSharedR0,colWBase+(fullSharedR0-wR0),fullSharedR1-fullSharedR0):0.0;
                            const double m0v=bCol.uncutMass3[0].value;
                            for(unsigned ui=0u;ui<nUncut;++ui) {
                                const auto& uw=uncutList[ui];
                                if(uw.rBegin>=uw.effEnd||!uw.fullCert)continue;
                                const auto& sm=slots[uw.s];
                                double uValDot=0.0;
                                if(hasSharedFull) {
                                    uValDot=sharedUncutValDot;
                                    if(fullSharedR0>uw.rBegin)
                                        uValDot+=dotProductAvx2(slab.uncutVal3+uw.rBegin,colWBase+(uw.rBegin-wR0),fullSharedR0-uw.rBegin);
                                    if(uw.effEnd>fullSharedR1)
                                        uValDot+=dotProductAvx2(slab.uncutVal3+fullSharedR1,colWBase+(fullSharedR1-wR0),uw.effEnd-fullSharedR1);
                                } else {
                                    uValDot=dotProductAvx2(slab.uncutVal3+uw.rBegin,colWBase+(uw.rBegin-wR0),uw.effEnd-uw.rBegin);
                                }
                                const double lw=getLw(sm.lowerIdx,uw.rBegin,uw.rBot);
                                mbScratch.pairDot[b][uw.s]+=(uValDot-m0v*lw)*invNorm;
                                if(uw.fullBound>mbScratch.pairErr[b][uw.s])mbScratch.pairErr[b][uw.s]=uw.fullBound;
                            }
                        }
                        if(anyNonFullUncut) {
                            for(unsigned ui=0u;ui<nUncut;++ui) {
                                const auto& uw=uncutList[ui];
                                if(uw.rBegin>=uw.effEnd||uw.fullCert)continue;
                                const auto& sm=slots[uw.s];
                                const auto& lb=lowerBufs[sm.lowerIdx];
                                double colDot=0.0,colErr=mbScratch.pairErr[b][uw.s];
                                bool ok3=true;
                                if(uw.split>uw.rBegin) {
                                    ok3=bi->uncut3ContractAvx2(col,uw.rBegin,uw.split-uw.rBegin,lb.lowerV,lb.lowerE,colWBase+(uw.rBegin-wR0),colDot,colErr);
                                }
                                if(!ok3) {
                                    uncut7List[nUncut7++]={uw.s,uw.rBegin,slotREnd[uw.s],slotREnd[uw.s],uw.rBot,false,0.0};
                                    continue;
                                }
                                if(uw.effEnd>uw.split) {
                                    colDot+=dotProductAvx2(slab.uncutZeroField3+uw.split,colWBase+(uw.split-wR0),uw.effEnd-uw.split);
                                    if(bCol.uncutZeroMaxBound>colErr)colErr=bCol.uncutZeroMaxBound;
                                }
                                mbScratch.pairDot[b][uw.s]+=colDot;
                                if(colErr>mbScratch.pairErr[b][uw.s])mbScratch.pairErr[b][uw.s]=colErr;
                            }
                        }
                    }

                    // Cut3 for primary bank b (certifying narrow/far-tail cut intervals at deg-3 via cutRem4Upper).
                    if(nCut>0u) {
                        unsigned nCut3=0u;
                        for(unsigned ki=0u;ki<nCut;++ki) {
                            auto& cw=cutList[ki];
                            if(!bi->cutIntervalMayCertifyDeg3(bCol,cw.x0D,cw.x1D,cw.rBegin,cw.rEnd)) {
                                cut7List[nCut7++]=cw;
                            } else {
                                if(nCut3!=ki)cutList[nCut3]=cw;
                                ++nCut3;
                            }
                        }
                        nCut=nCut3;
                    }
                    const auto tMbC30=(nCut>0u&&diagOn())?diagNowUs():0ull;
                    if(nCut>0u) {
                        if(!ensureCutMoments(&bCol.domPrims)) {
                            for(unsigned ki=0u;ki<nCut;++ki)
                                pairMask[b]=static_cast<std::uint16_t>(pairMask[b]&~(1u<<cutList[ki].s));
                            nCut=0u;
                        }
                    }
                    if(nCut>0u) {
                        const auto& slab=*bCol.slab;
                        double colCutBound=0.0;
                        const double colMaxCutRem4=bCol.deg3SoaReady?bi->cutRem4FromMom4(bCol,colMaxMom4):bCol.allMaxRem4;
                        const bool colCutAllCert=bCol.deg3SoaReady&&
                            bi->certifyCut3FullScalarWithRem(bCol,colMaxMass,maxBatchLowerV,maxBatchLowerE,colMaxCutRem4,colCutBound);
                        unsigned fullSharedR0=wR0,fullSharedR1=wR1;
                        bool anyFullCut=false,anyFallbackCut=false;
                        for(unsigned ki=0u;ki<nCut;++ki) {
                            auto& cw=cutList[ki];
                            const auto& sm=slots[cw.s];
                            const auto& st=uniqStored[cw.uniqIdx];
                            const auto& lb=lowerBufs[sm.lowerIdx];
                            unsigned effEnd=cw.rEnd;
                            if(bCol.skyZeroOk&&lowerZeroCertified&&effEnd>bCol.skyRowBegin&&effEnd>lb.botActiveEnd&&
                               std::abs(st[0].value)<=pitchD+1e-6&&st[0].error<=1e-6) {
                                effEnd=std::min(effEnd,std::max(lb.botActiveEnd,bCol.skyRowBegin));
                                if(bCol.skyZeroBound>mbScratch.pairErr[b][cw.s])mbScratch.pairErr[b][cw.s]=bCol.skyZeroBound;
                            }
                            cw.effEnd=effEnd;
                            cw.rBotEnd=lowerZeroCertified?std::clamp(lb.botActiveEnd,cw.rBegin,effEnd):effEnd;
                            if(cw.rBegin<effEnd) {
                                if(colCutAllCert){cw.fullCert=true;cw.fullBound=colCutBound;}
                                else if(bCol.deg3SoaReady) {
                                    const double r4=bi->cutRem4FromMom4(bCol,uniqMom4[cw.uniqIdx]);
                                    cw.fullCert=bi->certifyCut3FullScalarWithRem(bCol,st.data(),lb.maxLowerV,lb.maxLowerE,r4,cw.fullBound);
                                }
                                if(cw.fullCert) {
                                    anyFullCut=true;
                                    if(cw.rBegin>fullSharedR0)fullSharedR0=cw.rBegin;
                                    if(effEnd<fullSharedR1)fullSharedR1=effEnd;
                                } else if(bCol.colDeg3MustFail(cw.rBegin,effEnd)||(bCol.deg7SoaReady&&cutMoments7Ready)) {
                                    cut7List[nCut7++]=cw;
                                    cw.effEnd=cw.rBegin;
                                } else {
                                    anyFallbackCut=true;
                                    if(std::min(effEnd,bCol.groundRowEnd)>cw.rBotEnd)
                                        cw.gndCert=bi->certifyCut3GroundScalar(bCol,st[0],lowerZeroErr,cw.gndClamped,cw.gndBound);
                                    if(effEnd>std::max(cw.rBotEnd,bCol.groundRowEnd)&&bCol.deg3SoaReady)
                                        cw.horCert=bi->certifyCut3HorizonScalar(bCol,st.data(),lowerZeroErr,cw.horBound);
                                }
                            }
                        }
                        if(anyFullCut) {
                            const unsigned fullSharedGEnd=std::min(fullSharedR1,bCol.groundRowEnd);
                            const double sharedFullGndW=(fullSharedGEnd>fullSharedR0)?sumW(fullSharedR0,fullSharedGEnd):0.0;
                            const unsigned fullSharedHStart=std::max(fullSharedR0,bCol.groundRowEnd);
                            const unsigned fullSharedHEnd=std::min(fullSharedR1,bCol.skyRowBegin);
                            const bool hasFullHor=(fullSharedHEnd>fullSharedHStart);
                            double fullS0=0.0,fullS1=0.0,fullS2=0.0,fullS3=0.0;
                            if(hasFullHor) {
                                dot4MomentsAvx2(slab.c0v+fullSharedHStart,slab.c1v+fullSharedHStart,
                                    slab.c2v+fullSharedHStart,slab.c3v+fullSharedHStart,
                                    colWBase+(fullSharedHStart-wR0),fullSharedHEnd-fullSharedHStart,
                                    fullS0,fullS1,fullS2,fullS3);
                            }
                            const double sharedFullS0=pitchD*sharedFullGndW+fullS0;
                            for(unsigned ki=0u;ki<nCut;++ki) {
                                const auto& cw=cutList[ki];
                                if(cw.rBegin>=cw.effEnd||!cw.fullCert)continue;
                                const auto& sm=slots[cw.s];
                                const auto& st=uniqStored[cw.uniqIdx];
                                if(cw.rBegin==fullSharedR0&&cw.effEnd==fullSharedR1) {
                                    const double lw=getLw(sm.lowerIdx,cw.rBegin,cw.rBotEnd);
                                    mbScratch.pairDot[b][cw.s]+=(st[0].value*(sharedFullS0-lw)+st[1].value*fullS1+st[2].value*fullS2+st[3].value*fullS3)*invNorm;
                                    if(cw.fullBound>mbScratch.pairErr[b][cw.s])mbScratch.pairErr[b][cw.s]=cw.fullBound;
                                    continue;
                                }
                                double s0=0.0,s1=0.0,s2=0.0,s3=0.0;
                                const unsigned gEnd=std::min(cw.effEnd,bCol.groundRowEnd);
                                if(gEnd>cw.rBegin)s0=pitchD*sumW(cw.rBegin,gEnd);
                                const unsigned hStart=std::max(cw.rBegin,bCol.groundRowEnd);
                                const unsigned hEnd=std::min(cw.effEnd,bCol.skyRowBegin);
                                if(hEnd>hStart) {
                                    if(hasFullHor) {
                                        s0+=fullS0;s1=fullS1;s2=fullS2;s3=fullS3;
                                        if(fullSharedHStart>hStart) {
                                            double p0=0,p1=0,p2=0,p3=0;
                                            dot4MomentsAvx2(slab.c0v+hStart,slab.c1v+hStart,slab.c2v+hStart,slab.c3v+hStart,
                                                colWBase+(hStart-wR0),fullSharedHStart-hStart,p0,p1,p2,p3);
                                            s0+=p0;s1+=p1;s2+=p2;s3+=p3;
                                        }
                                        if(hEnd>fullSharedHEnd) {
                                            double p0=0,p1=0,p2=0,p3=0;
                                            dot4MomentsAvx2(slab.c0v+fullSharedHEnd,slab.c1v+fullSharedHEnd,slab.c2v+fullSharedHEnd,slab.c3v+fullSharedHEnd,
                                                colWBase+(fullSharedHEnd-wR0),hEnd-fullSharedHEnd,p0,p1,p2,p3);
                                            s0+=p0;s1+=p1;s2+=p2;s3+=p3;
                                        }
                                    } else {
                                        double h0=0,h1=0,h2=0,h3=0;
                                        dot4MomentsAvx2(slab.c0v+hStart,slab.c1v+hStart,slab.c2v+hStart,slab.c3v+hStart,
                                            colWBase+(hStart-wR0),hEnd-hStart,h0,h1,h2,h3);
                                        s0+=h0;s1=h1;s2=h2;s3=h3;
                                    }
                                }
                                const double lw=getLw(sm.lowerIdx,cw.rBegin,cw.rBotEnd);
                                mbScratch.pairDot[b][cw.s]+=(st[0].value*(s0-lw)+st[1].value*s1+st[2].value*s2+st[3].value*s3)*invNorm;
                                if(cw.fullBound>mbScratch.pairErr[b][cw.s])mbScratch.pairErr[b][cw.s]=cw.fullBound;
                            }
                        }
                        if(anyFallbackCut) {
                            for(unsigned ki=0u;ki<nCut;++ki) {
                                const auto& cw=cutList[ki];
                                if(cw.rBegin>=cw.effEnd||cw.fullCert)continue;
                                const auto& sm=slots[cw.s];
                                const auto& lb=lowerBufs[sm.lowerIdx];
                                const auto& st4=uniqStored[cw.uniqIdx];
                                std::array<Mid,8> st8{};
                                for(unsigned m=0u;m<4u;++m)st8[m]=st4[m];
                                double colDot=0.0,colErr=mbScratch.pairErr[b][cw.s];
                                bool ok3=true;
                                if(cw.rBotEnd>cw.rBegin) {
                                    ok3=bi->sumV5Contract3Avx2(col,cw.rBegin,cw.rBotEnd-cw.rBegin,st8,lb.lowerV,lb.lowerE,colWBase+(cw.rBegin-wR0),colDot,colErr);
                                }
                                const unsigned gLocalEnd=std::min(cw.effEnd,bCol.groundRowEnd);
                                if(ok3&&gLocalEnd>cw.rBotEnd) {
                                    if(cw.gndCert) {
                                        colDot+=cw.gndClamped*sumW(cw.rBotEnd,gLocalEnd);
                                        if(cw.gndBound>colErr)colErr=cw.gndBound;
                                    } else {
                                        ok3=bi->sumV5Contract3Avx2(col,cw.rBotEnd,gLocalEnd-cw.rBotEnd,st8,lb.lowerV,lb.lowerE,colWBase+(cw.rBotEnd-wR0),colDot,colErr);
                                    }
                                }
                                const unsigned hLocalStart=std::max(cw.rBotEnd,bCol.groundRowEnd);
                                if(ok3&&cw.effEnd>hLocalStart) {
                                    if(cw.horCert) {
                                        double s0=0.0,s1=0.0,s2=0.0,s3=0.0;
                                        dot4MomentsAvx2(slab.c0v+hLocalStart,slab.c1v+hLocalStart,
                                            slab.c2v+hLocalStart,slab.c3v+hLocalStart,
                                            colWBase+(hLocalStart-wR0),cw.effEnd-hLocalStart,s0,s1,s2,s3);
                                        colDot+=(st4[0].value*s0+st4[1].value*s1+st4[2].value*s2+st4[3].value*s3)*invNorm;
                                        if(cw.horBound>colErr)colErr=cw.horBound;
                                    } else {
                                        ok3=bi->sumV5Contract3Avx2(col,hLocalStart,cw.effEnd-hLocalStart,st8,lb.lowerV,lb.lowerE,colWBase+(hLocalStart-wR0),colDot,colErr);
                                    }
                                }
                                if(!ok3) {
                                    cut7List[nCut7++]=cw;
                                    continue;
                                }
                                mbScratch.pairDot[b][cw.s]+=colDot;
                                if(colErr>mbScratch.pairErr[b][cw.s])mbScratch.pairErr[b][cw.s]=colErr;
                            }
                        }
                        if(tMbC30)gDiagConicV5.mbCut3Us.fetch_add(diagNowUs()-tMbC30,std::memory_order_relaxed);
                    }

                    // Batched Degree-7 for primary bank b (reuses shared uniqStored7 + wPref + getLw + 2x dot4MomentsAvx2).
                    if(nUncut7>0u||nCut7>0u) {
                        const auto tMbD70=diagOn()?diagNowUs():0ull;
                        if(!bi->ensureFast(col,7,nullptr)||!bCol.deg7SoaReady) {
                            if(tMbD70)gDiagConicV5.mbDeg7PrepUs.fetch_add(diagNowUs()-tMbD70,std::memory_order_relaxed);
                            for(unsigned ui=0u;ui<nUncut7;++ui)pairMask[b]=static_cast<std::uint16_t>(pairMask[b]&~(1u<<uncut7List[ui].s));
                            for(unsigned ki=0u;ki<nCut7;++ki)pairMask[b]=static_cast<std::uint16_t>(pairMask[b]&~(1u<<cut7List[ki].s));
                            continue;
                        }
                        if(tMbD70)gDiagConicV5.mbDeg7PrepUs.fetch_add(diagNowUs()-tMbD70,std::memory_order_relaxed);
                        const auto& slab=*bCol.slab;
                        const auto& slab7=*bCol.slab7;
                        if(nUncut7>0u) {
                            if(!bCol.uncut7Valid) {
                                for(unsigned ui=0u;ui<nUncut7;++ui)pairMask[b]=static_cast<std::uint16_t>(pairMask[b]&~(1u<<uncut7List[ui].s));
                            } else {
                                double colU7Bound=0.0;
                                const bool colU7Cert=bi->certifyUncut7FullScalar(bCol,maxBatchLowerV,maxBatchLowerE,colU7Bound);
                                unsigned fullSharedR0=wR0,fullSharedR1=wR1;
                                bool anyFullU7=false,anyNonFullU7=false;
                                for(unsigned ui=0u;ui<nUncut7;++ui) {
                                    auto& uw=uncut7List[ui];
                                    const auto& lb=lowerBufs[slots[uw.s].lowerIdx];
                                    uw.rBot=lowerZeroCertified?std::clamp(lb.botActiveEnd,uw.rBegin,uw.effEnd):uw.effEnd;
                                    uw.split=(bCol.uncutZeroAllOk7&&lowerZeroCertified)?uw.rBot:uw.effEnd;
                                    if(colU7Cert){uw.fullCert=true;uw.fullBound=colU7Bound;}
                                    else uw.fullCert=bi->certifyUncut7FullScalar(bCol,lb.maxLowerV,lb.maxLowerE,uw.fullBound);
                                    if(uw.fullCert) {
                                        anyFullU7=true;
                                        if(uw.rBegin>fullSharedR0)fullSharedR0=uw.rBegin;
                                        if(uw.effEnd<fullSharedR1)fullSharedR1=uw.effEnd;
                                    } else anyNonFullU7=true;
                                }
                                if(anyFullU7) {
                                    if(diagOn())gDiagConicV5.mbU7F.fetch_add(1u,std::memory_order_relaxed);
                                    const bool hasSharedFull=(fullSharedR1>fullSharedR0);
                                    const double sharedValDot=hasSharedFull
                                        ?dotProductAvx2(slab7.uncutVal7+fullSharedR0,colWBase+(fullSharedR0-wR0),fullSharedR1-fullSharedR0):0.0;
                                    const double m0v=bCol.uncutMass7[0].value;
                                    for(unsigned ui=0u;ui<nUncut7;++ui) {
                                        const auto& uw=uncut7List[ui];
                                        if(!uw.fullCert)continue;
                                        const auto& sm=slots[uw.s];
                                        double uValDot=0.0;
                                        if(hasSharedFull) {
                                            uValDot=sharedValDot;
                                            if(fullSharedR0>uw.rBegin)
                                                uValDot+=dotProductAvx2(slab7.uncutVal7+uw.rBegin,colWBase+(uw.rBegin-wR0),fullSharedR0-uw.rBegin);
                                            if(uw.effEnd>fullSharedR1)
                                                uValDot+=dotProductAvx2(slab7.uncutVal7+fullSharedR1,colWBase+(fullSharedR1-wR0),uw.effEnd-fullSharedR1);
                                        } else {
                                            uValDot=dotProductAvx2(slab7.uncutVal7+uw.rBegin,colWBase+(uw.rBegin-wR0),uw.effEnd-uw.rBegin);
                                        }
                                        const double lw=getLw(sm.lowerIdx,uw.rBegin,uw.rBot);
                                        mbScratch.pairDot[b][uw.s]+=(uValDot-m0v*lw)*invNorm;
                                        if(uw.fullBound>mbScratch.pairErr[b][uw.s])mbScratch.pairErr[b][uw.s]=uw.fullBound;
                                    }
                                }
                                if(anyNonFullU7) {
                                    const auto t0=diagOn()?diagNowUs():0ull;
                                    if(t0)gDiagConicV5.mbU7S.fetch_add(1u,std::memory_order_relaxed);
                                    struct MbU7BotCache { unsigned lowerIdx,rBegin,split; double dot,err; };
                                    MbU7BotCache u7Cache[16];
                                    unsigned u7CacheCount=0u;
                                    for(unsigned ui=0u;ui<nUncut7;++ui) {
                                        const auto& uw=uncut7List[ui];
                                        if(uw.fullCert)continue;
                                        const auto& sm=slots[uw.s];
                                        const auto& lb=lowerBufs[sm.lowerIdx];
                                        double colDot=0.0,colErr=mbScratch.pairErr[b][uw.s];
                                        bool ok7=true;
                                        if(uw.split>uw.rBegin) {
                                            bool hit=false;
                                            for(unsigned ci=0u;ci<u7CacheCount;++ci) {
                                                if(u7Cache[ci].lowerIdx==sm.lowerIdx&&u7Cache[ci].rBegin==uw.rBegin&&u7Cache[ci].split==uw.split) {
                                                    colDot+=u7Cache[ci].dot;
                                                    if(u7Cache[ci].err>colErr)colErr=u7Cache[ci].err;
                                                    hit=true;break;
                                                }
                                            }
                                            if(!hit) {
                                                double bDot=0.0,bErr=0.0;
                                                ok7=bi->uncut7ContractAvx2(col,uw.rBegin,uw.split-uw.rBegin,lb.lowerV,lb.lowerE,colWBase+(uw.rBegin-wR0),bDot,bErr);
                                                if(ok7) {
                                                    colDot+=bDot;
                                                    if(bErr>colErr)colErr=bErr;
                                                    u7Cache[u7CacheCount++]={sm.lowerIdx,uw.rBegin,uw.split,bDot,bErr};
                                                }
                                            }
                                        }
                                        if(!ok7) {
                                            if(diagOn())gDiagConicV5.mbCertFail.fetch_add(1u,std::memory_order_relaxed);
                                            pairMask[b]=static_cast<std::uint16_t>(pairMask[b]&~(1u<<uw.s));
                                            continue;
                                        }
                                        if(uw.effEnd>uw.split) {
                                            colDot+=dotProductAvx2(slab7.uncutZeroField7+uw.split,colWBase+(uw.split-wR0),uw.effEnd-uw.split);
                                            if(bCol.uncutZeroMaxBound7>colErr)colErr=bCol.uncutZeroMaxBound7;
                                        }
                                        mbScratch.pairDot[b][uw.s]+=colDot;
                                        if(colErr>mbScratch.pairErr[b][uw.s])mbScratch.pairErr[b][uw.s]=colErr;
                                    }
                                    if(t0)gDiagConicV5.mbU7SUs.fetch_add(diagNowUs()-t0,std::memory_order_relaxed);
                                }
                            }
                        }
                        if(nCut7>0u) {
                            if(!ensureCutMoments7(&bCol.domPrims)) {
                                for(unsigned ki=0u;ki<nCut7;++ki)pairMask[b]=static_cast<std::uint16_t>(pairMask[b]&~(1u<<cut7List[ki].s));
                                continue;
                            }
                            double colCut7Bound=0.0;
                            const bool colCut7AllCert=bi->certifyCut7FullScalar(bCol,colMaxMass7,maxBatchLowerV,maxBatchLowerE,colCut7Bound);
                            unsigned fullSharedR0=wR0,fullSharedR1=wR1;
                            bool anyFullCut7=false,anyFbCut7=false;
                            for(unsigned ki=0u;ki<nCut7;++ki) {
                                auto& cw=cut7List[ki];
                                const auto& sm=slots[cw.s];
                                const auto& st7=uniqStored7[cw.uniqIdx];
                                const auto& lb=lowerBufs[sm.lowerIdx];
                                cw.effEnd=cw.rEnd;
                                cw.rBotEnd=lowerZeroCertified?std::clamp(lb.botActiveEnd,cw.rBegin,cw.rEnd):cw.rEnd;
                                if(colCut7AllCert){cw.fullCert=true;cw.fullBound=colCut7Bound;}
                                else cw.fullCert=bi->certifyCut7FullScalar(bCol,st7,lb.maxLowerV,lb.maxLowerE,cw.fullBound);
                                if(cw.fullCert) {
                                    anyFullCut7=true;
                                    if(cw.rBegin>fullSharedR0)fullSharedR0=cw.rBegin;
                                    if(cw.effEnd<fullSharedR1)fullSharedR1=cw.effEnd;
                                } else anyFbCut7=true;
                            }
                            if(anyFullCut7) {
                                const auto t0=diagOn()?diagNowUs():0ull;
                                if(t0)gDiagConicV5.mbC7F.fetch_add(1u,std::memory_order_relaxed);
                                const unsigned fullSharedGEnd=std::min(fullSharedR1,bCol.groundRowEnd);
                                const double sharedFullGndW=(fullSharedGEnd>fullSharedR0)?sumW(fullSharedR0,fullSharedGEnd):0.0;
                                const unsigned fullSharedHStart=std::max(fullSharedR0,bCol.groundRowEnd);
                                const unsigned fullSharedHEnd=std::min(fullSharedR1,bCol.skyRowBegin);
                                const bool hasFullHor=(fullSharedHEnd>fullSharedHStart);
                                double fullS0=0.0,fullS1=0.0,fullS2=0.0,fullS3=0.0,fullS4=0.0,fullS5=0.0,fullS6=0.0,fullS7=0.0;
                                if(hasFullHor) {
                                    const double* hW=colWBase+(fullSharedHStart-wR0);
                                    const unsigned hN=fullSharedHEnd-fullSharedHStart;
                                    dot8MomentsAvx2(slab.c0v+fullSharedHStart,slab.c1v+fullSharedHStart,
                                        slab.c2v+fullSharedHStart,slab.c3v+fullSharedHStart,
                                        slab7.c4v+fullSharedHStart,slab7.c5v+fullSharedHStart,
                                        slab7.c6v+fullSharedHStart,slab7.c7v+fullSharedHStart,
                                        hW,hN,fullS0,fullS1,fullS2,fullS3,fullS4,fullS5,fullS6,fullS7);
                                }
                                const double sharedFullS0=pitchD*sharedFullGndW+fullS0;
                                std::uint32_t uDotMask=0u;
                                double uDotCache[17]{};
                                for(unsigned ki=0u;ki<nCut7;++ki) {
                                    const auto& cw=cut7List[ki];
                                    if(cw.rBegin>=cw.effEnd||!cw.fullCert)continue;
                                    const auto& sm=slots[cw.s];
                                    const auto& st7=uniqStored7[cw.uniqIdx];
                                    if(cw.rBegin==fullSharedR0&&cw.effEnd==fullSharedR1) {
                                        const std::uint32_t uBit=1u<<cw.uniqIdx;
                                        double baseU=0.0;
                                        if(uDotMask&uBit) {
                                            baseU=uDotCache[cw.uniqIdx];
                                        } else {
                                            baseU=st7[0].value*sharedFullS0+st7[1].value*fullS1+st7[2].value*fullS2+st7[3].value*fullS3+
                                                  st7[4].value*fullS4+st7[5].value*fullS5+st7[6].value*fullS6+st7[7].value*fullS7;
                                            uDotCache[cw.uniqIdx]=baseU;uDotMask|=uBit;
                                        }
                                        const double lw=getLw(sm.lowerIdx,cw.rBegin,cw.rBotEnd);
                                        mbScratch.pairDot[b][cw.s]+=(baseU-st7[0].value*lw)*invNorm;
                                        if(cw.fullBound>mbScratch.pairErr[b][cw.s])mbScratch.pairErr[b][cw.s]=cw.fullBound;
                                        continue;
                                    }
                                    double s0=0.0,s1=0.0,s2=0.0,s3=0.0,s4=0.0,s5=0.0,s6=0.0,s7=0.0;
                                    const unsigned gEnd=std::min(cw.effEnd,bCol.groundRowEnd);
                                    if(gEnd>cw.rBegin)s0=pitchD*sumW(cw.rBegin,gEnd);
                                    const unsigned hStart=std::max(cw.rBegin,bCol.groundRowEnd);
                                    const unsigned hEnd=std::min(cw.effEnd,bCol.skyRowBegin);
                                    if(hEnd>hStart) {
                                        if(hasFullHor) {
                                            s0+=fullS0;s1=fullS1;s2=fullS2;s3=fullS3;
                                            s4=fullS4;s5=fullS5;s6=fullS6;s7=fullS7;
                                            if(fullSharedHStart>hStart) {
                                                double p0=0,p1=0,p2=0,p3=0,p4=0,p5=0,p6=0,p7=0;
                                                const double* hW=colWBase+(hStart-wR0);
                                                const unsigned hN=fullSharedHStart-hStart;
                                                dot8MomentsAvx2(slab.c0v+hStart,slab.c1v+hStart,slab.c2v+hStart,slab.c3v+hStart,
                                                    slab7.c4v+hStart,slab7.c5v+hStart,slab7.c6v+hStart,slab7.c7v+hStart,
                                                    hW,hN,p0,p1,p2,p3,p4,p5,p6,p7);
                                                s0+=p0;s1+=p1;s2+=p2;s3+=p3;s4+=p4;s5+=p5;s6+=p6;s7+=p7;
                                            }
                                            if(hEnd>fullSharedHEnd) {
                                                double p0=0,p1=0,p2=0,p3=0,p4=0,p5=0,p6=0,p7=0;
                                                const double* hW=colWBase+(fullSharedHEnd-wR0);
                                                const unsigned hN=hEnd-fullSharedHEnd;
                                                dot8MomentsAvx2(slab.c0v+fullSharedHEnd,slab.c1v+fullSharedHEnd,slab.c2v+fullSharedHEnd,slab.c3v+fullSharedHEnd,
                                                    slab7.c4v+fullSharedHEnd,slab7.c5v+fullSharedHEnd,slab7.c6v+fullSharedHEnd,slab7.c7v+fullSharedHEnd,
                                                    hW,hN,p0,p1,p2,p3,p4,p5,p6,p7);
                                                s0+=p0;s1+=p1;s2+=p2;s3+=p3;s4+=p4;s5+=p5;s6+=p6;s7+=p7;
                                            }
                                        } else {
                                            double h0=0,h1=0,h2=0,h3=0;
                                            const double* hW=colWBase+(hStart-wR0);
                                            const unsigned hN=hEnd-hStart;
                                            dot8MomentsAvx2(slab.c0v+hStart,slab.c1v+hStart,slab.c2v+hStart,slab.c3v+hStart,
                                                slab7.c4v+hStart,slab7.c5v+hStart,slab7.c6v+hStart,slab7.c7v+hStart,
                                                hW,hN,h0,h1,h2,h3,s4,s5,s6,s7);
                                            s0+=h0;s1=h1;s2=h2;s3=h3;
                                        }
                                    }
                                    const double lw=getLw(sm.lowerIdx,cw.rBegin,cw.rBotEnd);
                                    mbScratch.pairDot[b][cw.s]+=(
                                        st7[0].value*(s0-lw)+st7[1].value*s1+st7[2].value*s2+st7[3].value*s3+
                                        st7[4].value*s4+st7[5].value*s5+st7[6].value*s6+st7[7].value*s7)*invNorm;
                                    if(cw.fullBound>mbScratch.pairErr[b][cw.s])mbScratch.pairErr[b][cw.s]=cw.fullBound;
                                }
                                if(t0)gDiagConicV5.mbC7FUs.fetch_add(diagNowUs()-t0,std::memory_order_relaxed);
                            }
                            if(anyFbCut7) {
                                const auto t0=diagOn()?diagNowUs():0ull;
                                if(t0)gDiagConicV5.mbC7S.fetch_add(1u,std::memory_order_relaxed);
                                for(unsigned ki=0u;ki<nCut7;++ki) {
                                    const auto& cw=cut7List[ki];
                                    if(cw.rBegin>=cw.effEnd||cw.fullCert)continue;
                                    const auto& sm=slots[cw.s];
                                    const auto& lb=lowerBufs[sm.lowerIdx];
                                    const auto& st7=uniqStored7[cw.uniqIdx];
                                    double colDot=0.0,colErr=mbScratch.pairErr[b][cw.s];
                                    if(!bi->sumV5Contract7Avx2(col,cw.rBegin,cw.effEnd-cw.rBegin,st7,lb.lowerV,lb.lowerE,colWBase+(cw.rBegin-wR0),colDot,colErr)) {
                                        if(diagOn())gDiagConicV5.mbCertFail.fetch_add(1u,std::memory_order_relaxed);
                                        pairMask[b]=static_cast<std::uint16_t>(pairMask[b]&~(1u<<cw.s));
                                        continue;
                                    }
                                    mbScratch.pairDot[b][cw.s]+=colDot;
                                    if(colErr>mbScratch.pairErr[b][cw.s])mbScratch.pairErr[b][cw.s]=colErr;
                                }
                                if(t0)gDiagConicV5.mbC7SUs.fetch_add(diagNowUs()-t0,std::memory_order_relaxed);
                            }
                        }
                    }
                }
            }

            // Evaluate optional extra banks (e.g. cutoff perturbations c_m +/- dc) on baseRegion (deg3 + deg7).
            if(baseColActive) {
                const auto tExt0=diagOn()?diagNowUs():0ull;
                struct ExtG { std::uint64_t t; ~ExtG(){ if(t)gDiagConicV5.mbExtUs.fetch_add(diagNowUs()-t,std::memory_order_relaxed); } } extG{tExt0};
                const auto& bm=slots[count];
                const auto& baseLb=lowerBufs[bm.lowerIdx];
                const unsigned baseRBegin=slotRBegin[count],baseREnd=slotREnd[count];
                const double bx0D=slotX0D[count],bx1D=slotX1D[count];
                const bool baseUncut=slotUncut[count];
                const unsigned baseUIdx=slotUniqIdx[count];
                for(unsigned e=0u;e<extraCount;++e) {
                    if(!extraActive[e])continue;
                    const Impl* ei=extraImpls[e];
                    const double eHLo=ballLoD(ei->geomBall.h),eHHi=ballHiD(ei->geomBall.h);
                    if(extraSamePose[e]&&slotLvlValid[count]) {
                        if(slotLvlBotLo[count]>eHHi)continue; // Pure Sky without touching ei->ensure
                        if(slotLvlTopHi[count]<eHLo) { // Pure Ground without touching ei->ensure
                            if(!evalSlotGround(count,this,refCol)) {
                                extraActive[e]=false;
                            } else {
                                mbScratch.extraDot[e]+=slotGndDot[count];
                                if(slotGndErr[count]>mbScratch.extraErr[e])mbScratch.extraErr[e]=slotGndErr[count];
                            }
                            continue;
                        }
                    }
                    if(!ei->ensureFast(col,3,nullptr)){extraActive[e]=false;continue;}
                    const auto& eCol=ei->columns[col];
                    auto eMask=eCol.mask;
                    if(eMask==Column::Mask::Horizon) {
                        if(extraSamePose[e]&&slotLvlValid[count]) {
                            if(!(slotLvlBotHi[count]<eHLo&&slotLvlTopLo[count]>eHHi)) {
                                bool res=false;
                                double mvtLo=0.0,mvtHi=0.0;
                                if(eCol.mvtHorizonBoundsD(bx0D,bx1D,mvtLo,mvtHi)) {
                                    if(bm.regTopD<=mvtLo){eMask=Column::Mask::Ground;res=true;}
                                    else if(bm.regBottomD>=mvtHi){eMask=Column::Mask::Sky;res=true;}
                                    else if(bm.regBottomD<mvtLo&&bm.regTopD>mvtHi){res=true;}
                                }
                                if(!res) {
                                    const int rc=resolveOrClipMulti(ei,kMaxBanks+e,count,eMask,mbScratch.extraDot[e],mbScratch.extraErr[e]);
                                    if(rc>0)continue;
                                    if(rc<0){if(diagOn())gDiagConicV5.mbExtTopoFail.fetch_add(1u,std::memory_order_relaxed);extraActive[e]=false;continue;}
                                }
                            }
                        } else if(bm.regTopD<=eCol.horLoD)eMask=Column::Mask::Ground;
                        else if(bm.regBottomD>=eCol.horHiD)eMask=Column::Mask::Sky;
                        else if(!(bm.regBottomD<eCol.horLoD&&bm.regTopD>eCol.horHiD)) {
                            bool res=false;
                            double mvtLo=0.0,mvtHi=0.0;
                            if(eCol.mvtHorizonBoundsD(bx0D,bx1D,mvtLo,mvtHi)) {
                                if(bm.regTopD<=mvtLo){eMask=Column::Mask::Ground;res=true;}
                                else if(bm.regBottomD>=mvtHi){eMask=Column::Mask::Sky;res=true;}
                                else if(bm.regBottomD<mvtLo&&bm.regTopD>mvtHi){res=true;}
                            }
                            if(!res&&extraSamePose[e]) {
                                (void)ensureColLevels();
                                if(slotLvlValid[count]) {
                                    if(slotLvlTopHi[count]<eHLo){eMask=Column::Mask::Ground;res=true;}
                                    else if(slotLvlBotLo[count]>eHHi){eMask=Column::Mask::Sky;res=true;}
                                    else if(slotLvlBotHi[count]<eHLo&&slotLvlTopLo[count]>eHHi){res=true;}
                                }
                            }
                            if(!res&&!baseUncut&&!extraSamePose[e]) {
                                const Ball locB=ei->geomBall.horizon0Ball(ballFromBoundsD(bx0D,bx1D));
                                if(locB.valid()) {
                                    const double locLo=ballLoD(locB),locHi=ballHiD(locB);
                                    if(bm.regTopD<=locLo){eMask=Column::Mask::Ground;res=true;}
                                    else if(bm.regBottomD>=locHi){eMask=Column::Mask::Sky;res=true;}
                                    else if(bm.regBottomD<locLo&&bm.regTopD>locHi){res=true;}
                                }
                            }
                            if(!res) {
                                const int rc=resolveOrClipMulti(ei,kMaxBanks+e,count,eMask,mbScratch.extraDot[e],mbScratch.extraErr[e]);
                                if(rc>0)continue;
                                if(rc<0){if(diagOn())gDiagConicV5.mbExtTopoFail.fetch_add(1u,std::memory_order_relaxed);extraActive[e]=false;continue;}
                            }
                        }
                    }
                    if(eMask==Column::Mask::Sky)continue;
                    if(eMask==Column::Mask::Ground) {
                        if(!evalSlotGround(count,ei,eCol)) {
                            extraActive[e]=false;
                        } else {
                            mbScratch.extraDot[e]+=slotGndDot[count];
                            if(slotGndErr[count]>mbScratch.extraErr[e])mbScratch.extraErr[e]=slotGndErr[count];
                        }
                    } else if(baseUncut&&eCol.uncut3Valid) {
                        bool doneU=false;
                        if(!eCol.colDeg3MustFail(baseRBegin,baseREnd)) {
                            unsigned eEffEnd=baseREnd;
                            const Mid m0=eCol.uncutMass3[0];
                            if(eCol.skyZeroOk&&lowerZeroCertified&&eEffEnd>eCol.skyRowBegin&&eEffEnd>baseLb.botActiveEnd&&
                               std::abs(m0.value)<=pitchD+1e-6&&m0.error<=1e-6) {
                                eEffEnd=std::min(eEffEnd,std::max(baseLb.botActiveEnd,eCol.skyRowBegin));
                                if(eCol.skyZeroBound>mbScratch.extraErr[e])mbScratch.extraErr[e]=eCol.skyZeroBound;
                            }
                            if(baseRBegin>=eEffEnd){doneU=true;}
                            else {
                                double eBound=0.0;
                                if(eCol.deg3SoaReady&&ei->certifyUncut3FullScalar(eCol,baseLb.maxLowerV,baseLb.maxLowerE,eBound)) {
                                    const double uValDot=dotProductAvx2(eCol.slab->uncutVal3+baseRBegin,colWBase+(baseRBegin-wR0),eEffEnd-baseRBegin);
                                    const unsigned eRBot=lowerZeroCertified?std::clamp(baseLb.botActiveEnd,baseRBegin,eEffEnd):eEffEnd;
                                    const double lw=getLw(bm.lowerIdx,baseRBegin,eRBot);
                                    mbScratch.extraDot[e]+=(uValDot-m0.value*lw)*invNorm;
                                    if(eBound>mbScratch.extraErr[e])mbScratch.extraErr[e]=eBound;
                                    doneU=true;
                                } else {
                                    double eDot=0.0,eErr=mbScratch.extraErr[e];
                                    if(ei->uncut3ContractAvx2(col,baseRBegin,eEffEnd-baseRBegin,baseLb.lowerV,baseLb.lowerE,colWBase+(baseRBegin-wR0),eDot,eErr)) {
                                        mbScratch.extraDot[e]+=eDot;
                                        if(eErr>mbScratch.extraErr[e])mbScratch.extraErr[e]=eErr;
                                        doneU=true;
                                    }
                                }
                            }
                        }
                        if(!doneU) {
                            if(!ei->ensureFast(col,7,nullptr)||!eCol.deg7SoaReady||!eCol.uncut7Valid){extraActive[e]=false;continue;}
                            double eBound=0.0;
                            if(ei->certifyUncut7FullScalar(eCol,baseLb.maxLowerV,baseLb.maxLowerE,eBound)) {
                                const double uValDot=dotProductAvx2(eCol.slab7->uncutVal7+baseRBegin,colWBase+(baseRBegin-wR0),baseREnd-baseRBegin);
                                const unsigned eRBot=lowerZeroCertified?std::clamp(baseLb.botActiveEnd,baseRBegin,baseREnd):baseREnd;
                                const double lw=getLw(bm.lowerIdx,baseRBegin,eRBot);
                                mbScratch.extraDot[e]+=(uValDot-eCol.uncutMass7[0].value*lw)*invNorm;
                                if(eBound>mbScratch.extraErr[e])mbScratch.extraErr[e]=eBound;
                            } else {
                                double eDot=0.0,eErr=mbScratch.extraErr[e];
                                if(!ei->uncut7ContractAvx2(col,baseRBegin,baseREnd-baseRBegin,baseLb.lowerV,baseLb.lowerE,colWBase+(baseRBegin-wR0),eDot,eErr)) {
                                    if(diagOn())gDiagConicV5.mbExtCertFail.fetch_add(1u,std::memory_order_relaxed);
                                    extraActive[e]=false;continue;
                                }
                                mbScratch.extraDot[e]+=eDot;
                                if(eErr>mbScratch.extraErr[e])mbScratch.extraErr[e]=eErr;
                            }
                        }
                    } else {
                        bool doneC=false;
                        if(ei->cutIntervalMayCertifyDeg3(eCol,bx0D,bx1D,baseRBegin,baseREnd)&&ensureCutMoments(&eCol.domPrims)) {
                            const auto& bStored=uniqStored[baseUIdx];
                            unsigned eEffEnd=baseREnd;
                            if(eCol.skyZeroOk&&lowerZeroCertified&&eEffEnd>eCol.skyRowBegin&&eEffEnd>baseLb.botActiveEnd&&
                               std::abs(bStored[0].value)<=pitchD+1e-6&&bStored[0].error<=1e-6) {
                                eEffEnd=std::min(eEffEnd,std::max(baseLb.botActiveEnd,eCol.skyRowBegin));
                                if(eCol.skyZeroBound>mbScratch.extraErr[e])mbScratch.extraErr[e]=eCol.skyZeroBound;
                            }
                            if(baseRBegin>=eEffEnd){doneC=true;}
                            else {
                                double eBound=0.0;
                                const double eCutRem4=ei->cutRem4FromMom4(eCol,uniqMom4[baseUIdx]);
                                if(eCol.deg3SoaReady&&ei->certifyCut3FullScalarWithRem(eCol,bStored.data(),baseLb.maxLowerV,baseLb.maxLowerE,eCutRem4,eBound)) {
                                    const auto& eSlab=*eCol.slab;
                                    double es0=0.0,es1=0.0,es2=0.0,es3=0.0;
                                    const unsigned gEnd=std::min(eEffEnd,eCol.groundRowEnd);
                                    if(gEnd>baseRBegin)es0=pitchD*sumW(baseRBegin,gEnd);
                                    const unsigned hStart=std::max(baseRBegin,eCol.groundRowEnd);
                                    const unsigned hEnd=std::min(eEffEnd,eCol.skyRowBegin);
                                    if(hEnd>hStart) {
                                        double h0=0.0,h1=0.0,h2=0.0,h3=0.0;
                                        dot4MomentsAvx2(eSlab.c0v+hStart,eSlab.c1v+hStart,eSlab.c2v+hStart,eSlab.c3v+hStart,
                                            colWBase+(hStart-wR0),hEnd-hStart,h0,h1,h2,h3);
                                        es0+=h0;es1=h1;es2=h2;es3=h3;
                                    }
                                    const unsigned eRBot=lowerZeroCertified?std::clamp(baseLb.botActiveEnd,baseRBegin,eEffEnd):eEffEnd;
                                    const double lw=getLw(bm.lowerIdx,baseRBegin,eRBot);
                                    mbScratch.extraDot[e]+=(bStored[0].value*(es0-lw)+bStored[1].value*es1+bStored[2].value*es2+bStored[3].value*es3)*invNorm;
                                    if(eBound>mbScratch.extraErr[e])mbScratch.extraErr[e]=eBound;
                                    doneC=true;
                                } else if(!(eCol.deg7SoaReady&&cutMoments7Ready)) {
                                    std::array<Mid,8> st8{};
                                    for(unsigned m=0u;m<4u;++m)st8[m]=bStored[m];
                                    double eDot=0.0,eErr=mbScratch.extraErr[e];
                                    if(ei->sumV5Contract3Avx2(col,baseRBegin,eEffEnd-baseRBegin,st8,baseLb.lowerV,baseLb.lowerE,colWBase+(baseRBegin-wR0),eDot,eErr)) {
                                        mbScratch.extraDot[e]+=eDot;
                                        if(eErr>mbScratch.extraErr[e])mbScratch.extraErr[e]=eErr;
                                        doneC=true;
                                    }
                                }
                            }
                        }
                        if(!doneC) {
                            if(!ei->ensureFast(col,7,nullptr)||!eCol.deg7SoaReady||!ensureCutMoments7(&eCol.domPrims)) {
                                extraActive[e]=false;continue;
                            }
                            const auto& bStored7=uniqStored7[baseUIdx];
                            double eBound=0.0;
                            if(ei->certifyCut7FullScalar(eCol,bStored7,baseLb.maxLowerV,baseLb.maxLowerE,eBound)) {
                                const auto& eSlab=*eCol.slab;
                                const auto& eSlab7=*eCol.slab7;
                                double es0=0.0,es1=0.0,es2=0.0,es3=0.0,es4=0.0,es5=0.0,es6=0.0,es7=0.0;
                                const unsigned gEnd=std::min(baseREnd,eCol.groundRowEnd);
                                if(gEnd>baseRBegin)es0=pitchD*sumW(baseRBegin,gEnd);
                                const unsigned hStart=std::max(baseRBegin,eCol.groundRowEnd);
                                const unsigned hEnd=std::min(baseREnd,eCol.skyRowBegin);
                                if(hEnd>hStart) {
                                    double h0=0.0,h1=0.0,h2=0.0,h3=0.0;
                                    const double* hW=colWBase+(hStart-wR0);
                                    const unsigned hN=hEnd-hStart;
                                    dot8MomentsAvx2(eSlab.c0v+hStart,eSlab.c1v+hStart,eSlab.c2v+hStart,eSlab.c3v+hStart,
                                        eSlab7.c4v+hStart,eSlab7.c5v+hStart,eSlab7.c6v+hStart,eSlab7.c7v+hStart,
                                        hW,hN,h0,h1,h2,h3,es4,es5,es6,es7);
                                    es0+=h0;es1=h1;es2=h2;es3=h3;
                                }
                                const unsigned eRBot=lowerZeroCertified?std::clamp(baseLb.botActiveEnd,baseRBegin,baseREnd):baseREnd;
                                const double lw=getLw(bm.lowerIdx,baseRBegin,eRBot);
                                mbScratch.extraDot[e]+=(
                                    bStored7[0].value*(es0-lw)+bStored7[1].value*es1+bStored7[2].value*es2+bStored7[3].value*es3+
                                    bStored7[4].value*es4+bStored7[5].value*es5+bStored7[6].value*es6+bStored7[7].value*es7)*invNorm;
                                if(eBound>mbScratch.extraErr[e])mbScratch.extraErr[e]=eBound;
                            } else {
                                double eDot=0.0,eErr=mbScratch.extraErr[e];
                                if(!ei->sumV5Contract7Avx2(col,baseRBegin,baseREnd-baseRBegin,bStored7,baseLb.lowerV,baseLb.lowerE,colWBase+(baseRBegin-wR0),eDot,eErr)) {
                                    if(diagOn())gDiagConicV5.mbExtCertFail.fetch_add(1u,std::memory_order_relaxed);
                                    extraActive[e]=false;continue;
                                }
                                mbScratch.extraDot[e]+=eDot;
                                if(eErr>mbScratch.extraErr[e])mbScratch.extraErr[e]=eErr;
                            }
                        }
                    }
                }
            }
        }

        for(unsigned b=0u;b<bankCount;++b) {
            std::uint16_t rem=pairMask[b];
            while(rem!=0u) {
                const unsigned s=static_cast<unsigned>(__builtin_ctz(rem));
                rem=static_cast<std::uint16_t>(rem&(rem-1u));
                if(std::isfinite(mbScratch.pairDot[b][s])) {
                    const std::size_t idx=static_cast<std::size_t>(b)*count+s;
                    outDots[idx]=mbScratch.pairDot[b][s];
                    outMaxErrors[idx]=mbScratch.pairErr[b][s];
                    outOk[idx]=1u;
                }
            }
        }
        if(anyExtra) {
            for(unsigned e=0u;e<extraCount;++e) {
                if(extraActive[e]&&std::isfinite(mbScratch.extraDot[e])) {
                    outExtraDots[e]=mbScratch.extraDot[e];
                    outExtraMaxErrors[e]=mbScratch.extraErr[e];
                    outExtraOk[e]=1u;
                }
            }
        }
        return true;
    }
#endif
    static std::unique_ptr<Impl> createImpl(const Request& request,Work* work,bool fastMonotone) {
        if(work)*work={};
        const auto refuse=[&](Refusal reason)->std::unique_ptr<Impl>{if(work)work->refusal=reason;return nullptr;};
        if(!arithmeticAvailable())return refuse(Refusal::ArithmeticEnvironment);
        const double pitch=request.pixelPitchRad,sigma=request.psfSigmaRad;
        if(request.width<8||request.width>128||request.height<8||request.height>128||
            !std::isfinite(pitch)||pitch<1e-7||pitch*request.width>=1.4||pitch*request.height>=1.4||
            !std::isfinite(sigma)||sigma/pitch<.125||sigma/pitch>8||
            !std::isfinite(request.cutoff)||std::abs(request.cutoff)>1||
            !std::all_of(request.pointing.begin(),request.pointing.end(),[](double x){return std::isfinite(x);})||
            !std::all_of(request.up.begin(),request.up.end(),[](double x){return std::isfinite(x);}))return refuse(Refusal::Input);
        using V=weapon::V3;
        const V input{request.pointing[0],request.pointing[1],request.pointing[2]},inputUp{request.up[0],request.up[1],request.up[2]};
        if(!(measured::norm(input)>0)||std::abs(measured::norm(inputUp)-1)>1e-6)return refuse(Refusal::Input);
        const auto forward=measured::unit(input),upVector=measured::unit(inputUp);
        auto right=measured::unit(measured::cross(forward,upVector));
        if(measured::norm(right)<.5)right=measured::unit(measured::cross(forward,std::abs(forward.z)<.9?V{0,0,1}:V{0,1,0}));
        const auto vertical=measured::unit(measured::cross(right,forward));
        auto implementation=std::make_unique<Impl>();implementation->signature=request;
        auto& g=implementation->geometry;
        g.f={{I(forward.x),I(forward.y),I(forward.z)}};g.r={{I(right.x),I(right.y),I(right.z)}};
        g.v={{I(vertical.x),I(vertical.y),I(vertical.z)}};g.u={{I(upVector.x),I(upVector.y),I(upVector.z)}};
        const auto inner=[](const auto& a,const auto& b){I sum;for(unsigned n=0;n<3;++n)sum=sum+a[n]*b[n];return sum;};
        g.a=inner(g.f,g.u);g.b=inner(g.r,g.u);g.c=inner(g.v,g.u);g.h=I(request.cutoff);
        g.g00=inner(g.f,g.f);g.g01=inner(g.f,g.r);g.g02=inner(g.f,g.v);
        g.g11=inner(g.r,g.r);g.g12=inner(g.r,g.v);g.g22=inner(g.v,g.v);
        const auto sg=SharedColGeom::get(request.width,request.height,pitch,sigma);
        implementation->sharedGeom=sg;
        implementation->left=sg->left;implementation->right=sg->right;
        implementation->bottom=sg->bottom;implementation->top=sg->top;
        implementation->pitch=sg->pitch;implementation->sigma=sg->sigma;implementation->area=sg->area;
        implementation->invAreaHiD=sg->invAreaHiD;
        implementation->geomBall.init(g);
        implementation->tanBottomB=sg->tanBottomB;
        implementation->tanTopB=sg->tanTopB;
        for(unsigned k=0u;k<7u;++k)implementation->invSigmaPowB[k]=sg->invSigmaPowB[k];
        implementation->invSigmaB=sg->invSigmaB;
        implementation->inv3B=sg->inv3B;
        implementation->sp1B=sg->sp1B;
        implementation->sp2B=sg->sp2B;
        implementation->sp3B=sg->sp3B;
        for(unsigned k=0u;k<8u;++k) {
            implementation->spB[k]=sg->spB[k];
            implementation->invK[k]=sg->invK[k];
        }
        implementation->widthHiD=sg->widthHiD;
        implementation->mu4HiD=sg->mu4HiD;
        implementation->mu8HiD=sg->mu8HiD;
        implementation->farMarginD=sg->farMarginD;
        implementation->farErrD=sg->farErrD;
        const bool monoOk=fastMonotone
            ?(g.monotone(sg->tanLeftRightV5,sg->tanBottomTopV5)||
              g.monotone(tanI({implementation->left,implementation->right}),tanI({implementation->bottom,implementation->top})))
            :g.monotone(tanI({implementation->left,implementation->right}),tanI({implementation->bottom,implementation->top}));
        if(!monoOk)return refuse(Refusal::Cone);
        implementation->columns.resize(request.width);
        const bool useFlatSlabs=(static_cast<std::size_t>(request.width)*request.height<=8192u);
        if(useFlatSlabs) {
            const std::size_t stride=14u*request.height;
            const std::size_t total=static_cast<std::size_t>(request.width)*stride;
            implementation->flatSlabCount=total;
            implementation->flatSlabMem=SlabPool::instance().acquire(total);
            implementation->slabViews.resize(request.width);
            for(unsigned col=0u;col<request.width;++col) {
                implementation->slabViews[col].bind(implementation->flatSlabMem.get()+static_cast<std::size_t>(col)*stride,request.height);
            }
        }
        for(unsigned col=0;col<request.width;++col){auto& column=implementation->columns[col];
            const auto& c=sg->cols[col];
            column.pixelLow=c.pixelLow;column.pixelHigh=c.pixelHigh;
            column.spanLim=c.spanLim;column.anchor=c.anchor;column.anchorBall=c.anchorBall;
            for(unsigned edge=0u;edge<2u;++edge) {
                column.dxEdgeB[edge]=c.dxEdgeB[edge];
                column.off2EdgeB[edge]=c.off2EdgeB[edge];
                column.off3EdgeB[edge]=c.off3EdgeB[edge];
                for(unsigned k=0u;k<8u;++k)column.offEdgeB[edge][k]=c.offEdgeB[edge][k];
            }
            column.xDomLoD=c.xDomLoD;column.xDomHiD=c.xDomHiD;
            column.xDomain=c.xDomain;column.xDomBall=c.xDomBall;
        }
        return implementation;
    }

    struct SharedBankKeyV5 {
        unsigned width=0,height=0;
        std::array<std::uint64_t,9> bits{};
        bool operator==(const SharedBankKeyV5& o) const noexcept {
            return width==o.width&&height==o.height&&bits==o.bits;
        }
    };
    struct SharedBankKeyHashV5 {
        std::size_t operator()(const SharedBankKeyV5& k) const noexcept {
            std::uint64_t h=(static_cast<std::uint64_t>(k.width)<<32)^k.height;
            for(const auto b:k.bits) {
                std::uint64_t x=b+0x9e3779b97f4a7c15ull;
                x=(x^(x>>30))*0xbf58476d1ce4e5b9ull;
                x=(x^(x>>27))*0x94d049bb133111ebull;
                h^=x+(h<<6)+(h>>2);
            }
            return static_cast<std::size_t>(h);
        }
    };
    class SharedBankCacheV5 {
    public:
        SharedBankCacheV5() { (void)SlabPool::instance(); }
        static SharedBankCacheV5& instance() {
            static SharedBankCacheV5 cache;
            return cache;
        }
        static SharedBankKeyV5 makeKey(const Request& r) noexcept {
            SharedBankKeyV5 k;
            k.width=r.width;k.height=r.height;
            const double rawVals[9]={r.pixelPitchRad,r.psfSigmaRad,r.cutoff,
                r.pointing[0],r.pointing[1],r.pointing[2],r.up[0],r.up[1],r.up[2]};
            double vals[9];
            for(unsigned i=0u;i<9u;++i)vals[i]=(rawVals[i]==0.0)?0.0:rawVals[i];
            std::memcpy(k.bits.data(),vals,sizeof(vals));
            return k;
        }
        std::shared_ptr<Impl> get(const SharedBankKeyV5& key) {
            std::lock_guard<std::mutex> lock(mutex_);
            const auto it=map_.find(key);
            if(it==map_.end())return nullptr;
            it->second.tick=++clock_;
            return it->second.impl;
        }
        std::shared_ptr<Impl> putOrGet(const SharedBankKeyV5& key,std::shared_ptr<Impl> impl) {
            std::lock_guard<std::mutex> lock(mutex_);
            const auto it=map_.find(key);
            if(it!=map_.end()) {
                it->second.tick=++clock_;
                return it->second.impl;
            }
            constexpr std::size_t kMaxEntries=8192u;
            if(map_.size()>=kMaxEntries&&!map_.empty()) {
                auto victim=map_.begin();
                for(auto iter=map_.begin();iter!=map_.end();++iter) {
                    if(iter->second.tick<victim->second.tick)victim=iter;
                }
                if(victim!=map_.end())map_.erase(victim);
            }
            map_.emplace(key,Entry{impl,++clock_});
            return impl;
        }
    private:
        struct Entry {
            std::shared_ptr<Impl> impl;
            std::uint64_t tick=0;
        };
        std::mutex mutex_;
        std::unordered_map<SharedBankKeyV5,Entry,SharedBankKeyHashV5> map_;
        std::uint64_t clock_=0;
    };
};

Bank::Bank(std::shared_ptr<Impl> implementation):implementation_(std::move(implementation)){}
Bank::~Bank()=default;
Bank::Bank(Bank&&) noexcept=default;
Bank& Bank::operator=(Bank&&) noexcept=default;

std::unique_ptr<Bank> Bank::prepareSharedV5(const Request& request,Work* work) {
    auto raw=Impl::createImpl(request,work,true);
    if(!raw)return nullptr;
    raw->sharedColumns=std::make_unique<Impl::SharedColumn[]>(request.width);
    return std::unique_ptr<Bank>(new Bank(std::shared_ptr<Impl>(std::move(raw))));
}

std::unique_ptr<Bank> Bank::prepareCachedSharedV5(const Request& request) {
    if(!arithmeticAvailable())return nullptr;
    const auto key=Impl::SharedBankCacheV5::makeKey(request);
    if(auto cached=Impl::SharedBankCacheV5::instance().get(key)) {
        return std::unique_ptr<Bank>(new Bank(std::move(cached)));
    }
    auto raw=Impl::createImpl(request,nullptr,true);
    if(!raw)return nullptr;
    raw->sharedColumns=std::make_unique<Impl::SharedColumn[]>(request.width);
    std::shared_ptr<Impl> shared(std::move(raw));
    shared=Impl::SharedBankCacheV5::instance().putOrGet(key,std::move(shared));
    return std::unique_ptr<Bank>(new Bank(std::move(shared)));
}

std::unique_ptr<Bank> Bank::prepare(const Request& request,Work* work){
    auto raw=Impl::createImpl(request,work,false);
    if(!raw)return nullptr;
    return std::unique_ptr<Bank>(new Bank(std::shared_ptr<Impl>(std::move(raw))));
}

std::optional<Result> Bank::evaluate(const std::array<double,4>& region,Work* work) const {
    if(work)*work={};
    const auto refuse=[&](Refusal reason)->std::optional<Result>{if(work)work->refusal=reason;return std::nullopt;};
    if(!arithmeticAvailable())return refuse(Refusal::ArithmeticEnvironment);
    if(!std::all_of(region.begin(),region.end(),[](double x){return std::isfinite(x)&&std::abs(x)<=1.55;})||
        !(region[1]>region[0])||!(region[3]>region[2]))return refuse(Refusal::Input);
    const auto& state=*implementation_;const auto& p=state.signature;
    const L left=std::max(state.left,static_cast<L>(region[0])),right=std::min(state.right,static_cast<L>(region[1]));
    const L bottom=std::max(state.bottom,static_cast<L>(region[2])),top=std::min(state.top,static_cast<L>(region[3]));
    Result result;const auto cells=static_cast<std::size_t>(p.width)*p.height;
    result.field.assign(cells,0);result.absoluteError.assign(cells,upperPositive(extraTail));
    if(!(right>left&&top>bottom))return result;
    std::vector<Mid> lower(p.height),height(p.height);
    for(unsigned row=0;row<p.height;++row){const double low=(row-.5*p.height)*p.pixelPitchRad,high=low+p.pixelPitchRad;
        const I a=gaussianCumulative(I(bottom),I(low),I(high),state.sigma,work);
        const I b=gaussianCumulative(I(top),I(low),I(high),state.sigma,work);
        lower[row]=midpoint(a);height[row]=midpoint(intersect(b-a,0,(I(high)-I(low)).hi));
        if(!std::isfinite(lower[row].error)||!std::isfinite(height[row].error))return refuse(Refusal::Nonfinite);
    }
    for(unsigned col=0;col<p.width;++col){
        auto& column=state.columns[col];
        const L x0=std::max(left,column.xDomain.lo),x1=std::min(right,column.xDomain.hi);
        if(!(x1>x0))continue;
        if(!state.ensure(col,3,work))return refuse(Refusal::Root);
        auto mask=column.mask;
        if(mask==Impl::Column::Mask::Horizon){
            if(top<=column.horizonRange.lo)mask=Impl::Column::Mask::Ground;
            else if(bottom>=column.horizonRange.hi)mask=Impl::Column::Mask::Sky;
            else if(!(bottom<column.horizonRange.lo&&top>column.horizonRange.hi))return refuse(Refusal::Topology);
        }
        if(mask==Impl::Column::Mask::Sky){if(work)++work->analyticColumns;continue;}
        if(mask==Impl::Column::Mask::Ground){
            const auto integral=moments(I(x0),I(x1),I(column.pixelLow),I(column.pixelHigh),state.sigma,I(column.anchor),0,work);
            const Mid horizontal=midpoint(integral[0]);if(!std::isfinite(horizontal.error))return refuse(Refusal::Moment);
            for(unsigned row=0;row<p.height;++row){
                const double value=horizontal.value*height[row].value/(p.pixelPitchRad*p.pixelPitchRad);
                const L error=(std::abs(static_cast<L>(horizontal.value))*height[row].error+
                    std::abs(static_cast<L>(height[row].value))*horizontal.error+
                    static_cast<L>(horizontal.error)*height[row].error+
                    4*depsilon*std::abs(static_cast<L>(horizontal.value)*height[row].value)+4*dtiny)/state.area.lo+
                    extraTail+depsilon*std::abs(static_cast<L>(value));
                const auto final=state.finish(value,error);if(!final)return refuse(Refusal::ErrorBudget);
                const auto at=static_cast<std::size_t>(row)*p.width+col;result.field[at]=final->first;result.absoluteError[at]=final->second;
            }
            if(work)++work->analyticColumns;
            continue;
        }
        const auto evaluateDegree=[&](unsigned degree)->bool {
            const auto integral=moments(I(x0),I(x1),I(column.pixelLow),I(column.pixelHigh),state.sigma,I(column.anchor),degree,work);
            for(unsigned n=0;n<=degree;++n)if(!integral[n].valid())return false;
            for(unsigned row=0;row<p.height;++row){const auto final=state.sum(row,col,degree,integral,lower[row]);if(!final)return false;
                const auto at=static_cast<std::size_t>(row)*p.width+col;result.field[at]=final->first;result.absoluteError[at]=final->second;}
            return true;
        };
        if(evaluateDegree(3)){if(work)++work->degree3Columns;continue;}
        if(!state.ensure(col,7,work)||!evaluateDegree(7))return refuse(Refusal::ErrorBudget);
        if(work)++work->degree7Columns;
    }
    return result;
}
std::optional<Result> Bank::evaluateFastMoments(const std::array<double,4>& region,Work* work) const {
    const auto& p=implementation_->signature;
    const auto cells=static_cast<std::size_t>(p.width)*p.height;
    Result result;
    result.field.assign(cells,0.0);
    result.absoluteError.assign(cells,upperPositiveD<32>(extraTailD));
    double maxError=0;unsigned activeCount=0,colBegin=0,colEnd=0;
    if(!implementation_->evaluateFastCoreV5(region,result.field.data(),result.absoluteError.data(),
        maxError,nullptr,activeCount,colBegin,colEnd,work))return std::nullopt;
    return result;
}

bool Bank::evaluateFastIntoV5(const std::array<double,4>& region,FieldWorkspace& workspace,Work* work) const {
    const auto t0=diagOn()?diagNowUs():0ull;
    const auto& p=implementation_->signature;
    const auto cells=static_cast<std::size_t>(p.width)*p.height;
    if(workspace.width!=p.width||workspace.height!=p.height||workspace.field.size()!=cells) {
        workspace.field.assign(cells,0.0);
        workspace.width=p.width;workspace.height=p.height;
        workspace.activeRowCount=0;workspace.colBegin=0;workspace.colEnd=0;workspace.dirtyAll=false;
    } else if(workspace.dirtyAll) {
        std::fill(workspace.field.begin(),workspace.field.end(),0.0);
        workspace.activeRowCount=0;workspace.colBegin=0;workspace.colEnd=0;workspace.dirtyAll=false;
    } else if(workspace.activeRowCount>0&&workspace.colEnd>workspace.colBegin) {
        for(unsigned r=0;r<workspace.activeRowCount;++r) {
            double* rowPtr=workspace.field.data()+static_cast<std::size_t>(workspace.activeRows[r])*p.width;
            for(unsigned col=workspace.colBegin;col<workspace.colEnd;++col)rowPtr[col]=0.0;
        }
        workspace.activeRowCount=0;workspace.colBegin=0;workspace.colEnd=0;
    }
    workspace.dirtyAll=true;
    const bool ok=implementation_->evaluateFastCoreV5(region,workspace.field.data(),nullptr,
        workspace.maxError,workspace.activeRows.data(),workspace.activeRowCount,
        workspace.colBegin,workspace.colEnd,work);
    if(ok)workspace.dirtyAll=false;
    if(t0){gDiagConicV5.intoCalls.fetch_add(1u,std::memory_order_relaxed);gDiagConicV5.intoUs.fetch_add(diagNowUs()-t0,std::memory_order_relaxed);}
    return ok;
}

bool Bank::evaluateFastContractV5(const std::array<double,4>& region,const ColumnWeightsView& weights,
    double& outDot,double& outMaxError) const {
    if(!implementation_)return false;
    const auto t0=diagOn()?diagNowUs():0ull;
    bool r=false;
#if FSIM_CONIC_HAS_AVX2
    if(conicHasAvx2Fma())r=implementation_->evaluateFastContractCoreV5Avx2(region,weights,outDot,outMaxError);
    else
#endif
    r=implementation_->evaluateFastContractCoreV5(region,weights,outDot,outMaxError);
    if(t0){gDiagConicV5.coreCalls.fetch_add(1u,std::memory_order_relaxed);gDiagConicV5.coreUs.fetch_add(diagNowUs()-t0,std::memory_order_relaxed);if(!r)gDiagConicV5.coreFail.fetch_add(1u,std::memory_order_relaxed);}
    return r;
}

bool Bank::evaluateFastContractBatchV5(const std::array<double,4>* regions,unsigned count,
    const ColumnWeightsView& weights,double* outDots,double* outMaxErrors) const {
    if(!implementation_)return false;
    const auto t0=diagOn()?diagNowUs():0ull;
    bool r=false;
#if FSIM_CONIC_HAS_AVX2
    if(conicHasAvx2Fma()) {
        r=implementation_->evaluateFastContractBatchPlusBanksV5Avx2(
            regions,count,nullptr,nullptr,0u,weights,outDots,outMaxErrors,nullptr,nullptr,nullptr);
    } else
#endif
    {
        r=true;
        for(unsigned s=0;s<count;++s) {
            if(!implementation_->evaluateFastContractCoreV5(regions[s],weights,outDots[s],outMaxErrors[s])){r=false;break;}
        }
    }
    if(t0){gDiagConicV5.bpCalls.fetch_add(1u,std::memory_order_relaxed);gDiagConicV5.bpUs.fetch_add(diagNowUs()-t0,std::memory_order_relaxed);gDiagConicV5.bpFields.fetch_add(count,std::memory_order_relaxed);if(!r)gDiagConicV5.bpFail.fetch_add(1u,std::memory_order_relaxed);}
    return r;
}

bool Bank::evaluateFastContractBatchPlusBanksV5(const std::array<double,4>* regions,unsigned count,
    const std::array<double,4>& baseRegion,
    const Bank* const* extraBanks,unsigned extraCount,
    const ColumnWeightsView& weights,
    double* outDots,double* outMaxErrors,
    double* outExtraDots,double* outExtraMaxErrors,bool* outExtraOk) const {
    if(!implementation_)return false;
    const auto t0=diagOn()?diagNowUs():0ull;
    bool r=false;
#if FSIM_CONIC_HAS_AVX2
    if(conicHasAvx2Fma()) {
        r=implementation_->evaluateFastContractBatchPlusBanksV5Avx2(
            regions,count,&baseRegion,extraBanks,extraCount,weights,
            outDots,outMaxErrors,outExtraDots,outExtraMaxErrors,outExtraOk);
    } else
#endif
    {
        r=true;
        for(unsigned s=0;s<count;++s) {
            if(!implementation_->evaluateFastContractCoreV5(regions[s],weights,outDots[s],outMaxErrors[s])){r=false;break;}
        }
        if(r)for(unsigned e=0;e<extraCount;++e) {
            outExtraOk[e]=(extraBanks&&extraBanks[e]&&extraBanks[e]->implementation_&&
                extraBanks[e]->implementation_->evaluateFastContractCoreV5(baseRegion,weights,outExtraDots[e],outExtraMaxErrors[e]));
        }
    }
    if(t0){gDiagConicV5.bpCalls.fetch_add(1u,std::memory_order_relaxed);gDiagConicV5.bpUs.fetch_add(diagNowUs()-t0,std::memory_order_relaxed);gDiagConicV5.bpFields.fetch_add(count+extraCount,std::memory_order_relaxed);if(!r)gDiagConicV5.bpFail.fetch_add(1u,std::memory_order_relaxed);}
    return r;
}

bool Bank::evaluateFastContractBatchMultiBanksV5(
    const std::array<double,4>* regions,unsigned count,
    const Bank* const* banks,const std::uint16_t* bankSlotMask,unsigned bankCount,
    const std::array<double,4>* baseRegion,
    const Bank* const* extraBanks,unsigned extraCount,
    const ColumnWeightsView& weights,
    double* outDots,double* outMaxErrors,unsigned char* outOk,
    double* outExtraDots,double* outExtraMaxErrors,unsigned char* outExtraOk) {
    const auto t0=diagOn()?diagNowUs():0ull;
    const Impl* ref=nullptr;
    for(unsigned b=0u;b<bankCount&&!ref;++b) {
        if(banks&&banks[b]&&banks[b]->implementation_)ref=banks[b]->implementation_.get();
    }
    for(unsigned e=0u;e<extraCount&&!ref;++e) {
        if(extraBanks&&extraBanks[e]&&extraBanks[e]->implementation_)ref=extraBanks[e]->implementation_.get();
    }
    if(!ref) {
        for(unsigned b=0u;b<bankCount;++b)
            for(unsigned s=0u;s<count;++s)outOk[static_cast<std::size_t>(b)*count+s]=0u;
        for(unsigned e=0u;e<extraCount;++e)outExtraOk[e]=0u;
        return true;
    }
    bool r=false;
#if FSIM_CONIC_HAS_AVX2
    if(conicHasAvx2Fma()) {
        r=ref->evaluateFastContractBatchMultiBanksV5Avx2(
            regions,count,banks,bankSlotMask,bankCount,baseRegion,extraBanks,extraCount,
            weights,outDots,outMaxErrors,outOk,outExtraDots,outExtraMaxErrors,outExtraOk);
    } else
#endif
    {
        r=true;
        const std::uint16_t fullMask=(count==0u)?0u:static_cast<std::uint16_t>((1u<<count)-1u);
        for(unsigned b=0u;b<bankCount;++b) {
            const std::uint16_t m=static_cast<std::uint16_t>((bankSlotMask?bankSlotMask[b]:fullMask)&fullMask);
            for(unsigned s=0u;s<count;++s) {
                const std::size_t idx=static_cast<std::size_t>(b)*count+s;
                outOk[idx]=0u;
                if((m&static_cast<std::uint16_t>(1u<<s))==0u)continue;
                if(banks&&banks[b]&&banks[b]->implementation_&&
                   banks[b]->implementation_->evaluateFastContractCoreV5(regions[s],weights,outDots[idx],outMaxErrors[idx])) {
                    outOk[idx]=1u;
                }
            }
        }
        if(baseRegion) {
            for(unsigned e=0u;e<extraCount;++e) {
                outExtraOk[e]=(extraBanks&&extraBanks[e]&&extraBanks[e]->implementation_&&
                    extraBanks[e]->implementation_->evaluateFastContractCoreV5(*baseRegion,weights,outExtraDots[e],outExtraMaxErrors[e]))?1u:0u;
            }
        }
    }
    if(t0) {
        gDiagConicV5.mbCalls.fetch_add(1u,std::memory_order_relaxed);
        gDiagConicV5.mbUs.fetch_add(diagNowUs()-t0,std::memory_order_relaxed);
        std::uint64_t nOk=0,nFail=0,nEOk=0,nEFail=0;
        const std::uint16_t fullMask=(count==0u)?0u:static_cast<std::uint16_t>((1u<<count)-1u);
        for(unsigned b=0u;b<bankCount;++b) {
            const std::uint16_t m=static_cast<std::uint16_t>((bankSlotMask?bankSlotMask[b]:fullMask)&fullMask);
            for(unsigned s=0u;s<count;++s) {
                if((m&static_cast<std::uint16_t>(1u<<s))==0u)continue;
                if(r&&outOk[static_cast<std::size_t>(b)*count+s])++nOk;else ++nFail;
            }
        }
        for(unsigned e=0u;e<extraCount;++e){if(r&&outExtraOk[e])++nEOk;else ++nEFail;}
        gDiagConicV5.mbOk.fetch_add(nOk,std::memory_order_relaxed);
        gDiagConicV5.mbFailSlot.fetch_add(nFail,std::memory_order_relaxed);
        gDiagConicV5.mbExtOk.fetch_add(nEOk,std::memory_order_relaxed);
        gDiagConicV5.mbExtFail.fetch_add(nEFail,std::memory_order_relaxed);
    }
    return r;
}

bool Bank::evaluateFastContractMultiWeightsV5(const std::array<double,4>* regions,
    const ColumnWeightsView* weightsArr,unsigned count,
    double* outDots,double* outMaxErrors) const {
    if(!implementation_)return false;
#if FSIM_CONIC_HAS_AVX2
    if(conicHasAvx2Fma()) {
        return implementation_->evaluateFastContractMultiWeightsV5Avx2(
            regions,weightsArr,count,outDots,outMaxErrors);
    }
#endif
    for(unsigned s=0;s<count;++s) {
        if(!implementation_->evaluateFastContractCoreV5(regions[s],weightsArr[s],outDots[s],outMaxErrors[s]))return false;
    }
    return true;
}

bool Bank::ensureColumnV5(unsigned col) const {
    if(!implementation_||col>=implementation_->signature.width)return false;
    if(!implementation_->ensure(col,3,nullptr))return false;
    const auto& c=implementation_->columns[col];
    if(c.mask==Impl::Column::Mask::Horizon&&((c.deg3FailMaskLo|c.deg3FailMaskHi)!=0u)) {
        (void)implementation_->ensure(col,7,nullptr);
    }
    return true;
}

bool Bank::prepareRegionV5(const std::array<double,4>& region,RegionMoments& out) const {
    if(!implementation_)return false;
    return implementation_->prepareRegionV5Impl(region,out);
}

bool Bank::evaluateFastPreparedIntoV5(const RegionMoments& pre,FieldWorkspace& workspace) const {
    if(!implementation_)return false;
    const auto& p=implementation_->signature;
    if(!pre.valid||pre.width!=p.width||pre.height!=p.height||activeGaussianCacheV5) {
        return evaluateFastIntoV5(pre.region,workspace,nullptr);
    }
    const auto cells=static_cast<std::size_t>(p.width)*p.height;
    if(workspace.width!=p.width||workspace.height!=p.height||workspace.field.size()!=cells) {
        workspace.field.assign(cells,0.0);
        workspace.width=p.width;workspace.height=p.height;
        workspace.activeRowCount=0;workspace.colBegin=0;workspace.colEnd=0;workspace.dirtyAll=false;
    } else if(workspace.dirtyAll) {
        std::fill(workspace.field.begin(),workspace.field.end(),0.0);
        workspace.activeRowCount=0;workspace.colBegin=0;workspace.colEnd=0;workspace.dirtyAll=false;
    } else if(workspace.activeRowCount>0&&workspace.colEnd>workspace.colBegin) {
        for(unsigned r=0;r<workspace.activeRowCount;++r) {
            double* rowPtr=workspace.field.data()+static_cast<std::size_t>(workspace.activeRows[r])*p.width;
            for(unsigned col=workspace.colBegin;col<workspace.colEnd;++col)rowPtr[col]=0.0;
        }
        workspace.activeRowCount=0;workspace.colBegin=0;workspace.colEnd=0;
    }
    workspace.dirtyAll=true;
    const bool ok=implementation_->evaluateFastPreparedCoreV5(pre,workspace.field.data(),
        workspace.maxError,workspace.activeRows.data(),workspace.activeRowCount,
        workspace.colBegin,workspace.colEnd);
    if(ok)workspace.dirtyAll=false;
    return ok;
}

std::optional<Result> Bank::evaluateFastMemoV5(const std::array<double,4>& region,GaussianMemo& memo,Work* work) const {
    const auto& a=implementation_->signature;const auto& b=memo.implementation_->policy;
    if(!arithmeticAvailable()||a.width!=b.width||a.height!=b.height||
       gaussianBitsV5(a.pixelPitchRad)!=gaussianBitsV5(b.pixelPitchRad)||
       gaussianBitsV5(a.psfSigmaRad)!=gaussianBitsV5(b.psfSigmaRad))return evaluateFastMoments(region,work);
    GaussianScope scope(memo.implementation_.get());
    return evaluateFastMoments(region,work);
}

} // namespace fsim::ms::components::conic_moments_v4
