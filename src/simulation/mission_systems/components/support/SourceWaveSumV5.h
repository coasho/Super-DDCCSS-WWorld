#pragma once

// Internal exact-order source-wave summation. This is not a public SDK type.
#include <array>
#include <cfenv>
#include <cfloat>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>
#if (defined(__GNUC__) || defined(__clang__)) && defined(__x86_64__)
#include <immintrin.h>
#define FSIM_SOURCE_WAVE_HAS_AVX2 1
#else
#define FSIM_SOURCE_WAVE_HAS_AVX2 0
#if defined(__SSE__) || defined(_M_X64) || (defined(_M_IX86_FP) && _M_IX86_FP>=1)
#include <xmmintrin.h>
#endif
#endif

namespace fsim::ms::components::source_wave_sum_v5 {

inline bool arithmeticV5() noexcept {
#if FLT_EVAL_METHOD != 0 || defined(__FAST_MATH__) || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__>0)
    return false;
#endif
#if defined(__SSE__) || defined(_M_X64) || (defined(_M_IX86_FP) && _M_IX86_FP>=1)
    if((_mm_getcsr()&0xe040u)!=0)return false; // FTZ, DAZ, or non-nearest.
#else
    return false;
#endif
    return std::numeric_limits<double>::is_iec559&&std::fegetround()==FE_TONEAREST;
}

class OpticsV5 {
    // The inverse borrows these immutable arrays for one synchronous call.
    // No reference escapes the inverse lifetime and no cache is global.
    const std::vector<double>& solidAngles;
    const std::vector<double>& timeWeights;
    const unsigned width,height,exposureSamples;
    const std::size_t pixels,samples;
    const double pixelArea;
    bool powerOfTwoExposure=false;
    double invExposure=0.0;
    bool domain=false;
    std::vector<int> activeColMin,activeColMax,activeRowMin,activeRowMax;
    // Precomputed row-major combined optical weights: (solidAngles[idx]/pixelArea)*(timeWeights[ti,idx]/exposureSamples)
    // and per-(ti, row) nonzero column bounds for branchless AVX2 FMA row contraction.
    std::vector<double> weightedRowMajor;
    std::vector<std::uint16_t> rowColBegin,rowColEnd;
#if FSIM_SOURCE_WAVE_HAS_AVX2
    static inline bool hasAvx2Fma() noexcept {
        static const bool supported=__builtin_cpu_supports("avx2")&&__builtin_cpu_supports("fma");
        return supported;
    }
    __attribute__((target("avx2,fma")))
    static double dotRowAvx2(const double* __restrict a,const double* __restrict b,unsigned n) noexcept {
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
        double s=(tmp[0]+tmp[1])+(tmp[2]+tmp[3]);
        for(;i<n;++i)s+=a[i]*b[i];
        return s;
    }
    __attribute__((target("avx2,fma")))
    static void dotRow4Avx2(const double* __restrict wm,
        const double* x0,const double* x1,const double* x2,const double* x3,
        unsigned n,double& d0,double& d1,double& d2,double& d3) noexcept {
        __m256d a0=_mm256_setzero_pd(),a1=_mm256_setzero_pd(),a2=_mm256_setzero_pd(),a3=_mm256_setzero_pd();
        unsigned i=0;
        for(;i+4u<=n;i+=4u) {
            const __m256d vw=_mm256_loadu_pd(wm+i);
            a0=_mm256_fmadd_pd(_mm256_loadu_pd(x0+i),vw,a0);
            a1=_mm256_fmadd_pd(_mm256_loadu_pd(x1+i),vw,a1);
            a2=_mm256_fmadd_pd(_mm256_loadu_pd(x2+i),vw,a2);
            a3=_mm256_fmadd_pd(_mm256_loadu_pd(x3+i),vw,a3);
        }
        alignas(32) double t0[4],t1[4],t2[4],t3[4];
        _mm256_store_pd(t0,a0);_mm256_store_pd(t1,a1);_mm256_store_pd(t2,a2);_mm256_store_pd(t3,a3);
        double s0=(t0[0]+t0[1])+(t0[2]+t0[3]);
        double s1=(t1[0]+t1[1])+(t1[2]+t1[3]);
        double s2=(t2[0]+t2[1])+(t2[2]+t2[3]);
        double s3=(t3[0]+t3[1])+(t3[2]+t3[3]);
        for(;i<n;++i) {
            const double w=wm[i];
            s0+=x0[i]*w;s1+=x1[i]*w;s2+=x2[i]*w;s3+=x3[i]*w;
        }
        d0=s0;d1=s1;d2=s2;d3=s3;
    }
    __attribute__((target("avx2,fma")))
    static inline double hsumAvx2(__m256d v) noexcept {
        alignas(32) double t[4];
        _mm256_store_pd(t,v);
        return (t[0]+t[1])+(t[2]+t[3]);
    }
    __attribute__((target("avx2,fma")))
    static void dotRowMultiAvx2(const double* __restrict wm,
        const double* const* xPtrs,unsigned kCount,unsigned n,double* __restrict out) noexcept {
        // Stream wm once for up to 12 unique x-vectors (<=13 live YMM registers, zero spills).
        if(kCount==11u) {
            __m256d a0=_mm256_setzero_pd(),a1=_mm256_setzero_pd(),a2=_mm256_setzero_pd(),a3=_mm256_setzero_pd();
            __m256d a4=_mm256_setzero_pd(),a5=_mm256_setzero_pd(),a6=_mm256_setzero_pd(),a7=_mm256_setzero_pd();
            __m256d a8=_mm256_setzero_pd(),a9=_mm256_setzero_pd(),a10=_mm256_setzero_pd();
            const double* x0=xPtrs[0],*x1=xPtrs[1],*x2=xPtrs[2],*x3=xPtrs[3];
            const double* x4=xPtrs[4],*x5=xPtrs[5],*x6=xPtrs[6],*x7=xPtrs[7];
            const double* x8=xPtrs[8],*x9=xPtrs[9],*x10=xPtrs[10];
            unsigned i=0;
            for(;i+4u<=n;i+=4u) {
                const __m256d vw=_mm256_loadu_pd(wm+i);
                a0=_mm256_fmadd_pd(_mm256_loadu_pd(x0+i),vw,a0);
                a1=_mm256_fmadd_pd(_mm256_loadu_pd(x1+i),vw,a1);
                a2=_mm256_fmadd_pd(_mm256_loadu_pd(x2+i),vw,a2);
                a3=_mm256_fmadd_pd(_mm256_loadu_pd(x3+i),vw,a3);
                a4=_mm256_fmadd_pd(_mm256_loadu_pd(x4+i),vw,a4);
                a5=_mm256_fmadd_pd(_mm256_loadu_pd(x5+i),vw,a5);
                a6=_mm256_fmadd_pd(_mm256_loadu_pd(x6+i),vw,a6);
                a7=_mm256_fmadd_pd(_mm256_loadu_pd(x7+i),vw,a7);
                a8=_mm256_fmadd_pd(_mm256_loadu_pd(x8+i),vw,a8);
                a9=_mm256_fmadd_pd(_mm256_loadu_pd(x9+i),vw,a9);
                a10=_mm256_fmadd_pd(_mm256_loadu_pd(x10+i),vw,a10);
            }
            out[0]=hsumAvx2(a0);out[1]=hsumAvx2(a1);out[2]=hsumAvx2(a2);out[3]=hsumAvx2(a3);
            out[4]=hsumAvx2(a4);out[5]=hsumAvx2(a5);out[6]=hsumAvx2(a6);out[7]=hsumAvx2(a7);
            out[8]=hsumAvx2(a8);out[9]=hsumAvx2(a9);out[10]=hsumAvx2(a10);
            for(;i<n;++i) {
                const double w=wm[i];
                out[0]+=x0[i]*w;out[1]+=x1[i]*w;out[2]+=x2[i]*w;out[3]+=x3[i]*w;
                out[4]+=x4[i]*w;out[5]+=x5[i]*w;out[6]+=x6[i]*w;out[7]+=x7[i]*w;
                out[8]+=x8[i]*w;out[9]+=x9[i]*w;out[10]+=x10[i]*w;
            }
            return;
        }
        unsigned k=0u;
        for(;k+8u<=kCount;k+=8u) {
            __m256d a0=_mm256_setzero_pd(),a1=_mm256_setzero_pd(),a2=_mm256_setzero_pd(),a3=_mm256_setzero_pd();
            __m256d a4=_mm256_setzero_pd(),a5=_mm256_setzero_pd(),a6=_mm256_setzero_pd(),a7=_mm256_setzero_pd();
            const double* x0=xPtrs[k],*x1=xPtrs[k+1u],*x2=xPtrs[k+2u],*x3=xPtrs[k+3u];
            const double* x4=xPtrs[k+4u],*x5=xPtrs[k+5u],*x6=xPtrs[k+6u],*x7=xPtrs[k+7u];
            unsigned i=0;
            for(;i+4u<=n;i+=4u) {
                const __m256d vw=_mm256_loadu_pd(wm+i);
                a0=_mm256_fmadd_pd(_mm256_loadu_pd(x0+i),vw,a0);
                a1=_mm256_fmadd_pd(_mm256_loadu_pd(x1+i),vw,a1);
                a2=_mm256_fmadd_pd(_mm256_loadu_pd(x2+i),vw,a2);
                a3=_mm256_fmadd_pd(_mm256_loadu_pd(x3+i),vw,a3);
                a4=_mm256_fmadd_pd(_mm256_loadu_pd(x4+i),vw,a4);
                a5=_mm256_fmadd_pd(_mm256_loadu_pd(x5+i),vw,a5);
                a6=_mm256_fmadd_pd(_mm256_loadu_pd(x6+i),vw,a6);
                a7=_mm256_fmadd_pd(_mm256_loadu_pd(x7+i),vw,a7);
            }
            out[k]=hsumAvx2(a0);out[k+1u]=hsumAvx2(a1);out[k+2u]=hsumAvx2(a2);out[k+3u]=hsumAvx2(a3);
            out[k+4u]=hsumAvx2(a4);out[k+5u]=hsumAvx2(a5);out[k+6u]=hsumAvx2(a6);out[k+7u]=hsumAvx2(a7);
            for(;i<n;++i) {
                const double w=wm[i];
                out[k]+=x0[i]*w;out[k+1u]+=x1[i]*w;out[k+2u]+=x2[i]*w;out[k+3u]+=x3[i]*w;
                out[k+4u]+=x4[i]*w;out[k+5u]+=x5[i]*w;out[k+6u]+=x6[i]*w;out[k+7u]+=x7[i]*w;
            }
        }
        for(;k+4u<=kCount;k+=4u) {
            dotRow4Avx2(wm,xPtrs[k],xPtrs[k+1u],xPtrs[k+2u],xPtrs[k+3u],n,
                out[k],out[k+1u],out[k+2u],out[k+3u]);
        }
        for(;k<kCount;++k)out[k]=dotRowAvx2(xPtrs[k],wm,n);
    }
#endif
public:
    OpticsV5(const std::vector<double>& solid,const std::vector<double>& transmission,
        unsigned columns,unsigned rows,unsigned phases,unsigned exposures,double area):
        solidAngles(solid),timeWeights(transmission),width(columns),height(rows),exposureSamples(exposures),
        pixels(static_cast<std::size_t>(columns)*rows),samples(static_cast<std::size_t>(phases)*exposures),pixelArea(area) {
        if(!arithmeticV5()||width<8||width>128||height<8||height>128||phases<1||phases>512||
           exposureSamples<1||exposureSamples>16||!std::isfinite(pixelArea)||pixelArea<1e-14||pixelArea>1||
           solidAngles.size()!=pixels||timeWeights.size()!=pixels*samples)return;
        for(const auto value:solidAngles)if(!std::isfinite(value)||value<0||value>pixelArea)return;
        for(const auto value:timeWeights)if(!std::isfinite(value)||value<0||value>1)return;
        powerOfTwoExposure=(exposureSamples&(exposureSamples-1u))==0u;
        invExposure=powerOfTwoExposure?(1.0/static_cast<double>(exposureSamples)):0.0;
        activeColMin.assign(samples,static_cast<int>(width));
        activeColMax.assign(samples,-1);
        activeRowMin.assign(samples,static_cast<int>(height));
        activeRowMax.assign(samples,-1);
        weightedRowMajor.resize(samples*pixels,0.0);
        rowColBegin.assign(samples*height,static_cast<std::uint16_t>(width));
        rowColEnd.assign(samples*height,0u);
        const double invExpExact=1.0/static_cast<double>(exposureSamples);
        for(std::size_t ti=0;ti<samples;++ti) {
            const double* twBase=timeWeights.data()+ti*pixels;
            double* wmBase=weightedRowMajor.data()+ti*pixels;
            int c0=static_cast<int>(width),c1=-1,r0=static_cast<int>(height),r1=-1;
            for(unsigned row=0;row<height;++row) {
                const std::size_t rowOff=static_cast<std::size_t>(row)*width;
                const double* rowPtr=twBase+rowOff;
                double* wmRow=wmBase+rowOff;
                unsigned rc0=width,rc1=0u;
                for(unsigned col=0;col<width;++col) {
                    const double tw=rowPtr[col];
                    if(tw!=0.0) {
                        wmRow[col]=(solidAngles[rowOff+col]/pixelArea)*(tw*invExpExact);
                        if(col<rc0)rc0=col;
                        rc1=col+1u;
                        const int r=static_cast<int>(row),c=static_cast<int>(col);
                        if(c<c0)c0=c;
                        if(c>c1)c1=c;
                        if(r<r0)r0=r;
                        if(r>r1)r1=r;
                    }
                }
                rowColBegin[ti*height+row]=static_cast<std::uint16_t>(rc0);
                rowColEnd[ti*height+row]=static_cast<std::uint16_t>(rc1);
            }
            activeColMin[ti]=c0;activeColMax[ti]=c1;
            activeRowMin[ti]=r0;activeRowMax[ti]=r1;
        }
        domain=true;
    }
    bool eligibleOptics() const noexcept {return domain;}
    bool intersectActiveBounds(std::size_t timeIndex,int& col0,int& col1,int& row0,int& row1) const noexcept {
        if(!domain||timeIndex>=samples)return true;
        if(activeColMin[timeIndex]>activeColMax[timeIndex])return false;
        if(col0<activeColMin[timeIndex])col0=activeColMin[timeIndex];
        if(col1>activeColMax[timeIndex])col1=activeColMax[timeIndex];
        if(row0<activeRowMin[timeIndex])row0=activeRowMin[timeIndex];
        if(row1>activeRowMax[timeIndex])row1=activeRowMax[timeIndex];
        return col0<=col1&&row0<=row1;
    }

    // Stack-buffer overload avoiding per-trajectory 512 KB heap allocations
    // while preserving the exact nonzero row-major arithmetic and checks.
    // When subOut is non-null, writes the per-subexposure sum without changing
    // the exact cross-subexposure accumulation order in accumulator.
    bool addSampleRange(double& accumulator,const double* xProb,const double* yProb,
        unsigned colBegin,unsigned colEnd,unsigned rowBegin,unsigned rowEnd,
        std::size_t timeIndex,double* subOut=nullptr,bool arithmeticVerified=false) const noexcept {
        if(!domain||(!arithmeticVerified&&!arithmeticV5())||timeIndex>=samples||!xProb||!yProb||
           !std::isfinite(accumulator)||accumulator<0||(accumulator==0&&std::signbit(accumulator)))return false;
        const unsigned cEnd=colEnd<width?colEnd:width;
        const unsigned rEnd=rowEnd<height?rowEnd:height;
        std::array<unsigned,128> columns{},rows{};std::size_t columnCount=0,rowCount=0;
        for(unsigned col=colBegin;col<cEnd;++col) {
            const double value=xProb[col];
            if(!std::isfinite(value)||value<0||value>1)return false;
            if(value!=0)columns[columnCount++]=col;
        }
        for(unsigned row=rowBegin;row<rEnd;++row) {
            const double value=yProb[row];
            if(!std::isfinite(value)||value<0||value>1)return false;
            if(value!=0)rows[rowCount++]=row;
        }
        const double* twBase=timeWeights.data()+timeIndex*pixels;
        double subAcc=0.0;
        if(powerOfTwoExposure) {
            const double invExp=invExposure;
            for(std::size_t ri=0;ri<rowCount;++ri) {
                const auto row=rows[ri];
                const double yv=yProb[row];
                const std::size_t rowOff=static_cast<std::size_t>(row)*width;
                for(std::size_t ci=0;ci<columnCount;++ci) {
                    const auto col=columns[ci];
                    const auto index=rowOff+col;
                    const double tw=twBase[index];
                    if(tw==0.0)continue;
                    const double value=yv*xProb[col]*solidAngles[index]/pixelArea;
                    const double term=value*tw*invExp;
                    accumulator+=term;
                    if(subOut)subAcc+=term;
                }
            }
        } else {
            for(std::size_t ri=0;ri<rowCount;++ri) {
                const auto row=rows[ri];
                const double yv=yProb[row];
                const std::size_t rowOff=static_cast<std::size_t>(row)*width;
                for(std::size_t ci=0;ci<columnCount;++ci) {
                    const auto col=columns[ci];
                    const auto index=rowOff+col;
                    const double tw=twBase[index];
                    if(tw==0.0)continue;
                    const double value=yv*xProb[col]*solidAngles[index]/pixelArea;
                    const double term=value*tw/exposureSamples;
                    accumulator+=term;
                    if(subOut)subAcc+=term;
                }
            }
        }
        if(subOut)*subOut=subAcc;
        return true;
    }

    // Fast branchless AVX2 FMA separable contraction using precomputed combined
    // optical weights (solidAngles/pixelArea)*(timeWeights/exposureSamples) on the
    // exact active column span per row. For ConicFastV5 (certified <= 1e-9).
    bool addSampleRangeFastV5(double& accumulator,const double* xProb,const double* yProb,
        unsigned colBegin,unsigned colEnd,unsigned rowBegin,unsigned rowEnd,
        std::size_t timeIndex,double* subOut=nullptr) const noexcept {
        if(!domain||timeIndex>=samples||!xProb||!yProb||!std::isfinite(accumulator))return false;
        const unsigned cEnd=colEnd<width?colEnd:width;
        const unsigned rEnd=rowEnd<height?rowEnd:height;
        const double* wmBase=weightedRowMajor.data()+timeIndex*pixels;
        const std::uint16_t* rcBeg=rowColBegin.data()+timeIndex*height;
        const std::uint16_t* rcEnd=rowColEnd.data()+timeIndex*height;
#if FSIM_SOURCE_WAVE_HAS_AVX2
        const bool useAvx2=hasAvx2Fma();
#endif
        double subAcc=0.0;
        for(unsigned row=rowBegin;row<rEnd;++row) {
            const double yv=yProb[row];
            if(yv==0.0)continue;
            const unsigned c0=colBegin>rcBeg[row]?colBegin:static_cast<unsigned>(rcBeg[row]);
            const unsigned c1=cEnd<rcEnd[row]?cEnd:static_cast<unsigned>(rcEnd[row]);
            if(c0>=c1)continue;
            const double* wmRow=wmBase+static_cast<std::size_t>(row)*width+c0;
            const double* xRow=xProb+c0;
            const unsigned n=c1-c0;
            double rowDot=0.0;
#if FSIM_SOURCE_WAVE_HAS_AVX2
            if(useAvx2)rowDot=dotRowAvx2(xRow,wmRow,n);
            else
#endif
            {
                for(unsigned i=0;i<n;++i)rowDot+=xRow[i]*wmRow[i];
            }
            subAcc+=yv*rowDot;
        }
        accumulator+=subAcc;
        if(subOut)*subOut=subAcc;
        return true;
    }

    // Batched multi-slot separable contraction on one subexposure timeIndex,
    // streaming weightedRowMajor[timeIndex] once from cache across all slots.
    // All xProbs[s] must be zero-padded outside their active column range.
    bool addSampleRangeBatchFastV5(const double* const* xProbs,const double* const* yProbs,
        unsigned slotCount,unsigned unionColBegin,unsigned unionColEnd,
        unsigned unionRowBegin,unsigned unionRowEnd,std::size_t timeIndex,
        double* subOuts) const noexcept {
        if(!domain||timeIndex>=samples||slotCount==0u||slotCount>16u||!xProbs||!yProbs||!subOuts)return false;
        const unsigned cEnd=unionColEnd<width?unionColEnd:width;
        const unsigned rEnd=unionRowEnd<height?unionRowEnd:height;
        const double* wmBase=weightedRowMajor.data()+timeIndex*pixels;
        const std::uint16_t* rcBeg=rowColBegin.data()+timeIndex*height;
        const std::uint16_t* rcEnd=rowColEnd.data()+timeIndex*height;
        double acc[16]{};
        const double* uniqXBase[16];
        unsigned slotToUniqX[16];
        unsigned nUniqX=0u;
        for(unsigned s=0u;s<slotCount;++s) {
            const double* xp=xProbs[s];
            unsigned found=nUniqX;
            for(unsigned u=0u;u<nUniqX;++u) {
                if(uniqXBase[u]==xp){found=u;break;}
            }
            if(found==nUniqX)uniqXBase[nUniqX++]=xp;
            slotToUniqX[s]=found;
        }
#if FSIM_SOURCE_WAVE_HAS_AVX2
        const bool useAvx2=hasAvx2Fma();
#endif
        for(unsigned row=unionRowBegin;row<rEnd;++row) {
            const unsigned c0=unionColBegin>rcBeg[row]?unionColBegin:static_cast<unsigned>(rcBeg[row]);
            const unsigned c1=cEnd<rcEnd[row]?cEnd:static_cast<unsigned>(rcEnd[row]);
            if(c0>=c1)continue;
            unsigned activeIdx[16];
            double activeY[16];
            unsigned nAct=0u;
            unsigned xMask=0u;
            for(unsigned s=0u;s<slotCount;++s) {
                const double yv=yProbs[s][row];
                if(yv!=0.0) {
                    activeIdx[nAct]=s;
                    activeY[nAct]=yv;
                    xMask|=(1u<<slotToUniqX[s]);
                    ++nAct;
                }
            }
            if(nAct==0u)continue;
            const double* wmRow=wmBase+static_cast<std::size_t>(row)*width+c0;
            const unsigned n=c1-c0;
            const double* rowXPtrs[16];
            unsigned rowXUniq[16];
            unsigned nRowX=0u;
            for(unsigned u=0u;u<nUniqX;++u) {
                if(xMask&(1u<<u)) {
                    rowXPtrs[nRowX]=uniqXBase[u]+c0;
                    rowXUniq[nRowX]=u;
                    ++nRowX;
                }
            }
            double rowDots[16];
#if FSIM_SOURCE_WAVE_HAS_AVX2
            if(useAvx2) {
                dotRowMultiAvx2(wmRow,rowXPtrs,nRowX,n,rowDots);
            } else
#endif
            {
                for(unsigned k=0u;k<nRowX;++k) {
                    const double* xr=rowXPtrs[k];
                    double d=0.0;
                    for(unsigned i=0u;i<n;++i)d+=xr[i]*wmRow[i];
                    rowDots[k]=d;
                }
            }
            double uniqDot[16];
            for(unsigned k=0u;k<nRowX;++k)uniqDot[rowXUniq[k]]=rowDots[k];
            for(unsigned ai=0u;ai<nAct;++ai) {
                const unsigned s=activeIdx[ai];
                acc[s]+=activeY[ai]*uniqDot[slotToUniqX[s]];
            }
        }
        for(unsigned s=0u;s<slotCount;++s)subOuts[s]=acc[s];
        return true;
    }

    bool addSampleSlice(double& accumulator,const double* xProb,const double* yProb,
        std::size_t timeIndex,double* subOut=nullptr) const noexcept {
        return addSampleRange(accumulator,xProb,yProb,0u,width,0u,height,timeIndex,subOut,false);
    }

    // False leaves the caller's accumulator untouched and REQUIRES the exact
    // old dense loop. No refusal, threshold, tail cutoff, or replacement value.
    // A double& deliberately preserves addition order ACROSS subexposures.
    bool addSample(double& accumulator,const std::vector<double>& xProbability,
        const std::vector<double>& yProbability,std::size_t timeIndex) const noexcept {
        if(!domain||!arithmeticV5()||timeIndex>=samples||
           xProbability.size()!=samples*width||yProbability.size()!=samples*height)return false;
        return addSampleSlice(accumulator,xProbability.data()+timeIndex*width,
            yProbability.data()+timeIndex*height,timeIndex);
    }
};
} // namespace fsim::ms::components::source_wave_sum_v5
