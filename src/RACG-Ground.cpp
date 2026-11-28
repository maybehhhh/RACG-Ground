
// RACG-Ground: single-file LiDAR ground segmentation and SemanticKITTI evaluation.
// dpGroundRemove() contains the segmentation pipeline; main() runs it over an ordered manifest.
#include <array>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <omp.h>

#include <chrono>
#include <iostream>
#include <vector>
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <iomanip>
#include <string>
#include <cstdint>

#include <dirent.h>
#include <sys/stat.h>
#include <sys/types.h>

// Parameters for the local-plane refinement appended after point-wise classification.
// This post-processing stage is an engineering extension to the method described in the RA-L paper.
// Mode 4 combines the fitted-plane residual with the radial ground-height estimate.
static constexpr bool geometry_true3=false; // Merge the three lowest samples from each base bin when enabled.
static constexpr float geometry_high_add=0.8f; // Upward residual allowance for high-confidence cells.
static constexpr float geometry_sparse_add=0.8f; // Upward residual allowance for sparse cells.
static constexpr float geometry_residual_cap=10.0f; // Upper bound applied to the upward residual allowance.
static constexpr float geometry_local_cap=10.0f; // Maximum height above a cell's low-point anchor.
static constexpr int geometry_plane_mode=4; // 4: combine the plane test with the radial profile.
static constexpr float geometry_plane_size=1.5f; // Side length of each XY fitting cell, in metres.
static constexpr float geometry_plane_up=0.35f; // Upper residual limit for the plane-supported ground test.
static constexpr float geometry_plane_lowq=0.25f; // Quantile used to initialise the plane offset.
static constexpr int geometry_plane_win=2; // Neighbourhood radius: 2 gives a 5-by-5 window.
static constexpr float geometry_promote_up=0.08f; // Tighter upper residual limit for promoting a point to ground.
static constexpr float geometry_promote_path=0.15f; // Allowed height above the radial ground profile for promotion.

// The segmentation input is an XYZI point cloud. The optional RGB type is retained for the original interface.
using PointType = pcl::PointXYZI;
using PointRGB  = pcl::PointXYZRGB;

// Measures an individual processing stage and restores the caller's cout formatting after printing.
struct ScopedTimer {
    const char* name;
    std::chrono::high_resolution_clock::time_point st;
    explicit ScopedTimer(const char* n) : name(n), st(std::chrono::high_resolution_clock::now()) {}
~ScopedTimer() {
    auto ed = std::chrono::high_resolution_clock::now();
    double ms = std::chrono::duration<double, std::milli>(ed - st).count();

    auto old_flags = std::cout.flags();
    auto old_prec  = std::cout.precision();

    std::cout.setf(std::ios::fixed);
    std::cout << std::setprecision(3);
    std::cout << "[TIME] " << name << ": " << ms << " ms\n";

    std::cout.flags(old_flags);
    std::cout.precision(old_prec);
}
};
#define DBG(msg) do { std::cout << "[DEBUG] " << msg << std::endl; } while(0)

// Global segmentation parameters: polar-grid resolution, valid spatial range and point-level thresholds.
struct Params {
    int   S = 360;                 // Number of angular sectors.
    float maxR = 60.0f;            // Maximum radial range, in metres.
    float dR   = 1.5f;             // Width of the fixed radial bins, in metres.
    int   Mmin = 4;                // Minimum point count used when merging bins into a cell.
    float minZ = -20.0f;           // Lower height limit of the preprocessing window.
    float maxZ = 1.5f;             // Upper height limit of the preprocessing window.

    float tau_up_base=0.15f, tau_up_sigma=0.85f, tau_up_range_gain=0.039f, tau_up_cap=0.39f; // Adaptive upward tolerance.
    float tau_dn_base=0.30f, tau_dn_sigma=1.0f; // Adaptive downward tolerance.

    float G_thr_hi = 0.72f;         // Strict score threshold for lower-confidence cells.
    float G_thr_lo = 0.58f;         // Relaxed score threshold for higher-confidence cells.
    float G_dist_from = 10.0f;      // Range at which the distance-dependent threshold increase starts.
    float G_dist_gain = 0.2f;       // Maximum additional score threshold at the far range.
} P;

// Fixed-width radial bin. It stores point count, the three lowest heights and summary statistics.
struct BaseBin {
    int n=0; float min1=1e9f,min2=1e9f,min3=1e9f, maxz=-1e9f, sumz=0, sumz2=0, sumi=0;
    inline void add(const PointType& p){
        ++n; sumz+=p.z; sumz2+=p.z*p.z; sumi+=p.intensity;
        if(p.z<min1){min3=min2;min2=min1;min1=p.z;}
        else if(p.z<min2){min3=min2;min2=p.z;}
        else if(p.z<min3){min3=p.z;}
        if(p.z>maxz) maxz=p.z;
    }
};

// Adaptive polar cell formed by merging consecutive BaseBins in one sector.
// r_c and r_w are the cell's radial centre and width; lowAnchor() supplies its reference ground height.
struct Cell {
    int b0=0,b1=0,n=0; float r_c=0, r_w=0;
    float min1=1e9f,min2=1e9f,min3=1e9f,maxz=-1e9f,sumz=0,sumz2=0,sumi=0;
    inline float minZ() const { return min1; }
    inline float varZ() const { if(n<2) return 0.f; float m=sumz/n; return std::max(0.f, sumz2/n - m*m); }
    inline float lowAnchor() const {
        int k = (min1<1e9f) + (min2<1e9f) + (min3<1e9f);
        if (k == 0) return 0.f;
        if (k == 1) return min1;
        if (k == 2) return 0.5f*(min1 + min2);
        return (min1 + min2 + min3) / 3.f;
    }
};

// Median helper for small arrays (at most eight values).
inline float median_small(const float* v, int n){
    float a[8];
    for(int i=0;i<n;++i) a[i]=v[i];
    for(int i=1;i<n;++i){ float key=a[i]; int j=i-1; while(j>=0 && a[j]>key){a[j+1]=a[j];--j;} a[j+1]=key; }
    return a[n/2];
}
inline int sectorOf(float ang, int S){
    float sh = ang + (float)M_PI;
    int s = (int)(sh * S / (2.0f*(float)M_PI));
    if(s<0) s=0; else if(s>=S) s=S-1; return s;
}
inline int closestRingByRadius(const std::vector<Cell>& rings, float r){
    if(rings.empty()) return -1;
    int lo=0, hi=(int)rings.size()-1;
    if(r <= rings.front().r_c) return 0;
    if(r >= rings.back().r_c)  return hi;
    while(lo+1<hi){ int md=(lo+hi)>>1; if(rings[md].r_c<=r) lo=md; else hi=md; }
    return (std::fabs(rings[lo].r_c - r) <= std::fabs(rings[hi].r_c - r)) ? lo : hi;
}

// Frame-level confidence weights and the two thresholds used to assign cell modes.
struct TCAWConfig {
    float wa=0.40f, wb=0.40f, wd=0.20f;
    float R_hi=0.70f, R_md=0.40f;
};

// Smoothed scene statistics carried between consecutive frames of the same sequence.
struct EnvState {
    float smooth_sigma  = 0.05f;
    float smooth_sparse = 0.0f;
    bool  is_init       = false;
};

static EnvState g_env_state;

// Updates confidence weights and thresholds from the current frame's height variation and far-range sparsity.
// The EMA state is reset when the evaluation driver starts a new sequence.
static TCAWConfig adapt_gate_params(
    const std::vector<float>& sigma_base,
    const std::vector<std::vector<Cell>>& rings)
{

    float cur_sigma = 0.05f;
    // Use the median range-wise noise estimate as a frame-level roughness measure.
    if(!sigma_base.empty()){

        std::vector<float> sb = sigma_base;
        auto mid = sb.begin() + sb.size()/2;
        std::nth_element(sb.begin(), mid, sb.end());
        cur_sigma = *mid;
    }

    // Measure the fraction of far-range cells with fewer than eight points.
    float cur_sparse = 0.0f;
    size_t total = 0, far_sparse = 0;
    for(size_t s = 0; s < rings.size(); ++s){
        for(size_t k = 0; k < rings[s].size(); ++k){
            ++total;

            if(rings[s][k].r_c > 40.f && rings[s][k].n < 8) ++far_sparse;
        }
    }
    if(total > 0) cur_sparse = (float)far_sparse / total;

    // Initialise the temporal state on the first frame; subsequent frames use an EMA.
    if (!g_env_state.is_init) {

        g_env_state.smooth_sigma  = cur_sigma;
        g_env_state.smooth_sparse = cur_sparse;
        g_env_state.is_init       = true;
    } else {

        const float alpha = 0.40f;
        g_env_state.smooth_sigma  = (1.0f - alpha) * g_env_state.smooth_sigma  + alpha * cur_sigma;
        g_env_state.smooth_sparse = (1.0f - alpha) * g_env_state.smooth_sparse + alpha * cur_sparse;
    }

    TCAWConfig cfg;

    // Treat 0.05 as the nominal vertical-noise level; only excess variation changes the weights.
    float roughness = std::max(0.f, g_env_state.smooth_sigma - 0.05f);

    float k_weight = std::clamp(roughness * 2.5f, 0.f, 0.25f);

    // Shift weight from within-cell vertical dispersion to the upward-offset cue as roughness increases.
    cfg.wa = 0.40f - k_weight;
    cfg.wb = 0.40f + k_weight;
    cfg.wd = 1.0f - cfg.wa - cfg.wb;

    float base_R_hi = 0.70f;
    float R_drop = roughness * 2.0f;
    float R_lift = g_env_state.smooth_sparse * 0.15f;

    // Rough surfaces relax the confidence threshold; far-range sparsity raises it.
    cfg.R_hi = std::clamp(base_R_hi - R_drop + R_lift, 0.45f, 0.85f);

    cfg.R_md = std::clamp(cfg.R_hi - 0.25f, 0.25f, 0.60f);

    return cfg;
}
// Use a fixed OpenMP team during processing; the application controls its size through OMP_NUM_THREADS.
static inline void omp_init_once_stable() {
    static bool inited = false;
    if(inited) return;

    omp_set_dynamic(0);
    omp_set_nested(0);

    inited = true;
}

// Internal duration of the most recent dpGroundRemove() call, read by the evaluation driver.
float temp_ms = 0.f;

// Segments one XYZI scan into ground and non-ground clouds.
void dpGroundRemove(
    const pcl::PointCloud<PointType>::Ptr& inCloud,
    pcl::PointCloud<PointType>::Ptr& groundCloud,
    pcl::PointCloud<PointType>::Ptr& nongroundCloud,
    pcl::PointCloud<PointRGB>::Ptr coloredCloud = nullptr,
    pcl::PointCloud<PointRGB>::Ptr gridClassCloud = nullptr
)
{
    omp_init_once_stable();

    const int S = P.S;
    const float dR = P.dR;
    const float inv_dR = 1.f/std::max(1e-6f,dR);
    const int B = (int)std::ceil(P.maxR / dR);

    auto total_st = std::chrono::high_resolution_clock::now();

    // 0. Filter points by height and range, then cache each point's sector, radial bin and radius.
    // Two passes per thread first count output points and then fill disjoint ranges, preserving input order.
    pcl::PointCloud<PointType>::Ptr cloud(new pcl::PointCloud<PointType>);
    std::vector<int>   sec_idx;
    std::vector<int>   bin_idx;
    std::vector<float> radial;

    {
        ScopedTimer T("0) 预过滤 + 索引 (omp stable compact)");

        const float maxR2 = P.maxR*P.maxR;
        const auto& src = *inCloud;
        const size_t N = src.size();

        const int maxT = std::max(1, omp_get_max_threads());
        std::vector<size_t> local_cnt(maxT, 0);
        std::vector<size_t> offsets(maxT+1, 0);
        size_t M = 0;

        cloud->points.clear();
        sec_idx.clear();
        bin_idx.clear();
        radial.clear();

        int usedT = 1;

        #pragma omp parallel
        {
            const int tid = omp_get_thread_num();
            const int Tn  = omp_get_num_threads();
            if(tid==0) usedT = Tn;

            const size_t begin = (size_t)tid * N / (size_t)Tn;
            const size_t end   = (size_t)(tid+1) * N / (size_t)Tn;

            size_t cnt = 0;
            for(size_t i=begin; i<end; ++i){
                const PointType& p = src.points[i];
                const float z = p.z;
                if(z < P.minZ || z > P.maxZ) continue;
                const float x = p.x, y = p.y;
                const float r2 = x*x + y*y;
                if(r2 <= 1e-2f || r2 > maxR2) continue;
                ++cnt;
            }
            local_cnt[tid] = cnt;

            #pragma omp barrier
            #pragma omp single
            {
                offsets[0] = 0;
                for(int t=0; t<usedT; ++t){
                    offsets[t+1] = offsets[t] + local_cnt[t];
                }
                M = offsets[usedT];

                cloud->points.resize(M);
                cloud->width  = (uint32_t)M;
                cloud->height = 1;

                sec_idx.resize(M);
                bin_idx.resize(M);
                radial.resize(M);
            }
            #pragma omp barrier

            size_t w = offsets[tid];
            for(size_t i=begin; i<end; ++i){
                const PointType& p = src.points[i];
                const float z = p.z;
                if(z < P.minZ || z > P.maxZ) continue;
                const float x = p.x, y = p.y;
                const float r2 = x*x + y*y;
                if(r2 <= 1e-2f || r2 > maxR2) continue;

                const float r = std::sqrt(r2);
                const int   s = sectorOf(std::atan2(y, x), S);
                const int   b = std::min(B-1, std::max(0, (int)std::floor(r*inv_dR)));

                cloud->points[w] = p;
                sec_idx[w] = s;
                bin_idx[w] = b;
                radial[w]  = r;
                ++w;
            }
        }

        DBG("过滤后点数: " << cloud->size());
        if(cloud->empty()){
            groundCloud->clear(); *nongroundCloud = *inCloud;

            return;
        }
    }

    // 1. Accumulate point statistics in fixed-width radial bins.
    std::vector<std::vector<BaseBin>> base(S, std::vector<BaseBin>(B));
    {
        ScopedTimer T("1) BaseBin 统计");
        for(size_t i=0;i<cloud->size();++i) base[sec_idx[i]][bin_idx[i]].add(cloud->points[i]);
    }

    // 2. Adaptive ring aggregation (ASVR). Consecutive radial bins are merged until a cell reaches
    // the minimum point count. bin2ring maps every occupied base bin back to its adaptive cell.
    std::vector<std::vector<Cell>> rings(S);
    std::vector<std::vector<int>> bin2ring(S, std::vector<int>(B,-1));
    {
        ScopedTimer T("2) ASVR 合环");
        int M = std::max(5,P.Mmin);

        for(int s=0;s<S;++s){
            int b=0, b0=0, n_acc=0; float rc_acc=0.f;
            while(b<B){
                if(base[s][b].n==0 && n_acc==0){ ++b; ++b0; continue; }
                n_acc += base[s][b].n;
                rc_acc += (b+0.5f)*dR * base[s][b].n;
                if(n_acc>=M || b==B-1){
                    Cell c; c.b0=b0; c.b1=b; c.n=n_acc; c.r_w=(b-b0+1)*dR;
                    c.r_c = (n_acc>0)?(rc_acc/n_acc):((b0+b+1)*0.5f*dR);

                    for(int bb=b0; bb<=b; ++bb){
                        const auto& st=base[s][bb]; if(st.n==0) continue;
                        c.sumz+=st.sumz; c.sumz2+=st.sumz2; c.sumi+=st.sumi;

                        const float lows[3]={st.min1,st.min2,st.min3};
                        const int nlow=geometry_true3?3:1;
                        for(int j=0;j<nlow;++j){
                            float value=lows[j];
                            if(value<c.min1){c.min3=c.min2;c.min2=c.min1;c.min1=value;}
                            else if(value<c.min2){c.min3=c.min2;c.min2=value;}
                            else if(value<c.min3){c.min3=value;}
                        }
                        if(st.maxz>c.maxz) c.maxz=st.maxz;
                    }
                    int k=(int)rings[s].size();
                    for(int bb=b0;bb<=b;++bb) bin2ring[s][bb]=k;
                    rings[s].push_back(c);
                    ++b; b0=b; n_acc=0; rc_acc=0.f;
                }else ++b;
            }
        }

        size_t total_cells=0, min_cells=std::numeric_limits<size_t>::max(), max_cells=0;
        for(int s=0;s<S;++s){
            size_t c=rings[s].size(); total_cells+=c;
            min_cells=std::min(min_cells,c); max_cells=std::max(max_cells,c);
        }
        std::cout << "[INFO] ASVR 合环结果：Cell(网格)总数=" << total_cells
                  << "，平均每扇区=" << std::fixed << std::setprecision(5) << (double)total_cells/S
                  << "，min/sector=" << min_cells << "，max/sector=" << max_cells << "\n";
    }

    // 3. Build a radius-aligned 3-by-3 neighbourhood for each adaptive cell.
    // Adjacent sectors can have different ring boundaries, so neighbours are matched by radius.
    struct NeighborMap{ int idx[3][3]; };
    std::vector<std::vector<NeighborMap>> nb_map(S);
    {
        ScopedTimer T("3) 邻域映射(按半径对齐)");
        for(int s=0;s<S;++s){
            nb_map[s].resize(rings[s].size());
            for(int k=0;k<(int)rings[s].size();++k){
                float r0=rings[s][k].r_c; float w=std::max(0.4f,rings[s][k].r_w);
                for(int ds=-1; ds<=1; ++ds){
                    int ns=(s+ds+S)%S;
                    for(int dk=-1; dk<=1; ++dk){
                        int& ref=nb_map[s][k].idx[ds+1][dk+1];
                        if(ds==0 && dk==0){ ref=-1; continue; }
                        float rt=r0 + dk*w;
                        ref=closestRingByRadius(rings[ns], rt);
                    }
                }
            }
        }
    }

    // 4. Estimate the vertical noise scale at each range using the median absolute deviation (MAD)
    // of sector-wise low points.
    std::vector<float> sigma_base(B,0.05f);
    {
        ScopedTimer T("4) σ(MAD)");
        for(int b=0;b<B;++b){
            std::vector<float> hs; hs.reserve(S);
            for(int s=0;s<S;++s){ const auto& st=base[s][b]; if(st.n>0 && st.min1<1e9f) hs.push_back(st.min1); }
            if(hs.size()<3) { sigma_base[b]=0.05f; continue; }
            std::nth_element(hs.begin(), hs.begin()+hs.size()/2, hs.end());
            float med = hs[hs.size()/2];
            for(float& v: hs) v=std::fabs(v-med);
            std::nth_element(hs.begin(), hs.begin()+hs.size()/2, hs.end());
            float mad=hs[hs.size()/2]; sigma_base[b]=std::clamp(1.4826f*mad, 0.02f, 0.6f);
        }
    }

    // 5. Score each cell using vertical dispersion, upward offset and lateral height gradient.
    // The adaptive thresholds convert the score into a confidence mode for point classification.
    struct Gate { float R; uint8_t mode; float low_anchor; };
    std::vector<std::vector<Gate>> gates(S);

    std::vector<float> tau_up_b(B), tau_dn_b(B);
    for(int b=0;b<B;++b){ tau_up_b[b]=P.tau_up_base + P.tau_up_sigma*sigma_base[b]; tau_dn_b[b]=P.tau_dn_base + P.tau_dn_sigma*sigma_base[b]; }

    TCAWConfig tcaw = adapt_gate_params(sigma_base, rings);
    float wa=tcaw.wa, wb=tcaw.wb, wd=tcaw.wd, R_hi=tcaw.R_hi, R_md=tcaw.R_md;

    {
        ScopedTimer T("5) 置信度网格分类TCG");
        const float dtheta = 2.0f*(float)M_PI/S;
        for(int s=0;s<S;++s){
            const auto& rs=rings[s]; int Rn=(int)rs.size();
            gates[s].resize(Rn);
            for(int k=0;k<Rn;++k){
                const auto& cell=rs[k];
                if(cell.n <=5){
                    gates[s][k] = { 0.f, (uint8_t)3, cell.lowAnchor() };
                    continue;
                }

                int b0 = std::min(B-1,std::max(0, cell.b0));
                float sig = sigma_base[b0];

                float a = std::min(1.f, std::sqrt(std::max(0.f,cell.varZ()))/(0.05f+0.8f*sig));
                float tau_up0 = std::min(tau_up_b[b0], P.tau_up_cap);
                float b = std::clamp((cell.maxz - cell.lowAnchor() - 0.5f*tau_up0) / std::max(1e-3f,tau_up0), 0.f, 1.f);

                int sp=(s+1)%S, sm=(s-1+S)%S;
                int kp = nb_map[s][k].idx[+1+1][0+1];
                int km = nb_map[s][k].idx[-1+1][0+1];
                float hp = (kp>=0 && kp<(int)rings[sp].size())? rings[sp][kp].minZ(): cell.minZ();
                float hm = (km>=0 && km<(int)rings[sm].size())? rings[sm][km].minZ(): cell.minZ();
                float arc = std::max(0.2f, cell.r_c*dtheta);
                float d = std::min(1.f, std::fabs(hp-hm)/(2.f*arc)/0.25f);

                float Sscore = wa*a + wb*b + wd*d;
                float R = std::min(1.f, std::max(0.f, 1.f - Sscore));

                uint8_t mode=0;
                if(R>=R_hi) mode=0;
                else if(R>=R_md) mode=1;
                else mode=2;

                gates[s][k] = { R, mode, cell.lowAnchor() };
            }
        }
    }
    for (int s = 0; s < S; ++s) for (auto& g : gates[s]) if (g.mode == 2) g.mode = 1;

    // 5.5. Estimate one near-range ground seed per sector from low-point quantiles.
    // A bounded upward adjustment is applied when high-confidence candidates indicate a raised seed.
    struct SeedCfg {
        float R_ignore    = 5.0f;
        float win_width   = 4.5f;
        float expand_max  = 12.0f;
        float expand_step = 1.5f;
        float q_seed      = 0.30f;
        float q_snap_up   = 0.40f;
        float raise_cap   = 0.12f;
        float raise_thr   = 0.60f;
        float raise_gap   = 0.14f;
        float roof_r      = 3.0f;
        float roof_delta  = 0.20f;
    } SC;

    auto quantile_inplace = [](std::vector<float>& v, float q)->float{
        if(v.empty()) return std::numeric_limits<float>::quiet_NaN();
        if(q<=0.f) return *std::min_element(v.begin(), v.end());
        if(q>=1.f) return *std::max_element(v.begin(), v.end());
        size_t k = std::min(v.size()-1, (size_t)std::floor(q * (v.size()-1)));
        std::nth_element(v.begin(), v.begin()+k, v.end());
        return v[k];
    };

    std::vector<float> h_seed(S, std::numeric_limits<float>::quiet_NaN());
    {
        ScopedTimer T("5.5) 扇区稳健种子 + 降级");
        for(int s=0; s<S; ++s){
            const auto& rs = rings[s];

            float Rlo = SC.R_ignore, Rhi = SC.R_ignore + SC.win_width;
            std::vector<float> cand;  cand.reserve(8);
            std::vector<float> cand_hi0; cand_hi0.reserve(8);

            auto collect = [&](float lo, float hi){
                for(int k=0; k<(int)rs.size(); ++k){
                    float rc = rs[k].r_c;
                    if(rc < lo) continue;
                    if(rc > hi) break;
                    if(gates[s][k].mode==3 || rs[k].n<=5) continue;
                    float la = rs[k].lowAnchor();
                    cand.push_back(la);
                    if(gates[s][k].mode==0) cand_hi0.push_back(la);
                }
            };
            collect(Rlo, Rhi);
            while(cand.size()<3 && Rhi < SC.expand_max){
                Rlo += SC.expand_step; Rhi += SC.expand_step;
                collect(Rlo, Rhi);
            }

            float seed = 0.f;
            if(!cand.empty()){
                float q30 = quantile_inplace(cand, SC.q_seed);
                seed = q30;

                if(!cand_hi0.empty()){
                    int cnt_hi = 0;
                    for(float v : cand_hi0) if(v - q30 > SC.raise_gap) ++cnt_hi;
                    float ratio = (float)cnt_hi / (float)cand_hi0.size();
                    if(ratio > SC.raise_thr){
                        float q40 = quantile_inplace(cand, SC.q_snap_up);
                        float raised = std::min(q30 + SC.raise_cap, q40);
                        seed = raised;
                    }
                }
            }else{
                seed = (!rs.empty()) ? rs[0].lowAnchor() : 0.f;
            }

            h_seed[s] = seed;

            for(int k=0; k<(int)rs.size(); ++k){
                if(rs[k].r_c > SC.roof_r) break;
                if(gates[s][k].mode==0 && (rs[k].lowAnchor() - seed > SC.roof_delta)){
                    gates[s][k].mode = 1;
                }
            }
        }
    }

    // 6. Track the ground-height profile outwards along each sector. Low-point measurements constrain
    // the radial profile, while neighbouring sectors provide lateral consensus; a backward pass smooths it.
    std::vector<std::vector<float>> path_h(S);
    std::vector<std::vector<float>> slope_v(S);
    std::vector<std::vector<float>> z_lat(S);

    {
        ScopedTimer T("6) 鲁棒快速滤波");
        for(int s=0;s<S;++s){
            const auto& rs=rings[s]; int Rn=(int)rs.size();
            path_h[s].assign(Rn, 0.f); slope_v[s].assign(Rn, 0.f);
            if(Rn==0){ z_lat[s].clear(); continue; }
            z_lat[s].assign(Rn, 0.f);

            float h = h_seed[s];
            float v = 0.f;

            for(int k=0;k<Rn;++k){
                float dr = (k? rs[k].r_c - rs[k-1].r_c : std::max(0.3f, (Rn>=2? rs[1].r_c - rs[0].r_c : 0.5f)));
                float hp = h + v*dr; float vp = v;
                float base_allow = 0.12f + 0.30f*(rs[k].r_c / P.maxR);
                float up_allow   = std::max(0.08f, base_allow - 0.04f);
                float dn_allow   = base_allow + 0.12f;
                vp = std::clamp(vp, -dn_allow, up_allow);

                int sp=(s+1)%S, sm=(s-1+S)%S;
                int kp = nb_map[s][k].idx[+1+1][0+1];
                int km = nb_map[s][k].idx[-1+1][0+1];
                float zlat0 = 0.f; int cnt=0;
                if(kp>=0 && kp<(int)rings[sp].size()){ zlat0 += rings[sp][kp].lowAnchor(); ++cnt; }
                if(km>=0 && km<(int)rings[sm].size()){ zlat0 += rings[sm][km].lowAnchor(); ++cnt; }
                if(cnt>0) zlat0 /= cnt;

                bool has_meas = (gates[s][k].mode==0 || gates[s][k].mode==3);
                float z = rs[k].lowAnchor();
                int b0 = std::min(B-1,std::max(0, rs[k].b0));
                float tau_up0 = std::min(tau_up_b[b0], P.tau_up_cap);

                auto psi = [&](float rr){
                    if(rr > tau_up0) return 0.f;
                    float c = 0.5f*tau_up0;
                    if(rr < -c) return -c;
                    return rr;
                };

                float alpha=0.45f, beta=0.10f, lambda=0.10f;
                if(gates[s][k].mode==3){ alpha*=0.3f; beta*=0.3f; }

                float inc = 0.f;
                if(has_meas) inc += psi(z - hp);
                inc += lambda * (zlat0 - hp);

                h = hp + alpha * inc;
                v = vp + (has_meas? beta * inc / std::max(1e-3f,dr) : 0.f);

                path_h[s][k] = h;
                slope_v[s][k] = (k? (path_h[s][k]-path_h[s][k-1])/std::max(1e-3f,dr) : 0.f);
            }
        }

        for(int s=0;s<S;++s){
            int Rn=(int)path_h[s].size();
            if(Rn==0) continue;
            for(int k=Rn-2;k>=0;--k) path_h[s][k] = 0.7f*path_h[s][k] + 0.3f*path_h[s][k+1];
        }
        for(int s=0;s<S;++s){
            int Rn=(int)rings[s].size(); z_lat[s].assign(Rn,0.f);
            for(int k=0;k<Rn;++k){
                int sp=(s+1)%S, sm=(s-1+S)%S;
                int kp = nb_map[s][k].idx[+1+1][0+1];
                int km = nb_map[s][k].idx[-1+1][0+1];
                float acc=0.f; int c=0;
                if(kp>=0 && kp<(int)rings[sp].size()){ acc+=path_h[sp][kp]; ++c; }
                if(km>=0 && km<(int)rings[sm].size()){ acc+=path_h[sm][km]; ++c; }
                z_lat[s][k] = (c>0)? (acc/c) : path_h[s][k];
            }
        }
    }

    // 8. Classify points. High-confidence cells use asymmetric vertical tolerances; lower-confidence
    // cells also compare radial, adjacent-ring and lateral reference heights before applying the score threshold.
    groundCloud->clear(); nongroundCloud->clear();
    groundCloud->reserve(cloud->size()); nongroundCloud->reserve(cloud->size());

    std::vector<uint8_t> is_g(cloud->size()), mm(cloud->size());
    {
        ScopedTimer T("8) 逐点分类 (omp stable)");

        const float A_BASE = 0.25f;
        const float A_UP   = 0.06f;
        const float T_RISE = 0.02f;

        const float B_BASE = 0.25f;
        const float B_UP   = 0.04f;
        const float T_LAT  = 0.02f;

        const float C_NEAR = 0.10f;
        const float C_FAR  = 0.18f;
        const float C_FROM = 10.0f;

        const size_t Np = cloud->size();

        #pragma omp parallel
        {
            const int tid = omp_get_thread_num();
            const int Tn  = omp_get_num_threads();
            const size_t begin = (size_t)tid * Np / (size_t)Tn;
            const size_t end   = (size_t)(tid+1) * Np / (size_t)Tn;

            for(size_t i=begin; i<end; ++i){
                const auto& pt = cloud->points[i];
                int   s = sec_idx[i];
                int   b = bin_idx[i];
                float r = radial[i];

                int k = bin2ring[s][b];
                if(k<0){ is_g[i]=0; mm[i]=1; continue; }

                const auto& cell = rings[s][k];
                float dr     = r - cell.r_c;
                float z_path = path_h[s][k] + slope_v[s][k]*dr;
                float tau_up = std::min(tau_up_b[b] + (r/40.f)*P.tau_up_range_gain, P.tau_up_cap);
                float tau_dn = tau_dn_b[b];
                float diff   = pt.z - z_path;

                uint8_t mode = gates[s][k].mode;
                mm[i]=mode;

                // High-confidence and sparse cells use the direct asymmetric height-band test.
                if(mode==0 || mode==3){
                    const float additive=(mode==3)?geometry_sparse_add:geometry_high_add;
                    bool ok = (diff<=-0.02f) || (diff<=std::min(tau_up+additive,geometry_residual_cap) && diff>=-tau_dn);

                    ok = ok && pt.z<=cell.lowAnchor()+geometry_local_cap;
                    is_g[i] = ok?1:0;
                    continue;
                }

                float zC = cell.lowAnchor();
                float zP = (k>0) ? rings[s][k-1].lowAnchor() : zC;
                float zN = (k+1<(int)rings[s].size()) ? rings[s][k+1].lowAnchor() : zC;

                bool rising  = (zN > zC + T_RISE) && (zC > zP + T_RISE);
                float a_th = A_BASE + (rising ? A_UP : 0.f);

                bool hard_fail = false;
                // E1 measures consistency with the current cell's low-point height.
                float E1 = 1.f;
                if (pt.z <= zC) {
                    E1 = 1.f;
                } else if (pt.z >= zC + a_th) {
                    hard_fail = true;
                    E1 = 0.f;
                } else {
                    E1 = 1.f - (pt.z - zC) / std::max(1e-6f, a_th);
                }

                int sp = (s+1)%S, sm = (s-1+S)%S;
                int kR = nb_map[s][k].idx[+1+1][0+1];
                int kL = nb_map[s][k].idx[-1+1][0+1];

                float zR = (kR>=0 && kR<(int)rings[sp].size()) ? rings[sp][kR].lowAnchor() : zC;
                float zL = (kL>=0 && kL<(int)rings[sm].size()) ? rings[sm][kL].lowAnchor() : zC;
                float zLR = 0.5f*(zL + zR);

                bool lat_up = (zL > zC + T_LAT) && (zR > zC + T_LAT);
                float b_th  = B_BASE + (lat_up ? B_UP : 0.f);

                // E2 measures consistency with the average low-point height of the two neighbouring sectors.
                float E2 = 1.f;
                if (pt.z <= zLR) {
                    E2 = 1.f;
                } else if (pt.z >= zLR + b_th) {
                    hard_fail = true;
                    E2 = 0.f;
                } else {
                    E2 = 1.f - (pt.z - zLR) / std::max(1e-6f, b_th);
                }

                if (hard_fail){
                    is_g[i] = 0;
                    continue;
                }

                float denom = std::max(1e-3f, P.maxR - C_FROM);
                float frac  = (r <= C_FROM) ? 0.f : std::clamp((r - C_FROM)/denom, 0.f, 1.f);
                float c_th  = std::clamp(C_NEAR + (C_FAR - C_NEAR)*frac, 0.08f, 0.20f);

                float dabs  = std::fabs(pt.z - z_path);
                // E3 measures consistency with the estimated radial ground-height profile.
                float E3    = (dabs >= c_th) ? 0.f : 1.f - dabs / c_th;

                // Combine local, lateral and radial evidence into the point-level ground score.
                float G = 0.42f*E1 + 0.42f*E2 + 0.16f*E3;

                float R  = gates[s][k].R;
                float Rn = 0.f;
                if (R_hi > R_md + 1e-6f) Rn = std::clamp((R - 0)/(R_hi - 0), 0.0f, 1.0f);
                float G_thr = P.G_thr_lo + (1.f - Rn) * (P.G_thr_hi - P.G_thr_lo);
                if (r > P.G_dist_from){
                    float denom2 = std::max(1e-3f, P.maxR - P.G_dist_from);
                    float fracD  = std::clamp((r - P.G_dist_from)/denom2, 0.f, 1.f);
                    G_thr += P.G_dist_gain * fracD;
                }

                is_g[i] = (G >= G_thr) ? 1 : 0;
            }
        }
    }

    // 9. Local-plane refinement (engineering extension).
    // A lowest point is selected in each XY grid cell. For every occupied cell, a 5-by-5 neighbourhood
    // is used to fit z = ax + by + c with residual-based inlier selection; the fitted plane then refines point labels.
    if(geometry_plane_mode){
        const float size=std::max(0.5f,geometry_plane_size);
        const int side=(int)std::ceil(2*P.maxR/size)+3;
        struct LowCell{float x=0,y=0,z=1e9f;int n=0;};
        // Store the lowest observed point in each XY grid cell as a local ground sample.
        std::vector<LowCell> low(side*side);
        std::vector<int> point_cell(cloud->size());
        for(size_t i=0;i<cloud->size();++i){
            const auto& p=cloud->points[i];
            int x=(int)std::floor((p.x+P.maxR)/size)+1;
            int y=(int)std::floor((p.y+P.maxR)/size)+1;
            int id=y*side+x;point_cell[i]=id;auto& c=low[id];++c.n;
            if(p.z<c.z){c.x=p.x;c.y=p.y;c.z=p.z;}
        }
        struct Plane{float a=0,b=0,c=0;bool valid=false;};
        // Each occupied grid cell receives an independent plane; degenerate fits are marked invalid.
        std::vector<Plane> planes(side*side);

        // Schedule only occupied cells, avoiding work on empty parts of the XY grid.
        std::vector<int> active_cells;active_cells.reserve(low.size());
        for(int id=0;id<(int)low.size();++id)if(low[id].n)active_cells.push_back(id);
        #pragma omp parallel for schedule(static)
        for(int active_index=0;active_index<(int)active_cells.size();++active_index){
            int id=active_cells[active_index];int iy=id/side,ix=id%side;
            // Collect at most 25 neighbouring low points. XY coordinates are expressed relative to the
            // centre cell, which keeps the fitted intercept tied to that cell's lowest point.
            std::array<Eigen::Vector3f,25> points;int point_count=0;
            for(int dy=-geometry_plane_win;dy<=geometry_plane_win;++dy)
                for(int dx=-geometry_plane_win;dx<=geometry_plane_win;++dx){
                    int y=iy+dy,x=ix+dx;if(x<0||y<0||x>=side||y>=side)continue;
                    const auto& c=low[y*side+x];if(!c.n)continue;
                    points[point_count++]=Eigen::Vector3f(c.x-low[id].x,c.y-low[id].y,c.z);
                }
            if(point_count<6)continue;
            Eigen::Vector3f abc(0,0,low[id].z);
            bool valid=true;

            uint32_t previous_inlier_mask=0;
            // Refine the plane for at most four iterations: initialise it, adjust its offset by a low
            // residual quantile, then update the inlier set until it stabilises or the iteration limit is reached.
            for(int iteration=0;iteration<4;++iteration){
                // After the initial fit, shift the plane by the selected low residual quantile.
                if(iteration==1){

                    std::array<float,25> residual;
                    for(int j=0;j<point_count;++j){const auto& p=points[j];residual[j]=p.z()-abc.x()*p.x()-abc.y()*p.y()-abc.z();}
                    size_t k=(size_t)(geometry_plane_lowq*(point_count-1));
                    std::nth_element(residual.begin(),residual.begin()+k,residual.begin()+point_count);
                    abc.z()+=residual[k];
                }

                using Acc=float;
                Acc xx=0,xy=0,sx=0,yy=0,sy=0,xz=0,yz=0,sz=0;int n=0;
                uint32_t inlier_mask=0;
                // From the third pass onward, compare inlier masks before rebuilding the normal equations.
                if(iteration>=2){

                    for(int j=0;j<point_count;++j){const auto& p=points[j];
                        float residual=p.z()-abc.x()*p.x()-abc.y()*p.y()-abc.z();
                        if(residual>0.22f||residual<-0.45f)continue;
                        inlier_mask|=uint32_t(1)<<j;
                    }
                    if(inlier_mask==previous_inlier_mask)break;
                    for(int j=0;j<point_count;++j){const auto& p=points[j];
                        if(!(inlier_mask&(uint32_t(1)<<j)))continue;
                        Acc x=Acc(p.x()),y=Acc(p.y()),z=Acc(p.z());
                        xx+=x*x;xy+=x*y;sx+=x;yy+=y*y;sy+=y;xz+=x*z;yz+=y*z;sz+=z;++n;
                    }
                }else{
                    for(int j=0;j<point_count;++j){const auto& p=points[j];
                        float residual=p.z()-abc.x()*p.x()-abc.y()*p.y()-abc.z();
                        if(iteration>0&&(residual>0.22f||residual<-0.45f))continue;
                        inlier_mask|=uint32_t(1)<<j;
                        Acc x=Acc(p.x()),y=Acc(p.y()),z=Acc(p.z());
                        xx+=x*x;xy+=x*y;sx+=x;yy+=y*y;sy+=y;xz+=x*z;yz+=y*z;sz+=z;++n;
                    }
                }
                previous_inlier_mask=inlier_mask;

                Eigen::Matrix3f matrix;
                matrix<<float(xx),float(xy),float(sx),float(xy),float(yy),float(sy),float(sx),float(sy),float(n);
                if(n<5||std::fabs(matrix.determinant())<1e-3f){valid=false;break;}

                // Solve the three-parameter least-squares normal equations with an LDL^T factorisation.
                const Acc d0=xx;
                if(std::fabs(d0)<Acc(1e-12)){valid=false;break;}
                const Acc l10=xy/d0,l20=sx/d0,d1=yy-l10*xy;
                if(std::fabs(d1)<Acc(1e-12)){valid=false;break;}
                const Acc l21=(sy-l20*xy)/d1,d2=Acc(n)-l20*sx-l21*l21*d1;
                if(std::fabs(d2)<Acc(1e-12)){valid=false;break;}
                const Acc f0=xz,f1=yz-l10*f0,f2=sz-l20*f0-l21*f1;
                const Acc z0=f0/d0,z1=f1/d1,z2=f2/d2;
                const Acc cc=z2,bb=z1-l21*cc,aa=z0-l10*bb-l20*cc;
                abc=Eigen::Vector3f(float(aa),float(bb),float(cc));
                if(!abc.allFinite()||abc.head<2>().norm()>0.6f){valid=false;break;}
            }
            // Keep only finite, sufficiently supported planes with a limited slope.
            if(valid)planes[id]={abc.x(),abc.y(),abc.z(),true};
        }

        #pragma omp parallel for schedule(static)
        for(size_t i=0;i<cloud->size();++i){
            int id=point_cell[i];const auto& plane=planes[id];if(!plane.valid)continue;
            const auto& p=cloud->points[i];
            // Compare each point with its cell's fitted plane. Mode 4 keeps points supported by both
            // the local plane and radial profile, and promotes points that satisfy the stricter promotion test.
            float residual=p.z-(plane.a*(p.x-low[id].x)+plane.b*(p.y-low[id].y)+plane.c);
            bool ok=residual<=geometry_plane_up&&residual>=-0.45f;
            if(geometry_plane_mode==1)is_g[i]=ok;
            else if(geometry_plane_mode==2)is_g[i]=is_g[i]&&ok;
            else if(geometry_plane_mode==3)is_g[i]=is_g[i]||ok;
            else if(geometry_plane_mode==4){
                int s=sec_idx[i],b=bin_idx[i],k=bin2ring[s][b];
                float zpath=k>=0?path_h[s][k]+slope_v[s][k]*(radial[i]-rings[s][k].r_c):p.z;
                bool promote=residual<=geometry_promote_up&&residual>=-0.3f&&p.z<=zpath+geometry_promote_path;
                is_g[i]=(is_g[i]&&ok)||promote;
            }
        }
    }

    // Assemble the final ground and non-ground clouds and record the complete segmentation time.
    auto total_ed = std::chrono::high_resolution_clock::now();
    int veto=0, hi=0, lo=0, sp=0;
    for(size_t i=0;i<cloud->size();++i){
        const auto& p=cloud->points[i]; bool ok=is_g[i]; uint8_t m=mm[i];
        if(ok){ groundCloud->push_back(p); if(m==0) ++hi; else if(m==1) ++lo; else ++sp; }
        else { nongroundCloud->push_back(p); ++veto; }
    }
    DBG("分类统计 veto="<<veto<<" ground="<<groundCloud->size()<<" non="<<nongroundCloud->size()
        <<" high="<<hi<<" low="<<lo<<" sparse="<<sp);

double total_ms = std::chrono::duration<double, std::milli>(total_ed - total_st).count();
temp_ms = (float)total_ms;

auto old_flags = std::cout.flags();
auto old_prec  = std::cout.precision();

std::cout.setf(std::ios::fixed);
std::cout << std::setprecision(3);
std::cout << "[TIME] Ground 总处理完成 | 用时=" << total_ms << " ms | 地面点数=" << groundCloud->size()
          << " 非地面点数=" << nongroundCloud->size() << std::endl;

std::cout.flags(old_flags);
std::cout.precision(old_prec);
}

// SemanticKITTI batch-evaluation driver. It loads scans and labels, calls the segmentation function
                                                     // above, and writes per-frame timing and classification statistics.

#include <array>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <streambuf>
#include <unordered_set>

namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;

namespace {

// Uses a monotonic clock for evaluation timings.
double elapsed_ms(const Clock::time_point& begin, const Clock::time_point& end) {
    return std::chrono::duration<double, std::milli>(end - begin).count();
}

// Redirects cout during warm-up and timed runs so console output does not dominate batch processing.
class NullBuffer final : public std::streambuf {
public:
    int_type overflow(int_type ch) override { return traits_type::not_eof(ch); }
    std::streamsize xsputn(const char*, std::streamsize n) override { return n; }
};

class SilenceCout final {
    NullBuffer sink_;
    std::streambuf* previous_;
public:
    SilenceCout() : previous_(std::cout.rdbuf(&sink_)) {}
    ~SilenceCout() { std::cout.rdbuf(previous_); }
    SilenceCout(const SilenceCout&) = delete;
    SilenceCout& operator=(const SilenceCout&) = delete;
};

// One manifest entry: sequence ID, scan path and label path. The frame ID is taken from the scan filename.
struct Entry {
    std::string seq;
    std::string frame;
    fs::path scan;
    fs::path label;
};

std::string csv(const std::string& s) {
    if (s.find_first_of(",\"\r\n") == std::string::npos) return s;
    std::string result = "\"";
    for (char c : s) {
        if (c == '\"') result += '\"';
        result += c;
    }
    return result + '"';
}

// Reads a headerless three-column TSV: sequence, absolute scan path and absolute label path.
// Frames in each sequence must be contiguous and strictly increasing because the algorithm carries state between frames.
std::vector<Entry> read_manifest(const fs::path& path) {
    std::ifstream input(path);
    if (!input) throw std::runtime_error("无法读取 manifest: " + path.string());
    std::vector<Entry> result;
    std::string line;
    std::set<std::string> closed_sequences;
    std::string current_seq;
    std::string previous_frame;
    size_t line_number = 0;
    while (std::getline(input, line)) {
        ++line_number;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty()) continue;
        const auto first = line.find('\t');
        const auto second = first == std::string::npos ? first : line.find('\t', first + 1);
        if (first == std::string::npos || second == std::string::npos ||
            line.find('\t', second + 1) != std::string::npos) {
            throw std::runtime_error("manifest 必须恰好三列、无表头，错误行=" + std::to_string(line_number));
        }
        Entry entry{line.substr(0, first), {}, line.substr(first + 1, second - first - 1), line.substr(second + 1)};
        entry.frame = entry.scan.stem().string();
        if (entry.seq.empty() || !entry.scan.is_absolute() || !entry.label.is_absolute() ||
            entry.scan.extension() != ".bin" || entry.label.extension() != ".label" ||
            entry.frame.empty() || entry.frame != entry.label.stem().string()) {
            throw std::runtime_error("manifest 路径/序列/帧号错误，行=" + std::to_string(line_number));
        }

        if (entry.seq != current_seq) {
            if (!current_seq.empty()) closed_sequences.insert(current_seq);
            if (closed_sequences.count(entry.seq)) throw std::runtime_error("同一序列在 manifest 中非连续出现");
            current_seq = entry.seq;
            previous_frame.clear();
        }
        if (!previous_frame.empty() && entry.frame <= previous_frame)
            throw std::runtime_error("帧号未严格递增: " + entry.seq + "/" + entry.frame);
        previous_frame = entry.frame;
        result.push_back(std::move(entry));
    }
    if (!input.eof()) throw std::runtime_error("manifest 读取失败");
    if (result.empty()) throw std::runtime_error("manifest 没有任何帧");
    return result;
}

// Reads a raw binary array and checks the file length and read operation.
template<class T>
std::vector<T> read_binary(const fs::path& path) {
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    if (!file) throw std::runtime_error("无法读取文件: " + path.string());
    const auto end = file.tellg();
    if (end < 0 || static_cast<uint64_t>(end) % sizeof(T) != 0)
        throw std::runtime_error("二进制文件字节数错误: " + path.string());
    const auto byte_count = static_cast<uint64_t>(end);
    if (byte_count > static_cast<uint64_t>(std::numeric_limits<std::streamsize>::max()) ||
        byte_count / sizeof(T) > std::numeric_limits<size_t>::max())
        throw std::runtime_error("二进制文件过大: " + path.string());
    std::vector<T> result(static_cast<size_t>(byte_count / sizeof(T)));
    file.seekg(0);
    if (byte_count && !file.read(reinterpret_cast<char*>(result.data()), static_cast<std::streamsize>(byte_count)))
        throw std::runtime_error("二进制文件不完整: " + path.string());
    return result;
}

// Data loaded for one frame: XYZI points and the corresponding SemanticKITTI semantic labels.
struct FrameData {
    pcl::PointCloud<PointType>::Ptr cloud{new pcl::PointCloud<PointType>};
    std::vector<uint16_t> semantic;
};

// Loads a SemanticKITTI .bin scan and .label file, checking point counts and finite input values.
FrameData load_frame(const Entry& entry) {
    const auto raw = read_binary<float>(entry.scan);
    const auto labels = read_binary<uint32_t>(entry.label);
    if (raw.empty() || raw.size() % 4 != 0 || labels.size() != raw.size() / 4)
        throw std::runtime_error("scan 必须为非空 float32×4 且 label 数一致: " + entry.scan.string());
    FrameData result;
    result.cloud->resize(labels.size());
    result.semantic.resize(labels.size());
    result.cloud->is_dense = true;
    for (size_t i = 0; i < labels.size(); ++i) {
        for (size_t field = 0; field < 4; ++field) {
            if (!std::isfinite(raw[i * 4 + field]))
                throw std::runtime_error("输入含 NaN/Inf，点=" + std::to_string(i) + " 文件=" + entry.scan.string());
        }
        auto& p = result.cloud->points[i];
        p.x = raw[i * 4]; p.y = raw[i * 4 + 1]; p.z = raw[i * 4 + 2]; p.intensity = raw[i * 4 + 3];
        result.semantic[i] = static_cast<uint16_t>(labels[i] & 0xffffu);
    }
    return result;
}

// Compares original float bit patterns when mapping the output ground cloud back to input indices.
bool same_float_bits(float a, float b) {
    uint32_t aa, bb;
    std::memcpy(&aa, &a, sizeof(aa));
    std::memcpy(&bb, &b, sizeof(bb));
    return aa == bb;
}

bool same_point_bits(const PointType& a, const PointType& b) {

    return same_float_bits(a.x, b.x) && same_float_bits(a.y, b.y) &&
           same_float_bits(a.z, b.z) && same_float_bits(a.intensity, b.intensity);
}

// The ground cloud preserves the input points' relative order. This function reconstructs a full-length
// 0/1 prediction mask in the original scan order and checks that every output ground point was matched.
std::vector<uint8_t> map_ground(const pcl::PointCloud<PointType>& input,
                                const pcl::PointCloud<PointType>& ground) {
    std::vector<uint8_t> prediction(input.size(), 0);
    size_t matched = 0;
    for (size_t i = 0; i < input.size() && matched < ground.size(); ++i) {
        if (same_point_bits(input[i], ground[matched])) {
            prediction[i] = 1;
            ++matched;
        }
    }

    if (matched != ground.size())
        throw std::runtime_error("地面点不是原始输入的 XYZI 位值子序列，matched=" +
                                 std::to_string(matched) + " ground=" + std::to_string(ground.size()));
    return prediction;
}

// SemanticKITTI ground classes used to form the binary ground/non-ground confusion matrix.
bool is_ground(uint16_t label) {
    return label == 40 || label == 44 || label == 48 || label == 49 || label == 60 || label == 72;
}

// Marks points inside the same height and range limits used by the segmentation pre-filter.
bool in_source_roi(const PointType& point) {

    const float r2 = point.x * point.x + point.y * point.y;
    return !(point.z < P.minZ || point.z > P.maxZ || r2 <= 1e-2f || r2 > P.maxR * P.maxR);
}

// Confusion counts for one evaluation protocol.
struct Confusion { uint64_t tp=0, fp=0, tn=0, fn=0, ignored=0; };
struct ClassCounts { uint64_t pred_ground=0, total=0, roi_pred_ground=0, roi_total=0; };

struct Protocol {
    const char* name;
    bool roi;
    bool exclude52;
    bool exclude99;
};

// The same prediction is scored under five label/ROI protocols; each protocol changes only which points are counted.
const std::array<Protocol, 5> protocols{{
    {"all_valid", false, false, false},
    {"roi60_valid", true, false, false},
    {"all_valid_exclude52", false, true, false},
    {"official_valid", false, true, true},
    {"official_roi60", true, true, true},
}};

// Creates the output directory and refuses to overwrite an existing result file.
std::ofstream output_file(const fs::path& path) {
    if (!path.parent_path().empty()) fs::create_directories(path.parent_path());
    if (fs::exists(path)) throw std::runtime_error("拒绝覆盖已有结果: " + path.string());
    std::ofstream stream(path);
    if (!stream) throw std::runtime_error("无法创建输出: " + path.string());
    stream.exceptions(std::ios::badbit | std::ios::failbit);
    stream << std::fixed << std::setprecision(9);
    return stream;
}

// Parses a non-negative integer argument for warm-up or visualization frame count.
size_t parse_count(const char* text, const char* name) {
    const std::string s(text);
    if (s.empty() || s.find_first_not_of("0123456789") != std::string::npos)
        throw std::runtime_error(std::string(name) + " 必须为非负整数");
    const auto value = std::stoull(s);
    if (value > std::numeric_limits<size_t>::max()) throw std::runtime_error("计数过大");
    return static_cast<size_t>(value);
}

// Restricts generated prediction filenames to portable ASCII characters.
std::string safe_filename(const std::string& text) {
    std::string result;
    for (unsigned char c : text) {
        if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
            (c >= '0' && c <= '9') || c == '_' || c == '-') result += static_cast<char>(c);
        else throw std::runtime_error("可视化的序列/帧号含不支持的文件名字符");
    }
    return result;
}

}

// Batch evaluation entry point.
// Usage: RACG-Ground MANIFEST.tsv OUT_PREFIX [WARMUP=5] [VIS_COUNT=0]
int main(int argc, char** argv) {
    try {
        if (argc < 3 || argc > 5) {
            std::cerr << "用法: " << argv[0] << " MANIFEST.tsv OUT_PREFIX [WARMUP=5] [VIS_COUNT=0]\n";
            return 2;
        }
        static_assert(sizeof(float) == 4 && sizeof(uint32_t) == 4, "需要 32-bit float 和 uint32");
        const uint32_t endian_probe = 1;
        if (*reinterpret_cast<const uint8_t*>(&endian_probe) != 1)
            throw std::runtime_error("此读取器要求 little-endian 主机");
        // All scan and label paths in the manifest must be absolute; OUT_PREFIX determines the result filenames.
        const auto entries = read_manifest(argv[1]);
        const std::string prefix = argv[2];
        const size_t warmup = argc > 3 ? parse_count(argv[3], "WARMUP") : 5;
        const size_t vis_count = argc > 4 ? parse_count(argv[4], "VIS_COUNT") : 0;
        auto frames_csv = output_file(prefix + "_frames.csv");
        auto confusion_csv = output_file(prefix + "_confusion.csv");
        auto class_csv = output_file(prefix + "_class_counts.csv");
        frames_csv << "seq,frame,points,ground_count,full_ms,internal_ms,read_ms,mapping_ms\n";
        confusion_csv << "seq,frame,protocol,tp,fp,tn,fn,ignored\n";
        class_csv << "seq,frame,class,pred_ground,total,roi_pred_ground,roi_total\n";
        std::ofstream vis_manifest;
        if (vis_count) {
            vis_manifest = output_file(prefix + "_vis_manifest.tsv");
            vis_manifest << "seq\tframe\tscan\tlabel\tprediction\n";
        }
        const fs::path vis_dir = prefix + "_vis";
        const std::set<std::string> extra08{"000000", "001000", "002000", "003000", "004070"};
        std::string current_seq;
        double total_full_ms = 0;
        std::cerr << "frames=" << entries.size() << " omp_max_threads=" << omp_get_max_threads()
                  << " warmup_per_seq=" << warmup << '\n';
        // Process frames in manifest order. Frames within one sequence share the adaptive environment state.
        for (size_t frame_index = 0; frame_index < entries.size(); ++frame_index) {
            const auto& entry = entries[frame_index];
            const auto read_start = Clock::now();
            auto data = load_frame(entry);
            const double read_ms = elapsed_ms(read_start, Clock::now());
            const bool sequence_start = entry.seq != current_seq;
            // Warm up the runtime at the first scan of each sequence. Reset the EMA before every warm-up
            // pass and once more afterwards, so warm-up scans do not affect the first measured frame.
            if (sequence_start) {
                current_seq = entry.seq;
                g_env_state = EnvState{};

                for (size_t iteration = 0; iteration < warmup; ++iteration) {
                    g_env_state = EnvState{};
                    pcl::PointCloud<PointType>::Ptr warm_ground(new pcl::PointCloud<PointType>);
                    pcl::PointCloud<PointType>::Ptr warm_non(new pcl::PointCloud<PointType>);
                    SilenceCout silence;
                    dpGroundRemove(data.cloud, warm_ground, warm_non);
                }
                g_env_state = EnvState{};
            }
            pcl::PointCloud<PointType>::Ptr ground(new pcl::PointCloud<PointType>);
            pcl::PointCloud<PointType>::Ptr nonground(new pcl::PointCloud<PointType>);
            double full_ms;
            temp_ms = 0;
            {
                SilenceCout silence;
                const auto begin = Clock::now();
                dpGroundRemove(data.cloud, ground, nonground);
                full_ms = elapsed_ms(begin, Clock::now());
            }
            const double internal_ms = temp_ms;
            const auto mapping_start = Clock::now();
            const auto prediction = map_ground(*data.cloud, *ground);
            const double mapping_ms = elapsed_ms(mapping_start, Clock::now());
            total_full_ms += full_ms;
            frames_csv << csv(entry.seq) << ',' << csv(entry.frame) << ',' << data.cloud->size() << ','
                       << ground->size() << ',' << full_ms << ',' << internal_ms << ',' << read_ms << ',' << mapping_ms << '\n';

            // Compare the single prediction mask with the semantic labels under each configured protocol.
            std::array<Confusion, protocols.size()> counts{};
            std::map<uint16_t, ClassCounts> class_counts;
            for (size_t i = 0; i < prediction.size(); ++i) {
                const uint16_t semantic = data.semantic[i];
                const bool pred = prediction[i] != 0;
                const bool truth = is_ground(semantic);
                const bool roi = in_source_roi((*data.cloud)[i]);
                auto& by_class = class_counts[semantic];
                ++by_class.total;
                by_class.pred_ground += pred;
                by_class.roi_total += roi;
                by_class.roi_pred_ground += roi && pred;
                for (size_t p = 0; p < protocols.size(); ++p) {
                    const auto& protocol = protocols[p];
                    auto& c = counts[p];
                    if (semantic == 0 || semantic == 1 || (protocol.exclude52 && semantic == 52) ||
                        (protocol.exclude99 && semantic == 99) || (protocol.roi && !roi)) {
                        ++c.ignored;
                    } else if (pred && truth) ++c.tp;
                    else if (pred) ++c.fp;
                    else if (truth) ++c.fn;
                    else ++c.tn;
                }
            }
            for (size_t p = 0; p < protocols.size(); ++p) {
                const auto& c = counts[p];
                if (c.tp + c.fp + c.tn + c.fn + c.ignored != prediction.size())
                    throw std::runtime_error("混淆矩阵总数自检失败");
                confusion_csv << csv(entry.seq) << ',' << csv(entry.frame) << ',' << protocols[p].name << ','
                              << c.tp << ',' << c.fp << ',' << c.tn << ',' << c.fn << ',' << c.ignored << '\n';
            }
            for (const auto& item : class_counts) {
                const auto& c = item.second;
                class_csv << csv(entry.seq) << ',' << csv(entry.frame) << ',' << item.first << ','
                          << c.pred_ground << ',' << c.total << ',' << c.roi_pred_ground << ',' << c.roi_total << '\n';
            }

            // Optionally save prediction masks for external visualisation; the original scans and labels stay in place.
            if (vis_count && (frame_index < vis_count || (entry.seq == "08" && extra08.count(entry.frame)))) {
                fs::create_directories(vis_dir);
                const fs::path pred_path = fs::absolute(vis_dir / (safe_filename(entry.seq) + "_" + safe_filename(entry.frame) + ".pred.bin"));
                if (fs::exists(pred_path)) throw std::runtime_error("拒绝覆盖可视化预测: " + pred_path.string());
                std::ofstream pred_file(pred_path, std::ios::binary);
                pred_file.exceptions(std::ios::badbit | std::ios::failbit);
                pred_file.write(reinterpret_cast<const char*>(prediction.data()), static_cast<std::streamsize>(prediction.size()));
                pred_file.close();
                vis_manifest << entry.seq << '\t' << entry.frame << '\t' << entry.scan.string() << '\t'
                             << entry.label.string() << '\t' << pred_path.string() << '\n';
                vis_manifest.flush();
            }
            // Flush progress at sequence boundaries, every 100 frames and at the end of the manifest.
            if (sequence_start || (frame_index + 1) % 100 == 0 || frame_index + 1 == entries.size()) {

                frames_csv.flush(); confusion_csv.flush(); class_csv.flush();
                std::cerr << '[' << frame_index + 1 << '/' << entries.size() << "] " << entry.seq << '/'
                          << entry.frame << " full_ms=" << std::fixed << std::setprecision(3) << full_ms << '\n';
            }
        }
        frames_csv.close(); confusion_csv.close(); class_csv.close();
        if (vis_count) vis_manifest.close();
        std::cout << std::fixed << std::setprecision(6) << "completed_frames=" << entries.size()
                  << " mean_full_ms=" << total_full_ms / entries.size()
                  << " algorithm_hz=" << 1000.0 * entries.size() / total_full_ms << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "ERROR: " << error.what() << '\n';
        return 1;
    }
}
