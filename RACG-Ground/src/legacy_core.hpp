// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Yuqi Shi
// Internal numerical core, derived from the frozen evaluated implementation.
#pragma once
#include "racg_ground/racg_ground.hpp"
#include <ostream>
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

namespace racg_ground { namespace detail {
// 固定配置的独立可编译单文件：CLI与benchmark.cpp一致。





// 固定几何优化版本：以下常量对全部序列一致，不读取标注或帧身份。
static constexpr bool geometry_true3=false;
static constexpr float geometry_high_add=0.8f;
static constexpr float geometry_sparse_add=0.8f;
static constexpr float geometry_residual_cap=10.0f;
static constexpr float geometry_local_cap=10.0f;
static constexpr int geometry_plane_mode=4;
static constexpr int geometry_plane_win=2;

using PointType = pcl::PointXYZI;
using PointRGB  = pcl::PointXYZRGB;

// -------------------- 计时工具 --------------------
struct ScopedTimer {
    const char* name;
    std::ostream& output_;
    std::chrono::high_resolution_clock::time_point st;
    ScopedTimer(std::ostream& output, const char* n) : name(n), output_(output), st(std::chrono::high_resolution_clock::now()) {}
~ScopedTimer() {
    auto ed = std::chrono::high_resolution_clock::now();
    double ms = std::chrono::duration<double, std::milli>(ed - st).count();

    // 保存/恢复cout格式，避免影响后续输出
    auto old_flags = output_.flags();
    auto old_prec  = output_.precision();

    output_.setf(std::ios::fixed);
    output_ << std::setprecision(3);
    output_ << "[TIME] " << name << ": " << ms << " ms\n";

    output_.flags(old_flags);
    output_.precision(old_prec);
}
};
#define DBG(msg) do { logger << "[DEBUG] " << msg << std::endl; } while(0)

// ================== 参数 ==================
struct Params {
    int   S = 360;                 // 扇区数量
    float maxR = 60.0f;            // 量程
    float dR   = 1.5f;             // 基础小环最小步长(ASVR 基距)
    int   Mmin = 4;                // 每自适应环最少点数
    float minZ = -20.0f;           // 高度过滤
    float maxZ = 1.5f;

    // 分类带宽（按 MAD 自适应）
    float tau_up_base=0.15f, tau_up_sigma=0.85f, tau_up_range_gain=0.039f, tau_up_cap=0.39f;
    float tau_dn_base=0.30f, tau_dn_sigma=1.0f;

    // 低置信度 G 的动态阈值控制
    float G_thr_hi = 0.72f;     // 当 cell 置信度最低（R≈R_md）时采用的严格阈值
    float G_thr_lo = 0.58f;     // 当 cell 置信度最高（R≈R_hi）时采用的宽松阈值
    float G_dist_from = 10.0f;  // 超过该距离开始逐步加严
    float G_dist_gain = 0.2f;   // 最多额外加严幅度（20m->maxR 线性叠加）
};

// ================== 基础小环/自适应环结构 ==================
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

// 小 n（≤8）插入排序中位数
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
// ================== TCAW 自适应参数控制 (修改版：60%历史 + 40%当前) ==================

// 配置输出结构体
struct TCAWConfig {
    float wa=0.40f, wb=0.40f, wd=0.20f; // 权重
    float R_hi=0.70f, R_md=0.40f;       // 阈值
};

// 内部状态记忆 (只存平滑后的值)
struct EnvState {
    float smooth_sigma  = 0.05f; // 初始设为标准路面噪声水平
    float smooth_sparse = 0.0f;  // 初始设为非稀疏
    bool  is_init       = false; // 是否已初始化
};

// 静态全局变量，保持跨帧记忆
// EMA状态由Segmenter实例拥有，通过实参传入。

// 自适应主函数
static TCAWConfig adapt_gate_params(
    EnvState& g_env_state,
    const std::vector<float>& sigma_base,
    const std::vector<std::vector<Cell>>& rings)
{
    // ---------------------------------------------------------
    // 1. 计算当前帧的瞬时统计量 (Raw Observation)
    // ---------------------------------------------------------
    
    // [1.1] 瞬时粗糙度 (Raw Sigma)
    float cur_sigma = 0.05f;
    if(!sigma_base.empty()){
        // 使用中位数作为当前帧的代表性噪声水平
        std::vector<float> sb = sigma_base;
        auto mid = sb.begin() + sb.size()/2;
        std::nth_element(sb.begin(), mid, sb.end());
        cur_sigma = *mid;
    }

    // [1.2] 瞬时稀疏度 (Raw Sparsity)
    float cur_sparse = 0.0f;
    size_t total = 0, far_sparse = 0;
    for(size_t s = 0; s < rings.size(); ++s){
        for(size_t k = 0; k < rings[s].size(); ++k){
            ++total;
            // 定义：距离大于40m且点数少于8个的Cell为稀疏Cell
            if(rings[s][k].r_c > 40.f && rings[s][k].n < 8) ++far_sparse;
        }
    }
    if(total > 0) cur_sparse = (float)far_sparse / total;

    // ---------------------------------------------------------
    // 2. 跨帧平滑更新 (60% 历史 + 40% 当前)
    // ---------------------------------------------------------
    
    if (!g_env_state.is_init) {
        // 第一帧：直接信任当前值
        g_env_state.smooth_sigma  = cur_sigma;
        g_env_state.smooth_sparse = cur_sparse;
        g_env_state.is_init       = true;
    } else {
        // 后续帧：EMA 滤波 (Alpha = 0.4)
        // 公式：State = 0.6 * Old_State + 0.4 * New_Obs
        // 这样既能快速响应(3帧左右跟随变化)，又能滤除单帧极端的噪点
        const float alpha = 0.40f;
        g_env_state.smooth_sigma  = (1.0f - alpha) * g_env_state.smooth_sigma  + alpha * cur_sigma;
        g_env_state.smooth_sparse = (1.0f - alpha) * g_env_state.smooth_sparse + alpha * cur_sparse;
    }

    // ---------------------------------------------------------
    // 3. 基于绝对状态的参数映射 (Absolute Mapping)
    // ---------------------------------------------------------

    TCAWConfig cfg;

    // [3.1] 计算路况恶劣程度 (相对于标准路面 0.05 的增量)
    // 如果 smooth_sigma 很大，说明车正在烂路上走
    float roughness = std::max(0.f, g_env_state.smooth_sigma - 0.05f);
    
    // [3.2] 调整权重 (wa/wb)
    // 路越烂(roughness大) -> 降低 wa (相对高度不可靠) -> 增加 wb (依赖邻域一致性)
    // 系数 2.5 意味着：如果 sigma 增加 0.1 (非常颠)，wa 减少 0.25
    float k_weight = std::clamp(roughness * 2.5f, 0.f, 0.25f);
    
    cfg.wa = 0.40f - k_weight;
    cfg.wb = 0.40f + k_weight; 
    cfg.wd = 1.0f - cfg.wa - cfg.wb; // 归一化

    // [3.3] 调整阈值 (R_hi / R_md)
    // 策略：
    // 1. 粗糙惩罚(Drop)：路越烂，阈值越低(越宽容)，防止丢地面。
    //    系数 2.0：sigma 每增加 0.1，阈值下降 0.2。
    // 2. 稀疏奖励(Lift)：越稀疏，阈值越高(越严格)，防止远处噪点。
    //    系数 0.15：稀疏度每增加 10%，阈值上升 0.015。
    
    float base_R_hi = 0.70f;
    float R_drop = roughness * 2.0f;
    float R_lift = g_env_state.smooth_sparse * 0.15f;

    // 核心计算公式
    cfg.R_hi = std::clamp(base_R_hi - R_drop + R_lift, 0.45f, 0.85f);
    
    // R_md 始终比 R_hi 低 0.25~0.30，保持级差
    cfg.R_md = std::clamp(cfg.R_hi - 0.25f, 0.25f, 0.60f);

    return cfg;
}
static inline void omp_init_once_stable() {
    // OpenMP的调用线程ICV每次显式设置；避免原static bool在多实例/多线程中竞争。
    omp_set_dynamic(0);
    omp_set_nested(0);
}



// ================== 主流程 ==================
void dpGroundRemove(
    const pcl::PointCloud<PointType>::ConstPtr& inCloud,
    pcl::PointCloud<PointType>::Ptr& groundCloud,
    pcl::PointCloud<PointType>::Ptr& nongroundCloud,
    const Params& P, EnvState& g_env_state, const Config& config,
    std::ostream& logger, float& temp_ms,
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

    // ---------- 0) 预过滤 + 索引（稳定 OpenMP 版：单 parallel + 手动切片，避免调度/线程数波动） ----------
    pcl::PointCloud<PointType>::Ptr cloud(new pcl::PointCloud<PointType>);
    std::vector<int>   sec_idx;
    std::vector<int>   bin_idx;
    std::vector<float> radial;

    {
        ScopedTimer T(logger, "0) 预过滤 + 索引 (omp stable compact)");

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
            const int Tn  = omp_get_num_threads(); // 实际线程数（稳定：dynamic=0）
            if(tid==0) usedT = Tn;

            // 手动切片范围（两遍一致）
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
        } // end parallel

        DBG("过滤后点数: " << cloud->size());
        if(cloud->empty()){
            groundCloud->clear(); *nongroundCloud = *inCloud;
            // if(coloredCloud){
            //     coloredCloud->clear();
            //     for(const auto& p:*inCloud){
            //         PointRGB q; q.x=p.x;q.y=p.y;q.z=p.z;
            //         q.r=q.g=q.b=180;
            //         coloredCloud->push_back(q);
            //     }
            // }
            // if(gridClassCloud){ gridClassCloud->clear(); }
            return;
        }
    }

    // ---------- 1) BaseBin 统计（串行，避免原子/锁导致抖动） ----------
    std::vector<std::vector<BaseBin>> base(S, std::vector<BaseBin>(B));
    {
        ScopedTimer T(logger, "1) BaseBin 统计");
        for(size_t i=0;i<cloud->size();++i) base[sec_idx[i]][bin_idx[i]].add(cloud->points[i]);
    }

    // ---------- 2) ASVR 合环 + bin->ring（串行：S=360，保持稳定） ----------
    std::vector<std::vector<Cell>> rings(S);
    std::vector<std::vector<int>> bin2ring(S, std::vector<int>(B,-1));
    {
        ScopedTimer T(logger, "2) ASVR 合环");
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
                        // 原实现仅合并各基础环min1，单基础环时忽略min2/3。
                        // 开关开启时合并真实三个最低点，重复值也按原始点计入。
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
        logger << "[INFO] ASVR 合环结果：Cell(网格)总数=" << total_cells
                  << "，平均每扇区=" << std::fixed << std::setprecision(5) << (double)total_cells/S
                  << "，min/sector=" << min_cells << "，max/sector=" << max_cells << "\n";
    }

    // ---------- 3) 邻域映射（按半径对齐 3×3） ----------
    struct NeighborMap{ int idx[3][3]; };
    std::vector<std::vector<NeighborMap>> nb_map(S);
    {
        ScopedTimer T(logger, "3) 邻域映射(按半径对齐)");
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

    // ---------- 4) σ(MAD)（base-bin 全盘） ----------
    std::vector<float> sigma_base(B,0.05f);
    {
        ScopedTimer T(logger, "4) σ(MAD)");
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

    // ---------- 5) gates ----------
    struct Gate { float R; uint8_t mode; float low_anchor; };
    std::vector<std::vector<Gate>> gates(S);

    std::vector<float> tau_up_b(B), tau_dn_b(B);
    for(int b=0;b<B;++b){ tau_up_b[b]=P.tau_up_base + P.tau_up_sigma*sigma_base[b]; tau_dn_b[b]=P.tau_dn_base + P.tau_dn_sigma*sigma_base[b]; }

    TCAWConfig tcaw = adapt_gate_params(g_env_state, sigma_base, rings);
    float wa=tcaw.wa, wb=tcaw.wb, wd=tcaw.wd, R_hi=tcaw.R_hi, R_md=tcaw.R_md;

    {
        ScopedTimer T(logger, "5) 置信度网格分类TCG");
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

    // ---------- 5.5) 扇区级 Q30 种子 + 降级 ----------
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
        ScopedTimer T(logger, "5.5) 扇区稳健种子 + 降级");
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

    // ---------- 6) 鲁棒快速滤波 ----------
    std::vector<std::vector<float>> path_h(S);
    std::vector<std::vector<float>> slope_v(S);
    std::vector<std::vector<float>> z_lat(S);

    {
        ScopedTimer T(logger, "6) 鲁棒快速滤波");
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

    // // ---------- 7) UA ----------
    // std::vector<std::vector<float>> UA(S);
    // {
    //     ScopedTimer T(logger, "7) UA 上偏代用量");
    //     for(int s=0;s<S;++s){
    //         auto& rs=rings[s]; int Rn=(int)rs.size(); UA[s].assign(Rn,0.f);
    //         for(int k=0;k<Rn;++k){
    //             int b0 = std::min(B-1,std::max(0, rs[k].b0));
    //             float tau_up0 = std::min(tau_up_b[b0], P.tau_up_cap);
    //             float ua = std::max(0.f, (rs[k].maxz - path_h[s][k]) - 0.5f*tau_up0) / std::max(1e-3f, tau_up0);

    //             float a = std::min(1.f, std::sqrt(std::max(0.f,rs[k].varZ()))/(0.05f+0.8f*sigma_base[b0]));
    //             int sp=(s+1)%S, sm=(s-1+S)%S;
    //             int kp = nb_map[s][k].idx[+1+1][0+1];
    //             int km = nb_map[s][k].idx[-1+1][0+1];
    //             float hp = (kp>=0 && kp<(int)rings[sp].size())? rings[sp][kp].minZ(): rs[k].minZ();
    //             float hm = (km>=0 && km<(int)rings[sm].size())? rings[sm][km].minZ(): rs[k].minZ();
    //             float arc = std::max(0.2f, rs[k].r_c*(2.f*(float)M_PI/S));
    //             float d = std::min(1.f, std::fabs(hp-hm)/(2.f*arc)/0.25f);

    //             UA[s][k] = ua * (0.5f + 0.3f*a + 0.2f*d);
    //         }
    //     }
    // }

    // ---------- 8) 逐点分类（稳定 OpenMP：只并行这一步，手动切片减少波动） ----------
    groundCloud->clear(); nongroundCloud->clear();
    groundCloud->reserve(cloud->size()); nongroundCloud->reserve(cloud->size());
    // if(coloredCloud)   coloredCloud->reserve(cloud->size());
    // if(gridClassCloud) gridClassCloud->reserve(cloud->size());

    std::vector<uint8_t> is_g(cloud->size()), mm(cloud->size());
    {
        ScopedTimer T(logger, "8) 逐点分类 (omp stable)");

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

                if(mode==0 || mode==3){
                    const float additive=(mode==3)?geometry_sparse_add:geometry_high_add;
                    bool ok = (diff<=-0.02f) || (diff<=std::min(tau_up+additive,geometry_residual_cap) && diff>=-tau_dn);
                    // 本地低点高度只作为高/稀疏误检约束，不读取GT。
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
                float E3    = (dabs >= c_th) ? 0.f : 1.f - dabs / c_th;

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
        } // end parallel
    }


    if(config.enable_refinement){
        const float size=std::max(0.5f,config.plane_cell_size);
        const int side=(int)std::ceil(2*P.maxR/size)+3;
        struct LowCell{float x=0,y=0,z=1e9f;int n=0;};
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
        std::vector<Plane> planes(side*side);
        // 按实际有点的网格均分任务，避免按稀疏外缘/密集中心行分配失衡。
        // 每个网格仍使用原dy/dx次序，矩阵累加与4次迭代保持不变。
        std::vector<int> active_cells;active_cells.reserve(low.size());
        for(int id=0;id<(int)low.size();++id)if(low[id].n)active_cells.push_back(id);
        #pragma omp parallel for schedule(static)
        for(int active_index=0;active_index<(int)active_cells.size();++active_index){
            int id=active_cells[active_index];int iy=id/side,ix=id%side;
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
            // 固定窗口至多25个点，可完整编码本轮内点身份。
            // 迭代1会先改变截距，禁止在该轮据mask相同提前停。
            uint32_t previous_inlier_mask=0;
            for(int iteration=0;iteration<4;++iteration){
                if(iteration==1){
                    // 固定5×5窗口，邻点最多25个，使用栈数组减少小额堆分配。
                    std::array<float,25> residual;
                    for(int j=0;j<point_count;++j){const auto& p=points[j];residual[j]=p.z()-abc.x()*p.x()-abc.y()*p.y()-abc.z();}
                    size_t k=(size_t)(config.plane_low_quantile*(point_count-1));
                    std::nth_element(residual.begin(),residual.begin()+k,residual.begin()+point_count);
                    abc.z()+=residual[k];
                }
                // 对称正规方程仅累加6个独立元素，右端3项。
                using Acc=float;
                Acc xx=0,xy=0,sx=0,yy=0,sy=0,xz=0,yz=0,sz=0;int n=0;
                uint32_t inlier_mask=0;
                if(iteration>=2){
                    // 先验证内点身份收敛，收敛时连矩阵重累加也无需执行。
                    for(int j=0;j<point_count;++j){const auto& p=points[j];
                        float residual=p.z()-abc.x()*p.x()-abc.y()*p.y()-abc.z();
                        if(residual>config.fit_outlier_above||residual<-config.fit_outlier_below)continue;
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
                        if(iteration>0&&(residual>config.fit_outlier_above||residual<-config.fit_outlier_below))continue;
                        inlier_mask|=uint32_t(1)<<j;
                        Acc x=Acc(p.x()),y=Acc(p.y()),z=Acc(p.z());
                        xx+=x*x;xy+=x*y;sx+=x;yy+=y*y;sy+=y;xz+=x*z;yz+=y*z;sz+=z;++n;
                    }
                }
                previous_inlier_mask=inlier_mask;
                // 继续使用原float矩阵的det<1e-3判据；斜率判据也保持不变。
                Eigen::Matrix3f matrix;
                matrix<<float(xx),float(xy),float(sx),float(xy),float(yy),float(sy),float(sx),float(sy),float(n);
                if(n<5||std::fabs(matrix.determinant())<1e-3f){valid=false;break;}
                // 正定正规方程的无主元LDL^T，避免通用小矩阵分解的索引/置换开销。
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
                if(!abc.allFinite()||abc.head<2>().norm()>config.plane_slope_limit){valid=false;break;}
            }
            if(valid)planes[id]={abc.x(),abc.y(),abc.z(),true};
        }
        // 逐点修正只写各自is_g[i]，独立并行，不改变分类式或浮点运算。
        #pragma omp parallel for schedule(static)
        for(size_t i=0;i<cloud->size();++i){
            int id=point_cell[i];const auto& plane=planes[id];if(!plane.valid)continue;
            const auto& p=cloud->points[i];
            float residual=p.z-(plane.a*(p.x-low[id].x)+plane.b*(p.y-low[id].y)+plane.c);
            bool ok=residual<=config.plane_keep_above&&residual>=-config.plane_keep_below;
            if(geometry_plane_mode==1)is_g[i]=ok;
            else if(geometry_plane_mode==2)is_g[i]=is_g[i]&&ok;
            else if(geometry_plane_mode==3)is_g[i]=is_g[i]||ok;
            else if(geometry_plane_mode==4){
                int s=sec_idx[i],b=bin_idx[i],k=bin2ring[s][b];
                float zpath=k>=0?path_h[s][k]+slope_v[s][k]*(radial[i]-rings[s][k].r_c):p.z;
                bool promote=residual<=config.plane_recover_above&&residual>=-config.plane_recover_below&&p.z<=zpath+config.plane_path_margin;
                is_g[i]=(is_g[i]&&ok)||promote;
            }
        }
    }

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

// 保存/恢复cout格式
auto old_flags = logger.flags();
auto old_prec  = logger.precision();

logger.setf(std::ios::fixed);
logger << std::setprecision(3);
logger << "[TIME] Ground 总处理完成 | 用时=" << total_ms << " ms | 地面点数=" << groundCloud->size()
          << " 非地面点数=" << nongroundCloud->size() << std::endl;

logger.flags(old_flags);
logger.precision(old_prec);
}



#undef DBG
} }  // namespace racg_ground::detail
