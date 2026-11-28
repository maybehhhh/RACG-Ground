// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Yuqi Shi
// 无需下载数据：验证公开API、序列重置、实例隔离和非法输入边界。
#include "racg_ground/racg_ground.hpp"
#include <omp.h>
#include <future>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace racg_ground;
static void check(bool condition,const char*message) {
    if (!condition) throw std::runtime_error(message);
}
static Cloud::Ptr scene(bool rough=false) {
    Cloud::Ptr cloud(new Cloud);
    for (int ix=-35;ix<=35;++ix) for (int iy=-35;iy<=35;++iy) {
        Point p;p.x=ix*.5f;p.y=iy*.5f;
        p.z=-1.73f+(rough?.08f*std::sin(p.x):0.f);p.intensity=.5f;
        cloud->push_back(p);
    }
    for (int i=0;i<300;++i) {
        Point p;p.x=5.f+(i%15)*.12f;p.y=3.f+(i/15)*.12f;
        p.z=-.20f;p.intensity=.7f;cloud->push_back(p);
    }
    return cloud;
}
int main() {
    try {
        omp_set_dynamic(0);omp_set_num_threads(2);
        auto input=scene();Segmenter a,b;
        const auto first=a.process(input);
        check(first.ground_mask.size()==input->size(),"mask must cover all input points");
        check(first.ground&&first.non_ground,"both output clouds must exist");
        check(!first.ground->empty()&&!first.non_ground->empty(),"synthetic scene must exercise both labels");
        check(first.api_ms>=first.core_ms&&first.core_ms>0,"timing scope invalid");
        a.process(scene(true));
        const auto independent=b.process(input);
        check(first.ground_mask==independent.ground_mask,"state leaked across instances");
        a.reset();
        check(first.ground_mask==a.process(input).ground_mask,"reset did not restore initial state");
        auto worker=[&](){omp_set_num_threads(1);Segmenter s;return s.process(input).ground_mask;};
        auto one=std::async(std::launch::async,worker),two=std::async(std::launch::async,worker);
        check(one.get()==two.get(),"independent concurrent instances disagree");
        auto verbose_worker=[&](){omp_set_num_threads(1);Config c;c.verbose=true;Segmenter s(c);return s.process(input).ground_mask;};
        auto verbose_one=std::async(std::launch::async,verbose_worker),verbose_two=std::async(std::launch::async,verbose_worker);
        check(verbose_one.get()==verbose_two.get(),"independent verbose instances disagree");
        Cloud::Ptr empty(new Cloud);
        check(a.process(empty).ground_mask.empty(),"empty cloud must produce empty mask");
        auto bad=scene();(*bad)[0].x=std::numeric_limits<float>::quiet_NaN();bool rejected=false;
        try {a.process(bad);}catch(const std::invalid_argument&){rejected=true;}
        check(rejected,"NaN input must be rejected");
        rejected=false;
        try {Config c;c.radial_resolution=0;Segmenter invalid(c);}catch(const std::invalid_argument&){rejected=true;}
        check(rejected,"zero radial resolution must be rejected");
        rejected=false;
        try {Config c;c.max_radius=std::numeric_limits<float>::max();c.radial_resolution=c.max_radius;c.plane_cell_size=c.max_radius;Segmenter invalid(c);}catch(const std::invalid_argument&){rejected=true;}
        check(rejected,"overflowing float radius must be rejected");
        rejected=false;
        try {Config c;c.sectors=std::numeric_limits<int>::max();Segmenter invalid(c);}catch(const std::invalid_argument&){rejected=true;}
        check(rejected,"overflowing sector arithmetic must be rejected");
        Config baseline;baseline.enable_refinement=false;Segmenter radial(baseline);
        check(radial.process(input).ground_mask.size()==input->size(),"baseline path failed");
        std::cout<<"API, reset, independent state, concurrency and input checks passed.\n";
        return 0;
    } catch(const std::exception&e) {std::cerr<<e.what()<<'\n';return 1;}
}
