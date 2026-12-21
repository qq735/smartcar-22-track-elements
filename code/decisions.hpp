// 事件顺序示范。输入只是一组假设的布尔事件，实际传感器如何生成它们由读者决定。
// 不使用里程表、实拍、板端配置、传感器协议和任何项目头文件。
#pragma once
#include "geometry.hpp"
#include <optional>

namespace lesson {

// 08. 单环。近端开口只是出口，等到远端入口才开始绕圈。
struct RingTour {
    enum Phase { approach, keep_line, circle, merge, finished } phase=approach;
    void observe(bool near_opening,bool entrance,bool back_at_exit,bool lane_restored) {
        switch (phase) {
        case approach: if(near_opening)phase=keep_line;break;
        case keep_line: if(entrance)phase=circle;break;
        case circle: if(back_at_exit)phase=merge;break;
        case merge: if(lane_restored)phase=finished;break;
        case finished:break;
        }
    }
};

// 09. 八字示例用四个虚拟地标表示绕圈进度，不猜真实半径和转角。
// 在同一次调用里最多前进一个状态。刚看见另一个岛不能直接转过去。
struct DoubleTour {
    enum Event { fork, far_side, approaching_gap, crossed_gap, opposite_open, exit_seen, straight };
    enum Phase { seek, first, returning, between, ready, second, leaving, exit_lane, finished };
    Phase phase=seek;
    Turn active;
    explicit DoubleTour(Turn first_side):active(first_side) {}
    void observe(Event e) {
        switch(phase) {
        case seek: if(e==fork)phase=first;break;
        case first: if(e==far_side)phase=returning;break;
        case returning: if(e==approaching_gap)phase=between;break;
        case between: if(e==crossed_gap)phase=ready;break;
        case ready:
            if(e==opposite_open){active=other(active);phase=second;}
            break;
        case second: if(e==far_side)phase=leaving;break;
        case leaving: if(e==exit_seen)phase=exit_lane;break;
        case exit_lane: if(e==straight)phase=finished;break;
        case finished: break;
        }
    }
};

// 10. 坡道用连续的坡面类别表示。上坡后会经过坡顶平面，不能就此退出。
struct SlopeTour {
    enum Surface { flat, uphill, downhill };
    enum Phase { floor, climbing, crest, descending, finished } phase=floor;
    void observe(Surface s) {
        switch(phase) {
        case floor: if(s==uphill)phase=climbing;break;
        case climbing: if(s==flat)phase=crest;else if(s==downhill)phase=descending;break;
        case crest: if(s==downhill)phase=descending;break;
        case descending: if(s==flat)phase=finished;break;
        case finished:break;
        }
    }
};

// 11. 断路穿门。只有方向不能推出距离。必须知道柱脚才绘制穿门弧线。
struct PortalTour {
    enum Phase { lane, bearing, align, crossing, finished } phase=lane;
    void observe(bool break_seen,bool direction_ok,bool pair_ok,bool aligned,
                 bool through,bool road_back) {
        switch(phase) {
        case lane: if(break_seen && direction_ok)phase=bearing;break;
        case bearing: if(pair_ok)phase=align;break;
        case align:
            if(!pair_ok)phase=bearing;
            else if(aligned)phase=crossing;
            break;
        case crossing: if(through && road_back)phase=finished;break;
        case finished:break;
        }
    }
};

// 12. 条纹按“进入后离开”计一次。同一片条纹占多帧时也只会计一次。
// 输入已由上游识别为完整条纹区或无条纹区，无效画面不能算离开。
struct StripeCounter {
    bool occupied=false;
    unsigned passes=0;
    void observe(std::optional<bool> visible) {
        if(!visible.has_value())return;
        if(occupied && !*visible)++passes;
        occupied=*visible;
    }
    bool done(unsigned target)const { return target>0 && passes>=target; }
};

// 13. 纯数学演示。0 到 1 是相对需求，不对应脉宽或已验证的转速。
// 右转时外侧在左，左转时外侧在右。限制差值，保持均值不变。
struct Pair { double left,right; };
inline Pair outside_bias(double average,double signed_turn) {
    if(!(average>=0 && average<=1 && std::isfinite(signed_turn)))
        throw std::invalid_argument("invalid demand");
    const double room=std::min(average,1-average);
    const double bias=std::clamp(signed_turn,-room,room);
    return {average+bias,average-bias};
}

// 14. 分段时间的下界。实际还要加起步、制动、打滑和转向的时间损失。
struct Segment { double distance,speed_limit; };
inline double ideal_seconds(const std::vector<Segment>& pieces) {
    double sum=0;
    for(auto p:pieces) {
        if(!(p.distance>=0 && p.speed_limit>0 && std::isfinite(p.distance+p.speed_limit)))
            throw std::invalid_argument("bad time model");
        sum+=p.distance/p.speed_limit;
    }
    return sum;
}
} // namespace lesson

