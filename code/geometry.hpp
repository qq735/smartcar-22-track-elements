// 独立的 C++17 教学示例。所有坐标来自虚构场景，单位为格。
// 编译 demo.cpp 即可。这里没有相机驱动、车辆配置或执行器接口。
#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace lesson {

// 面向车头看，横轴向右为正，纵轴向前为正。
struct Point { double right, ahead; };
using Stroke = std::vector<Point>;
inline Point operator+(Point a, Point b) { return {a.right+b.right, a.ahead+b.ahead}; }
inline Point operator-(Point a, Point b) { return {a.right-b.right, a.ahead-b.ahead}; }
inline Point operator*(Point p, double k) { return {k*p.right, k*p.ahead}; }
inline double norm(Point a) { return std::hypot(a.right, a.ahead); }
inline Point unit(Point a) {
    const double len=norm(a);
    if (!(len>1e-8) || !std::isfinite(len)) throw std::invalid_argument("bad tangent");
    return a*(1.0/len);
}
inline Point right_normal(Point v) { return {v.ahead, -v.right}; }

// 01. 逆透视玩具模型。假设相机无横滚、光心在横向中央、地面水平。
// u 和 v 是图片列、行。horizon 是消失线，focal 是以像素计的焦距。
// 光线与地平面相交，得到以相机垂足为原点的示意坐标。
struct FlatCamera {
    double center, horizon, focal, height;
    Point ground(double u,double v) const {
        const double depth=v-horizon;
        if (!(depth>1e-6 && focal>0 && height>0) ||
            !std::isfinite(u+v+center+horizon+focal+height))
            throw std::domain_error("no ground intersection");
        return {(u-center)*height/depth, focal*height/depth};
    }
};

// 02. 同一断面的左右边取中点。只剩一条边时，按局部法线偏移。
inline Point halfway(Point a,Point b) { return (a+b)*0.5; }
inline Point from_edge(Point border,Point direction,double width,bool left_edge) {
    if (!(width>0)) throw std::invalid_argument("bad width");
    return border+right_normal(unit(direction))*(width*(left_edge?0.5:-0.5));
}

// 03. 三次贝塞尔。两端各给一个方向，分别约束起始和结束切线。
// 普通弯、S 弯、回头弯、十字断边和斜门都可用它演示。
inline Stroke bridge(Point a,Point da,Point b,Point db,double arm,int steps=24) {
    if (steps<2 || !(arm>0)) throw std::invalid_argument("bad sampling");
    const Point c=a+unit(da)*arm, d=b-unit(db)*arm;
    Stroke result;
    for (int i=0;i<=steps;++i) {
        const double t=double(i)/steps, s=1.0-t;
        result.push_back(a*(s*s*s)+c*(3*s*s*t)+d*(3*s*t*t)+b*(t*t*t));
    }
    return result;
}
inline Stroke joined(Stroke a,const Stroke& b) {
    if (a.empty() || b.empty() || norm(a.back()-b.front())>1e-6)
        throw std::invalid_argument("disconnected strokes");
    a.insert(a.end(),b.begin()+1,b.end());
    return a;
}

// 04. 十字只连接同侧近边和远边，再取断面中点。横向岔路不参与。
inline Stroke cross_lane(Point l0,Point l1,Point r0,Point r1) {
    if (l0.right>=r0.right || l1.right>=r1.right ||
        l1.ahead<=l0.ahead || r1.ahead<=r0.ahead)
        throw std::invalid_argument("inconsistent crossing");
    const Point f{0,1};
    const auto left=bridge(l0,f,l1,f,norm(l1-l0)/3);
    const auto right=bridge(r0,f,r1,f,norm(r1-r0)/3);
    Stroke out;
    for(std::size_t n=0;n<left.size();++n)out.push_back(halfway(left[n],right[n]));
    return out;
}

// 05. 从中间的公共切点绕行一周。半径是参数，两个环可不等大。
enum class Turn { left, right };
inline Turn other(Turn t) { return t==Turn::left?Turn::right:Turn::left; }
inline Stroke lobe(Turn t,double radius) {
    if (!(radius>0) || !std::isfinite(radius))throw std::invalid_argument("bad radius");
    const double sign=t==Turn::right?1.0:-1.0;
    const double tau=2.0*std::acos(-1.0);
    Stroke p;
    for(int k=0;k<=96;++k) {
        const double a=tau*k/96;
        p.push_back({sign*radius*(1-std::cos(a)),radius*std::sin(a)});
    }
    return p;
}
inline Stroke eight(Turn first,double r1,double r2) {
    return joined(lobe(first,r1),lobe(other(first),r2));
}

// 06. 绕障前后各一段曲线。调用者提供已经核准的净空中心。仅作绘图。
inline Stroke detour(Point clear_point,double road_end) {
    if (!(clear_point.ahead>0 && road_end>clear_point.ahead))
        throw std::invalid_argument("waypoint not on route");
    const Point f{0,1};
    return joined(bridge({0,0},f,clear_point,f,clear_point.ahead/3),
                  bridge(clear_point,f,{0,road_end},f,(road_end-clear_point.ahead)/3));
}

// 07. 两根柱子的地面落点求门心，门的法向用于约束穿越角。
inline Stroke through_gate(Point a,Point b,double body,double margin) {
    if (!(body>0 && margin>=0 && norm(b-a)>body+2*margin))
        throw std::invalid_argument("insufficient clearance");
    const auto center=halfway(a,b);
    auto forward=right_normal(unit(b-a));
    if(forward.ahead<0)forward=forward*(-1.);
    if(center.ahead<=0 || forward.ahead<0.2)throw std::invalid_argument("gate pose");
    return bridge({0,0},{0,1},center,forward,norm(center)*.32);
}

} // namespace lesson

