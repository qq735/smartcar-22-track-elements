// 用法：在代码目录执行 g++ -std=c++17 -Wall -Wextra -O2 demo.cpp -o demo
// 运行 demo 或 demo.exe。所有输入均为虚构数据，不连接任何硬件。
#include "decisions.hpp"
#include <iostream>

using namespace lesson;

void check(bool pass,const char* name) {
    if(!pass)throw std::runtime_error(name);
    std::cout<<"PASS  "<<name<<'\n';
}
bool close_to(double a,double b) { return std::abs(a-b)<1e-7; }
template<class F>
bool rejects(F action) {
    try {action();}catch(const std::logic_error&){return true;}
    return false;
}
void lanes() {
    FlatCamera cam{300,100,360,2};
    const auto l=cam.ground(260,180),r=cam.ground(340,180);
    check(close_to(halfway(l,r).right,0) && close_to(l.ahead,9),"project two pixels to a flat lane");
    check(rejects([&](){cam.ground(300,90);}),"reject horizon and sky");
    check(close_to(from_edge(l,{0,1},2,true).right,0),"single left edge");
    check(close_to(from_edge(r,{0,1},2,false).right,0),"single right edge");
    auto bend=bridge({0,0},{0,1},{3,3},{1,0},1.6);
    check(bend[1].ahead>0 && bend.back().right==3,"bend");
    auto s=joined(bridge({0,0},{0,1},{2,4},{0,1},1.4),
                  bridge({2,4},{0,1},{0,8},{0,1},1.4));
    check(s[24].right==2 && s.back().right==0,"S turn");
    auto u=bridge({0,0},{0,1},{4,0},{0,-1},3);
    check(u[12].ahead>2 && u[23].ahead>u.back().ahead,"U turn");
    auto omega=joined(bridge({-4,0},{1,0},{-2,2},{0,1},1.1),
                      bridge({-2,2},{0,1},{2,2},{0,-1},3));
    omega=joined(omega,bridge({2,2},{0,-1},{4,0},{1,0},1.1));
    check(omega.size()==73 && omega[36].ahead>omega[24].ahead,"omega bend");
    auto cross=cross_lane({-1,2},{-.8,5},{1,2},{1.2,5});
    check(close_to(cross.back().right,.2),"cross straight ahead");
    check(rejects([](){cross_lane({1,2},{-1,5},{-1,2},{1,5});}),"reject crossed edge order");
}

void circles(Turn first) {
    RingTour one;
    one.observe(true,true,false,false);
    check(one.phase==RingTour::keep_line,"pass the first opening");
    one.observe(false,true,false,false);
    one.observe(false,false,true,false);
    one.observe(false,false,false,true);
    check(one.phase==RingTour::finished,"single ring exit");
    const auto route=eight(first,3,4);
    check(close_to(norm(route[96]),0) && close_to(norm(route.back()),0),"common tangent");
    check(route[48].right*route[144].right<0,"opposite islands");
    check(route[95].ahead<0 && route[97].ahead>0,"continuous direction through the gap");
    using T=DoubleTour;
    T two(first);
    for(auto e:{T::fork,T::far_side,T::approaching_gap,T::opposite_open,T::exit_seen})
        two.observe(e);
    check(two.phase==T::between && two.active==first,"reject shortcut before the gap");
    two.observe(T::crossed_gap);
    two.observe(T::opposite_open);
    check(two.phase==T::second && two.active!=first,"change only after gap");
    for(auto e:{T::far_side,T::exit_seen,T::straight})two.observe(e);
    check(two.phase==T::finished,"two complete lobes then leave");
}

void obstacles() {
    SlopeTour slope;
    slope.observe(SlopeTour::uphill);slope.observe(SlopeTour::flat);
    check(slope.phase==SlopeTour::crest,"flat crest is not the finish");
    slope.observe(SlopeTour::downhill);slope.observe(SlopeTour::flat);
    check(slope.phase==SlopeTour::finished,"downhill then level");
    auto a=detour({.6,3},7),b=detour({-.6,3},7);
    check(a[24].right>0 && b[24].right<0,"choose the clear side");
    PortalTour portal;
    portal.observe(true,true,false,false,false,false);
    check(portal.phase==PortalTour::bearing,"direction only");
    const Point left{-3,8},right{1,9};
    const auto entry=through_gate(left,right,1,.4);
    check(norm(entry.back()-halfway(left,right))<1e-7,"oblique gate midpoint");
    check(rejects([](){through_gate({0,2},{1,2},1,.2);}),"reject narrow gate");
    portal.observe(false,true,true,false,false,false);
    portal.observe(false,true,true,true,false,false);
    portal.observe(false,false,false,false,true,false);
    check(portal.phase==PortalTour::crossing,"wait for the lane beyond");
    portal.observe(false,false,false,false,true,true);
    check(portal.phase==PortalTour::finished,"gate handoff");
}
void finish_and_balance() {
    StripeCounter marker;
    marker.observe(true);marker.observe(true);marker.observe(std::nullopt);
    check(!marker.done(1),"invalid frame cannot end a stripe");
    marker.observe(false);marker.observe(false);
    check(marker.passes==1 && !marker.done(2),"one passage counted exactly once");
    marker.observe(true);marker.observe(false);
    check(marker.done(2),"finish on requested count");
    const auto a=outside_bias(.5,.2),b=outside_bias(.5,-.2);
    check(a.left>a.right && close_to(a.left,b.right),"outside bias mirrors");
    check(close_to(outside_bias(.9,.7).left,1),"normalized saturation");
    check(close_to(ideal_seconds({{12,3},{4,2}}),6),"illustrative time bound");
    check(rejects([](){ideal_seconds({{2,0}});}),"invalid speed rejected");
}
int main() {
    try {
        lanes();circles(Turn::right);circles(Turn::left);
        obstacles();finish_and_balance();
        std::cout<<"All classroom examples passed. No hardware used.\n";
        return 0;
    } catch(const std::exception& e) {
        std::cerr<<"FAIL  "<<e.what()<<'\n';
        return 1;
    }
}

