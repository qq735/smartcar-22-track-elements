# 二十二届智能车元素完赛开源

把赛道拆成一组小问题。每个例子都说明进入条件、行驶路线，以及何时交回常规循线。

[图解手册 PDF](guide.pdf) · [逐页看图和代码](index.html) · [独立 C++17 示例](code/) · [八字演示视频](media/figure-eight.mp4)

## 八字怎么换环

![八字顺序和换环方向](figures/05-eight.png)

从右环接左环时，先沿右环走到两岛中间，穿过交汇处，再沿左岛的右侧转入。看到另一侧有路，只说明可以提前找路。先左后右时，路线左右互换。

[![八字运行预览，点击打开 MP4](media/preview.gif)](media/figure-eight.mp4)

视频展示实际走法。下面的例子用虚构数据演示几何关系和状态顺序，没有板端程序、实车参数和车载相机数据。不能据此推断视频中的控制实现或车速。

## 按元素找图和示例

| 走法 | 图解 | 代码入口 |
|---|---|---|
| 平地循线、逆透视、单边推中线 | [01 看图](figures/01-ground.png) | [FlatCamera、from_edge](code/geometry.hpp) |
| 普通弯、S 弯、回头弯、Ω 弯 | [02 看图](figures/02-bends.png) | [bridge、joined](code/geometry.hpp) |
| 十字和半十字 | [03 看图](figures/03-cross.png) | [cross_lane](code/geometry.hpp) |
| 单独左环、右环 | [04 看图](figures/04-rings.png) | [RingTour](code/decisions.hpp) |
| 八字双环与换环 | [05 看图](figures/05-eight.png) | [DoubleTour](code/decisions.hpp)、[eight](code/geometry.hpp) |
| 坡道与坡顶 | [06 看图](figures/06-slope.png) | [SlopeTour](code/decisions.hpp) |
| 砖障绕行 | [07 看图](figures/07-detour.png) | [detour](code/geometry.hpp) |
| 出库、断路、斜门、电磁定向 | [08 看图](figures/08-portal.png) | [PortalTour](code/decisions.hpp)、[through_gate](code/geometry.hpp) |
| 斑马线计次、终点停车 | [09 看图](figures/09-finish.png) | [StripeCounter](code/decisions.hpp) |
| 差速负压与分段时间 | [10 看图](figures/10-balance.png) | [outside_bias、ideal_seconds](code/decisions.hpp) |

## 在电脑上运行

只需要支持 C++17 的编译器。下载后在仓库根目录编译，编译产物放在本地。

```sh
g++ -std=c++17 -O2 -Wall -Wextra -pedantic code/demo.cpp -o demo
```

Windows PowerShell 执行 `.\demo.exe`，Linux 和 macOS 执行 `./demo`。正常结束会输出 41 行 PASS。也可以下载完整仓库后双击 `index.html`，在浏览器里并排查看每一张图和对应的函数。

- [demo.cpp](code/demo.cpp) 构造测试输入，演示正常通过和拒绝错误分支。
- [geometry.hpp](code/geometry.hpp) 处理平面投影、法线偏移、曲线拼接和几何示意。
- [decisions.hpp](code/decisions.hpp) 处理事件顺序、计次和相对需求分配。

### 试着改一处

在 `demo.cpp` 的 `circles()` 中交换两个半径，再观察公共切点是否仍然连续。还可以把 `crossed_gap` 事件移到 `opposite_open` 后面，看看为什么先看到另一条白道不能直接换环。

## 使用范围

几何示例采用任意长度单位，坐标向前、向右为正。坡面和门柱顶部不满足平面投影条件。代码从已识别的几何点或事件开始，没有图像识别器、硬件驱动或执行器输出。图解是教学示意，并非赛事规则或实车验证报告。

示例代码与原创图解采用 [MIT 许可](LICENSE)。`media/` 中的演示视频及其预览不在该许可范围内，视频权利归原权利人所有。

