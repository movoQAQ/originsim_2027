#pragma once
#include "map_server/grid.hpp"
namespace map_server
{
DistanceGrid preciseEdt(const BinaryGrid &obstacles);

// 复用静态底图 EDT，仅对动态新增障碍的局部膨胀窗口计算精确 EDT 并取最小值；
// 窗口外以到动态包围盒的欧氏距离做保守下界，确保全场安全且避免每帧重算全图。
DistanceGrid preciseEdtWithStaticCache(const BinaryGrid &fused_obstacles,
                                       const BinaryGrid &static_obstacles,
                                       const DistanceGrid &static_edt,
                                       double exact_pad_m);
}
