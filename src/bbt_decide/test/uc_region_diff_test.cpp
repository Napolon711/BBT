// 跨仓库判区差分测试（“测一个就知道另一个”的判区基础）。
// 只读编入 27BT_UC 的 navigation_core/config_loader/core（ROS-free），用同一份分区文件，
// 在密集网格上逐点比对 BBT classify 与 27BT_UC RegionMap::classify。
// 区域枚举顺序（own_low=0, own_high=1, mid=2, enemy_low=3, enemy_high=4）两边一致，红方可直接数值相等。
// 本测试可选：CMake 传 -DUC27_SOURCE_DIR=<27BT_UC/src/sentry_decide> 才构建；BBT 默认仍独立构建。
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

#include "bbt_decide/map_config.hpp"
#include "sentry_decide/navigation_core.hpp"

#define CHECK(x) do { if (!(x)) throw std::runtime_error("line " + std::to_string(__LINE__) + ": " #x); } while (0)

int main()
{
  const std::string maps = std::string(SRC_DIR) + "/config/maps.yaml";
  const std::string partition = std::string(SRC_DIR) + "/config/geometry/rmuc2027-region-partition.yaml";

  bbt_decide::Profile profile;
  std::string err;
  if (!bbt_decide::load_maps(maps, "UC", true, profile, err))
    throw std::runtime_error("BBT load_maps: " + err);

  sentry_decide::nav::RegionMap map;
  if (!map.load(partition, err))
    throw std::runtime_error("27BT_UC RegionMap: " + err);

  // 红方：同一官方/己方模板系，逐点判区必须完全一致。
  long long checked = 0;
  for (double x = 0.0125; x < 28.0; x += 0.025)
    for (double y = 0.0125; y < 15.0; y += 0.025)
    {
      const int bbt = bbt_decide::classify(profile, {x, y});
      const int uc = map.classify({x, y}, 1);
      if (bbt != uc)
        throw std::runtime_error("red mismatch at (" + std::to_string(x) + "," + std::to_string(y) +
                                 "): bbt=" + std::to_string(bbt) + " uc=" + std::to_string(uc));
      ++checked;
    }

  // 蓝方：验证分区文件 180° 中心对称性（A 将蓝方官方坐标翻成己方系 (28-x, 15-y) 后，
  // BBT 己方模板判区与 27BT_UC RegionMap::classify(p, 2) 逐点一致）。
  for (double x = 0.0125; x < 28.0; x += 0.05)
    for (double y = 0.0125; y < 15.0; y += 0.05)
    {
      const int uc_blue = map.classify({x, y}, 2);
      const int bbt_own = bbt_decide::classify(profile, {28.0 - x, 15.0 - y});
      if (uc_blue != bbt_own)
        throw std::runtime_error("blue mismatch at (" + std::to_string(x) + "," + std::to_string(y) +
                                 "): uc_blue=" + std::to_string(uc_blue) + " bbt_own=" + std::to_string(bbt_own));
      ++checked;
    }

  std::cout << "uc region diff tests passed (" << checked << " points)\n";
  return 0;
}
