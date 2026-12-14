// 地图库的单元测试：加载 maps.yaml 的 UC 两张表，并逐条触发设计文档 4.2 节的 8 条加载检查。
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <unistd.h>
#include <vector>

#include "bbt_decide/map_config.hpp"

using namespace bbt_decide;
#define CHECK(x) do { if (!(x)) throw std::runtime_error("line " + std::to_string(__LINE__) + ": " #x); } while (0)

namespace
{
std::string read_file(const std::string& path)
{
  std::ifstream input(path);
  CHECK(input.good());
  return std::string((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
}

const std::string original = read_file(std::string(SRC_DIR) + "/config/maps.yaml");

struct TempDirGuard
{
  std::filesystem::path path;
  ~TempDirGuard()
  {
    if (!path.empty())
    {
      std::error_code ec;
      std::filesystem::remove_all(path, ec);
    }
  }
};

// 把改过的 YAML 写进 /tmp 临时目录再加载；目录内软链 geometry/ 到真源，
// 避免污染源码树且让 region_partition 的相对路径（geometry/...）仍能解析。
bool load_text(const std::string& text, const std::string& map_type, bool enable_tunnel,
               Profile& profile, std::string& error)
{
  const std::string tmpl = "/tmp/bbt_map_test_XXXXXX";
  std::vector<char> dir(tmpl.begin(), tmpl.end());
  dir.push_back('\0');
  char* created = mkdtemp(dir.data());
  CHECK(created != nullptr);
  TempDirGuard guard{std::filesystem::path(created)};
  std::filesystem::create_symlink(std::filesystem::path(SRC_DIR) / "config" / "geometry",
                                  guard.path / "geometry");
  const std::filesystem::path yaml_path = guard.path / "maps.yaml";
  { std::ofstream out(yaml_path); out << text; }
  return load_maps(yaml_path.string(), map_type, enable_tunnel, profile, error);
}

// 要求被替换的片段在文件里只出现一次，免得改错表。
std::string replace_once(std::string text, const std::string& from, const std::string& to)
{
  const auto at = text.find(from);
  CHECK(at != std::string::npos);
  CHECK(text.find(from, at + 1) == std::string::npos);
  text.replace(at, from.size(), to);
  return text;
}

// 期望加载失败，并且错误信息指向第 rule 条。
void expect_rejected(const std::string& text, bool enable_tunnel, int rule)
{
  Profile profile;
  std::string error = "unchanged";
  if (load_text(text, "UC", enable_tunnel, profile, error))
    throw std::runtime_error(std::string(__FILE__) + ":" + std::to_string(__LINE__) + ": expected rule " + std::to_string(rule) + " to reject, but it loaded");
  if (error.find("第 " + std::to_string(rule) + " 条") == std::string::npos)
    throw std::runtime_error(std::string(__FILE__) + ":" + std::to_string(__LINE__) + ": expected rule " + std::to_string(rule) + ", got: " + error);
}

std::vector<int> ids_of(const std::vector<const Point*>& points)
{
  std::vector<int> ids;
  for (const Point* point : points) ids.push_back(point->id);
  return ids;
}

bool near(Vec2 a, Vec2 b)
{
  return std::hypot(a.x - b.x, a.y - b.y) < 1e-9;
}

// 过洞表那一段里 home 点那一行，前面的 "points:" 让它只匹配过洞表。
const std::string kTunnelHome =
    "        points:\n"
    "          - {id: 100, property: home, xy: [2.61, 1.52], region: own_low}   # 补给区\n"
    "          - {id: 28,";
const std::string kSamples =
    "      tunnel_center_samples: []              # 可选，离线标定工具的输入；一条记录含 tunnel、official_center_xy、field_map_center_xy\n";
const std::string kTransform = "      transform: {scale: 1.0, rotation_deg: 0.0, translation: [0.0, 0.0]}\n";
const std::string kTwoSamples =
    "      tunnel_center_samples:\n"
    "        - {tunnel: own_road_tunnel, official_center_xy: [9.32, 2.15], field_map_center_xy: [1.0, 2.0]}\n"
    "        - {tunnel: enemy_road_tunnel, official_center_xy: [18.68, 12.85], field_map_center_xy: [3.0, 4.0]}\n";

void uc_tunnel_table_loads()
{
  Profile profile;
  std::string error;
  CHECK(load_maps(std::string(SRC_DIR) + "/config/maps.yaml", "UC", true, profile, error));
  CHECK(profile.name == "UC");
  CHECK(profile.images.official.empty() && profile.images.field_map.empty() && profile.images.mystery.empty());
  CHECK(profile.enable_red_blue_calibration && profile.enable_official_to_map_calibration);
  CHECK(profile.transform.valid() && near(profile.transform.to_map({3.5, 7.25}), {3.5, 7.25}));
  CHECK(profile.monitor_ammo && profile.remote_ammo);
  CHECK(profile.enable_outpost && profile.enable_base_gain && profile.enable_fortress_gain);
  CHECK(profile.tunnel_center_samples.empty());

  std::vector<std::string> names;
  for (const Region& region : profile.regions)
  {
    names.push_back(region.name);
  }
  // 区域名表来自分区文件 regions 的顺序；多边形在 coverage_layers 里（红半模板 + 镜像）。
  CHECK(names == (std::vector<std::string>{"own_low", "own_high", "mid", "enemy_low", "enemy_high"}));
  CHECK(profile.coverage_layers.size() == 8);
  CHECK(profile.field_width == 28.0 && profile.field_height == 15.0);

  const PointTable& table_ = table(profile, true);
  std::vector<int> ids;
  for (const Point& point : table_.points) ids.push_back(point.id);
  CHECK(ids == (std::vector<int>{100, 28, 30, 40, 70, 101, 114, 201, 203, 205, 207, 210, 212}));
  CHECK(ids_of(points_with_property(table_, Property::Home)) == std::vector<int>({100}));
  CHECK(ids_of(points_with_property(table_, Property::Patrol)) == std::vector<int>({28, 40, 70, 101}));
  CHECK(ids_of(points_with_property(table_, Property::Retake)) == std::vector<int>({30}));
  CHECK(ids_of(points_with_property(table_, Property::Outpost)) == std::vector<int>({114}));
  CHECK(ids_of(points_with_property(table_, Property::OwnOutpostGain)) == std::vector<int>({201}));
  CHECK(ids_of(points_with_property(table_, Property::EnemyOutpostGain)) == std::vector<int>({203}));
  CHECK(ids_of(points_with_property(table_, Property::OwnFortressGain)) == std::vector<int>({205}));
  CHECK(ids_of(points_with_property(table_, Property::EnemyFortressGain)) == std::vector<int>({207}));
  CHECK(ids_of(points_with_property(table_, Property::OwnBaseGain)) == std::vector<int>({210}));
  CHECK(ids_of(points_with_property(table_, Property::EnemyBaseGain)) == std::vector<int>({212}));
  CHECK(find_point(table_, 114) && find_point(table_, 114)->property == Property::Outpost);
  CHECK(!find_point(table_, 301));  // rough-table point is not in the tunnel table
  CHECK(table_.rough_crossings.empty() && table_.direct_region_pairs.empty());

  CHECK(table_.tunnels.size() == 6);
  const Crossing& road = table_.tunnels.front();
  CHECK(road.id == "own_road_tunnel" && near(road.center, {9.32, 2.15}));
  CHECK(near(road.corners[0], {9.82, 3.5}) && near(road.corners[3], {9.82, 1}));
  CHECK(road.align[0].region == "own_low" && near(road.align[0].p, {9.32, 3.5}));
  CHECK(road.align[1].region == "mid" && near(road.align[1].p, {9.32, 1}));
  CHECK(table_.tunnels[5].id == "own_far_tunnel" && table_.tunnels[5].align[1].region == "own_high");

  // 区域判断：区域图里确认过的几处。
  const int mid = region_index(profile, "mid"), own_low = region_index(profile, "own_low");
  CHECK(mid >= 0 && own_low >= 0);
  CHECK(classify(profile, {13.5, 2.085}) == mid);       // 中线旁的细缝
  CHECK(classify(profile, {14.5, 12.915}) == mid);
  CHECK(classify(profile, {13.5, 2.09}) == mid);
  CHECK(classify(profile, {14, 7.5}) == mid);          // 场心
  CHECK(classify(profile, {6.344, 1.0}) >= 0);         // 全覆盖：公共边也有唯一区域（不再 -1）
  CHECK(classify(profile, {-0.01, 2}) == -1);          // 场外
  CHECK(classify(profile, {0, 0}) == own_low);         // 只属于一个区域的角
  CHECK(classify(profile, {2.61, 1.52}) == own_low);
}

void uc_rough_table_loads()
{
  Profile profile;
  std::string error;
  CHECK(load_maps(std::string(SRC_DIR) + "/config/maps.yaml", "UC", false, profile, error));
  const PointTable& table_ = table(profile, false);
  std::vector<int> ids;
  for (const Point& point : table_.points) ids.push_back(point.id);
  CHECK(ids == (std::vector<int>{100, 301, 302, 303, 304, 305, 306, 307, 308, 205, 210, 207, 212}));
  CHECK(ids_of(points_with_property(table_, Property::Patrol)) == std::vector<int>({301, 302, 303, 304, 305, 306}));
  CHECK(ids_of(points_with_property(table_, Property::Retake)) == std::vector<int>({307}));
  CHECK(ids_of(points_with_property(table_, Property::Outpost)) == std::vector<int>({308}));
  CHECK(table_.tunnels.empty());

  CHECK(table_.rough_crossings.size() == 2);
  const Crossing& own = table_.rough_crossings[0], enemy = table_.rough_crossings[1];
  CHECK(own.id == "own_road_bumps" && near(own.center, {6.41, 1.045}));
  CHECK(own.align[0].region == "own_low" && near(own.align[0].p, {4.21, 1.05}));
  CHECK(own.align[1].region == "mid" && near(own.align[1].p, {8.61, 1.05}));
  CHECK(near(own.corners[0], {5.21, 2.09}) && near(own.corners[3], {5.21, 0}));
  CHECK(enemy.id == "enemy_road_bumps");
  CHECK(enemy.align[0].region == "mid" && near(enemy.align[0].p, {19.39, 13.95}));
  CHECK(enemy.align[1].region == "enemy_low" && near(enemy.align[1].p, {23.79, 13.95}));

  CHECK(table_.direct_region_pairs.size() == 2);
  CHECK(table_.direct_region_pairs[0] == (RegionPair{"own_low", "own_high"}));
  CHECK(table_.direct_region_pairs[1] == (RegionPair{"enemy_low", "enemy_high"}));

  // 同一份解析结果换一张表检查：过洞表也能过。
  CHECK(validate_profile(profile, true, error));
}

void rule_1_and_2()
{
  Profile profile;
  std::string error = "unchanged";
  CHECK(!load_maps(std::string(SRC_DIR) + "/config/maps.yaml", "uc", true, profile, error));
  CHECK(error.find("第 1 条") != std::string::npos);
  CHECK(!load_maps("/nonexistent/maps.yaml", "UC", true, profile, error));
  CHECK(error.find("读不了") != std::string::npos);

  expect_rejected(replace_once(original, "      remote_ammo: true           # 远程换弹\n", ""), true, 2);
  expect_rejected(replace_once(original, "    enable_fortress_gain: true    # 有堡垒增益点\n", ""), true, 2);
  expect_rejected(replace_once(original, "    enable_outpost: true          # 有前哨；前哨任务和前哨增益点补给都由它开关\n", ""), true, 2);
}

void rule_3()
{
  // 没有 home
  expect_rejected(replace_once(original, kTunnelHome, "        points:\n          - {id: 28,"), true, 3);
  // 两个 home
  expect_rejected(replace_once(original, kTunnelHome,
      "        points:\n"
      "          - {id: 100, property: home, xy: [2.61, 1.52], region: own_low}\n"
      "          - {id: 100, property: home, xy: [2.61, 1.52], region: own_low}\n"
      "          - {id: 28,"), true, 3);
  // ID 重复
  expect_rejected(replace_once(original, "- {id: 40, property: patrol,", "- {id: 28, property: patrol,"), true, 3);
  // property 不认识：解析阶段就报错
  Profile profile;
  std::string error;
  CHECK(!load_text(replace_once(original, "- {id: 30, property: retake,", "- {id: 30, property: takeaway,"), "UC", true, profile, error));
  CHECK(error.find("读不了") != std::string::npos && error.find("property") != std::string::npos);
}

void rule_4()
{
  // 点不在它写的 region 里（点表 + 分层判区）。
  expect_rejected(replace_once(original, "- {id: 40, property: patrol, xy: [15.4, 4.45], region: mid}",
                                          "- {id: 40, property: patrol, xy: [15.4, 4.45], region: own_low}"), true, 4);
  // 点写了个不存在的 region。
  expect_rejected(replace_once(original, "- {id: 40, property: patrol, xy: [15.4, 4.45], region: mid}",
                                          "- {id: 40, property: patrol, xy: [15.4, 4.45], region: hill}"), true, 4);

  // 分层模型的几何校验：改解析好的 profile 再 validate_profile。
  Profile profile;
  std::string error;
  CHECK(load_maps(std::string(SRC_DIR) + "/config/maps.yaml", "UC", true, profile, error));
  const auto rejects4 = [&](Profile p) {
    std::string err;
    CHECK(!validate_profile(p, true, err));
    CHECK(err.find("第 4 条") != std::string::npos);
  };
  // 区域名重复。
  { Profile p = profile; p.regions.push_back(p.regions.front()); rejects4(std::move(p)); }
  // 层 region / mirror_region 名不存在。
  { Profile p = profile; p.coverage_layers[0].region = "hill"; rejects4(std::move(p)); }
  { Profile p = profile; p.coverage_layers[0].mirror_region = "hill"; rejects4(std::move(p)); }
  // 顶点少于 3。
  { Profile p = profile; p.coverage_layers[0].polygons[0] = {{0, 0}, {1, 1}}; rejects4(std::move(p)); }
  // 面积为 0。
  { Profile p = profile; p.coverage_layers[0].polygons[0] = {{0, 0}, {1, 0}, {2, 0}}; rejects4(std::move(p)); }
  // 自交叉（蝴蝶结， shoelace 面积也为 0）。
  { Profile p = profile; p.coverage_layers[0].polygons[0] = {{0, 0}, {2, 2}, {2, 0}, {0, 2}}; rejects4(std::move(p)); }
  // 层相互重叠是设计允许的（后层覆盖前层）：原 profile 能过加载已经说明这一点。
}

// 旧的内联区域模型（coverage_layers 为空）仍按公共边 -1 语义工作，供未填分区地图使用。
void legacy_inline_classify()
{
  Profile p;
  p.regions.push_back({"a", {{{0, 0}, {2, 0}, {2, 2}, {0, 2}}}});
  p.regions.push_back({"b", {{{2, 0}, {4, 0}, {4, 2}, {2, 2}}}});
  CHECK(p.coverage_layers.empty());
  CHECK(classify(p, {1, 1}) == 0);
  CHECK(classify(p, {3, 1}) == 1);
  CHECK(classify(p, {2, 1}) == -1);   // 公共边：旧模型返 -1
  CHECK(classify(p, {5, 1}) == -1);   // 场外
}

// 全覆盖 + 镜像对称：UC 分层判区与 27BT_UC 分区同构。
void coverage_grid_and_mirror()
{
  Profile profile;
  std::string error;
  CHECK(load_maps(std::string(SRC_DIR) + "/config/maps.yaml", "UC", true, profile, error));
  const int own_low = region_index(profile, "own_low");
  const int enemy_low = region_index(profile, "enemy_low");
  const int own_high = region_index(profile, "own_high");
  const int enemy_high = region_index(profile, "enemy_high");
  const int mid = region_index(profile, "mid");
  const auto mirror_of = [&](int r) {
    if (r == own_low) return enemy_low;
    if (r == enemy_low) return own_low;
    if (r == own_high) return enemy_high;
    if (r == enemy_high) return own_high;
    return mid;
  };
  // 5cm 网格：场内每点都有唯一区域，且 p 与 (28-x,15-y) 的区域互为镜像。
  for (double x = 0.025; x < 28.0; x += 0.05)
    for (double y = 0.025; y < 15.0; y += 0.05)
    {
      const int r = classify(profile, {x, y});
      CHECK(r >= 0);
      CHECK(classify(profile, {28.0 - x, 15.0 - y}) == mirror_of(r));
    }
}

void rule_5()
{
  // 通道 id 不能为空或重复
  expect_rejected(replace_once(original, "- id: own_road_tunnel\n", "- id: \"\"\n"), true, 5);
  expect_rejected(replace_once(original, "- id: enemy_near_tunnel\n", "- id: own_road_tunnel\n"), true, 5);
  expect_rejected(replace_once(original, "- id: enemy_road_bumps\n", "- id: own_road_bumps\n"), false, 5);
  // 对正点的 region 不存在
  expect_rejected(replace_once(original, "{p: [9.32, 3.5], region: own_low}   # A01", "{p: [9.32, 3.5], region: own_lowe}   # A01"), true, 5);
  // 两侧是同一个区域
  expect_rejected(replace_once(original, "{p: [9.32, 1], region: mid}   # A02", "{p: [9.32, 1], region: own_low}   # A02"), true, 5);
  // 起伏通道对正点的 region 不存在
  expect_rejected(replace_once(original, "{p: [4.21, 1.05], region: own_low}   # A01", "{p: [4.21, 1.05], region: town}   # A01"), false, 5);
  // 直接跨区里的 region 不存在
  expect_rejected(replace_once(original, "          - [own_low, own_high]\n", "          - [own_low, hill]\n"), false, 5);
}

void rule_6()
{
  // 前哨开关开着，却没有 retake 点
  expect_rejected(replace_once(original, "- {id: 30, property: retake,", "- {id: 30, property: patrol,"), true, 6);
  // 前哨开关开着，却没有 outpost 点
  expect_rejected(replace_once(original, "- {id: 308, property: outpost,", "- {id: 308, property: patrol,"), false, 6);
  // 前哨开关关着，表里却有前哨点
  expect_rejected(replace_once(original, "    enable_outpost: true          # 有前哨；前哨任务和前哨增益点补给都由它开关\n",
                                          "    enable_outpost: false\n"), true, 6);
  // 基地增益点开关关着，表里却有基地增益点
  expect_rejected(replace_once(original, "    enable_base_gain: true        # 有基地增益点\n", "    enable_base_gain: false\n"), true, 6);
  // 堡垒增益点开关关着，表里却有堡垒增益点
  expect_rejected(replace_once(original, "    enable_fortress_gain: true    # 有堡垒增益点\n", "    enable_fortress_gain: false\n"), false, 6);
  // 开关开着时可以没有某种增益点：UC 不过洞表就没有前哨增益点，照样能过（上面已经加载成功）。
}

void rule_7()
{
  const std::string crossing =
      "{id: stray, corners: [[0, 0], [1, 0], [1, 1], [0, 1]], center: [0.5, 0.5], "
      "align: [{p: [1.25, 1.52], region: own_low}, {p: [14, 7.5], region: mid}]}";
  expect_rejected(replace_once(original, "        rough_crossings: []          # 过洞表没有起伏\n",
                                          "        rough_crossings:\n          - " + crossing + "\n"), true, 7);
  expect_rejected(replace_once(original, "        tunnels: []                 # 不过洞表没有洞\n",
                                          "        tunnels:\n          - " + crossing + "\n"), false, 7);
}

void rule_8()
{
  const std::string one =
      "      tunnel_center_samples:\n"
      "        - {tunnel: own_road_tunnel, official_center_xy: [9.32, 2.15], field_map_center_xy: [1.0, 2.0]}\n";
  expect_rejected(replace_once(original, kSamples, one), true, 8);   // 只有 1 条
  std::string seven = "      tunnel_center_samples:\n";
  for (int k = 0; k < 7; ++k)
    seven += "        - {tunnel: own_road_tunnel, official_center_xy: [9.32, 2.15], field_map_center_xy: [1.0, 2.0]}\n";
  expect_rejected(replace_once(original, kSamples, seven), true, 8);  // 超过 6 条
  expect_rejected(replace_once(original, kSamples,
      "      tunnel_center_samples:\n"
      "        - {tunnel: no_such_tunnel, official_center_xy: [9.32, 2.15], field_map_center_xy: [1.0, 2.0]}\n"
      "        - {tunnel: enemy_road_tunnel, official_center_xy: [18.68, 12.85], field_map_center_xy: [3.0, 4.0]}\n"), true, 8);
  expect_rejected(replace_once(original, kTransform, ""), true, 8);   // 开着标定却没有变换
  expect_rejected(replace_once(original, kTransform,
      "      transform: {scale: 0.0, rotation_deg: 0.0, translation: [0.0, 0.0]}\n"), true, 8);
  expect_rejected(replace_once(original, kTransform,
      "      transform: {scale: 1.0, rotation_deg: 0.0, translation: [.nan, 0.0]}\n"), true, 8);

  Profile profile;
  std::string error;
  // 两条合法的样本能过；样本只在过洞表里找洞名。
  CHECK(load_text(replace_once(original, kSamples, kTwoSamples), "UC", false, profile, error));
  CHECK(profile.tunnel_center_samples.size() == 2 && profile.tunnel_center_samples[0].tunnel == "own_road_tunnel");
  CHECK(near(profile.tunnel_center_samples[1].field_map_center, {3.0, 4.0}));
  // 关着标定的地图不需要变换：把 UC 的标定关掉、去掉变换，仍然能过。
  CHECK(load_text(replace_once(replace_once(original,
      "      enable_official_to_map_calibration: true\n      # 离线标定工具解出的",
      "      enable_official_to_map_calibration: false\n      # 离线标定工具解出的"),
      kTransform, ""), "UC", true, profile, error));
}

void similarity_round_trips()
{
  Similarity identity;
  CHECK(near(identity.to_official(identity.to_map({9.32, 2.15})), {9.32, 2.15}));
  Similarity transform;
  transform.scale = 2.0;
  transform.rotation_deg = 90.0;
  transform.translation = {1.0, -3.0};
  CHECK(near(transform.to_official({1, 0}), {1, -1}));
  CHECK(near(transform.to_official({0, 1}), {-1, -3}));
  CHECK(near(transform.to_map({1, -1}), {1, 0}));
  CHECK(near(transform.to_map({-1, -3}), {0, 1}));
  const Vec2 point{3.3, 12.7};
  CHECK(near(transform.to_official(transform.to_map(point)), point));
  CHECK(near(transform.to_map(transform.to_official(point)), point));
}

void other_maps_are_present_but_incomplete()
{
  // UL 和神秘地图现在只有 profile，没有点表：选它们会停在第 3 条（没有 home 点）。
  Profile profile;
  std::string error;
  CHECK(!load_maps(std::string(SRC_DIR) + "/config/maps.yaml", "UL", true, profile, error));
  CHECK(error.find("第 3 条") != std::string::npos);
  CHECK(!load_maps(std::string(SRC_DIR) + "/config/maps.yaml", "unofficial_mystery", false, profile, error));
  CHECK(error.find("第 3 条") != std::string::npos);
}

void property_names()
{
  Property property = Property::Home;
  CHECK(property_from_string("enemy_base_gain", property) && property == Property::EnemyBaseGain);
  CHECK(!property_from_string("gain", property));
  CHECK(std::string(to_string(Property::OwnFortressGain)) == "own_fortress_gain");
  CHECK(is_gain(Property::OwnOutpostGain) && !is_gain(Property::Retake));
}
}  // namespace

int main()
{
  uc_tunnel_table_loads();
  uc_rough_table_loads();
  rule_1_and_2();
  rule_3();
  rule_4();
  rule_5();
  rule_6();
  rule_7();
  rule_8();
  similarity_round_trips();
  legacy_inline_classify();
  coverage_grid_and_mirror();
  other_maps_are_present_but_incomplete();
  property_names();
  std::cout << "map config tests passed\n";
}
