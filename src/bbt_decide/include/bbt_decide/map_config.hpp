// BBT 地图库：加载 maps.yaml，按 map_type + enable_tunnel 选出一张点表，做加载检查。
//
// 只管数据：不含决策或路由逻辑，不依赖 ROS，也不做任何和阵营有关的变换
// （红蓝转换仅由 A 对裁判/操作手坐标执行；B 与地图库均不接收阵营、不做红蓝镜像，红蓝两局共用同一份 map 标定）。
// 数据结构和加载检查见 docs/decision-logic.md 第 4 节、4.2 节。
#pragma once

#include <array>
#include <string>
#include <utility>
#include <vector>

namespace bbt_decide
{

struct Vec2
{
  double x = 0.0;
  double y = 0.0;
};

// 点的用途。own / enemy 只指增益点在哪一侧，能不能用看那处阵地是不是由我方完全控制。
enum class Property
{
  Home,
  Patrol,
  Retake,
  Outpost,
  OwnOutpostGain,
  EnemyOutpostGain,
  OwnFortressGain,
  EnemyFortressGain,
  OwnBaseGain,
  EnemyBaseGain,
};

const char* to_string(Property property);
// 文本不认识时返回 false。
bool property_from_string(const std::string& text, Property& property);
bool is_gain(Property property);

struct Point
{
  int id = 0;
  Property property = Property::Patrol;
  Vec2 xy;
  std::string region;
};

struct AlignPoint
{
  Vec2 p;
  std::string region;
};

// 洞和起伏通道共用这一种记录：名字当 ID，对正点各带所在区域。
struct Crossing
{
  std::string id;
  std::array<Vec2, 4> corners;
  Vec2 center;
  std::array<AlignPoint, 2> align;
};

using RegionPair = std::pair<std::string, std::string>;

struct PointTable
{
  std::vector<Point> points;              // 书写顺序就是巡逻顺序
  std::vector<Crossing> tunnels;          // 只有过洞表才有
  std::vector<Crossing> rough_crossings;  // 只有不过洞表才有
  std::vector<RegionPair> direct_region_pairs;
};

struct Region
{
  std::string name;
  std::vector<std::vector<Vec2>> polygons;
};

// 全覆盖分层判区（对齐 27BT_UC 的 rmuc2027-region-partition）：按 order 升序匹配，
// 后命中的层覆盖先命中的；每层同时测原多边形与镜像多边形（p -> (W-x, H-y)），
// 镜像命中取 mirror_region。层多边形以红半模板存放，场内任意点得到唯一区域。
struct CoverageLayer
{
  int order = 0;
  std::string region;
  std::string mirror_region;
  std::vector<std::vector<Vec2>> polygons;
};

struct Images
{
  std::string official;
  std::string field_map;
  std::string mystery;
};

struct CalibrationSample
{
  std::string tunnel;
  Vec2 official_center;
  Vec2 field_map_center;
};

// Nav2 map 坐标和官方图（decision）坐标之间的相似变换（与 27BT_UC 同方向）：
//   p_official = scale * R(rotation_deg) * p_map + translation
struct Similarity
{
  bool present = false;   // profile 里有没有写 transform
  double scale = 1.0;
  double rotation_deg = 0.0;
  Vec2 translation;
  // 写了，而且缩放、旋转角、平移都是有限数，缩放大于 0。
  bool valid() const;
  Vec2 to_map(Vec2 official) const;
  Vec2 to_official(Vec2 map) const;
};

// 地图 profile：两张点表共用的东西。
struct Profile
{
  std::string name;
  Images images;
  bool enable_red_blue_calibration = false;        // 控制 A 是否按 UC 28x15 对场地坐标（含操作手与队友/敌方位置）做红蓝转换
  bool enable_official_to_map_calibration = false;
  Similarity transform;                            // 离线标定工具解出的；没做实地标定时是不变换
  std::vector<CalibrationSample> tunnel_center_samples;
  bool monitor_ammo = false;                       // 回家锁存看不看弹量
  bool remote_ammo = false;                        // 远程换弹
  bool enable_outpost = false;                     // 前哨任务和前哨增益点补给
  // 前哨站本体坐标：[己方阵地前哨, 对方阵地前哨]，与点表同一坐标系（官方/决策系）
  std::array<Vec2, 2> outposts{};
  bool has_outposts = false;
  bool enable_base_gain = false;
  bool enable_fortress_gain = false;
  std::vector<Region> regions;
  // 非空时 classify 走全覆盖分层模型（27BT_UC 对齐）；为空时退回按区域多边形的旧模型。
  std::vector<CoverageLayer> coverage_layers;
  double field_width = 28.0;                       // 镜像变换 p -> (W-x, H-y) 用
  double field_height = 15.0;
  std::array<PointTable, 2> tables;                // [false] 不过洞表，[true] 过洞表
};

// 加载 maps.yaml 并检查选中的地图和点表（设计文档 4.2 节的 8 条）。出错时 error 是说明，返回 false。
// 只检查被选中的地图；其余地图只要能解析就行。
bool load_maps(const std::string& path, const std::string& map_type, bool enable_tunnel,
               Profile& profile, std::string& error);

// 对已经解析好的 profile 做第 2 到 8 条检查，给测试和“同一份文件选另一张表”用。
bool validate_profile(const Profile& profile, bool enable_tunnel, std::string& error);

const PointTable& table(const Profile& profile, bool enable_tunnel);

// 点属于哪个区域：返回 profile.regions 的下标。
// 有 coverage_layers 时按 27BT_UC 全覆盖分层语义（后层覆盖前层 + 镜像），场内任意点唯一区域；
// 否则按区域多边形，落在所有区域之外或两个区域公共边上时返回 -1。
int classify(const Profile& profile, Vec2 point);
// 没有这个区域时返回 -1。
int region_index(const Profile& profile, const std::string& name);
const Point* find_point(const PointTable& table, int id);
// 按点表书写顺序返回某种用途的全部点。
std::vector<const Point*> points_with_property(const PointTable& table, Property property);

}  // namespace bbt_decide
