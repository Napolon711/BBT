// BBT 地图库的实现：解析 maps.yaml，并对选中的地图做设计文档 4.2 节的加载检查。
#include "bbt_decide/map_config.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>

#include <yaml-cpp/yaml.h>

namespace bbt_decide
{
namespace
{
// 坐标判断的容差，单位 m。
constexpr double kEps = 1e-9;
constexpr double kPi = 3.14159265358979323846;

// 解析失败：缺字段、类型不对。和“加载检查没过”分开报。
struct ParseError : std::runtime_error
{
  using std::runtime_error::runtime_error;
};

[[noreturn]] void fail(const std::string& where, const std::string& what)
{
  throw ParseError(where + "：" + what);
}

// ---- 读 YAML：缺字段和类型不对都带上位置报错 ----

std::string where_at(const std::string& where, const YAML::Node& node, const std::string& fallback)
{
  try
  {
    const auto mark = node.Mark();
    return where + "（第 " + std::to_string(mark.line + 1) + " 行）";
  }
  catch (const YAML::Exception&)
  {
    return where + "（" + fallback + "）";
  }
}

YAML::Node field(const YAML::Node& parent, const std::string& key, const std::string& where, const std::string& hint)
{
  if (!parent || !parent.IsMap()) fail(where, "应当是一个映射");
  const YAML::Node node = parent[key];
  if (!node) fail(where, "缺少 " + key + (hint.empty() ? "" : "（" + hint + "）"));
  return node;
}

bool as_bool(const YAML::Node& node, const std::string& where)
{
  try { return node.as<bool>(); }
  catch (const YAML::Exception&) { fail(where, "应当是 true 或 false"); }
}

// finite_only=false 时放过 NaN 和无穷：变换里的这类值留给加载检查第 8 条去报。
double as_double(const YAML::Node& node, const std::string& where, bool finite_only = true)
{
  double value = 0.0;
  try { value = node.as<double>(); }
  catch (const YAML::Exception&) { fail(where, "应当是一个数"); }
  if (finite_only && !std::isfinite(value)) fail(where, "应当是有限数");
  return value;
}

std::string as_string(const YAML::Node& node, const std::string& where)
{
  try { return node.as<std::string>(); }
  catch (const YAML::Exception&) { fail(where, "应当是一个名字"); }
}

Vec2 as_vec2(const YAML::Node& node, const std::string& where)
{
  if (!node.IsSequence() || node.size() != 2) fail(where, "应当是 [x, y]");
  return {as_double(node[0], where + " 的 x"), as_double(node[1], where + " 的 y")};
}

std::vector<Vec2> as_polygon(const YAML::Node& node, const std::string& where)
{
  if (!node.IsSequence()) fail(where, "应当是点的列表");
  std::vector<Vec2> polygon;
  for (const auto& vertex : node) polygon.push_back(as_vec2(vertex, where + " 的一个顶点"));
  return polygon;
}

// ---- 解析 profile ----

Similarity parse_transform(const YAML::Node& node, const std::string& where)
{
  Similarity transform;
  transform.present = true;
  transform.scale = as_double(field(node, "scale", where, ""), where + " 的 scale", false);
  transform.rotation_deg = as_double(field(node, "rotation_deg", where, ""), where + " 的 rotation_deg", false);
  const YAML::Node translation = field(node, "translation", where, "");
  if (!translation.IsSequence() || translation.size() != 2) fail(where + " 的 translation", "应当是 [x, y]");
  transform.translation = {as_double(translation[0], where + " 的 translation 的 x", false),
                           as_double(translation[1], where + " 的 translation 的 y", false)};
  return transform;
}

Crossing parse_crossing(const YAML::Node& node, const std::string& where)
{
  Crossing crossing;
  crossing.id = as_string(field(node, "id", where, "洞和起伏通道用名字当 ID"), where + " 的 id");
  const auto corners = as_polygon(field(node, "corners", where, ""), where + " 的 corners");
  if (corners.size() != 4) fail(where + " 的 corners", "应当是四个角");
  std::copy(corners.begin(), corners.end(), crossing.corners.begin());
  crossing.center = as_vec2(field(node, "center", where, ""), where + " 的 center");
  const YAML::Node align = field(node, "align", where, "");
  if (!align.IsSequence() || align.size() != 2) fail(where + " 的 align", "应当是两个对正点");
  for (int k = 0; k < 2; ++k)
  {
    const std::string at = where + " 的 align[" + std::to_string(k) + "]";
    crossing.align[k].p = as_vec2(field(align[k], "p", at, ""), at + " 的 p");
    crossing.align[k].region = as_string(field(align[k], "region", at, ""), at + " 的 region");
  }
  return crossing;
}

PointTable parse_table(const YAML::Node& node, const std::string& where)
{
  PointTable table;
  if (!node || node.IsNull()) return table;
  if (!node.IsMap()) fail(where, "应当是一个映射");
  if (const YAML::Node points = node["points"])
  {
    if (!points.IsSequence()) fail(where + " 的 points", "应当是点的列表");
    for (const auto& item : points)
    {
      const std::string at = where_at(where + " 的一个点", item, "points");
      Point point;
      try { point.id = field(item, "id", at, "").as<int>(); }
      catch (const YAML::Exception&) { fail(at, "id 应当是整数"); }
      if (!property_from_string(as_string(field(item, "property", at, ""), at + " 的 property"), point.property))
        fail(at + " 的 property", "只能是 home、patrol、retake、outpost 或六种增益点名字");
      point.xy = as_vec2(field(item, "xy", at, ""), at + " 的 xy");
      point.region = as_string(field(item, "region", at, ""), at + " 的 region");
      table.points.push_back(point);
    }
  }
  for (const auto& entry : {std::make_pair("tunnels", &table.tunnels), std::make_pair("rough_crossings", &table.rough_crossings)})
  {
    if (const YAML::Node list = node[entry.first])
    {
      if (!list.IsSequence()) fail(where + " 的 " + entry.first, "应当是记录的列表");
      for (const auto& item : list) entry.second->push_back(parse_crossing(item, where_at(where + " 的 " + entry.first, item, entry.first)));
    }
  }
  if (const YAML::Node pairs = node["direct_region_pairs"])
  {
    if (!pairs.IsSequence()) fail(where + " 的 direct_region_pairs", "应当是区域对的列表");
    for (const auto& item : pairs)
    {
      const std::string at = where_at(where + " 的一个 direct_region_pair", item, "direct_region_pairs");
      if (!item.IsSequence() || item.size() != 2) fail(at, "应当是 [区域甲, 区域乙]");
      table.direct_region_pairs.emplace_back(as_string(item[0], at), as_string(item[1], at));
    }
  }
  return table;
}

// 加载 27BT_UC 式区域分区文件：区域名表 + 全覆盖 coverage_layers + 场地尺寸。
// 层多边形以红半模板存放，镜像命中取 mirror_region；按 order 升序 stable_sort。
void load_region_partition(const std::string& path, Profile& profile, const std::string& where)
{
  YAML::Node doc;
  try
  {
    doc = YAML::LoadFile(path);
  }
  catch (const YAML::Exception& e)
  {
    fail(where + " 的 region_partition", std::string("读不了分区文件 ") + path + "：" + e.what());
  }
  if (const YAML::Node fieldnode = doc["field"])
  {
    if (const YAML::Node w = fieldnode["width"]) profile.field_width = as_double(w, where + " 的 field.width");
    if (const YAML::Node h = fieldnode["height"]) profile.field_height = as_double(h, where + " 的 field.height");
  }
  if (profile.field_width <= 0.0 || profile.field_height <= 0.0)
    fail(where + " 的 field", "width 和 height 必须大于 0");
  const YAML::Node regions = doc["regions"];
  if (!regions || !regions.IsSequence() || regions.size() == 0)
    fail(where + " 的 region_partition", "分区文件缺少 regions 名称表");
  for (const auto& item : regions)
  {
    Region region;
    region.name = as_string(field(item, "name", where + " 的分区区域", ""), where + " 的分区区域 name");
    profile.regions.push_back(region);
  }
  const YAML::Node layers = doc["coverage_layers"];
  if (!layers || !layers.IsSequence() || layers.size() == 0)
    fail(where + " 的 region_partition", "分区文件缺少 coverage_layers");
  for (const auto& item : layers)
  {
    const std::string at = where + " 的一个 coverage_layer";
    CoverageLayer layer;
    try { layer.order = field(item, "order", at, "").as<int>(); }
    catch (const YAML::Exception&) { fail(at + " 的 order", "应当是整数"); }
    layer.region = as_string(field(item, "region", at, ""), at + " 的 region");
    layer.mirror_region = as_string(field(item, "mirror_region", at, ""), at + " 的 mirror_region");
    const YAML::Node polygons = field(item, "polygons", at, "");
    if (!polygons.IsSequence() || polygons.size() == 0) fail(at + " 的 polygons", "至少要有一个多边形");
    for (const auto& polygon : polygons) layer.polygons.push_back(as_polygon(polygon, at + " 的一个多边形"));
    profile.coverage_layers.push_back(std::move(layer));
  }
  std::stable_sort(profile.coverage_layers.begin(), profile.coverage_layers.end(),
                   [](const CoverageLayer& a, const CoverageLayer& b) { return a.order < b.order; });
}

Profile parse_profile(const YAML::Node& node, const std::string& name, const std::string& base_dir)
{
  Profile profile;
  profile.name = name;
  const std::string where = "地图 " + name;
  if (!node.IsMap()) fail(where, "应当是一个映射");
  const std::string rule2 = "设计文档 4.2 节第 2 条：开关必须显式写出";

  if (const YAML::Node images = node["images"])
  {
    const auto opt_image = [&](const char* key) -> std::string {
      const YAML::Node item = images[key];
      if (!item || item.IsNull()) return "";
      return as_string(item, where + " 的 images." + key);
    };
    profile.images.official = opt_image("official");
    profile.images.field_map = opt_image("field_map");
    profile.images.mystery = opt_image("mystery");
  }
  if (const YAML::Node calibration = node["calibration"])
  {
    if (!calibration.IsMap()) fail(where + " 的 calibration", "应当是一个映射");
    profile.enable_red_blue_calibration =
        as_bool(field(calibration, "enable_red_blue_calibration", where + " 的 calibration", ""), where + " 的 enable_red_blue_calibration");
    profile.enable_official_to_map_calibration =
        as_bool(field(calibration, "enable_official_to_map_calibration", where + " 的 calibration", ""), where + " 的 enable_official_to_map_calibration");
    if (const YAML::Node transform = calibration["transform"]) profile.transform = parse_transform(transform, where + " 的 transform");
    if (const YAML::Node samples = calibration["tunnel_center_samples"])
    {
      if (!samples.IsSequence()) fail(where + " 的 tunnel_center_samples", "应当是记录的列表");
      for (const auto& item : samples)
      {
        const std::string at = where_at(where + " 的一条标定样本", item, "tunnel_center_samples");
        CalibrationSample sample;
        sample.tunnel = as_string(field(item, "tunnel", at, ""), at + " 的 tunnel");
        sample.official_center = as_vec2(field(item, "official_center_xy", at, ""), at + " 的 official_center_xy");
        sample.field_map_center = as_vec2(field(item, "field_map_center_xy", at, ""), at + " 的 field_map_center_xy");
        profile.tunnel_center_samples.push_back(sample);
      }
    }
  }
  else fail(where, "缺少 calibration");
  const YAML::Node resources = field(node, "resources", where, rule2);
  profile.monitor_ammo = as_bool(field(resources, "monitor_ammo", where + " 的 resources", rule2), where + " 的 monitor_ammo");
  profile.remote_ammo = as_bool(field(resources, "remote_ammo", where + " 的 resources", rule2), where + " 的 remote_ammo");
  profile.enable_outpost = as_bool(field(node, "enable_outpost", where, rule2), where + " 的 enable_outpost");
  if (const YAML::Node outposts = node["outposts"])
  {
    if (!outposts.IsSequence() || outposts.size() != 2)
      fail(where + " 的 outposts", "必须是两个点：[己方阵地前哨, 对方阵地前哨]");
    profile.outposts[0] = as_vec2(outposts[0], where + " 的 outposts[0]");
    profile.outposts[1] = as_vec2(outposts[1], where + " 的 outposts[1]");
    profile.has_outposts = true;
  }
  profile.enable_base_gain = as_bool(field(node, "enable_base_gain", where, rule2), where + " 的 enable_base_gain");
  profile.enable_fortress_gain = as_bool(field(node, "enable_fortress_gain", where, rule2), where + " 的 enable_fortress_gain");

  if (const YAML::Node partition = node["region_partition"])
  {
    const std::string rel = as_string(partition, where + " 的 region_partition");
    const std::string path = base_dir.empty() ? rel : (std::filesystem::path(base_dir) / rel).string();
    load_region_partition(path, profile, where);
  }
  else if (const YAML::Node regions = node["regions"])
  {
    if (!regions.IsSequence()) fail(where + " 的 regions", "应当是区域的列表");
    for (const auto& item : regions)
    {
      const std::string at = where_at(where + " 的一个区域", item, "regions");
      Region region;
      region.name = as_string(field(item, "name", at, ""), at + " 的 name");
      const YAML::Node polygons = field(item, "polygons", at, "");
      if (!polygons.IsSequence() || polygons.size() == 0) fail(at + " 的 polygons", "至少要有一个多边形");
      for (const auto& polygon : polygons) region.polygons.push_back(as_polygon(polygon, at + " 的一个多边形"));
      profile.regions.push_back(region);
    }
  }
  if (const YAML::Node tables = node["point_tables"])
  {
    profile.tables[0] = parse_table(tables["enable_tunnel_false"], where + " 的 enable_tunnel_false");
    profile.tables[1] = parse_table(tables["enable_tunnel_true"], where + " 的 enable_tunnel_true");
  }
  return profile;
}

// ---- 平面几何 ----

double orient(Vec2 a, Vec2 b, Vec2 c)
{
  return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

// 点在不在一条边上。容差随边长放大，保持约 1e-9 m 的距离精度。
bool on_segment(Vec2 p, Vec2 a, Vec2 b)
{
  const double length = std::max(1.0, std::hypot(b.x - a.x, b.y - a.y));
  if (std::abs(orient(a, b, p)) > kEps * length) return false;
  return std::min(a.x, b.x) - kEps <= p.x && p.x <= std::max(a.x, b.x) + kEps &&
         std::min(a.y, b.y) - kEps <= p.y && p.y <= std::max(a.y, b.y) + kEps;
}

bool on_boundary(const std::vector<Vec2>& polygon, Vec2 p)
{
  const int n = static_cast<int>(polygon.size());
  for (int i = 0; i < n; ++i)
    if (on_segment(p, polygon[i], polygon[(i + 1) % n])) return true;
  return false;
}

// 奇偶射线法。点在边上时也算在内。
bool contains(const std::vector<Vec2>& polygon, Vec2 p)
{
  if (on_boundary(polygon, p)) return true;
  bool inside = false;
  const int n = static_cast<int>(polygon.size());
  for (int i = 0, j = n - 1; i < n; j = i++)
  {
    const Vec2 a = polygon[i], b = polygon[j];
    if ((a.y > p.y) != (b.y > p.y) && p.x < b.x + (p.y - b.y) * (a.x - b.x) / (a.y - b.y)) inside = !inside;
  }
  return inside;
}

// 严格在多边形内部：不在边上。
bool strictly_inside(const std::vector<Vec2>& polygon, Vec2 p)
{
  return contains(polygon, p) && !on_boundary(polygon, p);
}

// 两条线段是否在内部单点相交（共线重叠、端点相触都不算）。
bool properly_crosses(Vec2 a, Vec2 b, Vec2 c, Vec2 d)
{
  const double k1 = kEps * std::max(1.0, std::hypot(b.x - a.x, b.y - a.y));
  const double k2 = kEps * std::max(1.0, std::hypot(d.x - c.x, d.y - c.y));
  const double o1 = orient(a, b, c), o2 = orient(a, b, d), o3 = orient(c, d, a), o4 = orient(c, d, b);
  return ((o1 > k1 && o2 < -k1) || (o1 < -k1 && o2 > k1)) && ((o3 > k2 && o4 < -k2) || (o3 < -k2 && o4 > k2));
}

double area(const std::vector<Vec2>& polygon)
{
  double sum = 0.0;
  const int n = static_cast<int>(polygon.size());
  for (int i = 0; i < n; ++i)
  {
    const Vec2 a = polygon[i], b = polygon[(i + 1) % n];
    sum += a.x * b.y - b.x * a.y;
  }
  return std::abs(sum) / 2.0;
}

struct Box
{
  double x0, y0, x1, y1;
};

Box box(const std::vector<Vec2>& polygon)
{
  Box b{polygon.front().x, polygon.front().y, polygon.front().x, polygon.front().y};
  for (const auto& v : polygon)
  {
    b.x0 = std::min(b.x0, v.x); b.y0 = std::min(b.y0, v.y);
    b.x1 = std::max(b.x1, v.x); b.y1 = std::max(b.y1, v.y);
  }
  return b;
}

std::optional<Vec2> find_interior_point(const std::vector<Vec2>& polygon)
{
  const int n = static_cast<int>(polygon.size());
  for (int i = 0; i < n; ++i)
  {
    const Vec2 prev = polygon[(i + n - 1) % n];
    const Vec2 curr = polygon[i];
    const Vec2 next = polygon[(i + 1) % n];
    const Vec2 c{(prev.x + curr.x + next.x) / 3.0, (prev.y + curr.y + next.y) / 3.0};
    if (strictly_inside(polygon, c)) return c;
  }
  return std::nullopt;
}

// 两个多边形的内部有没有重叠。贴着边、共用顶点不算。
bool interiors_overlap(const std::vector<Vec2>& a, const std::vector<Vec2>& b)
{
  const Box ba = box(a), bb = box(b);
  if (ba.x1 < bb.x0 || bb.x1 < ba.x0 || ba.y1 < bb.y0 || bb.y1 < ba.y0) return false;
  for (const auto& v : a)
    if (strictly_inside(b, v)) return true;
  for (const auto& v : b)
    if (strictly_inside(a, v)) return true;
  const int na = static_cast<int>(a.size()), nb = static_cast<int>(b.size());
  for (int i = 0; i < na; ++i)
  {
    const Vec2 mid{(a[i].x + a[(i + 1) % na].x) * 0.5, (a[i].y + a[(i + 1) % na].y) * 0.5};
    if (strictly_inside(b, mid)) return true;
  }
  for (int j = 0; j < nb; ++j)
  {
    const Vec2 mid{(b[j].x + b[(j + 1) % nb].x) * 0.5, (b[j].y + b[(j + 1) % nb].y) * 0.5};
    if (strictly_inside(a, mid)) return true;
  }
  for (int i = 0; i < na; ++i)
    for (int j = 0; j < nb; ++j)
      if (properly_crosses(a[i], a[(i + 1) % na], b[j], b[(j + 1) % nb])) return true;
  if (const auto pa = find_interior_point(a); pa && strictly_inside(b, *pa)) return true;
  if (const auto pb = find_interior_point(b); pb && strictly_inside(a, *pb)) return true;
  return false;
}

// 多边形自己有没有交叉：不相邻的两条边在内部相交。
bool self_intersects(const std::vector<Vec2>& polygon)
{
  const int n = static_cast<int>(polygon.size());
  for (int i = 0; i < n; ++i)
    for (int j = i + 1; j < n; ++j)
    {
      const bool adjacent = j == i + 1 || (i == 0 && j == n - 1);
      if (!adjacent && properly_crosses(polygon[i], polygon[(i + 1) % n], polygon[j], polygon[(j + 1) % n])) return true;
    }
  return false;
}

bool has_crossing(const std::vector<Crossing>& crossings, const std::string& id)
{
  return std::any_of(crossings.begin(), crossings.end(), [&](const Crossing& c) { return c.id == id; });
}

std::string name_of(const Crossing& crossing)
{
  return "通道 " + crossing.id;
}
}  // namespace

const char* to_string(Property property)
{
  switch (property)
  {
    case Property::Home: return "home";
    case Property::Patrol: return "patrol";
    case Property::Retake: return "retake";
    case Property::Outpost: return "outpost";
    case Property::OwnOutpostGain: return "own_outpost_gain";
    case Property::EnemyOutpostGain: return "enemy_outpost_gain";
    case Property::OwnFortressGain: return "own_fortress_gain";
    case Property::EnemyFortressGain: return "enemy_fortress_gain";
    case Property::OwnBaseGain: return "own_base_gain";
    case Property::EnemyBaseGain: return "enemy_base_gain";
  }
  return "patrol";
}

bool property_from_string(const std::string& text, Property& property)
{
  static const std::pair<const char*, Property> names[] = {
      {"home", Property::Home}, {"patrol", Property::Patrol}, {"retake", Property::Retake}, {"outpost", Property::Outpost},
      {"own_outpost_gain", Property::OwnOutpostGain}, {"enemy_outpost_gain", Property::EnemyOutpostGain},
      {"own_fortress_gain", Property::OwnFortressGain}, {"enemy_fortress_gain", Property::EnemyFortressGain},
      {"own_base_gain", Property::OwnBaseGain}, {"enemy_base_gain", Property::EnemyBaseGain}};
  for (const auto& entry : names)
    if (text == entry.first)
    {
      property = entry.second;
      return true;
    }
  return false;
}

bool is_gain(Property property)
{
  return property != Property::Home && property != Property::Patrol && property != Property::Retake &&
         property != Property::Outpost;
}

bool Similarity::valid() const
{
  return present && std::isfinite(scale) && scale > 0.0 && std::isfinite(rotation_deg) &&
         std::isfinite(translation.x) && std::isfinite(translation.y);
}

Vec2 Similarity::to_map(Vec2 official) const
{
  const double theta = -rotation_deg * kPi / 180.0, c = std::cos(theta), s = std::sin(theta);
  const double x = (official.x - translation.x) / scale;
  const double y = (official.y - translation.y) / scale;
  return {c * x - s * y, s * x + c * y};
}

Vec2 Similarity::to_official(Vec2 map) const
{
  const double theta = rotation_deg * kPi / 180.0, c = std::cos(theta), s = std::sin(theta);
  return {scale * (c * map.x - s * map.y) + translation.x,
          scale * (s * map.x + c * map.y) + translation.y};
}

const PointTable& table(const Profile& profile, bool enable_tunnel)
{
  return profile.tables[enable_tunnel ? 1 : 0];
}

int region_index(const Profile& profile, const std::string& name)
{
  for (size_t k = 0; k < profile.regions.size(); ++k)
    if (profile.regions[k].name == name) return static_cast<int>(k);
  return -1;
}

// 与 27BT_UC navigation_core 的 inside() 一致的奇偶射线法（压边结果不保证）。
bool layer_inside(const std::vector<Vec2>& poly, Vec2 p)
{
  bool in = false;
  for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++)
  {
    const Vec2& a = poly[i];
    const Vec2& b = poly[j];
    if (((a.y > p.y) != (b.y > p.y)) &&
        (p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x))
      in = !in;
  }
  return in;
}

int classify(const Profile& profile, Vec2 point)
{
  if (!profile.coverage_layers.empty())
  {
    int found = -1;
    const Vec2 mirrored{profile.field_width - point.x, profile.field_height - point.y};
    for (const auto& layer : profile.coverage_layers)
    {
      const int region = region_index(profile, layer.region);
      const int mirror = region_index(profile, layer.mirror_region);
      for (const auto& polygon : layer.polygons)
      {
        if (layer_inside(polygon, point)) found = region;
        if (layer_inside(polygon, mirrored)) found = mirror;
      }
    }
    return found;
  }
  int found = -1;
  for (size_t k = 0; k < profile.regions.size(); ++k)
  {
    bool inside = false;
    for (const auto& polygon : profile.regions[k].polygons)
      if (contains(polygon, point))
      {
        inside = true;
        break;
      }
    if (!inside) continue;
    if (found >= 0) return -1;  // 两个区域的公共边
    found = static_cast<int>(k);
  }
  return found;
}

const Point* find_point(const PointTable& table, int id)
{
  const auto it = std::find_if(table.points.begin(), table.points.end(), [id](const Point& p) { return p.id == id; });
  return it == table.points.end() ? nullptr : &*it;
}

std::vector<const Point*> points_with_property(const PointTable& table, Property property)
{
  std::vector<const Point*> found;
  for (const auto& point : table.points)
    if (point.property == property) found.push_back(&point);
  return found;
}

bool validate_profile(const Profile& profile, bool enable_tunnel, std::string& error)
{
  error.clear();
  const PointTable& selected = table(profile, enable_tunnel);
  const auto reject = [&](int rule, const std::string& what) {
    error = "地图 " + profile.name + (enable_tunnel ? " 的过洞表" : " 的不过洞表") + "没通过加载检查第 " +
            std::to_string(rule) + " 条：" + what;
    return false;
  };

  // 第 2 条：开关是否显式写在解析时已经保证；这里确认变换样本等其余项。
  // 第 3 条：恰好一个 home 点，ID 不重复。（property 的取值在解析时检查。）
  {
    size_t homes = 0;
    std::set<int> ids;
    for (const auto& point : selected.points)
    {
      if (point.property == Property::Home) ++homes;
      if (!ids.insert(point.id).second) return reject(3, "点 ID " + std::to_string(point.id) + " 重复");
    }
    if (homes != 1) return reject(3, "应当恰好一个 home 点，现在有 " + std::to_string(homes) + " 个");
  }

  // 第 4 条：区域几何合法；每个点落在自己写的 region 里。
  {
    std::set<std::string> names;
    for (const auto& region : profile.regions)
      if (!names.insert(region.name).second) return reject(4, "区域名 " + region.name + " 重复");

    if (profile.coverage_layers.empty())
    {
      for (const auto& region : profile.regions)
        for (const auto& polygon : region.polygons)
        {
          if (polygon.size() < 3) return reject(4, "区域 " + region.name + " 有多边形少于 3 个顶点");
          if (area(polygon) <= kEps) return reject(4, "区域 " + region.name + " 有面积为 0 的多边形");
          if (self_intersects(polygon)) return reject(4, "区域 " + region.name + " 有多边形自己交叉");
        }
      for (size_t a = 0; a < profile.regions.size(); ++a)
        for (size_t b = a + 1; b < profile.regions.size(); ++b)
          for (const auto& pa : profile.regions[a].polygons)
            for (const auto& pb : profile.regions[b].polygons)
              if (interiors_overlap(pa, pb))
                return reject(4, "区域 " + profile.regions[a].name + " 和 " + profile.regions[b].name + " 的多边形重叠");
    }
    else
    {
      // 全覆盖分层：层按设计相互重叠（后层覆盖前层），不查互斥；只查层多边形合法与区域名存在。
      for (const auto& layer : profile.coverage_layers)
      {
        if (region_index(profile, layer.region) < 0) return reject(4, "层 region " + layer.region + " 不存在");
        if (region_index(profile, layer.mirror_region) < 0)
          return reject(4, "层 mirror_region " + layer.mirror_region + " 不存在");
        for (const auto& polygon : layer.polygons)
        {
          if (polygon.size() < 3) return reject(4, "层 " + layer.region + " 有多边形少于 3 个顶点");
          if (area(polygon) <= kEps) return reject(4, "层 " + layer.region + " 有面积为 0 的多边形");
          if (self_intersects(polygon)) return reject(4, "层 " + layer.region + " 有多边形自己交叉");
        }
      }
    }
    for (const auto& point : selected.points)
    {
      const int index = region_index(profile, point.region);
      if (index < 0) return reject(4, "点 " + std::to_string(point.id) + " 写的 region " + point.region + " 不存在");
      if (classify(profile, point.xy) != index)
        return reject(4, "点 " + std::to_string(point.id) + " 不在它写的 region " + point.region + " 里");
    }
  }

  // 第 5 条：洞、起伏通道 id 非空且不重复，两侧的 region 存在且不同；直接跨区里的 region 存在。
  for (const auto& crossings : {&selected.tunnels, &selected.rough_crossings})
  {
    std::set<std::string> crossing_ids;
    for (const auto& crossing : *crossings)
    {
      if (crossing.id.empty()) return reject(5, "通道 id 不能为空");
      const std::string name = name_of(crossing);
      if (!crossing_ids.insert(crossing.id).second) return reject(5, name + " 的 id 重复");
      const int first = region_index(profile, crossing.align[0].region);
      const int second = region_index(profile, crossing.align[1].region);
      if (first < 0) return reject(5, name + " 第一个对正点的 region " + crossing.align[0].region + " 不存在");
      if (second < 0) return reject(5, name + " 第二个对正点的 region " + crossing.align[1].region + " 不存在");
      if (first == second) return reject(5, name + " 两侧是同一个区域 " + crossing.align[0].region);
    }
  }
  for (const auto& pair : selected.direct_region_pairs)
  {
    if (region_index(profile, pair.first) < 0) return reject(5, "直接跨区里的区域 " + pair.first + " 不存在");
    if (region_index(profile, pair.second) < 0) return reject(5, "直接跨区里的区域 " + pair.second + " 不存在");
  }

  // 第 6 条：前哨开关管 retake、outpost 和前哨增益点；基地、堡垒增益点各由自己的开关管。
  {
    const auto count = [&](Property property) { return points_with_property(selected, property).size(); };
    const size_t outpost_points = count(Property::Retake) + count(Property::Outpost) +
                                  count(Property::OwnOutpostGain) + count(Property::EnemyOutpostGain);
    if (profile.enable_outpost)
    {
      if (count(Property::Retake) == 0) return reject(6, "前哨开关开着，表里没有 retake 点");
      if (count(Property::Outpost) == 0) return reject(6, "前哨开关开着，表里没有 outpost 点");
      if (!profile.has_outposts) return reject(6, "前哨开关开着，但没有配置 outposts 前哨坐标");
      for (const Vec2& p : profile.outposts)
        if (!std::isfinite(p.x) || !std::isfinite(p.y)) return reject(6, "outposts 前哨坐标不是有限数");
    }
    else if (outpost_points > 0) return reject(6, "前哨开关关着，表里却有 retake、outpost 或前哨增益点");
    const size_t base_points = count(Property::OwnBaseGain) + count(Property::EnemyBaseGain);
    const size_t fortress_points = count(Property::OwnFortressGain) + count(Property::EnemyFortressGain);
    if (!profile.enable_base_gain && base_points > 0) return reject(6, "基地增益点开关关着，表里却有基地增益点");
    if (!profile.enable_fortress_gain && fortress_points > 0) return reject(6, "堡垒增益点开关关着，表里却有堡垒增益点");
  }

  // 第 7 条：洞和起伏只能有一种。
  if (enable_tunnel && !selected.rough_crossings.empty()) return reject(7, "过洞表里不该有起伏通道");
  if (!enable_tunnel && !selected.tunnels.empty()) return reject(7, "不过洞表里不该有洞");

  // 第 8 条：标定样本可以不填，填了就 2 到 6 条、洞名在过洞表里存在；开着官方图标定时必须有合法的变换。
  {
    const size_t samples = profile.tunnel_center_samples.size();
    if (samples == 1) return reject(8, "标定样本只有 1 条，要 2 到 6 条");
    if (samples > 6) return reject(8, "标定样本有 " + std::to_string(samples) + " 条，最多 6 条");
    for (const auto& sample : profile.tunnel_center_samples)
      if (!has_crossing(profile.tables[1].tunnels, sample.tunnel))
        return reject(8, "标定样本的洞 " + sample.tunnel + " 不在过洞表里");
    if (profile.enable_official_to_map_calibration && !profile.transform.valid())
      return reject(8, "开着官方图到 map 的标定，却缺少合法的 transform");
  }
  return true;
}

bool load_maps(const std::string& path, const std::string& map_type, bool enable_tunnel,
               Profile& profile, std::string& error)
{
  error.clear();
  try
  {
    const YAML::Node root = YAML::LoadFile(path);
    const YAML::Node maps = field(root, "maps", "文件根", "");
    const YAML::Node node = maps[map_type];
    if (!node)
    {
      error = "没通过加载检查第 1 条：maps.yaml 里没有地图 " + map_type +
              "（map_type 只能是 UC、UL、unofficial_mystery）";
      return false;
    }
    const std::string base_dir = std::filesystem::path(path).parent_path().string();
    Profile parsed = parse_profile(node, map_type, base_dir);
    if (!validate_profile(parsed, enable_tunnel, error)) return false;
    profile = std::move(parsed);
    return true;
  }
  catch (const YAML::Exception& e)
  {
    error = std::string("maps.yaml 读不了：") + e.what();
  }
  catch (const ParseError& e)
  {
    error = std::string("maps.yaml 读不了：") + e.what();
  }
  return false;
}
}  // namespace bbt_decide
