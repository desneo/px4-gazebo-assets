#include "aisheng_d65/truth_tracking.hh"

#include <algorithm>
#include <cmath>
#include <limits>

namespace aisheng_d65
{
const char *ToString(TrackingBackend backend)
{
  return backend == TrackingBackend::CSRT ? "csrt" : "sim_truth";
}

bool ParseTrackingBackend(const std::string &text, TrackingBackend &backend)
{
  if (text == "sim_truth")
  {
    backend = TrackingBackend::SIM_TRUTH;
    return true;
  }
  if (text == "csrt")
  {
    backend = TrackingBackend::CSRT;
    return true;
  }
  return false;
}

std::optional<TruthProjection> ProjectTruthTarget(
  std::uint64_t entity, const std::string &name, const Vec3 &p,
  int width, int height, double hfov, double nearClip, double farClip)
{
  if (width <= 0 || height <= 0 || !std::isfinite(hfov) || hfov <= 0 ||
      hfov >= M_PI || !std::isfinite(nearClip) || !std::isfinite(farClip) ||
      nearClip <= 0 || farClip <= nearClip || !std::isfinite(p.x) ||
      !std::isfinite(p.y) || !std::isfinite(p.z) || p.x < nearClip ||
      p.x > farClip)
    return std::nullopt;
  const double focal = width / (2.0 * std::tan(hfov / 2.0));
  const double u = width / 2.0 - focal * p.y / p.x;
  const double v = height / 2.0 - focal * p.z / p.x;
  if (!std::isfinite(u) || !std::isfinite(v))
    return std::nullopt;
  return TruthProjection{entity, name, u, v, p.x, std::nullopt};
}

std::optional<TruthProjection> ProjectTruthTargetBounds(
  std::uint64_t entity, const std::string &name, const Vec3 &p,
  const std::array<Vec3, 8> &sensorCorners,
  int width, int height, double hfov, double nearClip, double farClip)
{
  auto base = ProjectTruthTarget(
    entity, name, p, width, height, hfov, nearClip, farClip);
  if (!base)
    return std::nullopt;
  const double focal = width / (2.0 * std::tan(hfov / 2.0));
  double minU = std::numeric_limits<double>::infinity();
  double maxU = -std::numeric_limits<double>::infinity();
  double minV = std::numeric_limits<double>::infinity();
  double maxV = -std::numeric_limits<double>::infinity();
  int validCorners = 0;
  for (const auto &corner : sensorCorners)
  {
    if (!std::isfinite(corner.x) || !std::isfinite(corner.y) ||
        !std::isfinite(corner.z) || corner.x < nearClip)
      continue;
    const double u = width / 2.0 - focal * corner.y / corner.x;
    const double v = height / 2.0 - focal * corner.z / corner.x;
    if (!std::isfinite(u) || !std::isfinite(v))
      continue;
    minU = std::min(minU, u);
    maxU = std::max(maxU, u);
    minV = std::min(minV, v);
    maxV = std::max(maxV, v);
    ++validCorners;
  }
  if (validCorners > 0 && maxU > 0.0 && minU < static_cast<double>(width) &&
      maxV > 0.0 && minV < static_cast<double>(height))
  {
    const double rawLeft = std::clamp(minU, 0.0, static_cast<double>(width));
    const double rawTop = std::clamp(minV, 0.0, static_cast<double>(height));
    const double rawRight = std::clamp(maxU, 0.0, static_cast<double>(width));
    const double rawBottom = std::clamp(maxV, 0.0, static_cast<double>(height));
    base->projected_box = Box{
      rawLeft, rawTop, std::max(0.0, rawRight - rawLeft),
      std::max(0.0, rawBottom - rawTop)};
  }
  return base;
}

std::optional<std::size_t> SelectTruthTarget(
  const std::vector<TruthProjection> &projections, const Box &selection,
  int width, int height)
{
  if (width <= 0 || height <= 0 || selection.w <= 0 || selection.h <= 0)
    return std::nullopt;
  std::optional<std::size_t> selected;
  double best = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < projections.size(); ++i)
  {
    const auto &p = projections[i];
    if (!std::isfinite(p.center_x) || !std::isfinite(p.center_y) ||
        p.center_x < 0 || p.center_x > width ||
        p.center_y < 0 || p.center_y > height ||
        p.center_x < selection.x || p.center_x > selection.x + selection.w ||
        p.center_y < selection.y || p.center_y > selection.y + selection.h)
      continue;
    const double distance = std::hypot(p.center_x - selection.Cx(),
                                       p.center_y - selection.Cy());
    if (distance < best)
    {
      best = distance;
      selected = i;
    }
  }
  return selected;
}

TruthObservation MakeTruthObservation(
  const TruthProjection &projection, const Box &initialBox,
  double initialDepth, int width, int height, std::int64_t frameSeq)
{
  TruthObservation observation;
  observation.status = TruthStatus::INVISIBLE;
  observation.frame_seq = frameSeq;
  if (width <= 0 || height <= 0 ||
      !std::isfinite(projection.depth) || projection.depth <= 0 ||
      !std::isfinite(projection.center_x) || !std::isfinite(projection.center_y))
    return observation;

  // 优先采用目标真实三维包围盒的像素投影，贴合实际机身轮廓并保留最小可见门限。
  if (projection.projected_box)
  {
    if (projection.center_x < 0.0 || projection.center_x > static_cast<double>(width) ||
        projection.center_y < 0.0 || projection.center_y > static_cast<double>(height))
      return observation;
    const Box &raw = *projection.projected_box;
    if (!std::isfinite(raw.x) || !std::isfinite(raw.y) ||
        !std::isfinite(raw.w) || !std::isfinite(raw.h) ||
        raw.w < 0.0 || raw.h < 0.0)
      return observation;
    const double cx = raw.x + raw.w / 2.0;
    const double cy = raw.y + raw.h / 2.0;
    const double boxW = std::max(raw.w + 2.0 * kTruthProjectedBoxPaddingPx, kTruthMinBoxPx);
    const double boxH = std::max(raw.h + 2.0 * kTruthProjectedBoxPaddingPx, kTruthMinBoxPx);
    const double left = std::clamp(cx - boxW / 2.0, 0.0, static_cast<double>(width));
    const double top = std::clamp(cy - boxH / 2.0, 0.0, static_cast<double>(height));
    const double right = std::clamp(cx + boxW / 2.0, 0.0, static_cast<double>(width));
    const double bottom = std::clamp(cy + boxH / 2.0, 0.0, static_cast<double>(height));
    if (right <= left || bottom <= top)
      return observation;
    observation.status = TruthStatus::VISIBLE;
    observation.box = {left, top, right - left, bottom - top};
    observation.center_x = projection.center_x;
    observation.center_y = projection.center_y;
    return observation;
  }

  if (initialBox.w <= 0 || initialBox.h <= 0 ||
      !std::isfinite(initialDepth) || initialDepth <= 0)
    return observation;

  const double scale = initialDepth / projection.depth;
  const double boxWidth = initialBox.w * scale;
  const double boxHeight = initialBox.h * scale;
  if (!std::isfinite(boxWidth) || !std::isfinite(boxHeight) ||
      boxWidth <= 0 || boxHeight <= 0)
    return observation;

  const double rawLeft = std::max(
    0.0, projection.center_x - boxWidth / 2.0);
  const double rawTop = std::max(
    0.0, projection.center_y - boxHeight / 2.0);
  const double rawRight = std::min(
    static_cast<double>(width), projection.center_x + boxWidth / 2.0);
  const double rawBottom = std::min(
    static_cast<double>(height), projection.center_y + boxHeight / 2.0);
  if (rawRight <= rawLeft || rawBottom <= rawTop)
    return observation;

  const double left = std::max(0.0, rawLeft - kTruthBoxPaddingPx);
  const double top = std::max(0.0, rawTop - kTruthBoxPaddingPx);
  const double right = std::min(
    static_cast<double>(width), rawRight + kTruthBoxPaddingPx);
  const double bottom = std::min(
    static_cast<double>(height), rawBottom + kTruthBoxPaddingPx);

  observation.status = TruthStatus::VISIBLE;
  observation.box = {left, top, right - left, bottom - top};
  observation.center_x = projection.center_x;
  observation.center_y = projection.center_y;
  return observation;
}
}
