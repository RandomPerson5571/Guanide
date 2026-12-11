#pragma once

// Pure single-wall geometry, separated from sensor validity checks and pose application.

#include <cmath>
#include <optional>

namespace guantrain::state::wall_reset {

// Field frame: west x=0, east x=width, south y=0, north y=height.
// theta is radians, zero along +x, positive counterclockwise.
// All lengths must use the same unit (meters for the existing localization).
// Convert PROS distance readings from mm and reject hardware error/no-hit values
// before calling. LemLib headings convert as theta = pi/2 - degrees*pi/180.
enum class Side { front, left, back, right };
enum class Wall { east, north, west, south };
enum class Axis { x, y };

// Dimensions of the corner-origin rectangular field, in the chosen length unit.
struct Field {
   double width;
   double height;
};

struct SensorMount {
   double a; // signed forward offset from robot origin to optical origin
   double b; // signed left offset from robot origin to optical origin
   Side side; // perpendicular beam: front 0, left +pi/2, back pi, right -pi/2
};

// Only one axis can be inferred from a single assigned wall. The other position
// coordinate and heading must come from the caller's existing estimate.
struct CoordinateEstimate {
   Axis axis;
   double coordinate;
};

// Computes a coordinate from the supplied pose and wall range.
// The wall is supplied per reading; it is never fixed by the sensor side.
// clearRay asserts that the return is from that finite wall segment, with no
// intervening obstacle. This cannot be established from range alone. The caller
// must also establish that the hit lies on the wall, using tangential position
// or other knowledge. One reading cannot determine the coordinate along a wall.
// nullopt means invalid input, an unconfirmed wall hit, a nearly parallel beam,
// or a beam pointing away from the assigned wall. Tune minNormalProjection to
// reject grazing incidence (absolute beam projection onto the wall normal).
// The caller decides how to combine/apply estimates; heading is not estimated.
// Example (front -> east):
// auto x = estimate({W, H}, theta, {a_f, b_f, Side::front}, r_f,
//                   Wall::east, true);
inline std::optional<CoordinateEstimate> estimate(
   Field field, double theta, SensorMount mount, double range, Wall wall,
   bool clearRay = false, double minNormalProjection = 1e-6) {
   if (!clearRay || !std::isfinite(field.width) || field.width <= 0 ||
       !std::isfinite(field.height) || field.height <= 0 ||
       !std::isfinite(theta) || !std::isfinite(mount.a) ||
       !std::isfinite(mount.b) || !std::isfinite(range) || range <= 0 ||
       !std::isfinite(minNormalProjection) || minNormalProjection <= 0 ||
       minNormalProjection > 1) {
      return std::nullopt;
   }

   const double c = std::cos(theta);
   const double s = std::sin(theta);
   // Rotate both the sensor translation and its beam with the robot heading.
   const double offsetX = mount.a * c - mount.b * s;
   const double offsetY = mount.a * s + mount.b * c;
   double beamX;
   double beamY;
   switch (mount.side) {
      case Side::front: beamX = c;  beamY = s;  break;
      case Side::left:  beamX = -s; beamY = c;  break;
      case Side::back:  beamX = -c; beamY = -s; break;
      case Side::right: beamX = s;  beamY = -c; break;
      default: return std::nullopt;
   }

   Axis axis;
   double wallCoordinate;
   double offset;
   double projection;
   double outwardSign;
   switch (wall) {
      case Wall::east:
         axis = Axis::x; wallCoordinate = field.width;
         offset = offsetX; projection = beamX; outwardSign = 1; break;
      case Wall::north:
         axis = Axis::y; wallCoordinate = field.height;
         offset = offsetY; projection = beamY; outwardSign = 1; break;
      case Wall::west:
         axis = Axis::x; wallCoordinate = 0;
         offset = offsetX; projection = beamX; outwardSign = -1; break;
      case Wall::south:
         axis = Axis::y; wallCoordinate = 0;
         offset = offsetY; projection = beamY; outwardSign = -1; break;
      default: return std::nullopt;
   }
   if (outwardSign * projection < minNormalProjection) return std::nullopt;

   // wallCoordinate = robotCoordinate + rotatedOffset + range * beamProjection
   // Subtract both the optical-origin displacement and the projected measured
   // range to recover the robot origin, rather than the sensor position.
   const double coordinate = wallCoordinate - offset - range * projection;
   if (!std::isfinite(coordinate)) return std::nullopt;
   return CoordinateEstimate{axis, coordinate};
}

} // namespace guantrain::state::wall_reset
