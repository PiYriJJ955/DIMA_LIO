#pragma once
#include <cmath>

namespace LI2Sup {
inline bool InRelocationSubmap(double x, double y, double centre_x, double centre_y,
                              double radius) {
  return std::isfinite(x) && std::isfinite(y) && std::isfinite(centre_x) &&
         std::isfinite(centre_y) && std::isfinite(radius) && radius > 0.0 &&
         std::hypot(x-centre_x, y-centre_y) <= radius;
}
}  // namespace LI2Sup
