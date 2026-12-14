#pragma once

#include <cmath>

namespace rescue_control
{
// 2 号套取框的机械限位。其他通道沿用协议范围。
inline bool servoAngleAllowed(int id, double angle_deg)
{
  if (!std::isfinite(angle_deg))
  {
    return false;
  }
  if (id == 2)
  {
    return angle_deg >= 110.0 && angle_deg <= 150.0;
  }
  return id == 1 && angle_deg >= 0.0 && angle_deg <= 270.0;
}
}  // namespace rescue_control
