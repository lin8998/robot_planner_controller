#ifndef COSTMAP_2D__COST_VALUES_HPP_
#define COSTMAP_2D__COST_VALUES_HPP_

namespace costmap_2d
{

static constexpr unsigned char NO_INFORMATION = 255;
static constexpr unsigned char LETHAL_OBSTACLE = 254;
static constexpr unsigned char INSCRIBED_INFLATED_OBSTACLE = 253;
static constexpr unsigned char MAX_NON_OBSTACLE = 252;
static constexpr unsigned char FREE_SPACE = 0;

}  // namespace costmap_2d

#endif  // COSTMAP_2D__COST_VALUES_HPP_
