#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <future>
#include "costmap_2d/costmap_layer.hpp"
#include "costmap_2d/costmap_2d_ros.hpp"
#include "costmap_2d/static_layer.hpp"
#include "costmap_2d/obstacle_layer.hpp"
#include "costmap_2d/inflation_layer.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_costmap_2d/inflation_layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav2_util/lifecycle_node.hpp"

using namespace costmap_2d;

class StaticProbe : public StaticLayer
{
public:
  using StaticLayer::mapCallback;
  using StaticLayer::incomingUpdate;
  using StaticLayer::interpretValue;
};

class ObstacleProbe : public ObstacleLayer
{
public:
  using ObstacleLayer::laserScanReadyCallback;
  /**
   * 功能：测试辅助：用合成点云替换观测缓存，并设置为新鲜观测。
   * 形参：points：[输入] 合成观测点的平面坐标，位于 map，单位 m。
   *       ox：[输入] 原点 x，单位 m；observe 中表示雷达原点。
   *       oy：[输入] 原点 y，单位 m；observe 中表示雷达原点。
   * 返回值：无（void）。
   */
  void observe(
    const std::vector<std::pair<float, float>> & points,
    double ox = 0.0, double oy = 0.0)
  {
    Observation obs;
    obs.cloud = std::make_shared<sensor_msgs::msg::PointCloud2>();
    obs.cloud->header.frame_id = "map";
    obs.cloud->header.stamp = node_->now();
    sensor_msgs::PointCloud2Modifier modifier(*obs.cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> x(*obs.cloud, "x"), y(*obs.cloud, "y"), z(
      *obs.cloud,
      "z");
    for (const auto & p : points) {*x = p.first; *y = p.second; *z = 0.1; ++x; ++y; ++z;}
    obs.origin.x = ox; obs.origin.y = oy; obs.origin.z = 0.1;
    obs.received = node_->now();
    observations_.clear();
    observations_.push_back(obs);
    last_scan_received_ = node_->now();
  }
  /**
   * 功能：测试辅助：仅清除观测队列，不删除本层障碍历史。
   * 形参：无。
   * 返回值：无（void）。
   */
  void forgetObservations() {observations_.clear();}
  /**
   * 功能：测试辅助：将最后接收时间拨到一秒前，模拟观测超时。
   * 形参：无。
   * 返回值：无（void）。
   */
  void expireUpdate()
  {
    last_scan_received_ = node_->now() - rclcpp::Duration::from_seconds(1.0);
  }
};

class BoundsProbe : public CostmapLayer
{
public:
  /**
   * 功能：测试桩的空 reset，不修改测试栅格。
   * 形参：无。
   * 返回值：无（void）。
   */
  void reset() override {}
  /**
   * 功能：查询本层是否支持区域清除历史栅格。
   * 形参：无。
   * 返回值：可清除返回 true，否则返回 false。
   */
  bool isClearable() const override {return true;}
  /**
   * 功能：测试辅助：匹配 master 尺寸并将本层设为 current。
   * 形参：无。
   * 返回值：无（void）；由 initialize 调用。
   */
  void onInitialize() override {matchSize(); current_ = true;}
  /**
   * 功能：测试辅助：仅上报固定点 (0.15,0.15)，验证局部更新范围。
   * 形参：第 1 个未命名 double：兼容图层接口的机器人位姿分量，本实现不使用。
   *       第 2 个未命名 double：兼容图层接口的机器人位姿分量，本实现不使用。
   *       第 3 个未命名 double：兼容图层接口的机器人位姿分量，本实现不使用。
   *       x0：[输入/输出] 世界坐标更新矩形边界，单位 m。
   *       y0：[输入/输出] 世界坐标更新矩形边界，单位 m。
   *       xn：[输入/输出] 世界坐标更新矩形边界，单位 m。
   *       yn：[输入/输出] 世界坐标更新矩形边界，单位 m。
   * 返回值：无（void）；通过 bounds 指针返回范围。
   */
  void updateBounds(
    double, double, double, double * x0, double * y0, double * xn,
    double * yn) override
  {touch(0.15, 0.15, x0, y0, xn, yn);}
  /**
   * 功能：测试辅助：记录更新面积并将测试层完全覆盖到 master。
   * 形参：m：[输入/输出] 待写入的合成主地图；调用者负责持有地图更新锁。
   *       x0：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   *       y0：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   *       xn：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   *       yn：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   * 返回值：无（void）。
   */
  void updateCosts(Costmap2D & m, int x0, int y0, int xn, int yn) override
  {
    area = (xn - x0) * (yn - y0);
    updateWithTrueOverwrite(m, x0, y0, xn, yn);
  }
  int area = 0;
};

class LayersTest : public ::testing::Test
{
protected:
  /**
   * 功能：在测试套件执行前初始化一次 ROS 上下文。
   * 形参：无。
   * 返回值：无（void）。
   */
  static void SetUpTestSuite() {int argc = 0; rclcpp::init(argc, nullptr);}
  /**
   * 功能：在测试套件完成后关闭 ROS 上下文。
   * 形参：无。
   * 返回值：无（void）。
   */
  static void TearDownTestSuite() {rclcpp::shutdown();}
  /**
   * 功能：为每项测试新建节点和可同步注入变换的 TF Buffer。
   * 形参：无。
   * 返回值：无（void）。
   */
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("layer_unit_test");
    tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    // Tests inject all required transforms synchronously; LaserProjection uses
    // the Buffer timeout API, which requires this flag even for cached TF.
    tf->setUsingDedicatedThread(true);
  }
  template<class T>
  /**
   * 功能：测试辅助：创建模板指定的图层并挂接到测试地图。
   * 形参：map：[输入/输出] 待挂接测试图层的容器。
   *       name：[输入] 节点或图层实例名，用于 ROS 命名与参数前缀。
   * 返回值：新图层的 std::shared_ptr<T>。
   */
  std::shared_ptr<T> add(LayeredCostmap & map, const std::string & name)
  {
    auto layer = std::make_shared<T>();
    layer->initialize(&map, name, tf, node.get());
    map.addPlugin(layer);
    return layer;
  }
  /**
   * 功能：测试辅助：构造 map 坐标系下的空闲正方形静态地图消息。
   * 形参：size：[输入] 测试地图每条边的栅格数。
   * 返回值：OccupancyGrid 共享指针，分辨率 0.1 m。
   */
  nav_msgs::msg::OccupancyGrid::SharedPtr mapMessage(int size = 20)
  {
    auto msg = std::make_shared<nav_msgs::msg::OccupancyGrid>();
    msg->header.frame_id = "map";
    msg->info.width = size; msg->info.height = size; msg->info.resolution = 0.1;
    msg->info.origin.orientation.w = 1.0;
    msg->data.assign(size * size, 0);
    return msg;
  }
  /**
   * 功能：测试辅助：先断言世界坐标落在地图内，再读取对应代价。
   * 形参：map：[输入] 测试用地图。
   *       x：[输入] 本地图坐标系中的位置，单位 m。
   *       y：[输入] 本地图坐标系中的位置，单位 m。
   * 返回值：对应栅格的 unsigned char 代价。
   */
  unsigned char at(const Costmap2D & map, double x, double y)
  {
    unsigned int mx, my;
    EXPECT_TRUE(map.worldToMap(x, y, mx, my));
    return map.getCost(mx, my);
  }
  std::shared_ptr<rclcpp::Node> node;
  std::shared_ptr<tf2_ros::Buffer> tf;
};

/**
 * 功能：验证滚动保留重叠区域、新区域初始化及大位移重置。
 * 形参：无（TEST/TEST_F 的套件名和用例名为注册宏参数，不是运行时形参）。
 * 返回值：无（void）；测试结果通过 GoogleTest 断言报告。
 */
TEST(Grid, RollingPreservesOverlapAndInitializesNewCells)
{
  Costmap2D grid(5, 5, 0.1, 0.0, 0.0, NO_INFORMATION);
  grid.setCost(2, 2, LETHAL_OBSTACLE);
  grid.updateOrigin(0.11, 0.0);
  EXPECT_NEAR(grid.getOriginX(), 0.1, 1e-9);
  EXPECT_EQ(grid.getCost(1, 2), LETHAL_OBSTACLE);
  EXPECT_EQ(grid.getCost(4, 2), NO_INFORMATION);
  grid.updateOrigin(-0.11, -0.11);
  EXPECT_EQ(grid.getCost(3, 3), LETHAL_OBSTACLE);
  grid.updateOrigin(10, 10);
  for (unsigned int i = 0; i < 25; ++i) {
    EXPECT_EQ(grid.getCost(i), NO_INFORMATION);
  }
}

/**
 * 功能：验证未知值合成与静态墙保护语义。
 * 形参：无（TEST/TEST_F 的套件名和用例名为注册宏参数，不是运行时形参）。
 * 返回值：无（void）；测试结果通过 GoogleTest 断言报告。
 */
TEST_F(LayersTest, MergeUnknownAndStaticProtection)
{
  LayeredCostmap map("map", false, true);
  map.resizeMap(5, 5, 0.1, 0, 0);
  auto layer = add<BoundsProbe>(map, "probe");
  auto * master = map.getCostmap();
  master->setCost(1, 1, LETHAL_OBSTACLE);
  layer->setCost(1, 1, FREE_SPACE);
  layer->updateWithMax(*master, 0, 0, 5, 5);
  EXPECT_EQ(master->getCost(1, 1), LETHAL_OBSTACLE);
  layer->updateWithOverwrite(*master, 0, 0, 5, 5);
  EXPECT_EQ(master->getCost(1, 1), FREE_SPACE);
  master->setCost(1, 1, 100);
  layer->setCost(1, 1, NO_INFORMATION);
  layer->updateWithMax(*master, 0, 0, 5, 5);
  EXPECT_EQ(master->getCost(1, 1), 100);
  layer->updateWithTrueOverwrite(*master, 0, 0, 5, 5);
  EXPECT_EQ(master->getCost(1, 1), NO_INFORMATION);
  layer->setCost(1, 1, FREE_SPACE);
  layer->updateWithMax(*master, 0, 0, 5, 5);
  EXPECT_EQ(master->getCost(1, 1), FREE_SPACE);
}

/**
 * 功能：验证仅重新合成 dirty bounds，而非每周期重置全图。
 * 形参：无（TEST/TEST_F 的套件名和用例名为注册宏参数，不是运行时形参）。
 * 返回值：无（void）；测试结果通过 GoogleTest 断言报告。
 */
TEST_F(LayersTest, OnlyDirtyBoundsAreRecomposed)
{
  LayeredCostmap map("map", false, false);
  map.resizeMap(20, 20, 0.1, 0, 0);
  auto layer = add<BoundsProbe>(map, "probe");
  map.updateMap(0, 0, 0);
  EXPECT_EQ(layer->area, 400);
  map.getCostmap()->setCost(19, 19, 123);
  map.updateMap(0, 0, 0);
  EXPECT_EQ(layer->area, 1);
  EXPECT_EQ(map.getCostmap()->getCost(19, 19), 123);
}

/**
 * 功能：验证三值转换与静态增量地图更新。
 * 形参：无（TEST/TEST_F 的套件名和用例名为注册宏参数，不是运行时形参）。
 * 返回值：无（void）；测试结果通过 GoogleTest 断言报告。
 */
TEST_F(LayersTest, StaticTrinaryAndIncrementalUpdates)
{
  LayeredCostmap map("map", false, true);
  map.resizeMap(20, 20, 0.1, 0, 0);
  auto layer = add<StaticProbe>(map, "static");
  EXPECT_EQ(layer->interpretValue(-1), NO_INFORMATION);
  EXPECT_EQ(layer->interpretValue(30), FREE_SPACE);
  EXPECT_EQ(layer->interpretValue(99), FREE_SPACE);
  EXPECT_EQ(layer->interpretValue(100), LETHAL_OBSTACLE);
  auto msg = mapMessage();
  msg->data[21] = 100;
  layer->mapCallback(msg);
  map.updateMap(0, 0, 0);
  EXPECT_EQ(map.getCostmap()->getCost(1, 1), LETHAL_OBSTACLE);
  auto update = std::make_shared<map_msgs::msg::OccupancyGridUpdate>();
  update->header.frame_id = "map";
  update->x = 1; update->y = 1; update->width = 1; update->height = 1; update->data = {0};
  layer->incomingUpdate(update);
  map.updateMap(0, 0, 0);
  EXPECT_EQ(map.getCostmap()->getCost(1, 1), FREE_SPACE);
  map.resetLayers();
  map.updateMap(0, 0, 0);
  EXPECT_TRUE(map.isCurrent());
}

/**
 * 功能：验证障碍历史保留及可见射线清除，遮挡不等同于障碍消失。
 * 形参：无（TEST/TEST_F 的套件名和用例名为注册宏参数，不是运行时形参）。
 * 返回值：无（void）；测试结果通过 GoogleTest 断言报告。
 */
TEST_F(LayersTest, PersistentObstacleClearsWithRayButNotOcclusion)
{
  LayeredCostmap map("map", false, false);
  map.resizeMap(60, 60, 0.1, -3, -3);
  auto layer = add<ObstacleProbe>(map, "obstacle");
  layer->observe({{1.05f, 0.05f}});
  map.updateMap(0, 0, 0);
  EXPECT_EQ(at(*layer, 1.05, 0.05), LETHAL_OBSTACLE);
  layer->observe({{0.55f, 0.025f}});
  map.updateMap(0, 0, 0);
  EXPECT_EQ(at(*layer, 1.05, 0.05), LETHAL_OBSTACLE);
  layer->observe({{2.05f, 0.05f}});
  map.updateMap(0, 0, 0);
  EXPECT_EQ(at(*layer, 1.05, 0.05), FREE_SPACE);
  EXPECT_EQ(at(*map.getCostmap(), 1.05, 0.05), FREE_SPACE);
}

/**
 * 功能：验证独立障碍层清除不会擦掉静态墙。
 * 形参：无（TEST/TEST_F 的套件名和用例名为注册宏参数，不是运行时形参）。
 * 返回值：无（void）；测试结果通过 GoogleTest 断言报告。
 */
TEST_F(LayersTest, IndependentClearingCannotEraseStaticWall)
{
  LayeredCostmap map("map", false, false);
  map.resizeMap(20, 20, 0.1, 0, 0);
  auto stat = add<StaticProbe>(map, "static");
  auto obs = add<ObstacleProbe>(map, "obstacle");
  auto msg = mapMessage();
  msg->data[5 * 20 + 10] = 100;
  stat->mapCallback(msg);
  obs->observe({{1.85f, 0.55f}}, 0.05, 0.55);
  map.updateMap(0.05, 0.55, 0);
  EXPECT_EQ(at(*obs, 1.05, 0.55), FREE_SPACE);
  EXPECT_EQ(at(*map.getCostmap(), 1.05, 0.55), LETHAL_OBSTACLE);
}

/**
 * 功能：验证地图边界射线裁剪不改变射线方向。
 * 形参：无（TEST/TEST_F 的套件名和用例名为注册宏参数，不是运行时形参）。
 * 返回值：无（void）；测试结果通过 GoogleTest 断言报告。
 */
TEST_F(LayersTest, ClearingClipsRayWithoutChangingDirection)
{
  LayeredCostmap map("map", false, true);
  map.resizeMap(20, 20, 0.1, 0, 0);
  auto obs = add<ObstacleProbe>(map, "obstacle");
  obs->observe({{4.0f, 2.0f}}, 0.05, 0.05);
  map.updateMap(0.05, 0.05, 0);
  EXPECT_EQ(at(*obs, 1.85, 0.95), FREE_SPACE);
  EXPECT_EQ(at(*obs, 1.85, 1.85), NO_INFORMATION);
}

/**
 * 功能：验证障碍源清除后旧膨胀区域被重算。
 * 形参：无（TEST/TEST_F 的套件名和用例名为注册宏参数，不是运行时形参）。
 * 返回值：无（void）；测试结果通过 GoogleTest 断言报告。
 */
TEST_F(LayersTest, RemovingSourceRemovesInflationHalo)
{
  LayeredCostmap map("map", false, false);
  map.resizeMap(60, 60, 0.1, -3, -3);
  map.setFootprint(nav2_costmap_2d::makeFootprintFromRadius(0.2));
  auto obs = add<ObstacleProbe>(map, "obstacle");
  add<InflationLayer>(map, "inflation");
  obs->observe({{1.05f, 0.05f}});
  map.updateMap(0, 0, 0);
  EXPECT_GT(at(*map.getCostmap(), 1.05, 0.35), FREE_SPACE);
  obs->observe({{2.55f, 0.05f}});
  map.updateMap(0, 0, 0);
  EXPECT_EQ(at(*map.getCostmap(), 1.05, 0.35), FREE_SPACE);
}

/**
 * 功能：验证 footprint clearing 只影响障碍层。
 * 形参：无（TEST/TEST_F 的套件名和用例名为注册宏参数，不是运行时形参）。
 * 返回值：无（void）；测试结果通过 GoogleTest 断言报告。
 */
TEST_F(LayersTest, FootprintClearsOnlyObstacleLayer)
{
  LayeredCostmap map("map", false, false);
  map.resizeMap(20, 20, 0.1, -1, -1);
  map.setFootprint(nav2_costmap_2d::makeFootprintFromRadius(0.25));
  auto obs = add<ObstacleProbe>(map, "obstacle");
  obs->observe({{0.05f, 0.05f}});
  map.updateMap(0, 0, 0);
  EXPECT_EQ(at(*obs, 0.05, 0.05), FREE_SPACE);
}

/**
 * 功能：逐格比较四种未知策略下本工程与原生 Nav2 的膨胀结果。
 * 形参：无（TEST/TEST_F 的套件名和用例名为注册宏参数，不是运行时形参）。
 * 返回值：无（void）；测试结果通过 GoogleTest 断言报告。
 */
TEST_F(LayersTest, InflationMatchesNativeNav2ForAllUnknownPolicies)
{
  for (const bool around : {false, true}) {
    for (const bool into : {false, true}) {
      std::vector<rclcpp::Parameter> params{
        {"inflation.inflate_unknown", into}, {"inflation.inflate_around_unknown", around},
        {"inflation.inflation_radius", 0.55}};
      node = std::make_shared<rclcpp::Node>(
        "inflation_compare", rclcpp::NodeOptions().parameter_overrides(params));
      auto native_node = std::make_shared<nav2_util::LifecycleNode>(
        "native_inflation_compare", "", rclcpp::NodeOptions().parameter_overrides(params));
      const auto footprint = nav2_costmap_2d::makeFootprintFromRadius(0.2);
      LayeredCostmap map("map", false, true);
      map.resizeMap(20, 20, 0.1, 0, 0);
      map.setFootprint(footprint);
      auto inflation = add<InflationLayer>(map, "inflation");
      nav2_costmap_2d::LayeredCostmap native("map", false, true);
      native.resizeMap(20, 20, 0.1, 0, 0);
      auto native_inflation = std::make_shared<nav2_costmap_2d::InflationLayer>();
      native.addPlugin(native_inflation);
      native_inflation->initialize(&native, "inflation", tf.get(), native_node, nullptr);
      native.setFootprint(footprint);
      for (unsigned int y = 0; y < 20; ++y) {
        for (unsigned int x = 0; x < 20; ++x) {
          unsigned char value = x >= 15 ? NO_INFORMATION : FREE_SPACE;
          if ((x == 5 && y == 6) || (x == 13 && y == 10) || (x == 8 && y == 12)) {
            value = LETHAL_OBSTACLE;
          }
          map.getCostmap()->setCost(x, y, value);
          native.getCostmap()->setCost(x, y, value);
        }
      }
      inflation->updateCosts(*map.getCostmap(), 0, 0, 20, 20);
      native_inflation->updateCosts(*native.getCostmap(), 0, 0, 20, 20);
      for (unsigned int y = 0; y < 20; ++y) {
        for (unsigned int x = 0; x < 20; ++x) {
          EXPECT_EQ(map.getCostmap()->getCost(x, y), native.getCostmap()->getCost(x, y))
            << "x=" << x << " y=" << y << " around=" << around << " into=" << into;
        }
      }
    }
  }
}

/**
 * 功能：验证 rolling 静态层从 odom 窗口向 map 源图进行 TF 采样。
 * 形参：无（TEST/TEST_F 的套件名和用例名为注册宏参数，不是运行时形参）。
 * 返回值：无（void）；测试结果通过 GoogleTest 断言报告。
 */
TEST_F(LayersTest, StaticRollingWindowTransformsFromOdomToMap)
{
  LayeredCostmap map("odom", true, true);
  map.resizeMap(10, 10, 0.1, 0, 0);
  auto stat = add<StaticProbe>(map, "static");
  auto msg = mapMessage();
  msg->data[1 * 20 + 11] = 100;
  stat->mapCallback(msg);
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "map"; transform.child_frame_id = "odom";
  transform.transform.translation.x = 1.0;
  transform.transform.rotation.w = 1.0;
  ASSERT_TRUE(tf->setTransform(transform, "unit_test", true));
  map.updateMap(0.475, 0.475, 0);
  EXPECT_EQ(at(*map.getCostmap(), 0.15, 0.15), LETHAL_OBSTACLE);
}

/**
 * 功能：验证多次滚动后障碍栅格与 master 仍然对齐。
 * 形参：无（TEST/TEST_F 的套件名和用例名为注册宏参数，不是运行时形参）。
 * 返回值：无（void）；测试结果通过 GoogleTest 断言报告。
 */
TEST_F(LayersTest, RollingObstacleGridStaysAlignedOverManyShifts)
{
  LayeredCostmap map("odom", true, false);
  map.resizeMap(30, 30, 0.1, -1.5, -1.5);
  auto obs = add<ObstacleProbe>(map, "obstacle");
  obs->observe({{0.85f, 0.85f}});
  map.updateMap(0, 0, 0);
  obs->forgetObservations();
  for (int step = 1; step < 12; ++step) {
    map.updateMap(step * 0.11, step * 0.035, 0);
    EXPECT_DOUBLE_EQ(obs->getOriginX(), map.getCostmap()->getOriginX());
    EXPECT_DOUBLE_EQ(obs->getOriginY(), map.getCostmap()->getOriginY());
    EXPECT_EQ(at(*obs, 0.85, 0.85), LETHAL_OBSTACLE);
    EXPECT_EQ(at(*map.getCostmap(), 0.85, 0.85), LETHAL_OBSTACLE);
  }
}

/**
 * 功能：验证正无穷激光返回可用于清除旧障碍。
 * 形参：无（TEST/TEST_F 的套件名和用例名为注册宏参数，不是运行时形参）。
 * 返回值：无（void）；测试结果通过 GoogleTest 断言报告。
 */
TEST_F(LayersTest, PositiveInfinityCanClearOldObstacle)
{
  node = std::make_shared<rclcpp::Node>(
    "infinite_scan_test",
    rclcpp::NodeOptions().parameter_overrides({{"obstacle.inf_is_valid", true}}));
  LayeredCostmap map("map", false, false);
  map.resizeMap(60, 60, 0.1, -3, -3);
  auto obs = add<ObstacleProbe>(map, "obstacle");
  obs->observe({{1.05f, 0.0f}});
  map.updateMap(0, 0, 0);
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "map"; transform.child_frame_id = "laser";
  transform.transform.rotation.w = 1.0;
  tf->setTransform(transform, "unit_test", true);
  auto scan = std::make_shared<sensor_msgs::msg::LaserScan>();
  scan->header.frame_id = "laser"; scan->header.stamp = node->now();
  scan->angle_min = 0; scan->angle_max = 0.01; scan->angle_increment = 0.01;
  scan->range_min = 0.01; scan->range_max = 5.0;
  scan->ranges = {std::numeric_limits<float>::infinity(), std::numeric_limits<float>::infinity()};
  obs->laserScanReadyCallback(scan);
  map.updateMap(0, 0, 0);
  EXPECT_EQ(at(*obs, 1.05, 0.0), FREE_SPACE);
  // The synthetic endpoint is beyond obstacle_max_range, so it must not mark.
  EXPECT_NE(at(*obs, 2.85, 0.0), LETHAL_OBSTACLE);
}

/**
 * 功能：验证全局圆覆盖局部已 padding 轮廓，且两种模型的硬膨胀区不同。
 * 形参：无（TEST/TEST_F 的套件名和用例名为注册宏参数，不是运行时形参）。
 * 返回值：无（void）；测试结果通过 GoogleTest 断言报告。
 */
TEST_F(LayersTest, ConfiguredGlobalCircleCoversPaddedLocalFootprint)
{
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "--params-file", TEST_PARAMS_FILE});
  options.parameter_overrides(
  {
    {"use_sim_time", false}, {"update_frequency", 0.0}, {"publish_frequency", 0.0}});
  auto local = std::make_shared<Costmap2DROS>("local_costmap", options);
  auto global = std::make_shared<Costmap2DROS>("global_costmap", options);
  auto footprint = local->getRobotFootprint();
  ASSERT_EQ(footprint.size(), 10u);
  // Nav2 parses the footprint string through float coordinates.
  EXPECT_NEAR(footprint[0].x, -0.217, 1e-7);
  EXPECT_NEAR(footprint[0].y, -0.153, 1e-7);
  auto global_footprint = global->getRobotFootprint();
  ASSERT_EQ(global_footprint.size(), 16u);
  const double global_inscribed = global->getLayeredCostmap()->getInscribedRadius();
  EXPECT_NEAR(global_inscribed, 0.28 * std::cos(std::acos(-1.0) / 16.0), 1e-9);
  for (const auto & point : global_footprint) {
    // The configured radius already includes clearance; no second padding.
    EXPECT_NEAR(std::hypot(point.x, point.y), 0.28, 1e-9);
  }
  for (const auto & point : footprint) {
    // Even the circle approximation's inscribed disk covers every local vertex,
    // so coverage is preserved for any relative orientation of the two models.
    EXPECT_GT(global_inscribed, std::hypot(point.x, point.y));
  }
  EXPECT_NEAR(local->getLayeredCostmap()->getInscribedRadius(), 0.093, 1e-7);

  LayeredCostmap global_grid("map", false, false);
  LayeredCostmap local_grid("map", false, false);
  global_grid.resizeMap(60, 60, 0.05, 0, 0);
  local_grid.resizeMap(60, 60, 0.05, 0, 0);
  global_grid.setFootprint(global_footprint);
  local_grid.setFootprint(footprint);
  auto global_obs = add<ObstacleProbe>(global_grid, "global_probe_obstacle");
  auto local_obs = add<ObstacleProbe>(local_grid, "local_probe_obstacle");
  add<InflationLayer>(global_grid, "global_probe_inflation");
  add<InflationLayer>(local_grid, "local_probe_inflation");
  global_obs->observe({{1.025f, 1.025f}});
  local_obs->observe({{1.025f, 1.025f}});
  global_grid.updateMap(0, 0, 0);
  local_grid.updateMap(0, 0, 0);
  // At 0.25 m from the same obstacle the center-only global planner is blocked,
  // while the local controller must use the actual oriented footprint to decide.
  EXPECT_EQ(at(*global_grid.getCostmap(), 1.275, 1.025), INSCRIBED_INFLATED_OBSTACLE);
  EXPECT_LT(at(*local_grid.getCostmap(), 1.275, 1.025), INSCRIBED_INFLATED_OBSTACLE);
}

/**
 * 功能：验证区域清图不修改静态层。
 * 形参：无（TEST/TEST_F 的套件名和用例名为注册宏参数，不是运行时形参）。
 * 返回值：无（void）；测试结果通过 GoogleTest 断言报告。
 */
TEST_F(LayersTest, RegionalClearDoesNotModifyStaticLayer)
{
  LayeredCostmap map("map", false, true);
  map.resizeMap(20, 20, 0.1, 0, 0);
  auto stat = add<StaticProbe>(map, "static");
  auto obs = add<ObstacleProbe>(map, "obstacle");
  auto msg = mapMessage();
  msg->data[10 * 20 + 10] = 100;
  stat->mapCallback(msg);
  obs->observe({{1.05f, 1.05f}, {1.55f, 1.55f}}, 0.05, 0.05);
  map.updateMap(0.05, 0.05, 0);
  obs->forgetObservations();
  map.clearRegion(1.05, 1.05, 0.4, false);
  EXPECT_EQ(at(*obs, 1.05, 1.05), NO_INFORMATION);
  EXPECT_EQ(at(*obs, 1.55, 1.55), LETHAL_OBSTACLE);
  map.updateMap(0.05, 0.05, 0);
  EXPECT_EQ(at(*map.getCostmap(), 1.05, 1.05), LETHAL_OBSTACLE);
  map.clearRegion(1.05, 1.05, 0.4, true);
  EXPECT_EQ(at(*obs, 1.55, 1.55), NO_INFORMATION);
}

/**
 * 功能：验证过期观测使地图非 current，但不自动删除障碍历史。
 * 形参：无（TEST/TEST_F 的套件名和用例名为注册宏参数，不是运行时形参）。
 * 返回值：无（void）；测试结果通过 GoogleTest 断言报告。
 */
TEST_F(LayersTest, StaleObservationsMakeMapNotCurrentWithoutErasingHistory)
{
  node = std::make_shared<rclcpp::Node>(
    "stale_test",
    rclcpp::NodeOptions().parameter_overrides({{"obstacle.expected_update_rate", 0.5}}));
  LayeredCostmap map("map", false, false);
  map.resizeMap(60, 60, 0.1, -3, -3);
  auto obs = add<ObstacleProbe>(map, "obstacle");
  map.updateMap(0, 0, 0);
  EXPECT_FALSE(map.isCurrent());
  obs->observe({{1.05f, 0.05f}});
  map.updateMap(0, 0, 0);
  EXPECT_TRUE(map.isCurrent());
  obs->expireUpdate();
  map.updateMap(0, 0, 0);
  EXPECT_FALSE(map.isCurrent());
  EXPECT_EQ(at(*map.getCostmap(), 1.05, 0.05), LETHAL_OBSTACLE);
  obs->observe({{2.05f, 0.05f}});
  map.updateMap(0, 0, 0);
  EXPECT_TRUE(map.isCurrent());
}

/**
 * 功能：验证非三值模式与 Nav2 的占据代价缩放一致。
 * 形参：无（TEST/TEST_F 的套件名和用例名为注册宏参数，不是运行时形参）。
 * 返回值：无（void）；测试结果通过 GoogleTest 断言报告。
 */
TEST_F(LayersTest, NonTrinaryStaticCostsFollowNav2Scaling)
{
  node = std::make_shared<rclcpp::Node>(
    "scaled_static_test",
    rclcpp::NodeOptions().parameter_overrides(
  {
    {"trinary_costmap", false}, {"lethal_cost_threshold", 65}}));
  LayeredCostmap map("map", false, false);
  map.resizeMap(20, 20, 0.1, 0, 0);
  auto stat = add<StaticProbe>(map, "static");
  EXPECT_EQ(stat->interpretValue(30), 117);
  EXPECT_EQ(stat->interpretValue(-1), FREE_SPACE);
  EXPECT_EQ(stat->interpretValue(65), LETHAL_OBSTACLE);
}

/**
 * 功能：验证地图快照深拷贝几何、栅格和轮廓且拒绝源/目标别名。
 * 形参：无（TEST/TEST_F 的套件名和用例名为注册宏参数，不是运行时形参）。
 * 返回值：无（void）；测试结果通过 GoogleTest 断言报告。
 */
TEST_F(LayersTest, CostmapSnapshotDeepCopiesGeometryCellsAndFootprint)
{
  auto options = rclcpp::NodeOptions().parameter_overrides(
  {
    {"plugins", std::vector<std::string>{}}, {"track_unknown_space", true},
    {"update_frequency", 0.0}, {"publish_frequency", 0.0}});
  auto ros_map = std::make_shared<Costmap2DROS>("snapshot_test", options);
  auto * layers = ros_map->getLayeredCostmap();
  layers->resizeMap(6, 4, 0.1, 1.0, -2.0);
  layers->setFootprint(nav2_costmap_2d::makeFootprintFromRadius(0.2));
  ros_map->getCostmap()->setCost(2, 1, LETHAL_OBSTACLE);

  Costmap2D snapshot;
  std::vector<geometry_msgs::msg::Point> footprint;
  ros_map->getCostmapSnapshot(snapshot, footprint);
  EXPECT_NE(snapshot.getCharMap(), ros_map->getCostmap()->getCharMap());
  EXPECT_EQ(snapshot.getSizeInCellsX(), 6u);
  EXPECT_EQ(snapshot.getSizeInCellsY(), 4u);
  EXPECT_DOUBLE_EQ(snapshot.getResolution(), 0.1);
  EXPECT_DOUBLE_EQ(snapshot.getOriginX(), 1.0);
  EXPECT_DOUBLE_EQ(snapshot.getOriginY(), -2.0);
  EXPECT_EQ(snapshot.getDefaultValue(), NO_INFORMATION);
  EXPECT_EQ(snapshot.getCost(2, 1), LETHAL_OBSTACLE);
  EXPECT_EQ(snapshot.getCost(0, 0), NO_INFORMATION);
  EXPECT_NEAR(footprint.front().x, 0.2, 1e-9);

  layers->resizeMap(3, 7, 0.2, -4.0, -5.0);
  layers->setFootprint(nav2_costmap_2d::makeFootprintFromRadius(0.3));
  ros_map->getCostmap()->setCost(2, 1, 99);
  // Live resize, writes and footprint changes must not alter an existing snapshot.
  EXPECT_EQ(snapshot.getSizeInCellsX(), 6u);
  EXPECT_DOUBLE_EQ(snapshot.getOriginX(), 1.0);
  EXPECT_EQ(snapshot.getCost(2, 1), LETHAL_OBSTACLE);
  EXPECT_NEAR(footprint.front().x, 0.2, 1e-9);
  ros_map->getCostmapSnapshot(snapshot, footprint);
  EXPECT_EQ(snapshot.getSizeInCellsX(), 3u);
  EXPECT_EQ(snapshot.getSizeInCellsY(), 7u);
  EXPECT_DOUBLE_EQ(snapshot.getResolution(), 0.2);
  EXPECT_DOUBLE_EQ(snapshot.getOriginX(), -4.0);
  EXPECT_DOUBLE_EQ(snapshot.getOriginY(), -5.0);
  EXPECT_EQ(snapshot.getCost(2, 1), 99);
  EXPECT_NEAR(footprint.front().x, 0.3, 1e-9);
  EXPECT_THROW(
    ros_map->getCostmapSnapshot(*ros_map->getCostmap(), footprint),
    std::invalid_argument);
}

/**
 * 功能：验证快照等候完整更新，复制后私有快照锁不阻塞实时地图写入。
 * 形参：无（TEST/TEST_F 的套件名和用例名为注册宏参数，不是运行时形参）。
 * 返回值：无（void）；测试结果通过 GoogleTest 断言报告。
 */
TEST_F(LayersTest, CostmapSnapshotWaitsForUpdateThenReleasesLiveMap)
{
  auto options = rclcpp::NodeOptions().parameter_overrides(
  {
    {"plugins", std::vector<std::string>{}}, {"update_frequency", 0.0},
    {"publish_frequency", 0.0}});
  auto ros_map = std::make_shared<Costmap2DROS>("snapshot_lock_test", options);
  auto * master = ros_map->getCostmap();
  Costmap2D snapshot;
  std::vector<geometry_msgs::msg::Point> footprint;
  std::unique_lock<std::recursive_mutex> update_lock(master->getMutex());
  master->setCost(0, 0, FREE_SPACE);  // Simulate the intermediate reset phase.
  std::promise<void> started;
  /**
   * 功能：异步尝试获取地图快照，验证读取会等待 master 完整更新。
   * 形参：无；引用捕获 started、ros_map、snapshot 和 footprint 等测试对象。
   * 返回值：无（void）；完成后通过 reader future 同步。
   */
  auto reader = std::async(
    std::launch::async, [&]() {
      started.set_value();
      ros_map->getCostmapSnapshot(snapshot, footprint);
    });
  started.get_future().wait();
  EXPECT_EQ(reader.wait_for(std::chrono::milliseconds(30)), std::future_status::timeout);
  master->setCost(0, 0, LETHAL_OBSTACLE);  // Finish composing the map.
  update_lock.unlock();
  reader.get();
  EXPECT_EQ(snapshot.getCost(0, 0), LETHAL_OBSTACLE);

  // Hold/use the private snapshot while another thread updates the live map.
  std::unique_lock<std::recursive_mutex> snapshot_lock(snapshot.getMutex());
  /**
   * 功能：异步修改实时地图，验证私有快照锁不会阻塞实时地图写入。
   * 形参：无；引用捕获 master 指针以访问实时栅格。
   * 返回值：无（void）；完成后通过 writer future 同步。
   */
  auto writer = std::async(
    std::launch::async, [&]() {
      std::lock_guard<std::recursive_mutex> lock(master->getMutex());
      master->setCost(0, 0, FREE_SPACE);
    });
  const auto status = writer.wait_for(std::chrono::seconds(1));
  EXPECT_EQ(status, std::future_status::ready);
  snapshot_lock.unlock();
  writer.get();
  EXPECT_EQ(snapshot.getCost(0, 0), LETHAL_OBSTACLE);
  EXPECT_EQ(master->getCost(0, 0), FREE_SPACE);
}
