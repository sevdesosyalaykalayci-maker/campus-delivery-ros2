// H6 (Görev 2): m-explore feature-based pose estimation (AKAZE, as the map_merge node) on two maps.
// Build against an m-explore build (see compare_map_merge.sh):
//   source /opt/ros/jazzy/setup.bash && cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build
// usage: estimate_pair a.pgm b.pgm [confidence]
#include <cmath>
#include <cstdio>
#include <string>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/core.hpp>
#include <combine_grids/merging_pipeline.h>

static nav_msgs::msg::OccupancyGrid::ConstSharedPtr load(const std::string& f)
{
  cv::Mat lut(1, 256, CV_8S, cv::Scalar(-1));
  lut.ptr<signed char>()[254] = 0; lut.ptr<signed char>()[0] = 100;
  cv::Mat img = cv::imread(f, cv::IMREAD_GRAYSCALE);
  auto g = std::make_shared<nav_msgs::msg::OccupancyGrid>();
  g->info.width = img.cols; g->info.height = img.rows; g->info.resolution = 0.05;
  g->data.resize(img.total());
  cv::Mat view(img.size(), CV_8S, g->data.data());
  cv::LUT(img, lut, view);
  return g;
}

int main(int argc, char** argv)
{
  std::vector<nav_msgs::msg::OccupancyGrid::ConstSharedPtr> maps{load(argv[1]), load(argv[2])};
  double conf = argc > 3 ? std::stod(argv[3]) : 0.6;
  combine_grids::MergingPipeline p;
  p.feed(maps.begin(), maps.end());
  int64 t0 = cv::getTickCount();
  bool ok = p.estimateTransforms(rclcpp::get_logger("est"), combine_grids::FeatureType::AKAZE, conf);
  double sec = (cv::getTickCount() - t0) / cv::getTickFrequency();
  auto tf = p.getTransforms();
  std::printf("ok=%d time_s=%.2f\n", ok, sec);
  for (size_t i = 0; i < tf.size(); ++i) {
    auto& q = tf[i].rotation;
    double yaw = 2 * std::atan2(q.z, q.w);
    bool valid = (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w) > 1e-9;
    std::printf("map%zu valid=%d tx=%.2f ty=%.2f yaw_deg=%.2f\n", i, valid,
                tf[i].translation.x, tf[i].translation.y, yaw * 180 / M_PI);
  }
}
