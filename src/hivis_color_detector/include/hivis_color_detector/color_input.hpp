// Colour image input, compressed (the bags: sensor_msgs/CompressedImage) or raw (the robot's RealSense driver:
// sensor_msgs/Image rgb8/bgr8). Decoding is lazy: only the frames actually used are decoded, at half size, BGR,
// the same as cv::imdecode(..., IMREAD_REDUCED_COLOR_2). Shared by hivis_color_detector and depth_person_detector.
#pragma once
#include <functional>
#include <string>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace hcd {
struct ColorImage {
  std_msgs::msg::Header header;
  sensor_msgs::msg::CompressedImage::ConstSharedPtr compressed;
  sensor_msgs::msg::Image::ConstSharedPtr raw;
};

// Raw rgb8 / bgr8 / rgba8 / bgra8 / mono8 -> half-size BGR. Empty on an unknown encoding.
inline cv::Mat halfBgr(const sensor_msgs::msg::Image& m) {
  int type = CV_8UC3, code = -1;
  if (m.encoding == "rgb8") code = cv::COLOR_RGB2BGR;
  else if (m.encoding == "bgr8") code = -2;
  else if (m.encoding == "rgba8") { type = CV_8UC4; code = cv::COLOR_RGBA2BGR; }
  else if (m.encoding == "bgra8") { type = CV_8UC4; code = cv::COLOR_BGRA2BGR; }
  else if (m.encoding == "mono8") { type = CV_8UC1; code = cv::COLOR_GRAY2BGR; }
  else return {};
  if (m.height == 0 || m.width == 0 || m.data.size() < size_t(m.step) * m.height) return {};
  const cv::Mat in(int(m.height), int(m.width), type, const_cast<uint8_t*>(m.data.data()), m.step);
  cv::Mat half; cv::resize(in, half, cv::Size(int(m.width) / 2, int(m.height) / 2), 0, 0, cv::INTER_AREA);
  if (code == -2) return half;
  cv::Mat out; cv::cvtColor(half, out, code); return out;
}

inline cv::Mat decodeHalf(const ColorImage& c) {
  if (c.compressed) return cv::imdecode(c.compressed->data, cv::IMREAD_REDUCED_COLOR_2);
  if (c.raw) return halfBgr(*c.raw);
  return {};
}

// format: "compressed" | "raw". Throws on anything else, so a typo fails at start-up, not silently.
template <class NodeT>
rclcpp::SubscriptionBase::SharedPtr subscribeColor(NodeT* node, const std::string& topic, const std::string& format,
                                                   std::function<void(ColorImage)> cb) {
  if (format == "compressed")
    return node->template create_subscription<sensor_msgs::msg::CompressedImage>(topic, rclcpp::SensorDataQoS(),
      [cb](sensor_msgs::msg::CompressedImage::ConstSharedPtr m) { cb({m->header, m, nullptr}); });
  if (format == "raw")
    return node->template create_subscription<sensor_msgs::msg::Image>(topic, rclcpp::SensorDataQoS(),
      [cb](sensor_msgs::msg::Image::ConstSharedPtr m) { cb({m->header, nullptr, m}); });
  throw std::invalid_argument("color_format must be 'compressed' or 'raw', got '" + format + "'");
}
}  // namespace hcd
