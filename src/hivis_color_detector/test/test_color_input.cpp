// Raw colour input: a raw rgb8 frame must give the same half-size BGR image as the compressed path.
#include <gtest/gtest.h>
#include "hivis_color_detector/color.hpp"
#include "hivis_color_detector/color_input.hpp"
using namespace hcd;
static sensor_msgs::msg::Image::SharedPtr rawFrom(const cv::Mat& bgr, const std::string& enc, int pad = 0) {
  auto m = std::make_shared<sensor_msgs::msg::Image>(); m->encoding = enc; m->height = bgr.rows; m->width = bgr.cols;
  cv::Mat c; if (enc == "rgb8") cv::cvtColor(bgr, c, cv::COLOR_BGR2RGB); else c = bgr;
  m->step = c.cols * 3 + pad; m->data.assign(size_t(m->step) * c.rows, 0);
  for (int r = 0; r < c.rows; ++r) std::memcpy(&m->data[size_t(r) * m->step], c.ptr(r), c.cols * 3);
  return m;
}
static cv::Mat frame() { cv::Mat im(720, 1280, CV_8UC3, cv::Scalar(60, 70, 60));
  cv::rectangle(im, cv::Rect(500, 200, 200, 300), cv::Scalar(20, 90, 240), -1); return im; }   // orange vest (BGR)
TEST(ColorInput, Rgb8MatchesCompressed) {
  const cv::Mat bgr = frame();
  std::vector<uint8_t> png; cv::imencode(".png", bgr, png);
  auto c = std::make_shared<sensor_msgs::msg::CompressedImage>(); c->format = "bgr8; png compressed"; c->data = png;
  const cv::Mat a = decodeHalf({c->header, c, nullptr}), b = decodeHalf({std_msgs::msg::Header(), nullptr, rawFrom(bgr, "rgb8")});
  ASSERT_EQ(a.size(), cv::Size(640, 360)); ASSERT_EQ(b.size(), a.size()); ASSERT_EQ(b.type(), CV_8UC3);
  EXPECT_LE(cv::norm(a, b, cv::NORM_INF), 2.0);   // resize filters differ slightly at the edges
  const cv::Vec3b p = b.at<cv::Vec3b>(170, 300); EXPECT_EQ(p, cv::Vec3b(20, 90, 240));   // BGR order, inside the vest
}
TEST(ColorInput, Bgr8WithRowPadding) {
  const cv::Mat b = decodeHalf({std_msgs::msg::Header(), nullptr, rawFrom(frame(), "bgr8", 64)});
  ASSERT_EQ(b.size(), cv::Size(640, 360)); EXPECT_EQ(b.at<cv::Vec3b>(170, 300), cv::Vec3b(20, 90, 240));
}
TEST(ColorInput, UnknownEncodingIsEmpty) {
  auto m = rawFrom(frame(), "bgr8"); m->encoding = "16UC1"; EXPECT_TRUE(halfBgr(*m).empty());
}
TEST(ColorInput, ShortBufferIsEmpty) {
  auto m = rawFrom(frame(), "bgr8"); m->data.resize(100); EXPECT_TRUE(halfBgr(*m).empty());
}
