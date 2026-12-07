// Copyright (c) 2015, ROS Perception
#include <gtest/gtest.h>
#include <memory>
#include <boost/endian/conversion.hpp>
#include <cv_bridge/cv_bridge.hpp>

TEST(CvBridgeTest, endianness)
{
  // Create an image of the type opposite to the platform
  sensor_msgs::msg::Image msg;
  msg.height = 1;
  msg.width = 1;
  msg.encoding = "32SC2";
  msg.step = 8;

  msg.data.resize(msg.step);
  int32_t * data = reinterpret_cast<int32_t *>(&msg.data[0]);

  // Write 1 and 2 in order, but with an endianness opposite to the platform
  if (boost::endian::order::native == boost::endian::order::little) {
    msg.is_bigendian = true;
    *(data++) = boost::endian::native_to_big(static_cast<int32_t>(1));
    *data = boost::endian::native_to_big(static_cast<int32_t>(2));
  } else {
    msg.is_bigendian = false;
    *(data++) = boost::endian::native_to_little(static_cast<int32_t>(1));
    *data = boost::endian::native_to_little(static_cast<int32_t>(2));
  }

  // Make sure the values are still the same
  cv_bridge::CvImageConstPtr img =
    cv_bridge::toCvShare(std::make_shared<sensor_msgs::msg::Image>(msg));
  ASSERT_EQ(img->image.type(), CV_32SC2);
  EXPECT_EQ(img->image.at<cv::Vec2i>(0, 0)[0], 1);
  EXPECT_EQ(img->image.at<cv::Vec2i>(0, 0)[1], 2);
  // Make sure we cannot share data
  EXPECT_NE(img->image.data, &msg.data[0]);
}

TEST(CvBridgeTest, oppositeEndianDepth)
{
  sensor_msgs::msg::Image msg;
  msg.width = 2;
  msg.height = 1;
  msg.step = 6;  // two depth samples followed by row padding
  msg.is_bigendian = boost::endian::order::native == boost::endian::order::little;
  if (msg.is_bigendian) {
    msg.data = {0x12, 0x34, 0xab, 0xcd, 0, 0};
  } else {
    msg.data = {0x34, 0x12, 0xcd, 0xab, 0, 0};
  }
  for (const auto encoding : {"16UC1", "mono16"}) {
    msg.encoding = encoding;
    const auto image = cv_bridge::toCvCopy(msg);
    ASSERT_EQ(image->image.type(), CV_16UC1);
    EXPECT_EQ(image->image.at<uint16_t>(0, 0), 0x1234);
    EXPECT_EQ(image->image.at<uint16_t>(0, 1), 0xabcd);
  }
}
