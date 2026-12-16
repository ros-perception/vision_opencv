// Copyright (c) 2015, ROS Perception
#include <gtest/gtest.h>
#include <opencv2/opencv.hpp>

#include "cv_bridge/rgb_colors.hpp"

TEST(RGBColors, testGetRGBColor)
{
  cv::Vec3d color;
  // red
  color = cv_bridge::rgb_colors::getRGBColor(cv_bridge::rgb_colors::RED);
  EXPECT_EQ(1, color[0]);
  EXPECT_EQ(0, color[1]);
  EXPECT_EQ(0, color[2]);
  // sandybrown
  color = cv_bridge::rgb_colors::getRGBColor(cv_bridge::rgb_colors::SANDYBROWN);
  EXPECT_NEAR(0.957, color[0], 1e-3);
  EXPECT_NEAR(0.643, color[1], 1e-3);
  EXPECT_NEAR(0.376, color[2], 1e-3);
  // gray
  color = cv_bridge::rgb_colors::getRGBColor(cv_bridge::rgb_colors::GRAY);
  EXPECT_EQ(0.502, color[0]);
  EXPECT_EQ(0.502, color[1]);
  EXPECT_EQ(0.502, color[2]);
  // palevioletred
  color = cv_bridge::rgb_colors::getRGBColor(cv_bridge::rgb_colors::PALEVIOLETRED);
  EXPECT_NEAR(0.859, color[0], 1e-3);
  EXPECT_NEAR(0.439, color[1], 1e-3);
  EXPECT_NEAR(0.576, color[2], 1e-3);
}
