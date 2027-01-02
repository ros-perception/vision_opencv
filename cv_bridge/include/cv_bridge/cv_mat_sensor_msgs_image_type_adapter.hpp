// Copyright 2021 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef CV_BRIDGE__CV_MAT_SENSOR_MSGS_IMAGE_TYPE_ADAPTER_HPP_
#define CV_BRIDGE__CV_MAT_SENSOR_MSGS_IMAGE_TYPE_ADAPTER_HPP_

#include <bit>
#include <cstddef>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <variant>

#include "opencv2/core/mat.hpp"

#include "rclcpp/type_adapter.hpp"
#include "sensor_msgs/msg/image.hpp"

#include "cv_bridge/visibility_control.hpp"

namespace cv_bridge
{
/// A potentially owning, potentially non-owning, container of a cv::Mat and ROS header.
/**
 * The two main use cases for this are publishing user controlled data, and
 * recieving data from the middleware that may have been a ROS message
 * originally or may have been an cv::Mat originally.
 *
 * In the first case, publishing user owned data, the user will want to provide
 * their own cv::Mat.
 * The cv::Mat may own the data or it may not, so in the latter case, it is up
 * to the user to ensure the data the cv::Mat points to remains valid as long
 * as the middleware needs it.
 *
 * In the second case, receiving data from the middleware, the middleware will
 * either give a new ROSCvMatContainer which owns a sensor_msgs::msg::Image or
 * it will give a ROSCvMatContainer that was previously published by the user
 * (in the case of intra-process communication).
 * If the container owns the sensor_msgs::msg::Image, then the cv::Mat will just
 * reference data field of this message, so the container needs to be kept.
 * If the container was published by the user it may or may not own the data
 * and the cv::Mat it contains may or may not own the data.
 *
 * For these reasons, it is advisable to use cv::Mat::clone() if you intend to
 * copy the cv::Mat and let this container go.
 *
 * For more details about the ownership behavior of cv::Mat see documentation
 * for these methods of cv::Mat:
 *
 *   - template<typename _Tp > cv::Mat::Mat(const std::vector<_Tp> &, bool)
 *   - Mat & cv::Mat::operator=(const Mat &)
 *   - void cv::Mat::addref()
 *   - void cv::Mat::release()
 *
 */
class ROSCvMatContainer
{
  static constexpr bool is_bigendian_system = std::endian::native == std::endian::big;

public:
  /// Storage of the sensor_msgs::msg::Image that the cv::Mat may reference.
  using SensorMsgsImageStorageType = std::variant<
    std::nullptr_t,
    std::unique_ptr<sensor_msgs::msg::Image>,
    std::shared_ptr<sensor_msgs::msg::Image>
  >;

  CV_BRIDGE_PUBLIC
  ROSCvMatContainer() = default;

  /// Copy constructor, which makes a deep copy of the cv::Mat.
  CV_BRIDGE_PUBLIC
  explicit ROSCvMatContainer(const ROSCvMatContainer & other)
  : header_(other.header_), frame_(other.frame_.clone()), is_bigendian_(other.is_bigendian_)
  {
    if (std::holds_alternative<std::shared_ptr<sensor_msgs::msg::Image>>(other.storage_)) {
      storage_ = std::get<std::shared_ptr<sensor_msgs::msg::Image>>(other.storage_);
    } else if (std::holds_alternative<std::unique_ptr<sensor_msgs::msg::Image>>(other.storage_)) {
      storage_ = std::make_unique<sensor_msgs::msg::Image>(
        *std::get<std::unique_ptr<sensor_msgs::msg::Image>>(other.storage_));
    }
  }

  /// Copy assignment, which makes a deep copy of the cv::Mat.
  CV_BRIDGE_PUBLIC
  ROSCvMatContainer & operator=(const ROSCvMatContainer & other)
  {
    if (this != &other) {
      header_ = other.header_;
      frame_ = other.frame_.clone();
      is_bigendian_ = other.is_bigendian_;
      if (std::holds_alternative<std::shared_ptr<sensor_msgs::msg::Image>>(other.storage_)) {
        storage_ = std::get<std::shared_ptr<sensor_msgs::msg::Image>>(other.storage_);
      } else if (std::holds_alternative<std::unique_ptr<sensor_msgs::msg::Image>>(other.storage_)) {
        storage_ = std::make_unique<sensor_msgs::msg::Image>(
          *std::get<std::unique_ptr<sensor_msgs::msg::Image>>(other.storage_));
      } else if (std::holds_alternative<std::nullptr_t>(other.storage_)) {
        storage_ = nullptr;
      }
    }
    return *this;
  }

  /// Store an owning pointer to a sensor_msg::msg::Image, and create a cv::Mat that references it.
  CV_BRIDGE_PUBLIC
  explicit ROSCvMatContainer(std::unique_ptr<sensor_msgs::msg::Image> unique_sensor_msgs_image);

  /// Store an owning pointer to a sensor_msg::msg::Image, and create a cv::Mat that references it.
  CV_BRIDGE_PUBLIC
  explicit ROSCvMatContainer(std::shared_ptr<sensor_msgs::msg::Image> shared_sensor_msgs_image);

  /// Shallow copy the given cv::Mat into this class, but do not own the data directly.
  CV_BRIDGE_PUBLIC
  ROSCvMatContainer(
    const cv::Mat & mat_frame,
    const std_msgs::msg::Header & header,
    bool is_bigendian = is_bigendian_system,
    std::optional<std::string> encoding_override = std::nullopt);

  /// Move the given cv::Mat into this class.
  CV_BRIDGE_PUBLIC
  ROSCvMatContainer(
    cv::Mat && mat_frame,
    const std_msgs::msg::Header & header,
    bool is_bigendian = is_bigendian_system,
    std::optional<std::string> encoding_override = std::nullopt);

  /// Copy the sensor_msgs::msg::Image into this contain and create a cv::Mat that references it.
  CV_BRIDGE_PUBLIC
  explicit ROSCvMatContainer(const sensor_msgs::msg::Image & sensor_msgs_image);

  /// Return true if this class owns the data the cv_mat references.
  /**
   * Note that this does not check if the cv::Mat owns its own data, only if
   * this class owns a sensor_msgs::msg::Image that the cv::Mat references.
   */
  CV_BRIDGE_PUBLIC
  bool
  is_owning() const;

  /// Const access the cv::Mat in this class.
  CV_BRIDGE_PUBLIC
  const cv::Mat &
  cv_mat() const;

  /// Get a shallow copy of the cv::Mat that is in this class.
  /**
   * Note that if you want to let this container go out of scope you should
   * make a deep copy with cv::Mat::clone() beforehand.
   */
  CV_BRIDGE_PUBLIC
  cv::Mat
  cv_mat();

  /// Const access the ROS Header.
  CV_BRIDGE_PUBLIC
  const std_msgs::msg::Header &
  header() const;

  /// Access the ROS Header.
  CV_BRIDGE_PUBLIC
  std_msgs::msg::Header &
  header();

  /// Get shared const pointer to the sensor_msgs::msg::Image if available, otherwise nullptr.
  CV_BRIDGE_PUBLIC
  std::shared_ptr<const sensor_msgs::msg::Image>
  get_sensor_msgs_msg_image_pointer() const;

  /// Get copy as a unique pointer to the sensor_msgs::msg::Image.
  CV_BRIDGE_PUBLIC
  std::unique_ptr<sensor_msgs::msg::Image>
  get_sensor_msgs_msg_image_pointer_copy() const;

  /// Get a copy of the image as a sensor_msgs::msg::Image.
  CV_BRIDGE_PUBLIC
  sensor_msgs::msg::Image
  get_sensor_msgs_msg_image_copy() const;

  /// Get a copy of the image as a sensor_msgs::msg::Image.
  CV_BRIDGE_PUBLIC
  void
  get_sensor_msgs_msg_image_copy(sensor_msgs::msg::Image & sensor_msgs_image) const;

  /// Return true if the data is stored in big endian, otherwise return false.
  CV_BRIDGE_PUBLIC
  bool
  is_bigendian() const;

  /// Return the encoding override if provided.
  CV_BRIDGE_PUBLIC
  std::optional<std::string>
  encoding_override() const;

private:
  std_msgs::msg::Header header_;
  cv::Mat frame_;
  SensorMsgsImageStorageType storage_;
  bool is_bigendian_;
  std::optional<std::string> encoding_override_;
};

}  // namespace cv_bridge

static void fill_sensor_msgs_image_from_cvmat(
  const cv::Mat & cv_mat,
  sensor_msgs::msg::Image & image,
  const std_msgs::msg::Header & header,
  const std::optional<std::string> & encoding_override = std::nullopt)
{
  const bool yuv420_semi_planar = encoding_override.has_value() &&
    (encoding_override.value() == "nv12" || encoding_override.value() == "nv21");
  if (yuv420_semi_planar) {
    // The cv::Mat holds the Y plane followed by the half height interleaved UV plane
    if (cv_mat.type() != CV_8UC1 || (cv_mat.rows % 3) != 0 || (cv_mat.cols % 2) != 0) {
      throw std::runtime_error(
              "a " + encoding_override.value() + " image needs a CV_8UC1 cv::Mat with an even "
              "number of columns and a number of rows multiple of 3");
    }
    image.height = cv_mat.rows / 3 * 2;
  } else {
    image.height = cv_mat.rows;
  }
  image.width = cv_mat.cols;

  if (encoding_override.has_value() && !encoding_override.value().empty()) {
    image.encoding = encoding_override.value();
  } else {
    switch (cv_mat.type()) {
      case CV_8UC1:
        image.encoding = "mono8";
        break;
      case CV_8UC3:
        image.encoding = "bgr8";
        break;
      case CV_16SC1:
        image.encoding = "mono16";
        break;
      case CV_8UC4:
        image.encoding = "rgba8";
        break;
      default:
        throw std::runtime_error("unsupported encoding type");
    }
  }

  // The rows of a cropped cv::Mat are not contiguous, and only the pixels of its last row can be
  // read, not a full step. Copy the rows without the bytes between them.
  const size_t row_size = cv_mat.cols * cv_mat.elemSize();
  image.step = static_cast<sensor_msgs::msg::Image::_step_type>(row_size);
  image.data.resize(row_size * cv_mat.rows);
  for (int row = 0; row < cv_mat.rows; ++row) {
    memcpy(image.data.data() + row * row_size, cv_mat.ptr(row), row_size);
  }
  image.header = header;
}

/// Type adapter to publish and subscribe to cv_bridge::ROSCvMatContainer as
/// sensor_msgs::msg::Image.
template<>
struct rclcpp::TypeAdapter<cv_bridge::ROSCvMatContainer, sensor_msgs::msg::Image>
{
  /// Marks this adapter as specialized
  using is_specialized = std::true_type;
  /// The type used in the code
  using custom_type = cv_bridge::ROSCvMatContainer;
  /// The message sent over the topic
  using ros_message_type = sensor_msgs::msg::Image;

  /// Copy the image and the header of the container into a message.

  static void convert_to_ros_message(
    const custom_type & source,
    ros_message_type & destination)
  {
    fill_sensor_msgs_image_from_cvmat(
      source.cv_mat(), destination, source.header(), source.encoding_override());
  }

  /// Copy the message into the container, and reference it from its cv::Mat.
  static void convert_to_custom(
    const ros_message_type & source,
    custom_type & destination)
  {
    destination = cv_bridge::ROSCvMatContainer(source);
  }
};

#endif  // CV_BRIDGE__CV_MAT_SENSOR_MSGS_IMAGE_TYPE_ADAPTER_HPP_
