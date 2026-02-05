// Copyright 2008, 2019 Willow Garage, Inc., Andreas Klintberg, Joshua Whitley
// All rights reserved.
//
// Software License Agreement (BSD License 2.0)
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//
// * Redistributions of source code must retain the above copyright
//   notice, this list of conditions and the following disclaimer.
// * Redistributions in binary form must reproduce the above
//   copyright notice, this list of conditions and the following
//   disclaimer in the documentation and/or other materials provided
//   with the distribution.
// * Neither the name of {copyright_holder} nor the names of its
//   contributors may be used to endorse or promote products derived
//   from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
// "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
// LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
// FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
// COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
// INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
// BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
// LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
// ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <rclcpp/rclcpp.hpp>
#include <cv_bridge/cv_bridge.h>
#include <image_geometry/pinhole_camera_model.h>
#include <image_transport/image_transport.hpp>
#include <sensor_msgs/image_encodings.hpp>

#include <thread>
#include <memory>
#include <vector>

#include "tracetools_image_pipeline/tracetools.h"
#include "image_proc/rectify.hpp"

namespace image_proc
{

RectifyNode::RectifyNode(const rclcpp::NodeOptions & options)
: Node("RectifyNode", options)
{
  queue_size_ = this->declare_parameter("queue_size", 5);
  interpolation = this->declare_parameter("interpolation", 1);
  pub_rect_ = image_transport::create_publisher(this, "image_rect");
  subscribeToCamera();
}


// Handles (un)subscribing when clients (un)subscribe
void RectifyNode::subscribeToCamera()
{
  std::lock_guard<std::mutex> lock(connect_mutex_);

  /*
  *  SubscriberStatusCallback not yet implemented
  *
  if (pub_rect_.getNumSubscribers() == 0)
    sub_camera_.shutdown();
  else if (!sub_camera_)
  {
  */
  sub_camera_ = image_transport::create_camera_subscription(
    this, "image", std::bind(
      &RectifyNode::imageCb,
      this, std::placeholders::_1, std::placeholders::_2), "raw");
  // }
}
void RectifyNode::imageCb(
  const sensor_msgs::msg::Image::ConstSharedPtr & image_msg,
  const sensor_msgs::msg::CameraInfo::ConstSharedPtr & info_msg)
{
  RCLCPP_INFO(this->get_logger(), "[Debug] Callback triggered. Image: valid, CameraInfo: valid");

  // Publisher exists
  RCLCPP_INFO(this->get_logger(), "[Debug] Publisher subscribers: %zu", pub_rect_.getNumSubscribers());

  // Convert ROS image to OpenCV
  cv::Mat image;
  try {
    cv_bridge::CvImageConstPtr cv_ptr = cv_bridge::toCvCopy(image_msg, sensor_msgs::image_encodings::BGR8);
    image = cv_ptr->image;
    RCLCPP_INFO(this->get_logger(),
                "[Debug] Image converted to OpenCV (rows=%d cols=%d)", image.rows, image.cols);
  } catch (cv_bridge::Exception& e) {
    RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
    return;
  }

  RCLCPP_INFO(this->get_logger(),
            "[Debug] Camera model initialized from CameraInfo (w=%u h=%u)",
            info_msg->width, info_msg->height);

  RCLCPP_INFO(this->get_logger(),
    "[Debug] Camera K: [%f %f %f; %f %f %f; %f %f %f]",
    info_msg->k[0], info_msg->k[1], info_msg->k[2],
    info_msg->k[3], info_msg->k[4], info_msg->k[5],
    info_msg->k[6], info_msg->k[7], info_msg->k[8]);

  RCLCPP_INFO(this->get_logger(), "[Debug] Distortion coefficients D (size=%zu):", info_msg->d.size());
  for (size_t i = 0; i < info_msg->d.size(); ++i) {
      RCLCPP_INFO(this->get_logger(), "  D[%zu] = %f", i, info_msg->d[i]);
  }



  // Initialize camera model from CameraInfo
  model_.fromCameraInfo(info_msg);
  RCLCPP_INFO(this->get_logger(), "[Debug] Camera model initialized from CameraInfo");

cv::Matx33d K = model_.intrinsicMatrix();  // K
cv::Matx34d P = model_.projectionMatrix(); // P
RCLCPP_INFO(get_logger(), "[Debug] Camera K: [%f %f %f; %f %f %f; %f %f %f]",
            K(0,0), K(0,1), K(0,2),
            K(1,0), K(1,1), K(1,2),
            K(2,0), K(2,1), K(2,2));

RCLCPP_INFO(get_logger(), "[Debug] Camera P: [%f %f %f %f; %f %f %f %f; %f %f %f %f]",
            P(0,0), P(0,1), P(0,2), P(0,3),
            P(1,0), P(1,1), P(1,2), P(1,3),
            P(2,0), P(2,1), P(2,2), P(2,3));



  // Resize if necessary
  if (image.rows != info_msg->height || image.cols != info_msg->width) {
    RCLCPP_INFO(this->get_logger(),
                "[Debug] Resizing image from (%d,%d) to match CameraInfo (%u,%u)",
                image.rows, image.cols, info_msg->width, info_msg->height);
    cv::resize(image, image, cv::Size(info_msg->width, info_msg->height));
    RCLCPP_INFO(this->get_logger(), "[Debug] Resize complete");
  }

  // Rectify
  // Get rectification maps from the camera model
  cv::Mat map1, map2;
  RCLCPP_INFO(this->get_logger(), "[Debug] Image type before rectify: %d", image.type());
  
  try {
    // Get the rectification maps
    cv::Size image_size(info_msg->width, info_msg->height);
    
    // Get camera matrices
    cv::Mat K(3, 3, CV_64F);
    cv::Mat D(info_msg->d.size(), 1, CV_64F);
    cv::Mat R(3, 3, CV_64F);
    cv::Mat P(3, 4, CV_64F);
    
    // Fill K matrix
    for (int i = 0; i < 9; i++) {
      K.at<double>(i) = info_msg->k[i];
    }
    
    // Fill D matrix
    for (size_t i = 0; i < info_msg->d.size(); i++) {
      D.at<double>(i) = info_msg->d[i];
    }
    
    // Fill R matrix
    for (int i = 0; i < 9; i++) {
      R.at<double>(i) = info_msg->r[i];
    }
    
    // Fill P matrix
    for (int i = 0; i < 12; i++) {
      P.at<double>(i) = info_msg->p[i];
    }
    
    RCLCPP_INFO(this->get_logger(), "[Debug] Computing rectification maps");
    
    // Compute rectification maps
    cv::initUndistortRectifyMap(K, D, R, P(cv::Rect(0,0,3,3)), image_size, CV_32FC1, map1, map2);
    
    RCLCPP_INFO(this->get_logger(), "[Debug] Applying remap");
    
    // Apply rectification
    cv::Mat rect;
    cv::remap(image, rect, map1, map2, interpolation);
    
    RCLCPP_INFO(this->get_logger(), "[Debug] Rectification complete (rect: %dx%d type=%d)", 
                rect.rows, rect.cols, rect.type());
    
    if (rect.empty()) {
      RCLCPP_ERROR(this->get_logger(), "Rectified image is empty");
      return;
    }

    // Publish rectified image
    sensor_msgs::msg::Image::SharedPtr rect_msg =
      cv_bridge::CvImage(image_msg->header, sensor_msgs::image_encodings::BGR8, rect).toImageMsg();
    pub_rect_.publish(rect_msg);
    RCLCPP_INFO(this->get_logger(), "[Debug] Rectified image published");
    
  } catch (cv::Exception& e) {
    RCLCPP_ERROR(this->get_logger(), "OpenCV exception during rectification: %s", e.what());
    return;
  } catch (std::exception& e) {
    RCLCPP_ERROR(this->get_logger(), "Exception during rectification: %s", e.what());
    return;
  }
}



}  // namespace image_proc

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(image_proc::RectifyNode)
