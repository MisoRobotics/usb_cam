/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2014, Robert Bosch LLC.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the Robert Bosch nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 *********************************************************************/

#include <cstring>
#include <filesystem>

#include <camera_info_manager/camera_info_manager.h>
#include <image_transport/image_transport.h>
#include <memory>
#include <misocpp/diagnostic_updater_wrapper.h>
#include <ros/ros.h>
#include <sensor_msgs/CompressedImage.h>
#include <sstream>
#include <std_srvs/Empty.h>
#include <std_srvs/SetBool.h>
#include <thread>
#include <usb_cam/detection_roi.h>
#include <usb_cam/device_utils.h>
#include <usb_cam/half_res.h>
#include <usb_cam/usb_cam.h>
#include <vector>
#include <xmlrpcpp/XmlRpcValue.h>

namespace usb_cam {

namespace {
// udev lists e.g. /dev/video0; flippy-config may use /dev/v4l/by-path/...
// symlinks to the same node.
std::string resolve_v4l_device_path(const std::string &p) {
  try {
    return std::filesystem::weakly_canonical(p).string();
  } catch (const std::exception &) {
    return p;
  }
}
} // namespace

//! \brief Manual Mode on V4L2 auto_exposure setting
const int AUTO_EXPOSURE_MANUAL_MODE = 1;

//! \brief Aperture Priority Mode on V4L2 auto_exposure setting
const int AUTO_EXPOSURE_APERTURE_PRIORITY_MODE = 3;

//! \brief Delay time in seconds to wait before set auto_exposure setting
const int WAIT_CHANGING_AUTO_EXPOSURE_SEC = 2;

//! \brief Write and read-back attempts for camera controls. A UVC control
//! write can fail transiently ("Protocol error") right after an auto mode
//! change, e.g. auto_exposure or white_balance_automatic, which would
//! otherwise leave the camera on the value that auto mode picked.
const int CONTROL_WRITE_ATTEMPTS = 5;

//! \brief Delay in seconds between control write attempts
const double CONTROL_WRITE_RETRY_DELAY_SEC = 0.5;

//! \brief Timer period in seconds between calls to reset camera exposure
//! setting
const double AUTO_RESET_EXPOSURE_PERIOD = 60.0;

//! \brief Timer period in seconds between calls to reset camera exposure
//! setting
const double ONE_SHOT_RESET_EXPOSURE_WAIT = 1.0;

class UsbCamNode {
  misocpp::DiagnosticHeartbeat heartbeat_;
  std::unique_ptr<misocpp::DiagnosticFrequency> diag_freq_image_raw_{nullptr};
  std::unique_ptr<misocpp::DiagnosticFrequency> diag_freq_camera_info_{nullptr};
  double expected_freq_, auto_reset_exposure_period_;
  ros::Timer auto_reset_exposure_timer_;
  bool enable_auto_reset_exposure_;

public:
  // private ROS node handle
  ros::NodeHandle node_;

  // shared image message
  sensor_msgs::Image img_;
  sensor_msgs::CompressedImage compressed_img_;
  // image_raw, camera_info and image_compressed are each published only while
  // they have subscribers; camera_info is a plain publisher (not part of the
  // image_transport publisher), so it is tracked separately.
  image_transport::Publisher image_pub_;
  ros::Publisher camera_info_pub_;
  ros::Publisher compressed_image_pub_;

  // Detection-ROI crop: the rectangle of the image that aruco_detect searches,
  // derived from the same blacklist_regions / detection_roi_margin_px params
  // aruco_detect reads. Published on ~roi/image_raw and ~roi/camera_info
  // (camera_info.roi holds the offset and size).
  image_transport::CameraPublisher roi_pub_;
  sensor_msgs::Image roi_img_;
  bool publish_detection_roi_{false};
  std::string detection_roi_param_ns_;
  double detection_roi_refresh_period_{10.0};
  ros::Time last_roi_param_refresh_;
  // (x, y) points of each blacklist polygon
  std::vector<std::vector<std::pair<int, int>>> roi_region_points_;
  int roi_margin_px_{100};
  bool have_roi_params_{false};

  // Scaled-down output (default ~image_1080 / ~image_1080_info at half
  // resolution). Same result as the image_proc/resize nodes the GPU feeds used,
  // but resized here from the frame this node already decodes, only while
  // subscribed and at most half_res_max_rate Hz.
  image_transport::Publisher half_res_pub_;
  ros::Publisher half_res_info_pub_;
  sensor_msgs::Image half_res_img_;
  bool publish_half_res_{false};
  double half_res_scale_{0.5};
  int half_res_interpolation_{3}; // cv::INTER_AREA
  double half_res_max_rate_{0.0}; // Hz, <= 0 means every frame
  ros::Time last_half_res_pub_;
  bool roi_params_warned_{false};

  // parameters
  std::string video_device_name_, io_method_name_, pixel_format_name_,
      camera_name_, camera_info_url_;
  std::string serial_number_;
  bool streaming_status_;
  int image_width_, image_height_, framerate_, bits_per_pixel_, exposure_,
      brightness_, contrast_, saturation_, sharpness_, focus_, white_balance_,
      gain_, power_line_frequency_, gamma_, backlight_compensation_;
  bool autofocus_, autoexposure_, auto_white_balance_;
  bool init_cam_reset_;
  boost::shared_ptr<camera_info_manager::CameraInfoManager> cinfo_;

  UsbCam cam_;

  ros::ServiceServer service_start_, service_stop_,
      service_auto_reset_exposure_, reset_exposure_;

  bool service_start_cap(std_srvs::Empty::Request &,
                         std_srvs::Empty::Response &) {
    cam_.start_capturing();
    return true;
  }

  bool reset_exposure_call(std_srvs::Empty::Request &,
                           std_srvs::Empty::Response &) {
    ros::Rate srv_rate(5);
    bool timeout = 20.0;
    float start_time = ros::Time::now().toSec();
    while (node_.ok() && (ros::Time::now().toSec() - start_time < timeout)) {
      if (init_cam_reset_) {
        break;
      }
      srv_rate.sleep();
    }
    resetExposureSettings();
    return true;
  }

  bool service_stop_cap(std_srvs::Empty::Request &,
                        std_srvs::Empty::Response &) {
    cam_.stop_capturing();
    return true;
  }

  bool service_auto_reset_exposure(std_srvs::SetBool::Request &req,
                                   std_srvs::SetBool::Response &res) {
    enable_auto_reset_exposure_ = req.data;
    res.success = true;
    res.message = "";
    return true;
  }

  UsbCamNode() : node_("~") {
    // advertise the main image topic
    image_transport::ImageTransport it(node_);
    image_pub_ = it.advertise("image_raw", 1);
    camera_info_pub_ = node_.advertise<sensor_msgs::CameraInfo>(
        image_pub_.getTopic().substr(
            0, image_pub_.getTopic().find_last_of('/') + 1) +
            "camera_info",
        1);
    compressed_image_pub_ =
        node_.advertise<sensor_msgs::CompressedImage>("image_compressed", 1);

    // Detection-ROI crop topic (see roi_pub_).
    node_.param("publish_detection_roi", publish_detection_roi_, true);
    node_.param("detection_roi_param_ns", detection_roi_param_ns_,
                std::string("aruco_detect"));
    node_.param("detection_roi_refresh_period", detection_roi_refresh_period_,
                10.0);
    if (publish_detection_roi_) {
      roi_pub_ = it.advertiseCamera("roi/image_raw", 1);
    }

    // Scaled-down output (see half_res_pub_).
    std::string half_res_topic;
    node_.param("publish_half_res", publish_half_res_, false);
    node_.param("half_res_topic", half_res_topic, std::string("image_1080"));
    node_.param("half_res_scale", half_res_scale_, 0.5);
    node_.param("half_res_interpolation", half_res_interpolation_, 3);
    node_.param("half_res_max_rate", half_res_max_rate_, 0.0);
    if (publish_half_res_) {
      half_res_pub_ = it.advertise(half_res_topic, 1);
      half_res_info_pub_ =
          node_.advertise<sensor_msgs::CameraInfo>(half_res_topic + "_info", 1);
    }

    // grab the parameters
    node_.param("serial_no", serial_number_, std::string(""));
    node_.param("video_device", video_device_name_, std::string("/dev/video0"));
    node_.param("brightness", brightness_, -1); // 0-255, -1 "leave alone"
    node_.param("contrast", contrast_, -1);     // 0-255, -1 "leave alone"
    node_.param("saturation", saturation_, -1); // 0-255, -1 "leave alone"
    node_.param("sharpness", sharpness_, -1);   // 0-255, -1 "leave alone"
    // possible values: mmap, read, userptr
    node_.param("io_method", io_method_name_, std::string("mmap"));
    node_.param("image_width", image_width_, 640);
    node_.param("image_height", image_height_, 480);
    node_.param("framerate", framerate_, 30);
    // possible values: yuyv, uyvy, mjpeg, yuvmono10, rgb24
    node_.param("pixel_format", pixel_format_name_, std::string("mjpeg"));
    node_.param("bits_per_pixel", bits_per_pixel_, 12);
    // enable/disable autofocus
    node_.param("autofocus", autofocus_, false);
    node_.param("focus", focus_, -1); // 0-255, -1 "leave alone"
    // enable/disable autoexposure
    node_.param("autoexposure", autoexposure_, true);
    node_.param("auto_reset_exposure_period", auto_reset_exposure_period_,
                AUTO_RESET_EXPOSURE_PERIOD); // No reset if < 0
    node_.param("exposure", exposure_, 100);
    node_.param("gain", gain_, -1); // 0-100?, -1 "leave alone"
    // enable/disable auto white balance temperature
    node_.param("auto_white_balance", auto_white_balance_, true);
    node_.param("white_balance", white_balance_, 4000);
    node_.param("power_line_frequency", power_line_frequency_, 1);
    node_.param("gamma", gamma_, 50);
    node_.param("backlight_compensation", backlight_compensation_, 1);

    // load the camera info
    node_.param("camera_frame_id", img_.header.frame_id,
                std::string("head_camera"));
    node_.param("camera_name", camera_name_, std::string("head_camera"));
    node_.param("camera_info_url", camera_info_url_, std::string(""));

    bool publish_luma_only = false;
    node_.param("publish_luma_only", publish_luma_only, publish_luma_only);
    cinfo_.reset(new camera_info_manager::CameraInfoManager(node_, camera_name_,
                                                            camera_info_url_));

    init_cam_reset_ = false;

    // create Services
    service_start_ = node_.advertiseService(
        "start_capture", &UsbCamNode::service_start_cap, this);
    service_stop_ = node_.advertiseService("stop_capture",
                                           &UsbCamNode::service_stop_cap, this);
    reset_exposure_ = node_.advertiseService(
        "manual_reset_exposure", &UsbCamNode::reset_exposure_call, this);
    service_auto_reset_exposure_ = node_.advertiseService(
        "reset_exposure", &UsbCamNode::service_auto_reset_exposure, this);

    if (!serial_number_.empty()) {
      str_map map_dev_serial = get_serial_dev_info();
      clear_unsupported_devices(map_dev_serial, pixel_format_name_);

      std::vector<std::string> serial_matches;
      for (const auto &dev_serial : map_dev_serial) {
        if (serial_number_ == dev_serial.second) {
          serial_matches.push_back(dev_serial.first);
        }
      }

      if (serial_matches.empty()) {
        ROS_FATAL("USB camera with serial number '%s' cannot be found.",
                  serial_number_.c_str());
        node_.shutdown();
        return;
      }

      if (serial_matches.size() == 1) {
        video_device_name_ = serial_matches.front();
      } else {
        // Several V4L nodes can report the same USB serial; keep the
        // `video_device` param (e.g. by-path) when it resolves to the same dev
        // node as one of the udev entries.
        const std::string wanted_resolved =
            resolve_v4l_device_path(video_device_name_);
        bool device_ok = false;
        for (const auto &path : serial_matches) {
          if (resolve_v4l_device_path(path) == wanted_resolved) {
            device_ok = true;
            break;
          }
        }
        if (!device_ok) {
          std::ostringstream oss;
          oss << "USB serial '" << serial_number_
              << "' matches several devices; set per-camera video_device "
                 "in world_launch (e.g. /dev/v4l/by-path/...). Candidates:";
          for (const auto &path : serial_matches) {
            oss << ' ' << path;
          }
          ROS_FATAL("%s", oss.str().c_str());
          node_.shutdown();
          return;
        }
      }
    }

    // check for default camera info
    if (!cinfo_->isCalibrated()) {
      cinfo_->setCameraName(video_device_name_);
      sensor_msgs::CameraInfo camera_info;
      camera_info.header.frame_id = img_.header.frame_id;
      camera_info.width = image_width_;
      camera_info.height = image_height_;
      cinfo_->setCameraInfo(camera_info);
    }

    if (publish_luma_only && pixel_format_name_ != "mjpeg") {
      ROS_WARN("%s: publish_luma_only requires pixel_format mjpeg; publishing "
               "full color instead.",
               camera_name_.c_str());
      publish_luma_only = false;
    }
    cam_.set_publish_luma_only(publish_luma_only);

    ROS_INFO("Starting '%s' (%s) at %dx%d via %s (%s %d bpp) at %i FPS%s",
             camera_name_.c_str(), video_device_name_.c_str(), image_width_,
             image_height_, io_method_name_.c_str(), pixel_format_name_.c_str(),
             bits_per_pixel_, framerate_,
             publish_luma_only ? " [MJPEG luma -> mono8]" : "");
    if (pixel_format_name_ != "mjpeg") {
      ROS_WARN(
          "%s: image_compressed is only published when pixel_format is mjpeg.",
          camera_name_.c_str());
    }

    // set the IO method
    UsbCam::io_method io_method =
        UsbCam::io_method_from_string(io_method_name_);
    if (io_method == UsbCam::IO_METHOD_UNKNOWN) {
      ROS_FATAL("Unknown IO method '%s'", io_method_name_.c_str());
      node_.shutdown();
      return;
    }

    // set the pixel format
    UsbCam::pixel_format pixel_format =
        UsbCam::pixel_format_from_string(pixel_format_name_);
    if (pixel_format == UsbCam::PIXEL_FORMAT_UNKNOWN) {
      ROS_FATAL("Unknown pixel format '%s'", pixel_format_name_.c_str());
      node_.shutdown();
      return;
    }

    // start the camera
    cam_.start(video_device_name_.c_str(), io_method, pixel_format,
               bits_per_pixel_, image_width_, image_height_, framerate_);

    // set camera parameters
    if (brightness_ >= 0) {
      setControl("brightness", brightness_);
    }

    if (contrast_ >= 0) {
      setControl("contrast", contrast_);
    }

    if (saturation_ >= 0) {
      setControl("saturation", saturation_);
    }

    if (sharpness_ >= 0) {
      setControl("sharpness", sharpness_);
    }

    if (gain_ >= 0) {
      setControl("gain", gain_);
    }

    if (power_line_frequency_ >= 0) {
      setControl("power_line_frequency", power_line_frequency_);
    }

    if (gamma_ >= 0) {
      setControl("gamma", gamma_);
    }

    if (backlight_compensation_ >= 0) {
      setControl("backlight_compensation", backlight_compensation_);
    }

    // check auto white balance
    if (auto_white_balance_) {
      // The camera picks the white balance, so there is nothing to check.
      cam_.set_v4l_parameter("white_balance_automatic", 1);
    } else {
      setModeControl("white_balance_automatic", 0);
      setControl("white_balance_temperature", white_balance_);
    }

    // Just loading the file configuration without reset exposure routine.
    if (!autoexposure_) {
      setManualExposure();
    } else {
      // turn on exposure auto control
      setModeControl("auto_exposure", AUTO_EXPOSURE_APERTURE_PRIORITY_MODE);
    }

    // check auto focus
    if (autofocus_) {
      cam_.set_auto_focus(1);
      setModeControl("focus_auto", 1);
    } else {
      setModeControl("focus_auto", 0);
      if (focus_ >= 0) {
        setControl("focus_absolute", focus_);
      }
    }

    std::string ns = ros::this_node::getNamespace();
    expected_freq_ = static_cast<double>(framerate_);
    std::filesystem::path topic = ns;
    topic /= image_pub_.getTopic();
    diag_freq_image_raw_ = std::make_unique<misocpp::DiagnosticFrequency>(
        topic.c_str(), expected_freq_, expected_freq_);
    ROS_ASSERT(diag_freq_image_raw_);
    std::string s(topic);
    s = s.erase(s.rfind('/'), std::string::npos);
    topic = s;
    topic /= "camera_info";
    diag_freq_camera_info_ = std::make_unique<misocpp::DiagnosticFrequency>(
        topic.c_str(), expected_freq_, expected_freq_);
    ROS_ASSERT(diag_freq_camera_info_);

    enable_auto_reset_exposure_ = true;
    bool timer_oneshot = auto_reset_exposure_period_ <= 0;
    double timer_period = timer_oneshot ? ONE_SHOT_RESET_EXPOSURE_WAIT
                                        : auto_reset_exposure_period_;
    auto_reset_exposure_timer_ = node_.createTimer(
        ros::Duration(timer_period),
        boost::bind(&UsbCamNode::checkAutoResetExposure, this, _1),
        timer_oneshot);
  }

  virtual ~UsbCamNode() { cam_.shutdown(); }

  /**
   * (Re)load the blacklist regions and margin that aruco_detect uses. Called
   * periodically so the crop follows changes and works regardless of startup
   * order.
   */
  void refreshDetectionRoiParams() {
    last_roi_param_refresh_ = ros::Time::now();
    // Relative names resolve under this node's private namespace
    // (<cameras>/<camera_name>/aruco_detect/...), where aruco_detect's params
    // live.
    const std::string ns =
        detection_roi_param_ns_.empty() ? "" : detection_roi_param_ns_ + "/";

    XmlRpc::XmlRpcValue regions_param;
    std::vector<std::vector<std::pair<int, int>>> region_points;
    bool ok = node_.getParam(ns + "blacklist_regions", regions_param) &&
              regions_param.getType() == XmlRpc::XmlRpcValue::TypeArray;
    for (int i = 0; ok && i < regions_param.size(); ++i) {
      XmlRpc::XmlRpcValue &region = regions_param[i];
      if (region.getType() != XmlRpc::XmlRpcValue::TypeArray) {
        ok = false;
        break;
      }
      std::vector<std::pair<int, int>> points;
      for (int j = 0; j < region.size(); ++j) {
        XmlRpc::XmlRpcValue &point = region[j];
        if (point.getType() != XmlRpc::XmlRpcValue::TypeArray ||
            point.size() != 2 ||
            point[0].getType() != XmlRpc::XmlRpcValue::TypeInt ||
            point[1].getType() != XmlRpc::XmlRpcValue::TypeInt) {
          ok = false;
          break;
        }
        points.emplace_back(static_cast<int>(point[0]),
                            static_cast<int>(point[1]));
      }
      region_points.push_back(points);
    }

    int margin_px = 100; // aruco_detect default
    node_.param(ns + "detection_roi_margin_px", margin_px, margin_px);

    if (!ok) {
      if (have_roi_params_ || !roi_params_warned_) {
        ROS_WARN("%s: %s is missing or invalid; ~roi/image_raw carries the "
                 "full frame until it is available.",
                 camera_name_.c_str(),
                 node_.resolveName(ns + "blacklist_regions").c_str());
        roi_params_warned_ = true;
      }
      have_roi_params_ = false;
      roi_region_points_.clear();
      return;
    }
    if (!have_roi_params_ || region_points != roi_region_points_ ||
        margin_px != roi_margin_px_) {
      ROS_INFO(
          "%s: loaded %zu blacklist regions (margin %d px) for ~roi/image_raw",
          camera_name_.c_str(), region_points.size(), margin_px);
    }
    roi_region_points_ = region_points;
    roi_margin_px_ = margin_px;
    have_roi_params_ = true;
  }

  /** Publish the detection-ROI crop of img_ on ~roi/image_raw (full frame if no
   * crop can be derived). */
  void publishDetectionRoi(const sensor_msgs::CameraInfo &full_info) {
    if ((ros::Time::now() - last_roi_param_refresh_).toSec() >=
        detection_roi_refresh_period_) {
      refreshDetectionRoiParams();
    }

    const int width = static_cast<int>(img_.width);
    const int height = static_cast<int>(img_.height);
    if (width <= 0 || height <= 0 || img_.step == 0)
      return;

    DetectionRoi roi;
    if (!have_roi_params_ ||
        !deriveDetectionRoiFromBlacklist(roi_region_points_, width, height,
                                         roi_margin_px_, roi)) {
      roi.x = 0;
      roi.y = 0;
      roi.width = width;
      roi.height = height;
    }

    const size_t bytes_per_pixel = img_.step / img_.width;
    const size_t src_offset = static_cast<size_t>(roi.x) * bytes_per_pixel;
    const size_t row_bytes = static_cast<size_t>(roi.width) * bytes_per_pixel;

    roi_img_.header = img_.header;
    roi_img_.encoding = img_.encoding;
    roi_img_.is_bigendian = img_.is_bigendian;
    roi_img_.height = static_cast<uint32_t>(roi.height);
    roi_img_.width = static_cast<uint32_t>(roi.width);
    roi_img_.step = static_cast<uint32_t>(row_bytes);
    roi_img_.data.resize(row_bytes * roi.height);
    for (int row = 0; row < roi.height; ++row) {
      std::memcpy(&roi_img_.data[row * row_bytes],
                  &img_.data[(roi.y + row) * img_.step + src_offset],
                  row_bytes);
    }

    // Standard ROS convention: width/height stay the full sensor size, roi
    // gives the crop.
    sensor_msgs::CameraInfo roi_info = full_info;
    roi_info.roi.x_offset = static_cast<uint32_t>(roi.x);
    roi_info.roi.y_offset = static_cast<uint32_t>(roi.y);
    roi_info.roi.width = static_cast<uint32_t>(roi.width);
    roi_info.roi.height = static_cast<uint32_t>(roi.height);
    roi_info.roi.do_rectify = false;

    roi_pub_.publish(roi_img_, roi_info);
  }

  /** Publish the scaled-down copy of img_ and its camera_info. */
  void publishHalfRes(const sensor_msgs::CameraInfo &full_info) {
    if (!resizeImageMsg(img_, half_res_scale_, half_res_scale_,
                        half_res_interpolation_, half_res_img_)) {
      ROS_WARN_THROTTLE(10.0, "%s: cannot scale %s images for %s",
                        camera_name_.c_str(), img_.encoding.c_str(),
                        half_res_pub_.getTopic().c_str());
      return;
    }
    half_res_pub_.publish(half_res_img_);
    half_res_info_pub_.publish(
        scaleCameraInfo(full_info, half_res_scale_, half_res_scale_));
  }

  bool take_and_send_image() {
    // Only decode and publish image_raw / roi/image_raw while someone
    // subscribes to them.
    const bool image_raw_wanted = image_pub_.getNumSubscribers() > 0;
    const bool roi_wanted =
        publish_detection_roi_ && roi_pub_.getNumSubscribers() > 0;
    // camera_info and image_compressed are likewise only produced while
    // subscribed.
    const bool camera_info_wanted = camera_info_pub_.getNumSubscribers() > 0;
    const bool compressed_wanted =
        compressed_image_pub_.getNumSubscribers() > 0;
    // Scaled output: only while subscribed, rate-limited like
    // topic_tools/throttle.
    const ros::Time now = ros::Time::now();
    const bool half_res_wanted =
        publish_half_res_ && half_res_pub_.getNumSubscribers() > 0 &&
        (half_res_max_rate_ <= 0.0 || last_half_res_pub_.isZero() ||
         (now - last_half_res_pub_).toSec() >= 1.0 / half_res_max_rate_);
    cam_.set_decode_enabled(image_raw_wanted || roi_wanted || half_res_wanted);
    cam_.set_compressed_enabled(compressed_wanted);

    // grab the image
    if (!cam_.grab_image(&img_)) {
      ros::shutdown();
    }

    if (image_raw_wanted) {
      image_pub_.publish(img_);
    }

    // The camera info is also the source for the roi and scaled outputs.
    if (camera_info_wanted || roi_wanted || half_res_wanted) {
      sensor_msgs::CameraInfoPtr ci(
          new sensor_msgs::CameraInfo(cinfo_->getCameraInfo()));
      ci->header.frame_id = img_.header.frame_id;
      ci->header.stamp = img_.header.stamp;

      if (camera_info_wanted) {
        camera_info_pub_.publish(ci);
      }
      if (roi_wanted) {
        publishDetectionRoi(*ci);
      }
      if (half_res_wanted) {
        last_half_res_pub_ = now;
        publishHalfRes(*ci);
      }
    }
    // Tick for every captured frame, so the diagnostics reflect the camera
    // rate even while nothing is subscribed to these topics.
    diag_freq_camera_info_->tick();
    diag_freq_image_raw_->tick();

    if (compressed_wanted) {
      compressed_img_.header = img_.header;
      if (cam_.fill_compressed_image(&compressed_img_)) {
        compressed_image_pub_.publish(compressed_img_);
      }
    }

    return true;
  }

  void resetExposureSettings() {
    // Set auto exposure to on
    setModeControl("auto_exposure", AUTO_EXPOSURE_APERTURE_PRIORITY_MODE);

    std::this_thread::sleep_for(
        std::chrono::seconds{WAIT_CHANGING_AUTO_EXPOSURE_SEC});

    // Switch back to manual exposure and apply the configured level
    setManualExposure(WAIT_CHANGING_AUTO_EXPOSURE_SEC);
  }

  /**
   * Put the camera in manual exposure mode at the configured exposure level,
   * verifying each control reads back and retrying if it does not.
   *
   * @param settle_sec Seconds to wait after the mode change before writing
   *     the exposure level.
   * @return false if either control could not be applied.
   */
  bool setManualExposure(int settle_sec = 0) {
    const bool mode_ok =
        setModeControl("auto_exposure", AUTO_EXPOSURE_MANUAL_MODE);
    if (settle_sec > 0)
      std::this_thread::sleep_for(std::chrono::seconds{settle_sec});
    const bool level_ok =
        exposure_ < 0 || setControl("exposure_time_absolute", exposure_);
    const bool gain_ok = gain_ < 0 || setControl("gain", gain_);
    return mode_ok && level_ok && gain_ok;
  }

  /**
   * Set a camera control, read it back, and retry until it sticks.
   *
   * @param value Changed to the nearest value the control accepts, if it does
   *     not accept this one, so later writes use that value.
   * @return false if the control could not be applied.
   */
  bool setControl(const std::string &param, int &value) {
    return cam_.set_v4l_parameter_verified(param, value, CONTROL_WRITE_ATTEMPTS,
                                           CONTROL_WRITE_RETRY_DELAY_SEC);
  }

  /** setControl() for a fixed value, such as an auto mode switch. */
  bool setModeControl(const std::string &param, int value) {
    return setControl(param, value);
  }

  void checkAutoResetExposure(const ros::TimerEvent &) {
    if (enable_auto_reset_exposure_) {
      resetExposureSettings();
    }
    init_cam_reset_ = true;
  }

  bool spin() {
    ros::Rate loop_rate(this->framerate_);
    while (node_.ok()) {
      if (cam_.is_capturing() && !cam_.is_changing_config()) {
        if (!take_and_send_image())
          ROS_WARN("USB camera did not respond in time.");
      }
      heartbeat_.update();
      loop_rate.sleep();
    }
    return true;
  }
};

} // namespace usb_cam

int main(int argc, char **argv) {
  ros::init(argc, argv, "usb_cam");
  // Will need more threads if we add more callbacks
  ros::AsyncSpinner spinner{2};
  spinner.start();
  usb_cam::UsbCamNode a;
  a.spin();
  return EXIT_SUCCESS;
}
