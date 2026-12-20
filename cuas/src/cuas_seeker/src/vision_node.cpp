#include "cuas_seeker/vision_node.hpp"

#include "cuas_core/kalibr_camchain.hpp"
#include "cuas_core/kinematics.hpp"
#include "cuas_onboard/conversions.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <opencv2/imgproc.hpp>

#include <exception>
#include <string>

namespace cuas_seeker {

VisionNode::VisionNode(const rclcpp::NodeOptions& options) : rclcpp::Node("cuas_seeker", options) {
  declare_parameter("backend", std::string("opencv_blob"));  // opencv_blob | yolox_ort | yolox_onnx | yolox_tensorrt
  declare_parameter("model_path", std::string(""));
  declare_parameter("width", 640);
  declare_parameter("height", 480);
  declare_parameter("fov_az_rad", 1.745);  // ~100° strapdown MVP
  declare_parameter("fov_el_rad", 1.22);
  declare_parameter("dnn_idle_in_midcourse", true);
  declare_parameter("engine_imgsz", 1280);  // TensorRT FP16 contract
  declare_parameter("conf_thresh", 0.25);
  declare_parameter("nms_iou", 0.45);  // vision/detect/src/detector.cpp
  declare_parameter("class_layout", std::string("program"));  // program | coco
  declare_parameter("letterbox_style", std::string("center"));  // center = detector.cpp; topleft = Megvii
  declare_parameter("input_scale", 1.0 / 255.0);  // detector.cpp RGB/255; native Megvii is 1.0
  declare_parameter("r_seeker_min_m", 25.0);
  declare_parameter("r_seeker_lock_m", 400.0);
  declare_parameter("min_quality", 0.55);
  declare_parameter("target_size_m", 0.40);
  declare_parameter("lock_min_conf", 0.45);
  declare_parameter("lock_min_box_side_px", 6.0);
  declare_parameter("lock_min_box_area_px", 64.0);
  declare_parameter("lock_quality_min", 0.6);
  declare_parameter("camchain_yaml", std::string(""));
  declare_parameter("require_canister_launch", false);

  require_canister_launch_ = get_parameter("require_canister_launch").as_bool();
  canister_airborne_ = !require_canister_launch_;
  canister_hatch_open_ = !require_canister_launch_;

  cam_ = cuas::CameraModel::from_fov(get_parameter("width").as_int(), get_parameter("height").as_int(),
                                     get_parameter("fov_az_rad").as_double(),
                                     get_parameter("fov_el_rad").as_double());
  cuas::KalibrCamchain camchain = cuas::sil_placeholder_camchain();
  std::string camchain_path = get_parameter("camchain_yaml").as_string();
  if (camchain_path.empty()) {
    try {
      camchain_path = ament_index_cpp::get_package_share_directory("cuas_core") +
                      "/config/camchain-imucam-sil.yaml";
    } catch (const std::exception&) {
      camchain_path.clear();
    }
  }
  if (!camchain_path.empty()) {
    std::string err;
    if (cuas::load_kalibr_camchain(camchain_path, &camchain, &err)) {
      cam_ = cuas::camera_from_camchain(camchain);
      RCLCPP_INFO(get_logger(), "Loaded Kalibr-shaped camchain %s (measured=%s)",
                  camchain_path.c_str(), camchain.measured ? "true" : "false");
      if (!camchain.measured) {
        RCLCPP_WARN(get_logger(),
                    "T_cam_imu is a SIL placeholder; cannot run Kalibr without a camera (%s)",
                    camchain.reason.c_str());
      }
    } else {
      RCLCPP_WARN(get_logger(), "camchain load failed (%s); using compiled SIL T_cam_imu",
                  err.c_str());
      camchain = cuas::sil_placeholder_camchain();
    }
  }
  dnn_idle_in_midcourse_ = get_parameter("dnn_idle_in_midcourse").as_bool();
  gates_.r_seeker_min_m = get_parameter("r_seeker_min_m").as_double();
  gates_.r_seeker_lock_m = get_parameter("r_seeker_lock_m").as_double();
  gates_.q_lock_min = get_parameter("min_quality").as_double();
  gates_.target_size_m_default = get_parameter("target_size_m").as_double();

  cuas_vision::YoloxConfig ycfg;
  ycfg.imgsz = get_parameter("engine_imgsz").as_int();
  ycfg.conf_thresh = static_cast<float>(get_parameter("conf_thresh").as_double());
  ycfg.nms_iou = static_cast<float>(get_parameter("nms_iou").as_double());
  ycfg.input_scale = static_cast<float>(get_parameter("input_scale").as_double());
  ycfg.class_layout = get_parameter("class_layout").as_string() == "coco"
                          ? cuas_vision::YoloxClassLayout::Coco
                          : cuas_vision::YoloxClassLayout::Program;
  ycfg.letterbox_style = get_parameter("letterbox_style").as_string() == "topleft"
                             ? cuas_vision::LetterboxStyle::TopLeft
                             : cuas_vision::LetterboxStyle::Center;

  cuas_vision::PipelineConfig cfg;
  cfg.cam = cam_;
  cfg.gates = gates_;
  cfg.handover = cuas::handover_from_gates(gates_);
  cfg.handover.camchain = camchain;
  cfg.lock.min_conf = static_cast<float>(get_parameter("lock_min_conf").as_double());
  cfg.lock.min_box_side_px = static_cast<float>(get_parameter("lock_min_box_side_px").as_double());
  cfg.lock.min_box_area_px = static_cast<float>(get_parameter("lock_min_box_area_px").as_double());
  cfg.lock.lock_quality_min = static_cast<float>(get_parameter("lock_quality_min").as_double());
  cfg.wingspan_m = get_parameter("target_size_m").as_double();
  pipe_ = std::make_unique<cuas_vision::VisionPipeline>(
      cuas_vision::create_detector(get_parameter("backend").as_string(),
                                   get_parameter("model_path").as_string(), ycfg),
      cfg);

  const auto qos = rclcpp::QoS(5).best_effort();
  sub_img_ = create_subscription<sensor_msgs::msg::Image>(
      "/camera/image_raw", qos, std::bind(&VisionNode::on_image, this, std::placeholders::_1));
  sub_own_ = create_subscription<cuas_msgs::msg::OwnshipState>(
      "/cuas/px4/ownship", qos, std::bind(&VisionNode::on_ownship, this, std::placeholders::_1));
  sub_fused_ = create_subscription<cuas_msgs::msg::FusedTrack>(
      "/cuas/onboard/fused_track", qos, std::bind(&VisionNode::on_fused, this, std::placeholders::_1));
  sub_des_ = create_subscription<cuas_msgs::msg::TargetDesignation>(
      "/cuas/ground/target_designation", rclcpp::QoS(1).reliable().transient_local(),
      std::bind(&VisionNode::on_des, this, std::placeholders::_1));
  if (require_canister_launch_) {
    const auto qos_can = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    sub_can_ = create_subscription<cuas_msgs::msg::CanisterStatus>(
        "/cuas/canister/status", qos_can,
        std::bind(&VisionNode::on_canister, this, std::placeholders::_1));
  }
  pub_meas_ = create_publisher<cuas_msgs::msg::SeekerMeasurement>("/cuas/seeker/measurement", qos);
  pub_cue_ = create_publisher<cuas_msgs::msg::SeekerMeasurement>("/cuas/seeker/cue", qos);
}

void VisionNode::on_des(const cuas_msgs::msg::TargetDesignation::SharedPtr msg) {
  track_id_ = msg->track_id;
}

void VisionNode::on_canister(const cuas_msgs::msg::CanisterStatus::SharedPtr msg) {
  canister_hatch_open_ = msg->hatch_open;
  canister_airborne_ = msg->airborne &&
                       cuas::canister_allows_seeker_lock(static_cast<cuas::CanisterPhase>(msg->phase));
}

bool VisionNode::seeker_lock_allowed() const {
  if (!require_canister_launch_) {
    return true;
  }
  return cuas::canister_allows_seeker_lock(canister_hatch_open_, canister_airborne_);
}

void VisionNode::on_ownship(const cuas_msgs::msg::OwnshipState::SharedPtr msg) {
  ownship_ = cuas_onboard::from_msg(*msg);
  ownship_.qw = msg->q[0];
  ownship_.qx = msg->q[1];
  ownship_.qy = msg->q[2];
  ownship_.qz = msg->q[3];
}

void VisionNode::on_fused(const cuas_msgs::msg::FusedTrack::SharedPtr msg) {
  fused_ = cuas_onboard::from_msg(msg->state);
  have_fused_ = true;
  fused_range_m_ = msg->range_m;
  if (track_id_ == 0) {
    track_id_ = msg->track_id;
  }
}

void VisionNode::on_image(const sensor_msgs::msg::Image::SharedPtr msg) {
  if (msg->encoding != "bgr8" && msg->encoding != "rgb8") {
    return;
  }
  cv::Mat wrapped(static_cast<int>(msg->height), static_cast<int>(msg->width), CV_8UC3,
                  const_cast<uint8_t*>(msg->data.data()), msg->step);
  cv::Mat bgr;
  if (msg->encoding == "rgb8") {
    cv::cvtColor(wrapped, bgr, cv::COLOR_RGB2BGR);
  } else {
    bgr = wrapped;
  }

  cuas::PredLos cue;
  if (ownship_.valid && have_fused_) {
    cue = cuas::predict_los(ownship_, fused_, track_id_);
    if (fused_range_m_ > 1.0) {
      cue.range_m = fused_range_m_;
    }
  }

  cuas_msgs::msg::SeekerMeasurement cue_msg;
  cue_msg.header.stamp = msg->header.stamp;  // exposure time, not publish time
  cue_msg.locked = false;
  cue_msg.associated = false;
  cue_msg.az_rad = cue.az_rad;
  cue_msg.el_rad = cue.el_rad;
  cue_msg.range_m = cue.range_m;
  cue_msg.range_valid = false;
  cue_msg.associated_track_id = track_id_;
  cue_msg.backend = "cue";
  pub_cue_->publish(cue_msg);

  const bool run_det = true;  // 3σ cue crop is inside the detector for blob SIL
  (void)dnn_idle_in_midcourse_;
  const double t = cuas_onboard::stamp_to_s(msg->header.stamp);
  const bool allow_lock = seeker_lock_allowed();
  auto s = pipe_->process(bgr, t, cue, run_det, allow_lock);
  cuas::apply_tube_fov_lock_gate(s, allow_lock);

  cuas_msgs::msg::SeekerMeasurement m;
  m.header.stamp = msg->header.stamp;
  m.locked = s.locked;
  m.associated = s.associated;
  m.range_m = s.range_m;
  m.range_valid = s.range_valid;
  m.range_to_go_s = s.range_to_go_s;
  m.az_rad = s.az_rad;
  m.el_rad = s.el_rad;
  m.los_rate_az = s.los_rate_az;
  m.los_rate_el = s.los_rate_el;
  m.quality = s.quality;
  m.associated_track_id = s.associated ? track_id_ : 0;
  m.bbox_u = s.bbox_u;
  m.bbox_v = s.bbox_v;
  m.bbox_w = s.bbox_w;
  m.bbox_h = s.bbox_h;
  m.backend = pipe_->backend();
  m.classification = static_cast<uint8_t>(s.classification);
  m.nis = s.nis;
  m.confirm_hits = s.confirm_hits;
  m.ambiguous = s.ambiguous;
  m.in_fov = s.in_fov;
  m.yaw_err_rad = s.yaw_err_rad;
  pub_meas_->publish(m);
}

}  // namespace cuas_seeker
