#ifndef ICP_REGISTRATION_HPP
#define ICP_REGISTRATION_HPP

// std
#include <filesystem>
#include <mutex>

#include <atomic>
#include <cstddef>
#include <cstdint>

// ros
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl/impl/point_types.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/timer.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>


// pcl
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/crop_box.h>
#include <pcl/point_cloud.h>
#include <pcl/registration/icp.h>
#include <pcl/registration/ndt.h>

// ScanContext
#include "Scancontext.h"
#include "icp_registration/recovery_guard.hpp"
#include "icp_registration/registration_quality.hpp"

namespace icp {
using PointType = pcl::PointXYZI;
using PointCloudXYZI = pcl::PointCloud<pcl::PointXYZI>;
using PointCloudXYZIN = pcl::PointCloud<pcl::PointXYZINormal>;

struct KeyframePose {
  std::string filename;
  double x, y, z;
  double qw, qx, qy, qz;
};

struct IcpResult {
  bool converged = false;
  double score = std::numeric_limits<double>::max();
  Eigen::Matrix4d map_to_laser = Eigen::Matrix4d::Identity();
};

// Get initial map to odom pose estimation using ICP algorithm
class IcpNode : public rclcpp::Node {
public:
  IcpNode(const rclcpp::NodeOptions &options);
  ~IcpNode();
private:
  void pointcloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void continuousRealignTimerCallback();
  void publishContinuousQuality(bool solver_converged, bool accepted,
                                bool low_support_accepted);
  void initialPoseCallback(
      const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg,
      bool skip_sc = false);
  void initialPoseRequestCallback(
      const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);
  // Queue an operator pose even when a slow automatic SC/grid search is in
  // progress.  The next timer tick starts it after the worker has stopped.
  void processPendingInitialPoseRequest();

  Eigen::Matrix4d multiAlignSync(PointCloudXYZI::Ptr source,
                                 const Eigen::Matrix4d &init_guess,
                                 bool use_tight_prior = false);

  // Single ICP refine pass (used by continuous realign and dual-ICP recovery)
  IcpResult runIcpRefine(const PointCloudXYZI::Ptr &source,
                         const Eigen::Matrix4d &initial_guess);

  // Map cropping: extract local submap around estimated position
  PointCloudXYZI::Ptr cropMapByPosition(
      const PointCloudXYZI::Ptr &full_map,
      const Eigen::Vector3d &position, double radius) const;

  // TF smoothing: update map→odom with optional smooth transition
  void updateMapToOdom(const Eigen::Matrix4d &new_transform, bool force_snap = false);
  Eigen::Matrix4d projectTransformToPlane(const Eigen::Matrix4d &transform) const;
  geometry_msgs::msg::Pose projectPoseToPlane(
      const geometry_msgs::msg::Pose &pose) const;

  // SC-based relocalization
  bool loadScanContextDatabase();
  bool loadKeyframePoses();
  PointCloudXYZI::Ptr buildSubmap(int center_idx, int half_range);
  bool scRelocalize(PointCloudXYZI::Ptr cloud, Eigen::Matrix4d &result_transform);
  bool mapPoseFromTransform(const Eigen::Matrix4d &map_to_odom,
                            const std::string &target_frame,
                            const rclcpp::Time &stamp,
                            Eigen::Matrix4d &map_to_target);
  void seedLastAcceptedBasePose(const Eigen::Matrix4d &map_to_odom,
                                const rclcpp::Time &stamp,
                                const std::string &source);

  // GPS-filtered SC relocalization
  std::vector<int> filterKeyframesByGps(double gps_x, double gps_y, double radius) const;

  // LIO yaw jump detection using wheel odometry
  void checkLioYawJump(double lio_yaw);
  void publishLocalizationHold(const std::string &reason);
  void publishLocalizationState(bool healthy, const std::string &reason,
                                bool force = false);
  void registerAlignmentFailure(const std::string &reason,
                                bool immediately_unhealthy = false,
                                bool stability_sample_recorded = false);
  void resetLocalizationStability(const std::string &reason);
  void fineAlignmentGuardStateCallback(
      const std_msgs::msg::UInt8::SharedPtr msg);
  void refreshFineAlignmentCompletedLease();

  // ROS2 part
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      initial_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      initial_pose_volatile_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr
      pointcloud_sub_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  std::mutex mutex_;
  std::mutex cloud_mutex_;
  std::mutex initial_pose_request_mutex_;
  bool last_initial_pose_request_valid_ = false;
  std::int64_t last_initial_pose_request_stamp_ns_ = 0;
  rclcpp::Time last_initial_pose_request_receive_time_{0, 0, RCL_ROS_TIME};
  geometry_msgs::msg::Pose last_initial_pose_request_;
  geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr
      pending_initial_pose_request_;
  rclcpp::TimerBase::SharedPtr manual_pose_request_timer_;
  // A manual pose is an authoritative request.  Set this while an automatic
  // worker is running so its candidate loop aborts before it can stage a
  // stale global hypothesis.
  std::atomic_bool manual_alignment_cancel_requested_{false};
  std::atomic<bool> stop_tf_thread_{false};
  std::unique_ptr<std::thread> tf_publisher_thread_;
  std::thread align_thread_;
  std::mutex align_thread_mutex_;

  // Timer for continuous realignment (decoupled from cloud arrival rate)
  rclcpp::TimerBase::SharedPtr continuous_realign_timer_;

  // Voxelfilter used to downsample the pointcloud
  pcl::VoxelGrid<pcl::PointXYZI> voxel_rough_filter_;
  pcl::VoxelGrid<pcl::PointXYZI> voxel_refine_filter_;

  // ICP
  int rough_iter_;
  int refine_iter_;
  pcl::IterativeClosestPoint<PointType, PointType> icp_rough_;
  pcl::IterativeClosestPoint<PointType, PointType> icp_refine_;

  // NDT
  pcl::NormalDistributionsTransform<PointType, PointType> ndt_;

  // ScanContext
  SCManager sc_manager_;
  bool sc_loaded_;
  std::vector<KeyframePose> keyframe_poses_;
  std::filesystem::path map_dir_;
  int submap_half_range_;
  std::string sc_body_frame_;  // frame used during mapping (mid360_link)

  // NDT parameters
  double ndt_resolution_;
  double ndt_step_size_;
  int ndt_max_iterations_;
  double ndt_epsilon_;
  double ndt_score_thresh_;
  double sc_icp_thresh_ = 0.25;

  // Store
  PointCloudXYZI::Ptr cloud_in_;
  rclcpp::Time cloud_stamp_{0, 0, RCL_ROS_TIME};  // timestamp of cloud_in_
  PointCloudXYZI::Ptr refine_map_;
  PointCloudXYZI::Ptr rough_map_;
  geometry_msgs::msg::TransformStamped map_to_odom_;
  std::filesystem::path pcd_path_;
  std::string map_frame_id_, odom_frame_id_, base_frame_id_, laser_frame_id_;
  bool success_;
  double score_;
  double thresh_;
  double continuous_thresh_;
  double xy_offset_;
  double yaw_offset_;
  double yaw_resolution_;
  geometry_msgs::msg::Pose initial_pose_;
  bool constrain_to_2d_;
  // Keep z in nearest-neighbour correspondence search while the estimated
  // transform remains planar.  Projecting every shelf layer to z=0 makes
  // repeated supermarket aisles falsely appear identical.
  bool preserve_3d_structure_for_planar_icp_ = true;
  double continuous_icp_max_correspondence_distance_ = 0.5;
  double global_icp_max_correspondence_distance_ = 1.0;
  double continuous_min_inlier_ratio_ = 0.80;
  double continuous_max_inlier_rmse_ = 0.15;
  double continuous_max_median_distance_ = 0.10;
  registration_quality::RegistrationQuality continuous_quality_;
  bool continuous_quality_ok_ = false;

  bool is_ready_;
  bool publish_identity_until_localized_ = true;
  std::atomic_bool localization_healthy_{false};
  std::atomic_bool manual_initial_pose_pending_{false};
  bool first_scan_;
  rclcpp::Time node_start_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_auto_realign_time_;
  double auto_realign_interval_sec_;
  double initial_alignment_delay_sec_;
  double continuous_realign_interval_sec_;
  rclcpp::Time last_continuous_realign_time_;
  std::size_t min_points_for_alignment_;
  std::atomic_bool alignment_in_progress_;

  // Localization health state.  A transform is published as soon as a global
  // candidate exists, but motion remains locked until enough recent local
  // refinements agree.  Repeated failures return to global SC/NDT.
  int localization_stable_count_ = 0;
  int continuous_failure_count_ = 0;
  int localization_stable_samples_ = 4;
  int localization_stability_window_size_ = 5;
  int max_continuous_failures_ = 3;
  double localization_stable_pos_thresh_ = 0.06;
  double localization_stable_yaw_thresh_ = 0.04;
  double localization_stable_score_thresh_ = 0.05;
  double max_base_translation_speed_ = 0.85;
  double translation_jump_margin_ = 0.15;
  double recovery_wheel_position_gate_ = 0.20;
  double recovery_wheel_yaw_gate_ = 0.30;
  // Healthy-path wheel translation innovation gate.  Wheel odometry may not
  // move map->odom, but a gross continuous-ICP translation that follows a
  // FAST-LIO forward jump (e.g. inside a self-similar shelf aisle) is vetoed
  // here so the chassis holds and the trusted wheel-anchored LOCAL_RECOVERY
  // re-derives the pose, instead of publishing a pose hundreds of millimetres
  // away from the static map.
  double continuous_wheel_position_gate_ = 0.20;
  // A long shelf face parallel to the direction of travel makes point-to-point
  // 2D ICP translation along that face (the longitudinal/aisle direction)
  // almost unconstrained: the scan slides along the self-similar edge without
  // raising the residual, so ICP (and FAST-LIO) alias by 0.2-0.9 m.  When the
  // aligned scan cloud is elongated by at least this anisotropy ratio, the
  // longitudinal component of the ICP translation is replaced by the wheel-
  // propagated prediction while the well-constrained perpendicular and yaw
  // components are kept from ICP.
  double continuous_degeneracy_min_anisotropy_ = 2.0;
  // Least-squares localizability gate: when the point-to-plane normal-equation
  // Hessian of the planar pose is this ill-conditioned (lam_max/lam_min), the
  // weakest eigenvector is treated as the unobservable direction and the wheel
  // prediction supplies that component (translation and, if yaw-weighted, yaw).
  // Unlike the point-spread anisotropy this detects two parallel shelf faces
  // bounding the short axis while the along-aisle direction stays free.
  double continuous_degeneracy_min_condition_ = 6.0;
  double trusted_recovery_anchor_timeout_sec_ = 30.0;
  double local_recovery_timeout_sec_ = 12.0;
  bool local_recovery_active_ = false;
  bool global_recovery_active_ = false;
  rclcpp::Time local_recovery_start_time_{0, 0, RCL_ROS_TIME};
  std::string last_localization_state_reason_;

  // A continuous ICP correction that made localization unhealthy must not be
  // published immediately.  Keep the last verified map->odom transform live
  // while the chassis is stopped and stage consecutive ICP candidates here.
  // Only a candidate sequence that is mutually consistent is committed.
  bool recovery_candidate_valid_ = false;
  std::atomic<bool> manual_pose_anchor_active_{false};
  recovery_guard::StabilityWindow recovery_stability_window_{5, 4};
  double recovery_candidate_base_x_ = 0.0;
  double recovery_candidate_base_y_ = 0.0;
  double recovery_candidate_base_yaw_ = 0.0;

  // Map cropping
  double map_crop_radius_;

  // TF smoothing state
  geometry_msgs::msg::TransformStamped map_to_odom_target_;
  geometry_msgs::msg::TransformStamped map_to_odom_current_;
  rclcpp::Time tf_smooth_start_time_;
  double tf_smooth_duration_;
  bool tf_smoothing_active_;
  bool initial_localization_done_;

  // SC fallback: when SC matches a keyframe but NDT/ICP fails,
  // pass the keyframe pose to grid-search as a better initial guess
  geometry_msgs::msg::Pose sc_fallback_pose_;
  bool has_sc_fallback_pose_ = false;
  bool sc_match_ambiguous_ = false;
  // When SC reports repeated geometry, a broad grid search is still useful
  // on a stationary chassis, but its result must pass a much stricter score
  // gate than an operator-provided /initialpose.  The candidate is then
  // staged and verified by the existing multi-frame stability gate.
  bool allow_ambiguous_sc_grid_fallback_ = true;
  double global_grid_score_thresh_ = 0.04;
  double global_grid_score_margin_ = 0.015;
  double global_grid_candidate_separation_ = 1.0;
  bool global_grid_ambiguous_ = false;
  bool reject_ambiguous_global_candidates_ = true;

  // GPS-assisted SC relocalization
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr gps_map_sub_;
  std::mutex gps_mutex_;
  bool has_gps_position_ = false;
  double gps_map_x_ = 0.0;
  double gps_map_y_ = 0.0;
  double gps_filter_radius_ = 20.0;

  // Continuous ICP sanity check: track last accepted map→base pose
  bool last_accepted_base_valid_ = false;
  double last_accepted_base_x_ = 0.0;
  double last_accepted_base_y_ = 0.0;
  double last_accepted_base_yaw_ = 0.0;
  rclcpp::Time last_accepted_base_stamp_{0, 0, RCL_ROS_TIME};
  double last_accepted_wheel_x_ = 0.0;
  double last_accepted_wheel_y_ = 0.0;
  double last_accepted_wheel_yaw_ = 0.0;
  bool last_accepted_wheel_valid_ = false;
  rclcpp::Time localization_loss_time_{0, 0, RCL_ROS_TIME};
  bool localization_loss_time_valid_ = false;

  // Wheel odometry subscription for LIO yaw jump detection
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel_odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr lio_odom_sub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr localization_hold_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr localization_state_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
      localization_quality_pub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr
      fine_alignment_guard_state_sub_;
  std::mutex wheel_odom_mutex_;
  double wheel_odom_x_ = 0.0;
  double wheel_odom_y_ = 0.0;
  double wheel_odom_yaw_ = 0.0;
  double wheel_odom_linear_speed_ = 0.0;
  double wheel_odom_angular_speed_ = 0.0;
  rclcpp::Time wheel_odom_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_wheel_rotation_stamp_{0, 0, RCL_ROS_TIME};
  bool wheel_odom_valid_ = false;
  double lio_odom_yaw_ = 0.0;
  rclcpp::Time lio_odom_stamp_{0, 0, RCL_ROS_TIME};
  bool lio_odom_valid_ = false;

  // Continuous ICP has weak x/y observability while the chassis spins.
  double pure_rotation_angular_speed_thresh_ = 0.10;
  double pure_rotation_linear_speed_thresh_ = 0.05;
  double pure_rotation_translation_freeze_settle_time_ = 1.25;
  double pure_rotation_anchor_release_distance_ = 0.05;
  double pure_rotation_weak_quality_margin_factor_ = 1.05;
  double pure_rotation_weak_quality_max_duration_ = 10.0;
  double post_rotation_weak_quality_max_duration_ = 8.0;
  double post_rotation_weak_quality_max_travel_ = 0.20;
  double post_rotation_weak_quality_max_linear_speed_ = 0.20;
  double continuous_translation_correction_limit_ = 0.12;
  bool pure_rotation_anchor_valid_ = false;
  double pure_rotation_anchor_map_x_ = 0.0;
  double pure_rotation_anchor_map_y_ = 0.0;
  double pure_rotation_anchor_map_yaw_ = 0.0;
  double pure_rotation_anchor_wheel_x_ = 0.0;
  double pure_rotation_anchor_wheel_y_ = 0.0;
  double pure_rotation_anchor_wheel_yaw_ = 0.0;
  double pure_rotation_anchor_lio_wheel_divergence_ = 0.0;
  bool pure_rotation_anchor_lio_wheel_divergence_valid_ = false;
  bool pure_rotation_weak_quality_hold_active_ = false;
  // When true, the pure-rotation window holds the full map->odom pose (translation
  // AND yaw) at the wheel-propagated prediction instead of keeping the ICP yaw.
  // The self-similar shelf aisle leaves the coupled (yaw, along-aisle) mode
  // weakly observable, so the ICP yaw can lag the turn by several degrees per
  // in-place rotation and latch a growing map->base heading offset.
  bool pure_rotation_freeze_full_pose_ = true;
  rclcpp::Time pure_rotation_weak_quality_hold_start_time_{
      0, 0, RCL_ROS_TIME};

  // Absolute wheel dead-reckoning anchor for the self-similar aisle.  A
  // corridor bounded by two parallel, near-identical shelf faces leaves the
  // along-aisle translation almost unobservable, so continuous ICP (and the
  // odom seed it refines) can slide 0.2-0.9 m while the wheels track the true
  // motion.  The healthy-path wheel innovation gate is *relative* to the
  // previous accepted pose, so it cannot see that the slide has accumulated
  // frame by frame.  Keep an absolute anchor that is refreshed only on
  // well-conditioned frames; while degenerate, replace the ICP translation
  // along the wheel-travel axis with the anchor's wheel dead-reckoned
  // prediction, removing the cumulative along-aisle bias.
  bool wheel_dr_anchor_valid_ = false;
  double wheel_dr_anchor_map_x_ = 0.0;
  double wheel_dr_anchor_map_y_ = 0.0;
  double wheel_dr_anchor_map_yaw_ = 0.0;
  double wheel_dr_anchor_wheel_x_ = 0.0;
  double wheel_dr_anchor_wheel_y_ = 0.0;
  double wheel_dr_anchor_wheel_yaw_ = 0.0;
  bool wheel_dr_travel_dir_valid_ = false;
  double wheel_dr_travel_dir_x_ = 0.0;
  double wheel_dr_travel_dir_y_ = 0.0;

  // Unmapped structure dilutes inlier_ratio while residuals stay tight.  This
  // channel accepts such frames and does not require rotation, so it also
  // covers standing still.  See low_support_guard.hpp.
  double continuous_low_support_min_inlier_ratio_ = 0.60;
  int continuous_low_support_min_inlier_count_ = 800;
  double continuous_low_support_residual_tighten_ = 0.95;
  double continuous_low_support_max_duration_ = 20.0;
  bool continuous_low_support_active_ = false;
  rclcpp::Time continuous_low_support_start_time_{0, 0, RCL_ROS_TIME};

  // A near-field delivery alignment deliberately moves through geometry that
  // is weakly represented in the global map. Keep the last verified map->odom
  // only under a bounded lease backed by fresh, agreeing wheel/LIO odometry.
  std::mutex fine_alignment_guard_mutex_;
  bool fine_alignment_guard_active_ = false;
  bool fine_alignment_guard_completed_ = false;
  bool fine_alignment_guard_release_pending_ = false;
  double fine_alignment_guard_anchor_wheel_x_ = 0.0;
  double fine_alignment_guard_anchor_wheel_y_ = 0.0;
  double fine_alignment_guard_anchor_divergence_ = 0.0;
  rclcpp::Time fine_alignment_guard_start_time_{0, 0, RCL_ROS_TIME};
  double fine_alignment_guard_max_duration_ = 30.0;
  double fine_alignment_guard_max_travel_ = 0.45;
  double fine_alignment_guard_max_linear_speed_ = 0.10;
  double fine_alignment_guard_max_divergence_ = 0.25;
  std::size_t fine_alignment_guard_min_inlier_count_ = 800;
  double fine_alignment_guard_min_inlier_ratio_ = 0.65;
  double fine_alignment_guard_max_inlier_rmse_ = 0.165;
  double fine_alignment_guard_max_median_distance_ = 0.120;

  // LIO-wheel yaw divergence tracking
  // divergence = (lio_yaw - wheel_yaw), should stay stable when LIO is healthy
  double prev_lio_wheel_divergence_ = 0.0;
  bool prev_divergence_valid_ = false;

  // LIO yaw jump detection state
  bool lio_yaw_jump_detected_ = false;
  rclcpp::Time lio_jump_detect_time_{0, 0, RCL_ROS_TIME};

  // Consecutive sanity-check reject counter: catches gradual LIO drift
  // that the single-frame divergence detector misses
  int consecutive_reject_count_ = 0;
  static constexpr int kMaxConsecutiveRejects = 1;

  // LIO yaw jump detection parameters
  //
  // ``lio_yaw_jump_detection_enabled_`` gates the raw-LIO-yaw-vs-wheel-yaw
  // jump trigger.  It is required when ``odom->base_link`` is owned by the
  // estimator (a raw LIO yaw flip would then corrupt the published pose).  When
  // the launch chain makes the chassis wheel odometry authoritative for
  // ``odom->base_link`` (odom_source=wheel) and the body cloud is robot
  // relative, the estimator's world yaw is irrelevant to map->base, so this
  // trigger is disabled to stop a harmless LIO yaw glitch from parking
  // localization in the mirrored dual-ICP recovery path.  The rejection-driven
  // recovery below still sets the same flag, so map-level recovery is retained.
  bool lio_yaw_jump_detection_enabled_ = true;
  double lio_jump_divergence_thresh_ = 0.5;  // rad (~29°), divergence change threshold
  double lio_jump_icp_score_factor_ = 0.1;   // score < thresh * factor
  double lio_jump_detection_timeout_ = 10.0;  // seconds

  // Absolute yaw divergence: track calibrated offset between ICP map→base yaw and wheel odom yaw.
  // If the accepted ICP yaw drifts far from (wheel_yaw + offset), LIO is drifting gradually.
  double icp_wheel_yaw_offset_ = 0.0;   // calibrated: accepted_base_yaw - wheel_yaw
  bool icp_wheel_yaw_offset_valid_ = false;
  double icp_wheel_yaw_offset_alpha_ = 0.1;  // low-pass filter gain for offset tracking
  double icp_wheel_abs_yaw_thresh_ = 1.5;    // rad (~86°), trigger dual-ICP if exceeded
  double icp_wheel_recovery_yaw_gate_thresh_ = 0.52;  // rad (~30°)
  double wheel_odom_pose_timeout_ = 0.5;  // seconds
};
} // namespace icp
#endif
