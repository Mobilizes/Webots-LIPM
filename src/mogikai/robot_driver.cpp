// Copyright (c) 2025 ICHIRO ITS
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#include <mogikai/robot_driver.hpp>

#include "jitsuyo/cli.hpp"
#include "jitsuyo/config.hpp"
#include "keisan/geometry/point_3.hpp"
#include "webots/Motor.hpp"

namespace mogikai
{

RobotDriver::RobotDriver()
{
  sync_configuration();

  time_elapsed_ = 0.0;

  support_leg = BothLeg;  // Swing leg is right leg
  previous_support_leg = LeftLeg;
}

void RobotDriver::load_configuration()
{
  nlohmann::json config;
  if (!jitsuyo::load_config("/home/mob/ros2-ws/configuration/mob/mogikai/", "robot.json", config)) {
    throw std::runtime_error("Failed to load `robot.json`");
  }

  bool valid_config = true;

  nlohmann::json kinematic_section;
  valid_config &= jitsuyo::assign_val(config, "kinematic", kinematic_section);
  valid_config &= jitsuyo::assign_val(kinematic_section, "thigh_length", thigh_length_);
  valid_config &= jitsuyo::assign_val(kinematic_section, "calf_length", calf_length_);
  valid_config &= jitsuyo::assign_val(kinematic_section, "ankle_length", ankle_length_);
  valid_config &= jitsuyo::assign_val(kinematic_section, "leg_length", leg_length_);

  nlohmann::json offset_section;
  valid_config &= jitsuyo::assign_val(config, "offset", offset_section);
  valid_config &= jitsuyo::assign_val(offset_section, "x_offset", x_offset_);
  valid_config &= jitsuyo::assign_val(offset_section, "y_offset", y_offset_);
  valid_config &= jitsuyo::assign_val(offset_section, "z_offset", z_offset_);
  valid_config &= jitsuyo::assign_val(offset_section, "lx_offset", lx_offset_);
  valid_config &= jitsuyo::assign_val(offset_section, "ly_offset", ly_offset_);
  valid_config &= jitsuyo::assign_val(offset_section, "lz_offset", lz_offset_);
  valid_config &= jitsuyo::assign_val(offset_section, "rx_offset", rx_offset_);
  valid_config &= jitsuyo::assign_val(offset_section, "ry_offset", ry_offset_);
  valid_config &= jitsuyo::assign_val(offset_section, "rz_offset", rz_offset_);

  nlohmann::json joints_direction_section;
  valid_config &= jitsuyo::assign_val(config, "joints_direction", joints_direction_section);
  valid_config &=
    jitsuyo::assign_val(joints_direction_section, "shoulder_r", joints_direction_[ShoulderR]);
  valid_config &=
    jitsuyo::assign_val(joints_direction_section, "shoulder_l", joints_direction_[ShoulderL]);
  valid_config &=
    jitsuyo::assign_val(joints_direction_section, "arm_upper_r", joints_direction_[ArmUpperR]);
  valid_config &=
    jitsuyo::assign_val(joints_direction_section, "arm_upper_l", joints_direction_[ArmUpperL]);
  valid_config &=
    jitsuyo::assign_val(joints_direction_section, "arm_lower_r", joints_direction_[ArmLowerR]);
  valid_config &=
    jitsuyo::assign_val(joints_direction_section, "arm_lower_l", joints_direction_[ArmLowerL]);
  valid_config &=
    jitsuyo::assign_val(joints_direction_section, "pelv_yaw_r", joints_direction_[PelvYR]);
  valid_config &=
    jitsuyo::assign_val(joints_direction_section, "pelv_yaw_l", joints_direction_[PelvYL]);
  valid_config &=
    jitsuyo::assign_val(joints_direction_section, "pelv_roll_r", joints_direction_[PelvR]);
  valid_config &=
    jitsuyo::assign_val(joints_direction_section, "pelv_roll_l", joints_direction_[PelvL]);
  valid_config &=
    jitsuyo::assign_val(joints_direction_section, "leg_upper_r", joints_direction_[LegUpperR]);
  valid_config &=
    jitsuyo::assign_val(joints_direction_section, "leg_upper_l", joints_direction_[LegUpperL]);
  valid_config &=
    jitsuyo::assign_val(joints_direction_section, "leg_lower_r", joints_direction_[LegLowerR]);
  valid_config &=
    jitsuyo::assign_val(joints_direction_section, "leg_lower_l", joints_direction_[LegLowerL]);
  valid_config &=
    jitsuyo::assign_val(joints_direction_section, "ankle_r", joints_direction_[AnkleR]);
  valid_config &=
    jitsuyo::assign_val(joints_direction_section, "ankle_l", joints_direction_[AnkleL]);
  valid_config &= jitsuyo::assign_val(joints_direction_section, "foot_r", joints_direction_[FootR]);
  valid_config &= jitsuyo::assign_val(joints_direction_section, "foot_l", joints_direction_[FootL]);

  nlohmann::json walking_section;
  valid_config &= jitsuyo::assign_val(config, "walking", walking_section);
  valid_config &= jitsuyo::assign_val(walking_section, "ssp_time", ssp_time_);
  valid_config &= jitsuyo::assign_val(walking_section, "dsp_time", dsp_time_);
  valid_config &= jitsuyo::assign_val(walking_section, "x_swing", x_swing_);
  valid_config &= jitsuyo::assign_val(walking_section, "y_swing", y_swing_);
  valid_config &= jitsuyo::assign_val(walking_section, "z_swing", z_swing_);

  if (!valid_config) {
    throw std::runtime_error("Failed to load config file `robot.json`");
  }
}

void RobotDriver::save_configuration()
{
  nlohmann::json config;

  config["kinematic"] = {{"thigh_length", thigh_length_}, {"calf_length", calf_length_},
    {"ankle_length", ankle_length_}, {"leg_length", leg_length_}};

  config["offset"] = {
    {"x_offset", x_offset_},
    {"y_offset", y_offset_},
    {"z_offset", z_offset_},
    {"lx_offset", lx_offset_},
    {"ly_offset", ly_offset_},
    {"lz_offset", lz_offset_},
    {"rx_offset", rx_offset_},
    {"ry_offset", ry_offset_},
    {"rz_offset", rz_offset_},
  };

  config["joints_direction"] = {{"shoulder_r", joints_direction_[ShoulderR]},
    {"shoulder_l", joints_direction_[ShoulderL]}, {"arm_upper_r", joints_direction_[ArmUpperR]},
    {"arm_upper_l", joints_direction_[ArmUpperL]}, {"arm_lower_r", joints_direction_[ArmLowerR]},
    {"arm_lower_l", joints_direction_[ArmLowerL]}, {"pelv_yaw_r", joints_direction_[PelvYR]},
    {"pelv_yaw_l", joints_direction_[PelvYL]}, {"pelv_roll_r", joints_direction_[PelvR]},
    {"pelv_roll_l", joints_direction_[PelvL]}, {"leg_upper_r", joints_direction_[LegUpperR]},
    {"leg_upper_l", joints_direction_[LegUpperL]}, {"leg_lower_r", joints_direction_[LegLowerR]},
    {"leg_lower_l", joints_direction_[LegLowerL]}, {"ankle_r", joints_direction_[AnkleR]},
    {"ankle_l", joints_direction_[AnkleL]}, {"foot_r", joints_direction_[FootR]},
    {"foot_l", joints_direction_[FootL]}};

  config["walking"] = {{"ssp_time", ssp_time_}, {"dsp_time", dsp_time_}, {"x_swing", x_swing_},
    {"y_swing", y_swing_}, {"z_swing", z_swing_}};

  if (!jitsuyo::save_config("/home/mob/ros2-ws/configuration/mob/mogikai/", "robot.json", config)) {
    throw std::runtime_error("Failed to save `robot.json`");
  }
}

void RobotDriver::sync_configuration()
{
  load_configuration();
  save_configuration();
}

std::array<keisan::Point3, 2> RobotDriver::compute_endpoint()
{
  // in ms
  double current_t = std::fmod(time_elapsed_, ssp_time_ + dsp_time_);
  double sin_progress;
  if (current_t < ssp_time_ / 2) {
    sin_progress = current_t / (ssp_time_ / 2);
  } else if (current_t < ssp_time_) {
    sin_progress = (ssp_time_ - current_t) / (ssp_time_ / 2);
  }

  keisan::Point3 endpoint_l = {0, 0, 0};
  keisan::Point3 endpoint_r = {0, 0, 0};

  if (current_t < ssp_time_) {
    if (initial_endpoint) {
      if (previous_support_leg == LeftLeg) {
        support_leg = RightLeg;
      } else if (previous_support_leg == RightLeg) {
        support_leg = LeftLeg;
      }
      previous_support_leg = BothLeg;
    }
    if (support_leg == RightLeg) {
      endpoint_l.x = x_swing_;
      endpoint_l.y = std::sin(sin_progress) * y_swing_;
      endpoint_l.z = std::sin(sin_progress) * z_swing_;
    } else if (support_leg == LeftLeg) {
      endpoint_r.x = x_swing_;
      endpoint_r.y = std::sin(sin_progress) * -y_swing_;
      endpoint_r.z = std::sin(sin_progress) * z_swing_;
    }
  } else if (current_t < ssp_time_ + dsp_time_) {
    if (support_leg != BothLeg) {
      previous_support_leg = support_leg;
      support_leg = BothLeg;
    }

    initial_endpoint = true;
  }

  return {endpoint_l, endpoint_r};
}

// Adapted from ichiro-its/aruku
std::optional<std::vector<keisan::Angle<double>>> RobotDriver::compute_inverse_kinematic(
  int index_addition, keisan::Point3 translation_target, keisan::Euler<double> rotation_target)
{
  using keisan::Euler;
  using keisan::Matrix;
  using keisan::Point3;

  translation_target.z -= leg_length_;
  auto matrix_translation = keisan::translation_matrix(translation_target);
  auto matrix_rotation = keisan::rotation_matrix(rotation_target);

  auto matrix_transformation = matrix_translation * matrix_rotation;

  auto vector = Point3(translation_target.x + matrix_transformation[0][2] * ankle_length_,
    translation_target.y + matrix_transformation[1][2] * ankle_length_,
    translation_target.z + matrix_transformation[2][2] * ankle_length_);

  // get knee
  double vector_magnitude = vector.magnitude();
  double acos_result =
    acos((pow(vector_magnitude, 2) - pow(thigh_length_, 2) - pow(calf_length_, 2)) /
         (2 * thigh_length_ * calf_length_));

  if (std::isnan(acos_result)) {
    return {};
  }

  std::vector<keisan::Angle<double>> angles_offset(initial_joints_.size(), 0.0_pi_rad);
  angles_offset[LegLowerR + index_addition] = keisan::make_radian(acos_result);

  // get ankle roll
  auto matrix = matrix_transformation;
  if (!matrix.inverse()) {
    return {};
  }

  double k = std::hypot(matrix[1][3], matrix[2][3]);
  double l = std::hypot(matrix[1][3], (matrix[2][3] - ankle_length_));
  double m = (k * k - l * l - pow(ankle_length_, 2)) / (2 * l * ankle_length_);
  m = keisan::clamp(m, -1.0, 1.0);

  acos_result = acos(m);
  if (std::isnan(acos_result)) {
    return {};
  }
  if (matrix[1][3] < 0.0) {
    angles_offset[FootR + index_addition] = keisan::make_radian(-acos_result);
  } else {
    angles_offset[FootR + index_addition] = keisan::make_radian(acos_result);
  }

  // get hip yaw
  matrix_translation = keisan::translation_matrix(Point3(0, 0, -ankle_length_));
  matrix_rotation =
    keisan::rotation_matrix(Euler(angles_offset[FootR + index_addition], 0.0_pi_rad, 0.0_pi_rad));

  matrix = matrix_translation * matrix_rotation;
  if (!matrix.inverse()) {
    return {};
  }

  matrix = matrix_transformation * matrix;
  double atan_result = atan2(-matrix[0][1], matrix[1][1]);
  if (std::isinf(atan_result)) {
    return {};
  }
  angles_offset[PelvYR + index_addition] = keisan::make_radian(atan_result);

  // get hip roll
  k = -matrix[0][1] * angles_offset[PelvYR + index_addition].sin();
  l = matrix[1][1] * angles_offset[PelvYR + index_addition].cos();
  atan_result = atan2(matrix[2][1], k + l);

  if (std::isinf(atan_result)) {
    return {};
  }
  angles_offset[PelvR + index_addition] = keisan::make_radian(atan_result);

  // get hip pitch and ankle pitch
  atan_result = atan2(matrix[0][2] * angles_offset[PelvYR + index_addition].cos() +
                        matrix[1][2] * angles_offset[PelvYR + index_addition].sin(),
    matrix[0][0] * angles_offset[PelvYR + index_addition].cos() +
      matrix[1][0] * angles_offset[PelvYR + index_addition].sin());
  if (std::isinf(atan_result)) {
    return {};
  }

  k = angles_offset[LegLowerR + index_addition].sin() * calf_length_;
  l = -thigh_length_ - angles_offset[LegLowerR + index_addition].cos() * calf_length_;

  double n = angles_offset[PelvYR + index_addition].cos() * vector.x;
  double o = angles_offset[PelvYR + index_addition].sin() * vector.y;
  m = n + o;

  o = angles_offset[PelvR + index_addition].cos() * vector.z;
  double p = angles_offset[PelvYR + index_addition].sin() *
             angles_offset[PelvR + index_addition].sin() * vector.x;
  double q = angles_offset[PelvYR + index_addition].cos() *
             angles_offset[PelvR + index_addition].sin() * vector.y;
  n = o + p - q;

  double s = (k * n + l * m) / (k * k + l * l);
  double t = (n - k * s) / l;

  double theta_result = atan_result;
  atan_result = atan2(s, t);
  if (std::isinf(atan_result)) {
    return {};
  }
  angles_offset[LegUpperR + index_addition] = keisan::make_radian(atan_result);
  angles_offset[AnkleR + index_addition] = keisan::make_radian(theta_result) -
                                           angles_offset[LegLowerR + index_addition] -
                                           angles_offset[LegUpperR + index_addition];

  return angles_offset;
}

void RobotDriver::init(
  webots_ros2_driver::WebotsNode * node, std::unordered_map<std::string, std::string> & parameters)
{
  robot_ = new webots::Supervisor;
  robot_node_ = robot_->getSelf();

  for (int i = 0; i < 20; ++i) {
    motors_[i] = robot_->getMotor(motor_names_[i]);
    if (!motors_[i]) {
      throw std::runtime_error("Failed to initialize motor " + motor_names_[i]);
    }

    motors_[i]->setPosition(initial_joints_[i]);
    motors_[i]->setVelocity(motors_[i]->getMaxVelocity());
  }
}

void RobotDriver::step()
{
  jitsuyo::clear();

  if (!fallen_) {
    time_elapsed_ += robot_->getBasicTimeStep();
  }
  jitsuyo::print_parameter("time elapsed", time_elapsed_);

  step_vision();
  step_gait();
}

void RobotDriver::step_vision() {};

void RobotDriver::step_gait()
{
  if (time_elapsed_ > increment_ * (ssp_time_ + dsp_time_)) {
    increment_++;
    load_configuration();
  }

  keisan::Point3 left_leg;
  left_leg.x = lx_offset_ + x_offset_;
  left_leg.y = ly_offset_ + y_offset_;
  left_leg.z = lz_offset_ + z_offset_;

  keisan::Euler<double> left_rotation;
  left_rotation.roll = 0.0_pi_rad;
  left_rotation.pitch = 0.0_pi_rad;
  left_rotation.yaw = 0.0_pi_rad;

  keisan::Point3 right_leg;
  right_leg.x = rx_offset_ + x_offset_;
  right_leg.y = ry_offset_ - y_offset_;
  right_leg.z = rz_offset_ + z_offset_;

  keisan::Euler<double> right_rotation;
  right_rotation.roll = 0.0_pi_rad;
  right_rotation.pitch = 0.0_pi_rad;
  right_rotation.yaw = 0.0_pi_rad;

  // for (int i = 0; i < 20; ++i) {
  //   std::cout << motor_names_[i] << ": " << motors_[i]->getTargetPosition() << std::endl;
  // }

  std::array<keisan::Point3, 2> endpoints = compute_endpoint();
  left_leg += endpoints[0];
  right_leg += endpoints[1];

  std::array<double, 20> joints = initial_joints_;

  auto angle_result = compute_inverse_kinematic(0, right_leg, right_rotation);
  jitsuyo::print_parameter("Right IK result", angle_result.has_value());
  if (angle_result.has_value()) {
    // for (int i = 0; i < 20; ++i) {
    //   std::cout << motor_names_[i] << " : " << angle_result.value()[i].radian() << std::endl;
    // }
    if (increment_ > 1) {
      for (int i = 0; i < 20; ++i) {
        joints[i] += angle_result.value()[i].radian() * joints_direction_[i];
      }
    }
  }

  angle_result = compute_inverse_kinematic(1, left_leg, left_rotation);
  jitsuyo::print_parameter("Left IK result", angle_result.has_value());
  if (angle_result.has_value()) {
    // for (int i = 0; i < 20; ++i) {
    //   std::cout << motor_names_[i] << " : " << angle_result.value()[i].radian() << std::endl;
    // }
    if (increment_ > 1) {
      for (int i = 0; i < 20; ++i) {
        joints[i] += angle_result.value()[i].radian() * joints_direction_[i];
      }
    }
  }

  const double * com = robot_node_->getCenterOfMass();

  keisan::Point3 support_polygon_centroid;

  int size = 0;
  webots::ContactPoint * contact_points = robot_node_->getContactPoints(true, &size);
  for (int i = 0; i < size; ++i) {
    webots::ContactPoint contact_point = contact_points[i];
    auto points = contact_point.point;
    support_polygon_centroid.x += points[0] / size;
    support_polygon_centroid.y += points[1] / size;
    support_polygon_centroid.z += points[2] / size;
  }

  if (com[2] < 0.15) {
    fallen_ = true;
  }

  std::cout << "Contact points : " << size << std::endl;

  std::cout << "SPC x : " << support_polygon_centroid.x << std::endl;
  std::cout << "SPC y : " << support_polygon_centroid.y << std::endl;
  std::cout << "SPC z : " << support_polygon_centroid.z << std::endl;

  std::cout << "COM x : " << com[0] << std::endl;
  std::cout << "COM y : " << com[1] << std::endl;
  std::cout << "COM z : " << com[2] << std::endl;

  std::cout << "Diff x : " << support_polygon_centroid.x - com[0] << std::endl;
  std::cout << "Diff y : " << support_polygon_centroid.y - com[1] << std::endl;
  std::cout << "Diff z : " << support_polygon_centroid.z - com[2] << std::endl;

  for (int i = 0; i < 20; ++i) {
    motors_[i]->setPosition(joints[i]);
  }
}

}  // namespace mogikai

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(mogikai::RobotDriver, webots_ros2_driver::PluginInterface)
