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
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#ifndef MOGIKAI__ROBOT_DRIVER_HPP_
#define MOGIKAI__ROBOT_DRIVER_HPP_

#include <keisan/keisan.hpp>
#include <webots_ros2_driver/PluginInterface.hpp>
#include <webots_ros2_driver/WebotsNode.hpp>

#include "webots/Robot.hpp"
#include "webots/Supervisor.hpp"

namespace mogikai
{

using keisan::literals::operator""_deg;
using keisan::literals::operator""_pi;
using keisan::literals::operator""_pi_rad;

class RobotDriver : public webots_ros2_driver::PluginInterface
{
public:
  RobotDriver();
  ~RobotDriver() {};

  void init(webots_ros2_driver::WebotsNode * node,
    std::unordered_map<std::string, std::string> & parameters) override;
  void step() override;

  void load_configuration();
  void save_configuration();
  void sync_configuration();

  void step_vision();
  void step_gait();

  std::array<keisan::Point3, 2> compute_endpoint();

  std::optional<std::vector<keisan::Angle<double>>> compute_inverse_kinematic(
    int index_addition, keisan::Point3 translation_target, keisan::Euler<double> rotation_target);

  // enum {
  //   RIGHT_SHOULDER_PITCH, LEFT_SHOULDER_PITCH,
  //   RIGHT_SHOULDER_ROLL, LEFT_SHOULDER_ROLL,
  //   RIGHT_ELBOW, LEFT_ELBOW,
  //   RIGHT_HIP_YAW, LEFT_HIP_YAW,
  //   RIGHT_HIP_ROLL, LEFT_HIP_ROLL,
  //   RIGHT_HIP_PITCH, LEFT_HIP_PITCH,
  //   RIGHT_KNEE, LEFT_KNEE,
  //   RIGHT_ANKLE_PITCH, LEFT_ANKLE_PITCH,
  //   RIGHT_ANKLE_ROLL, LEFT_ANKLE_ROLL,
  //   NECK_YAW, NECK_PITCH,
  // };

  enum
  {
    RightLeg,
    LeftLeg,
    BothLeg
  };
  int support_leg;
  int previous_support_leg;
  bool initial_endpoint;

  enum
  {
    ShoulderR,
    ShoulderL,
    ArmUpperR,
    ArmUpperL,
    ArmLowerR,
    ArmLowerL,
    PelvYR,
    PelvYL,
    PelvR,
    PelvL,
    LegUpperR,
    LegUpperL,
    LegLowerR,
    LegLowerL,
    AnkleR,
    AnkleL,
    FootR,
    FootL,
    Neck,
    Head,
  };

  const std::string motor_names_[20] = {"ShoulderR", "ShoulderL", "ArmUpperR", "ArmUpperL",
    "ArmLowerR", "ArmLowerL", "PelvYR", "PelvYL", "PelvR", "PelvL", "LegUpperR", "LegUpperL",
    "LegLowerR", "LegLowerL", "AnkleR", "AnkleL", "FootR", "FootL", "Neck", "Head"};

  const std::array<double, 20> initial_joints_ = {-0.844739, 0.721868, -0.311786, 0.307178,
    0.511451, -0.516059, 8.3095e-08, -8.31736e-08, 0.00614378, -0.00614421, -0.631251, 0.631251,
    0.929214, -0.929214, 0.523738, -0.523739, 0, 0, 0, 0};

  // const std::array<double, 20> initial_joints_ = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
  //                                                 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

  std::array<int, 20> joints_direction_;

  webots::Supervisor * robot_;
  webots::Node * robot_node_;
  webots::Motor * motors_[20];

  double time_elapsed_;
  int increment_;

  double thigh_length_;
  double calf_length_;
  double ankle_length_;
  double leg_length_;

  double x_offset_;
  double y_offset_;
  double z_offset_;

  double lx_offset_;
  double ly_offset_;
  double lz_offset_;

  double rx_offset_;
  double ry_offset_;
  double rz_offset_;

  double ssp_time_;
  double dsp_time_;

  double x_swing_;
  double y_swing_;
  double z_swing_;

  bool fallen_;
};

}  // namespace mogikai

#endif  // MOGIKAI__ROBOT_DRIVER_HPP_
