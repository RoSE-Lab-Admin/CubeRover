// Copyright (c) 2022 Samsung Research America, @artofnothingness Alexey Budyakov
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

#ifndef NAV2_MPPI_CONTROLLER__MODELS__OPTIMIZER_SETTINGS_HPP_
#define NAV2_MPPI_CONTROLLER__MODELS__OPTIMIZER_SETTINGS_HPP_

#include <cstddef>
#include "nav2_mppi_controller/models/constraints.hpp"

namespace mppi::models
{

/**
 * @struct mppi::models::OptimizerSettings
 * @brief Settings for the optimizer to use
 */
struct OptimizerSettings
{
  models::ControlConstraints base_constraints{0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
  models::ControlConstraints constraints{0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
  models::SamplingStd sampling_std{0.0f, 0.0f, 0.0f};
  float model_dt{0.0f};
  float temperature{0.0f};
  float gamma{0.0f};
  unsigned int batch_size{0u};
  unsigned int time_steps{0u};
  unsigned int iteration_count{0u};
  bool shift_control_sequence{false};
  size_t retry_attempt_limit{0};
  // fork-only: model the base controller's rate limiter in the rollouts (see
  // Optimizer::updateStateVelocities). Only the predicted (applied) velocities
  // are limited -- the sampled commands are not, so MPPI can still try hard
  // turn commands and sees them build up at the base controller's rate.
  bool rate_limiter_enabled{false};
  float rate_limiter_timeout{0.5f};  // s; base controller cmd_vel_timeout
  float rate_limiter_ax{0.5f};       // m/s^2; base controller linear.x.max_acceleration
  float rate_limiter_az{0.4f};  // rad/s^2; angular.z.max_acceleration (0.2117 before 12/09)
};

}  // namespace mppi::models

#endif  // NAV2_MPPI_CONTROLLER__MODELS__OPTIMIZER_SETTINGS_HPP_
