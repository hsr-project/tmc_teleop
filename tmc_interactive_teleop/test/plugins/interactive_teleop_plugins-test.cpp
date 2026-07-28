/*
Copyright (c) 2026 TOYOTA MOTOR CORPORATION
All rights reserved.
Redistribution and use in source and binary forms, with or without
modification, are permitted (subject to the limitations in the disclaimer
below) provided that the following conditions are met:
* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.
* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.
* Neither the name of the copyright holder nor the names of its contributors may be used
  to endorse or promote products derived from this software without specific
  prior written permission.
NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
"AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE
GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT
OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH
DAMAGE.
*/

#include <pluginlib/class_list_macros.hpp>
#include <tmc_interactive_teleop/joystick_control.hpp>
#include <tmc_interactive_teleop/marker.hpp>
#include <tmc_interactive_teleop/marker_control.hpp>
#include <tmc_interactive_teleop/one_time_control.hpp>
#include "joystick_control-test.hpp"
#include "marker_control-test.hpp"
#include "marker-test.hpp"
#include "one_time_control-test.hpp"

PLUGINLIB_EXPORT_CLASS(tmc_interactive_teleop::MarkerTest1, tmc_interactive_teleop::AbstractMarker)

PLUGINLIB_EXPORT_CLASS(tmc_interactive_teleop::MarkerTest2, tmc_interactive_teleop::AbstractMarker)

PLUGINLIB_EXPORT_CLASS(tmc_interactive_teleop::MarkerControlTest1, tmc_interactive_teleop::AbstractMarkerControl)

PLUGINLIB_EXPORT_CLASS(tmc_interactive_teleop::MarkerControlTest2, tmc_interactive_teleop::AbstractMarkerControl)

PLUGINLIB_EXPORT_CLASS(tmc_interactive_teleop::JoystickControlTest1, tmc_interactive_teleop::AbstractJoystickControl)

PLUGINLIB_EXPORT_CLASS(tmc_interactive_teleop::JoystickControlTest2, tmc_interactive_teleop::AbstractJoystickControl)

PLUGINLIB_EXPORT_CLASS(tmc_interactive_teleop::OneTimeControlTest1, tmc_interactive_teleop::AbstractOneTimeControl)

PLUGINLIB_EXPORT_CLASS(tmc_interactive_teleop::OneTimeControlTest2, tmc_interactive_teleop::AbstractOneTimeControl)
