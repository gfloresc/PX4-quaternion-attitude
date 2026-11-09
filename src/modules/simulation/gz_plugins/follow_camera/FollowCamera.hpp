/****************************************************************************
 *
 *   Copyright (c) 2026 Gerardo Flores. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file FollowCamera.hpp
 *
 * Gazebo world system that moves a (static, kinematic) camera-rig model so that it
 * follows a target model with an eased (first-order) motion and always looks at it:
 * tripod-on-rails look for the video recordings.
 *
 * SDF:
 *   <plugin filename="FollowCamera" name="custom::FollowCamera">
 *     <camera_model>video_follow</camera_model>
 *     <target_model>x500_0</target_model>
 *     <offset>-4 -3 2</offset>        world-frame offset of the camera from the target [m]
 *     <time_constant>0.8</time_constant>   easing [s]
 *     <orbit_rate>0</orbit_rate>      optional slow orbit of the offset about z [rad/s]
 *     <topic_prefix>/video/follow</topic_prefix>
 *   </plugin>
 * Runtime configuration (scenario runners): <prefix>/offset (gz.msgs.Vector3d),
 * <prefix>/tau (gz.msgs.Double), <prefix>/orbit_rate (gz.msgs.Double).
 */

#pragma once

#include <gz/sim/System.hh>
#include <gz/math/Pose3.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/vector3d.pb.h>
#include <gz/msgs/double.pb.h>
#include <mutex>
#include <string>

namespace custom
{

class FollowCamera :
	public gz::sim::System,
	public gz::sim::ISystemConfigure,
	public gz::sim::ISystemPreUpdate
{
public:
	void Configure(const gz::sim::Entity &_entity,
		       const std::shared_ptr<const sdf::Element> &_sdf,
		       gz::sim::EntityComponentManager &_ecm,
		       gz::sim::EventManager &_eventMgr) final;

	void PreUpdate(const gz::sim::UpdateInfo &_info,
		       gz::sim::EntityComponentManager &_ecm) final;

private:
	std::string _camera_model{"video_follow"};
	std::string _target_model{"x500_0"};
	gz::math::Vector3d _offset{-4, -3, 2};
	double _tau{0.8};
	double _orbit_rate{0.0};
	gz::sim::Entity _cam{gz::sim::kNullEntity};
	gz::sim::Entity _target{gz::sim::kNullEntity};
	gz::math::Vector3d _pos;
	gz::math::Vector3d _look;
	bool _init{false};
	double _t_prev{0};
	std::string _prefix{"/video/follow"};
	gz::transport::Node _node;
	std::mutex _mutex;
	void onOffset(const gz::msgs::Vector3d &_msg);
	void onTau(const gz::msgs::Double &_msg);
	void onOrbit(const gz::msgs::Double &_msg);
};

} // namespace custom
