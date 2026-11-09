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

#include "FollowCamera.hpp"

#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>

#include <chrono>
#include <cmath>
#include <iostream>

using namespace custom;

GZ_ADD_PLUGIN(
	FollowCamera,
	gz::sim::System,
	FollowCamera::ISystemConfigure,
	FollowCamera::ISystemPreUpdate
)

void FollowCamera::Configure(const gz::sim::Entity &, const std::shared_ptr<const sdf::Element> &_sdf,
			     gz::sim::EntityComponentManager &, gz::sim::EventManager &)
{
	if (_sdf->HasElement("camera_model")) { _camera_model = _sdf->Get<std::string>("camera_model"); }

	if (_sdf->HasElement("target_model")) { _target_model = _sdf->Get<std::string>("target_model"); }

	if (_sdf->HasElement("offset")) { _offset = _sdf->Get<gz::math::Vector3d>("offset"); }

	if (_sdf->HasElement("time_constant")) { _tau = _sdf->Get<double>("time_constant"); }

	if (_sdf->HasElement("orbit_rate")) { _orbit_rate = _sdf->Get<double>("orbit_rate"); }

	if (_sdf->HasElement("topic_prefix")) { _prefix = _sdf->Get<std::string>("topic_prefix"); }

	_node.Subscribe(_prefix + "/offset", &FollowCamera::onOffset, this);
	_node.Subscribe(_prefix + "/tau", &FollowCamera::onTau, this);
	_node.Subscribe(_prefix + "/orbit_rate", &FollowCamera::onOrbit, this);

	std::cout << "[FollowCamera] '" << _camera_model << "' follows '" << _target_model << "' offset " << _offset << std::endl;
}

void FollowCamera::onOffset(const gz::msgs::Vector3d &_msg)
{
	std::lock_guard<std::mutex> lock(_mutex);
	_offset.Set(_msg.x(), _msg.y(), _msg.z());
}

void FollowCamera::onTau(const gz::msgs::Double &_msg)
{
	std::lock_guard<std::mutex> lock(_mutex);
	_tau = std::max(0.01, _msg.data());
}

void FollowCamera::onOrbit(const gz::msgs::Double &_msg)
{
	std::lock_guard<std::mutex> lock(_mutex);
	_orbit_rate = _msg.data();
}

void FollowCamera::PreUpdate(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &_ecm)
{
	if (_info.paused) { return; }

	std::lock_guard<std::mutex> lock(_mutex);

	if (_cam == gz::sim::kNullEntity) {
		_cam = _ecm.EntityByComponents(gz::sim::components::Name(_camera_model), gz::sim::components::Model());
	}

	if (_target == gz::sim::kNullEntity) {
		_target = _ecm.EntityByComponents(gz::sim::components::Name(_target_model), gz::sim::components::Model());
	}

	if (_cam == gz::sim::kNullEntity || _target == gz::sim::kNullEntity) { return; }

	const auto target_pose = gz::sim::worldPose(_target, _ecm);
	const double t = std::chrono::duration<double>(_info.simTime).count();
	const double dt = _init ? std::max(1e-4, t - _t_prev) : 0.0;
	_t_prev = t;

	gz::math::Vector3d off = _offset;

	if (std::fabs(_orbit_rate) > 1e-12) {
		const double a = _orbit_rate * t;
		off.Set(_offset.X() * std::cos(a) - _offset.Y() * std::sin(a), _offset.X() * std::sin(a) + _offset.Y() * std::cos(a), _offset.Z());
	}

	const gz::math::Vector3d pos_des = target_pose.Pos() + off;
	const gz::math::Vector3d look_des = target_pose.Pos();

	if (!_init) {
		_pos = pos_des; _look = look_des; _init = true;

	} else {
		const double a = 1.0 - std::exp(-dt / _tau);
		_pos += (pos_des - _pos) * a;
		_look += (look_des - _look) * a;
	}

	// orientation: x axis of the camera link towards the look point (gz camera looks along +x)
	const gz::math::Vector3d d = _look - _pos;
	const double yaw = std::atan2(d.Y(), d.X());
	const double pitch = -std::atan2(d.Z(), std::hypot(d.X(), d.Y()));
	const gz::math::Pose3d pose(_pos, gz::math::Quaterniond(0.0, pitch, yaw));

	auto *pc = _ecm.Component<gz::sim::components::Pose>(_cam);

	if (pc) {
		*pc = gz::sim::components::Pose(pose);
		_ecm.SetChanged(_cam, gz::sim::components::Pose::typeId, gz::sim::ComponentState::OneTimeChange);
	}
}
