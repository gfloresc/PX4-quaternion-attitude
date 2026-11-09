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

#include "BodyTorqueSchedule.hpp"

#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/msgs/Utility.hh>

#include <chrono>
#include <iostream>

using namespace custom;

GZ_ADD_PLUGIN(
	BodyTorqueSchedule,
	gz::sim::System,
	BodyTorqueSchedule::ISystemConfigure,
	BodyTorqueSchedule::ISystemPreUpdate
)

void BodyTorqueSchedule::Configure(const gz::sim::Entity &,
				   const std::shared_ptr<const sdf::Element> &_sdf,
				   gz::sim::EntityComponentManager &,
				   gz::sim::EventManager &)
{
	if (_sdf->HasElement("model_name")) { _model_name = _sdf->Get<std::string>("model_name"); }

	if (_sdf->HasElement("link_name")) { _link_name = _sdf->Get<std::string>("link_name"); }

	if (_sdf->HasElement("topic_prefix")) { _prefix = _sdf->Get<std::string>("topic_prefix"); }

	_node.Subscribe(_prefix + "/schedule", &BodyTorqueSchedule::onSchedule, this);
	_node.Subscribe(_prefix + "/stop", &BodyTorqueSchedule::onStop, this);
	_applied_pub = _node.Advertise<gz::msgs::Wrench>(_prefix + "/applied");

	std::cout << "[BodyTorqueSchedule] model '" << _model_name << "' link '" << _link_name
		  << "' topics " << _prefix << "/{schedule,stop,applied}" << std::endl;
}

void BodyTorqueSchedule::onSchedule(const gz::msgs::Float_V &_msg)
{
	const int n_data = _msg.data_size();

	if (n_data < 4) {
		std::cerr << "[BodyTorqueSchedule] schedule message too short" << std::endl;
		return;
	}

	std::lock_guard<std::mutex> lock(_mutex);
	_pending_bias.Set(_msg.data(0), _msg.data(1), _msg.data(2));
	const int n = static_cast<int>(_msg.data(3));
	_pending_pulses.clear();

	for (int i = 0; i < n && 4 + 5 * i + 4 < n_data; i++) {
		const int k = 4 + 5 * i;
		_pending_pulses.push_back({_msg.data(k), _msg.data(k + 1),
					   gz::math::Vector3d(_msg.data(k + 2), _msg.data(k + 3), _msg.data(k + 4))});
	}

	_pending_payload = Payload{};
	const int k = 4 + 5 * n;

	if (n_data >= k + 6) {
		_pending_payload.enabled = true;
		_pending_payload.t_attach = _msg.data(k);
		_pending_payload.t_detach = _msg.data(k + 1);
		_pending_payload.mass = _msg.data(k + 2);
		_pending_payload.offset_frd.Set(_msg.data(k + 3), _msg.data(k + 4), _msg.data(k + 5));
	}

	_pending = true;
	std::cout << "[BodyTorqueSchedule] schedule received: bias " << _pending_bias << ", "
		  << _pending_pulses.size() << " pulses" << (_pending_payload.enabled ? ", payload" : "") << std::endl;
}

void BodyTorqueSchedule::onStop(const gz::msgs::Empty &)
{
	std::lock_guard<std::mutex> lock(_mutex);
	_pending = false;
	_active = false;
	_pulses.clear();
	_bias.Set(0, 0, 0);
	_payload = Payload{};
	std::cout << "[BodyTorqueSchedule] schedule cleared" << std::endl;
}

bool BodyTorqueSchedule::findLink(gz::sim::EntityComponentManager &_ecm)
{
	const gz::sim::Entity model = _ecm.EntityByComponents(gz::sim::components::Name(_model_name),
				      gz::sim::components::Model());

	if (model == gz::sim::kNullEntity) { return false; }

	_link_entity = gz::sim::Model(model).LinkByName(_ecm, _link_name);

	if (_link_entity == gz::sim::kNullEntity) { return false; }

	gz::sim::Link link(_link_entity);
	link.EnableVelocityChecks(_ecm, true); // creates the WorldPose component
	std::cout << "[BodyTorqueSchedule] attached to " << _model_name << "::" << _link_name << std::endl;
	return true;
}

void BodyTorqueSchedule::PreUpdate(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &_ecm)
{
	if (_info.paused) { return; }

	const double t = std::chrono::duration<double>(_info.simTime).count();

	{
		std::lock_guard<std::mutex> lock(_mutex);

		if (_pending) {
			_bias = _pending_bias;
			_pulses = _pending_pulses;
			_payload = _pending_payload;
			_t_start = t;
			_active = true;
			_pending = false;
			std::cout << "[BodyTorqueSchedule] activated at sim time " << t << " s" << std::endl;
		}
	}

	if (!_active) { return; }

	if (_link_entity == gz::sim::kNullEntity && !findLink(_ecm)) { return; }

	const double tau_t = t - _t_start;
	gz::math::Vector3d torque_frd = _bias;

	for (const auto &p : _pulses) {
		if (tau_t >= p.t0 && tau_t < p.t1) { torque_frd += p.torque; }
	}

	// FRD (PX4 body) -> FLU (Gazebo body): x, -y, -z ; then body -> world
	gz::sim::Link link(_link_entity);
	const auto pose = link.WorldPose(_ecm);

	if (!pose) { return; }

	gz::math::Vector3d force_world(0, 0, 0);

	// emulated point-mass payload: weight at a body-frame offset -> world force + body torque
	if (_payload.enabled && tau_t >= _payload.t_attach && tau_t < _payload.t_detach) {
		force_world.Set(0, 0, -_payload.mass * 9.81);
		const gz::math::Vector3d f_flu = pose->Rot().RotateVectorReverse(force_world);
		const gz::math::Vector3d r_flu(_payload.offset_frd.X(), -_payload.offset_frd.Y(), -_payload.offset_frd.Z());
		const gz::math::Vector3d tau_flu = r_flu.Cross(f_flu);
		torque_frd += gz::math::Vector3d(tau_flu.X(), -tau_flu.Y(), -tau_flu.Z());
	}

	const gz::math::Vector3d torque_flu(torque_frd.X(), -torque_frd.Y(), -torque_frd.Z());
	const gz::math::Vector3d torque_world = pose->Rot().RotateVector(torque_flu);

	const bool nonzero = torque_frd.SquaredLength() > 0.0 || force_world.SquaredLength() > 0.0;

	if (nonzero) {
		link.AddWorldWrench(_ecm, force_world, torque_world);
	}

	// publish what was applied (every step: continuous record for the analysis);
	// torque in the FRD body frame, force in the world frame
	gz::msgs::Wrench msg;
	gz::msgs::Set(msg.mutable_torque(), torque_frd);
	gz::msgs::Set(msg.mutable_force(), force_world);
	auto *stamp = msg.mutable_header()->mutable_stamp();
	const auto secs = std::chrono::duration_cast<std::chrono::seconds>(_info.simTime);
	stamp->set_sec(static_cast<int32_t>(secs.count()));
	stamp->set_nsec(static_cast<int32_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(_info.simTime - secs).count()));
	_applied_pub.Publish(msg);
	_last_nonzero = nonzero;
}
