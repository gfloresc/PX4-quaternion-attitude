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
 * @file BodyTorqueSchedule.hpp
 *
 * Gazebo world system that applies a deterministic schedule of *body-frame*
 * disturbance torques (constant bias + rectangular pulses) to one link, for the
 * SITL validation of the attitude controllers (SPEC Sec. 7).
 *
 * SDF:
 *   <plugin filename="BodyTorqueSchedule" name="custom::BodyTorqueSchedule">
 *     <model_name>x500_0</model_name>
 *     <link_name>base_link</link_name>
 *     <topic_prefix>/quat_att/disturbance</topic_prefix>
 *   </plugin>
 *
 * Topics (prefix = topic_prefix):
 *   prefix/schedule  (gz.msgs.Float_V, subscribed)
 *       [bias_x, bias_y, bias_z, n, (t0, t1, tx, ty, tz) x n,
 *        optional payload: t_attach, t_detach, mass_kg, ox, oy, oz]
 *       torques in N m in the PX4 body frame (FRD: x forward, y right, z down),
 *       times in seconds relative to the first simulation step after reception.
 *       The optional payload emulates a point mass attached at the body-frame offset
 *       (ox, oy, oz) [m] between t_attach and t_detach: its weight is applied as a world
 *       force at that offset (i.e. the force plus the body-frame torque r x F).
 *   prefix/stop      (gz.msgs.Empty, subscribed): clears the schedule.
 *   prefix/applied   (gz.msgs.Wrench, published every step while a schedule is
 *       active): torque actually applied in the FRD body frame, header stamp =
 *       simulation time.  Used to log the disturbance next to the ULog.
 *
 * The torque is rotated to the world frame with the link's current pose and
 * applied with Link::AddWorldWrench for one step, every step, so the result is
 * a body-fixed torque independent of the vehicle attitude.
 */

#pragma once

#include <gz/sim/System.hh>
#include <gz/sim/Link.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/float_v.pb.h>
#include <gz/msgs/empty.pb.h>
#include <gz/msgs/wrench.pb.h>

#include <mutex>
#include <string>
#include <vector>

namespace custom
{

struct TorquePulse {
	double t0;
	double t1;
	gz::math::Vector3d torque; // FRD, N m
};

class BodyTorqueSchedule :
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
	void onSchedule(const gz::msgs::Float_V &_msg);
	void onStop(const gz::msgs::Empty &_msg);
	bool findLink(gz::sim::EntityComponentManager &_ecm);

	std::string _model_name{"x500_0"};
	std::string _link_name{"base_link"};
	std::string _prefix{"/quat_att/disturbance"};

	gz::sim::Entity _link_entity{gz::sim::kNullEntity};
	gz::transport::Node _node;
	gz::transport::Node::Publisher _applied_pub;

	std::mutex _mutex;
	bool _pending{false};      // schedule received, waiting for the first step
	bool _active{false};
	double _t_start{0.0};      // sim time at activation [s]
	gz::math::Vector3d _bias{0, 0, 0};
	std::vector<TorquePulse> _pulses;
	gz::math::Vector3d _pending_bias{0, 0, 0};
	std::vector<TorquePulse> _pending_pulses;
	bool _last_nonzero{false};

	struct Payload {
		bool enabled{false};
		double t_attach{0}, t_detach{1e9}, mass{0};
		gz::math::Vector3d offset_frd{0, 0, 0};
	} _payload, _pending_payload;
};

} // namespace custom
