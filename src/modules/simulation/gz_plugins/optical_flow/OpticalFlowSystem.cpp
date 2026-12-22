/****************************************************************************
 *
 *   Copyright (c) 2025-2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *	notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *	notice, this list of conditions and the following disclaimer in
 *	the documentation and/or other materials provided with the
 *	distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *	used to endorse or promote products derived from this software
 *	without specific prior written permission.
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

#include "OpticalFlowSystem.hpp"

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Camera.hh>
#include <sdf/Camera.hh>
#include <sdf/Sensor.hh>

#include <opencv2/imgproc.hpp>

#include <cmath>

#include "opticalflow.pb.h"

using namespace custom;

void OpticalFlowSystem::Configure(const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &,
				  gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &)
{
	const auto camera = ecm.Component<gz::sim::components::Camera>(entity);

	if (!camera || !camera->Data().CameraSensor()) {
		gzerr << "OpticalFlowSystem must be attached to a camera sensor" << std::endl;
		return;
	}

	_camera_entity = entity;
	_horizontal_fov = camera->Data().CameraSensor()->HorizontalFov().Radian();
}

void OpticalFlowSystem::PreUpdate(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &ecm)
{
	// The model is not attached to the world yet in Configure(), so the topic names are only complete here
	if (_initialized || _camera_entity == gz::sim::kNullEntity) {
		return;
	}

	_initialized = true;

	const auto camera = ecm.Component<gz::sim::components::Camera>(_camera_entity);

	if (!camera) {
		return;
	}

	const std::string sensor_topic = "/" + gz::sim::scopedName(_camera_entity, ecm, "/");
	const std::string image_topic = camera->Data().Topic().empty() ? sensor_topic + "/image" : camera->Data().Topic();
	const std::string flow_topic = sensor_topic + "/optical_flow";

	_publisher = _node.Advertise<px4::msgs::OpticalFlow>(flow_topic);

	if (!_publisher) {
		gzerr << "Failed to advertise optical flow on " << flow_topic << std::endl;
		return;
	}

	if (!_node.Subscribe(image_topic, &OpticalFlowSystem::imageCallback, this)) {
		gzerr << "Failed to subscribe to camera images on " << image_topic << std::endl;
		return;
	}

	gzmsg << "Publishing optical flow from " << image_topic << " on " << flow_topic << std::endl;
}

void OpticalFlowSystem::imageCallback(const gz::msgs::Image &msg)
{
	const bool is_rgb = msg.pixel_format_type() == gz::msgs::PixelFormatType::RGB_INT8;
	const bool is_gray = msg.pixel_format_type() == gz::msgs::PixelFormatType::L_INT8;

	if (!is_rgb && !is_gray) {
		gzerr << "Optical flow needs an R8G8B8 or L8 camera image" << std::endl;
		return;
	}

	const int width = static_cast<int>(msg.width());
	const int height = static_cast<int>(msg.height());
	const size_t step = static_cast<size_t>(width) * (is_rgb ? 3 : 1);

	if (width == 0 || height == 0 || msg.data().size() < step * height) {
		gzerr << "Invalid optical flow camera image" << std::endl;
		return;
	}

	// The image is only read
	const cv::Mat image(height, width, is_rgb ? CV_8UC3 : CV_8UC1, const_cast<char *>(msg.data().data()), step);
	cv::Mat gray = image;

	if (is_rgb) {
		cv::cvtColor(image, gray, cv::COLOR_RGB2GRAY);
	}

	const int64_t image_time_us = msg.header().stamp().sec() * 1000000LL + msg.header().stamp().nsec() / 1000;
	const int64_t integration_time_us = image_time_us - _last_image_time_us;
	const bool first_image = _last_image_time_us == 0 || integration_time_us <= 0;
	_last_image_time_us = image_time_us;

	if (first_image) {
		// Also after a simulation reset, when the time jumps back
		_tracker.reset();
	}

	const OpticalFlowTracker::Result flow = _tracker.update(gray);

	if (first_image) {
		return;
	}

	// Pinhole camera with square pixels
	const double focal_length = (width / 2.) / std::tan(_horizontal_fov / 2.);

	px4::msgs::OpticalFlow flow_msg;
	flow_msg.set_time_usec(image_time_us);
	flow_msg.set_integration_time_us(static_cast<uint32_t>(integration_time_us));
	flow_msg.set_integrated_x(static_cast<float>(std::atan2(flow.translation.x, focal_length)));
	flow_msg.set_integrated_y(static_cast<float>(std::atan2(flow.translation.y, focal_length)));
	flow_msg.set_quality(flow.quality);

	if (!_publisher.Publish(flow_msg)) {
		gzwarn << "Failed to publish optical flow" << std::endl;
	}
}

GZ_ADD_PLUGIN(OpticalFlowSystem, gz::sim::System,
	      OpticalFlowSystem::ISystemConfigure,
	      OpticalFlowSystem::ISystemPreUpdate
	     )
GZ_ADD_PLUGIN_ALIAS(OpticalFlowSystem, "custom::OpticalFlowSystem")
