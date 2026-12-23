/****************************************************************************
 *
 *   Copyright (c) 2013-2023 PX4 Development Team. All rights reserved.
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
 * @file geofence.h
 * Provides functions for handling the geofence
 *
 * @author Jean Cyr <jean.m.cyr@gmail.com>
 * @author Thomas Gubler <thomasgubler@gmail.com>
 */

#pragma once

#include <float.h>

#include <dataman_client/DatamanClient.hpp>
#include <lib/mathlib/mathlib.h>
#include <lib/perf/perf_counter.h>
#include <px4_platform_common/module_params.h>
#include <drivers/drv_hrt.h>
#include <lib/geo/geo.h>
#include <px4_platform_common/defines.h>
#include <uORB/Subscription.hpp>
#include <uORB/topics/geofence_result.h>
#include <uORB/topics/geofence_status.h>
#include <uORB/topics/home_position.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/sensor_gnss.h>
#include "./RTLPlanner/geofence_interface.h"

#if defined(PX4_STORAGEDIR)
#define GEOFENCE_FILENAME PX4_STORAGEDIR"/etc/geofence.txt"
#else
#define GEOFENCE_FILENAME PX4_ROOTFSDIR"/etc/geofence.txt"
#endif

class Navigator;


class Geofence : public ModuleParams, public GeofenceInterface
{
public:
	Geofence(Navigator *navigator);
	Geofence(const Geofence &) = delete;
	Geofence &operator=(const Geofence &) = delete;
	virtual ~Geofence();

	/* Source, corresponding to the param GF_SOURCE */
	enum {
		GF_SOURCE_GLOBALPOS = 0,
		GF_SOURCE_GPS = 1
	};

	/**
	 * @brief function to call regularly to do background work
	 */
	void run();

	/**
	 * update the geofence from dataman.
	 */
	void updateFence();


	/**
	 * Check if a 3D point passes the Geofence test.
	 * Checks max distance, max altitude, inside polygon or circle.
	 * In addition to checkPolygons(), this takes all additional parameters into account.
	 *
	 * @return false for a geofence violation
	 */
	bool checkPointAgainstAllGeofences(double lat, double lon, float altitude);

	static constexpr size_t MAX_PATH_CHECKS = 32;

	struct PathCheck {
		matrix::Vector2d start; ///< latitude, longitude in degrees
		matrix::Vector2d end;
		float end_radius{0.f}; ///< Circle radius at end in metres; zero checks only the path.
		float margin{0.f}; ///< Distance in metres the path and the end circle keep from every polygon and circle.
	};

	/**
	 * Check 1..MAX_PATH_CHECKS paths and optional circles at their ends against the areas of every FenceLevel.
	 * With emergency_only, only the FenceLevel::Emergency areas are checked. The route planner asks for this when
	 * the vehicle is outside the contingency geofence but inside the emergency geofence: every way back in crosses
	 * the contingency geofence, so the vehicle's paths can only be checked against the emergency geofence.
	 * Circles are also checked against the maximum distance from Home, less GF_CONT_H_MARGIN.
	 * A path's margin makes coming closer than it to a polygon or circle boundary a breach too.
	 * Boundary contact is a breach, including contact by a circle. Callers choose the circles;
	 * a fixed-wing waypoint turned into a loiter to reach its altitude cannot be predicted here.
	 * At least one endpoint of each path must be valid under the existing point check.
	 * For a connected chain, checking the first point is enough if all preceding paths pass.
	 * Check anchors and paths against the same loaded fence; check positions against Home and altitude limits separately.
	 * Uses cached fence data only. Paths may cross the antimeridian.
	 * Polygon checks approximate great-circle paths with a 2 m subdivision target; this is not a clearance margin.
	 * Great circles approximate local guidance near the EKF origin. Paths that could reach a pole or exceed
	 * the subdivision budget are unavailable when polygon fences are loaded.
	 *
	 * @return true when results are available (true per clear path); false if unavailable or invalid.
	 * On failure, results are false when the count is valid.
	 */
	bool checkPathBatch(const PathCheck *paths, size_t num_paths, bool *results, bool emergency_only = false);
	bool isReadyForPathChecks() const { return _path_check_ready; }

	/** True while a fence update is loading or a failed load waits for its retry. */
	bool isFenceUpdatePending() const
	{
		return _initiate_fence_updated || _dataman_state != DatamanState::UpdateRequestWait || _fence_retry_time != 0;
	}

	/**
	 * @brief check if the horizontal distance to Home is greater than the maximum allowed distance
	 *
	 * @param margin distance in metres to keep from the maximum allowed distance
	 * @return true if the horizontal distance to Home is smaller than the maximum allowed distance
	 */
	bool isCloserThanMaxDistToHome(double lat, double lon, float altitude, float margin = 0.f);


	/**
	 * @brief check if the altitude above Home is greater than the maximum allowed altitude
	 *
	 * @return true if the altitude above Home is smaller than the maximum allowed altitude
	 */
	bool isBelowMaxAltitude(float altitude);

	/** True if the position keeps GF_CONT_H_MARGIN from the maximum distance to Home, or one of the two is 0. */
	bool isCloserThanContMaxDistToHome(double lat, double lon)
	{
		const float margin = getContGeofenceMargin();
		return margin <= FLT_EPSILON || isCloserThanMaxDistToHome(lat, lon, 0.f, margin);
	}

	/** Check the altitude band from a loaded fence file, if configured. */
	bool isWithinAltitudeBand(float altitude);

	/** Check the emergency geofence: its polygons and circles and the fence-file altitude band. */
	virtual bool isInsidePolygonOrCircle(double lat, double lon, float altitude);

	/** Check the polygons and circles of every FenceLevel, without the altitude band. */
	bool isInsideHorizontalFences(double lat, double lon, float altitude);

	/**
	 * True if a circle lies inside the polygons and circles without touching a boundary.
	 * The Home and altitude limits are not checked.
	 * Checked like a mission path without length, on the loaded fence: like the point checks,
	 * it also answers while a fence update is pending.
	 *
	 * @param radius Circle radius in metres; zero checks the centre only.
	 */
	bool isCircleInside(double lat, double lon, float radius);

	/**
	 * GF_CONT_H_MARGIN [m], the horizontal distance the contingency geofence keeps from the emergency geofence:
	 * from the maximum distance to Home and from the polygons and circles. Zero if disabled.
	 * The polygons and circles need the path checks, so boards built without them have no such parameter.
	 */
	float getContGeofenceMargin() const
	{
#if defined(CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS)
		return math::max(_param_gf_cont_h_margin.get(), 0.f);
#else
		return 0.f;
#endif // CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS
	}

	/**
	 * The margin kept from the polygons and circles of the geofence plan: GF_CONT_H_MARGIN, or 0 if the plan has
	 * contingency geofence areas, which replace the margin there. The distance from Home always keeps the margin,
	 * see getContGeofenceMargin().
	 */
	float getContGeofencePlanMargin() const { return hasContGeofenceAreas() ? 0.f : getContGeofenceMargin(); }

	/** True if the plan has contingency geofence areas. Always false on boards without the path checks. */
	bool hasContGeofenceAreas() const { return kMaxFenceLevel >= FenceLevel::Contingency && _has_cont_geofence_areas; }

	/**
	 * Check the contingency geofence of the plan: its contingency geofence areas if it has any, GF_CONT_H_MARGIN
	 * from the polygons and circles of the emergency geofence otherwise. True if neither is set.
	 */
#if defined(CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS)
	bool isInsideContGeofence(double lat, double lon);
#else
	bool isInsideContGeofence(double lat, double lon) { return true; }
#endif // CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS

	/** Check the contingency geofence areas only, not the margin. True if the plan has none. */
	bool isInsideContGeofenceAreas(double lat, double lon)
	{
		return !hasContGeofenceAreas() || isInsideFenceLevel(lat, lon, 0.f, FenceLevel::Contingency);
	}

	/** Check the polygons and circles of the emergency geofence only, without the altitude band. */
	bool isInsideEmerGeofenceAreas(double lat, double lon) { return isInsideFenceLevel(lat, lon, 0.f, FenceLevel::Emergency); }

	bool valid();

	/**
	 * Load a single inclusion polygon, replacing any already existing polygons.
	 * The file has one of the following formats:
	 * - Decimal Degrees:
	 * 0 900
	 * 47.475273548913222 8.52672100067138672
	 * 47.4608261578541359 8.53414535522460938
	 * 47.4613484218861217 8.56444358825683594
	 * 47.4830758091035534 8.53470325469970703
	 *
	 * - Degree-Minute-Second:
	 * 0 900
	 * DMS -26 -34 -10.4304 151 50 14.5428
	 * DMS -26 -34 -11.8416 151 50 21.8580
	 * DMS -26 -34 -36.5628 151 50 28.1112
	 * DMS -26 -34 -37.1640 151 50 24.1620
	 *
	 * Where the first line is min, max altitude in meters AMSL.
	 */
	int loadFromFile(const char *filename);

	bool isEmpty() { return (!_fence_loaded || (_num_polygons == 0)); }

	int getSource() { return _param_gf_source.get(); }
	int getGeofenceAction() { return _param_gf_action.get(); }

	/**
	 * GF_CONT_ACTION, or None while the contingency geofence is disabled: no margin and no contingency geofence areas.
	 * The value is passed on as set: commander decides what a breach triggers and keeps Terminate out, see
	 * Failsafe::fromGfContActParam().
	 */
	int getContGeofenceAction() const
	{
		// While a new fence loads, hasContGeofenceAreas() keeps the value of the previous fence.
		const bool enabled = getContGeofenceMargin() > FLT_EPSILON || hasContGeofenceAreas();
		return enabled ? _param_gf_cont_action.get() : geofence_result_s::GF_ACTION_NONE;
	}

	float getMaxHorDistanceHome() { return _param_gf_max_hor_dist.get(); }

	bool isHomeRequired();

	/**
	 * Returns true once after the polygon set changes (e.g. dataman finished loading a new fence),
	 * then clears the flag. Navigator polls this to know when to rebuild the avoidance planner's
	 * vertex graph.
	 */
	bool consumeFenceUpdated()
	{
		const bool updated = _geofence_updated;
		_geofence_updated = false;
		return updated;
	}

	/**
	 * print Geofence status to the console
	 */
	void printStatus();

private:
	friend class GeofenceTestPeer;

	enum class DatamanState {
		UpdateRequestWait,
		Read,
		ReadWait,
		Load,
		Error
	};

	Navigator   *_navigator{nullptr};
	PolygonInfo *_polygons{nullptr};

	mission_stats_entry_s _stats;
	mission_stats_entry_s _stats_read{}; ///< Read buffer; a failed response overwrites it, so _stats is only set on success.
	DatamanState _dataman_state{DatamanState::UpdateRequestWait};
	DatamanState _error_state{DatamanState::UpdateRequestWait};
	DatamanCache _dataman_cache{"geofence_dm_cache_miss", 0};
	DatamanClient	&_dataman_client = _dataman_cache.client();
#if defined(CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS)
	perf_counter_t _cont_check_perf {perf_alloc(PC_ELAPSED, "navigator: contingency geofence")};
#endif // CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS

	float _altitude_min{0.0f};
	float _altitude_max{0.0f};

	int _num_polygons{0};

	MapProjection _projection_reference{}; ///< class to convert (lon, lat) to local [m]

	uint32_t _opaque_id{0}; ///< dataman geofence id: if it does not match, the polygon data was updated
	bool _fence_loaded{false}; ///< Used by live point checks; may remain true while an update is pending.
	bool _path_check_ready{false}; ///< Update succeeded with no newer request pending.
	uint8_t _path_pieces[MAX_PATH_CHECKS] {}; ///< Pieces per path of the batch in checkPaths(), off the stack
	bool _has_cont_geofence_areas{false}; ///< A loaded area has the contingency geofence level.
	bool _initiate_fence_updated{true}; ///< flag indicating if fence updated is needed
	hrt_abstime _fence_retry_time{0}; ///< Next retry of a failed load; zero when none is scheduled.
	uint8_t _fence_load_failures{0}; ///< Consecutive failed load attempts.
	enum class FailureReport : uint8_t { None, PreviousFenceActive, NoFence }; ///< Ordered by severity.
	FailureReport _failure_report{FailureReport::None}; ///< What the operator was last told about a failed load.
	static constexpr uint8_t kMaxFenceLoadRetries = 3;
	static constexpr hrt_abstime kFenceRetryDelay = 1_s; ///< Doubles with each failure.
	bool _geofence_updated{false}; ///< set when polygons change, consumed by Navigator to rebuild avoidance graph

	uORB::Publication<geofence_status_s> _geofence_status_pub{ORB_ID(geofence_status)};

	enum class LoadResult { Loaded, ReadFailed, Invalid };

	/**
	 * implementation of updateFence()
	 * @return Loaded, or why the fence was cleared
	 */
	LoadResult _updateFence();

	/**
	 * Validate one circle or polygon before it is added to the fence.
	 */
	LoadResult _validateFenceArea(unsigned index, const mission_fence_point_s &first);

	/**
	 * Finish a fence update, report its result, and notify the avoidance planner.
	 */
	void _finishFenceUpdate(LoadResult result);

	/**
	 * Report the first failed load (or the loss of the previous fence), then schedule a bounded, backed-off retry.
	 */
	void _scheduleFenceRetry();

	/**
	 * Tell the operator a fence load succeeded after a reported failure.
	 */
	void _reportFenceRecovered();

	void _publishStatus(uint8_t status);

	/**
	 * Free the loaded polygons and leave the fence empty.
	 */
	void _clearFence();

	/**
	 * Tell the operator that a fence load failed and whether the previous fence still protects.
	 */
	void _reportFenceLoadFailure();

	/**
	 * Tell the operator which fence item made the fence unusable.
	 */
	void _reportInvalidFence(unsigned index);

	/**
	 * Check if a single point is within a polygon
	 * @return true if within polygon
	 */
	bool insidePolygon(const PolygonInfo &polygon, double lat, double lon, float altitude);

	/**
	 * Check if a single point is within a circle
	 * @param polygon must be a circle!
	 * @return true if within polygon the circle
	 */
	bool insideCircle(const PolygonInfo &polygon, double lat, double lon, float altitude);

	bool checkPaths(const PathCheck *paths, size_t num_paths, bool *results, bool emergency_only = false);
	bool _readFencePoint(unsigned index, mission_fence_point_s &point);
	bool _fencePointValid(const mission_fence_point_s &point) const;
	bool checkPolygonPaths(const PolygonInfo &polygon, const PathCheck *paths, const uint8_t *pieces, size_t num_paths,
			       bool *results);
	bool checkCirclePaths(const PolygonInfo &polygon, const PathCheck *paths, size_t num_paths, bool *results);

	// The highest level an area can have. Contingency geofence areas, like GF_CONT_H_MARGIN, need the path checks.
#if defined(CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS)
	static constexpr FenceLevel kMaxFenceLevel = FenceLevel::Contingency;
#else
	static constexpr FenceLevel kMaxFenceLevel = FenceLevel::Emergency;
#endif // CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS

	bool isInsideFenceLevel(double lat, double lon, float altitude, FenceLevel level);

	/**
	 * Check if a single point is within a polygon or circle
	 * @return true if within polygon or circle
	 */

	bool checkPointAgainstPolygonCircle(const PolygonInfo &polygon, double lat, double lon, float altitude);

	/**
	 * Check polygon or circle geofence fullfills the requirements relative to Home.
	 * @return true if checks pass
	 */
	bool checkHomeRequirementsForGeofence(const PolygonInfo &polygon);

	/**
	 * Check polygon or circle geofence fullfills the requirements relative to the current vehicle position.
	 * @return true if checks pass
	 */
	bool checkCurrentPositionRequirementsForGeofence(const PolygonInfo &polygon);

	PolygonInfo getPolygonInfoByIndex(int index) override { return _polygons[index]; }

	matrix::Vector2<double>getPolygonVertexByIndex(int poly_idx, int idx) override;

	int getNumPolygons() const override { return _num_polygons; }

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::GF_ACTION>)         _param_gf_action,
		(ParamInt<px4::params::GF_SOURCE>)         _param_gf_source,
		(ParamFloat<px4::params::GF_MAX_HOR_DIST>) _param_gf_max_hor_dist,
		(ParamFloat<px4::params::GF_MAX_VER_DIST>) _param_gf_max_ver_dist,
#if defined(CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS)
		(ParamFloat<px4::params::GF_CONT_H_MARGIN>) _param_gf_cont_h_margin,
#endif // CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS
		(ParamInt<px4::params::GF_CONT_ACTION>)    _param_gf_cont_action
	)
};
