@###############################################
@#
@# EmPy template
@#
@###############################################
@# Generates publications and subscriptions for XRCE
@#
@# Context:
@#  - msgs (List) list of all RTPS messages
@#  - topics (List) list of all topic names
@#  - spec (msggen.MsgSpec) Parsed specification of the .msg file
@###############################################
@{
import os


}@

#include <utilities.hpp>

#include <uxr/client/client.h>
#include <ucdr/microcdr.h>

#include <mathlib/mathlib.h>
#include <uORB/Publication.hpp>
#include <uORB/PublicationMulti.hpp>
#include <uORB/uORB.h>
@[for include in type_includes]@
#include <uORB/ucdr/@(include).h>
#include <uORB/topics/@(include).h>
@[end for]@

// Minimum interval (ms) between uORB updates forwarded to DDS (/fmu/out/*).
// 4ms ~= 250Hz.
#define UXRCE_DEFAULT_POLL_INTERVAL_MS 4

// Timeout for the Agent to acknowledge buffered data requests.
#define UXRCE_REQUEST_DATA_TIMEOUT_MS 1000

typedef bool (*UcdrSerializeMethod)(const void* data, ucdrBuffer& buf, int64_t time_offset);

static constexpr int max_topic_size = 512;
@[    for pub in publications]@
static_assert(sizeof(@(pub['simple_base_type'])_s) <= max_topic_size, "topic too large, increase max_topic_size");
@[    end for]@



// SFINAE to use R::MESSAGE_VERSION if it exists, and 0 otherwise
template <typename R>
class MessageVersionHelper
{
	template <typename C>
	static constexpr uint32_t get(decltype(&C::MESSAGE_VERSION)) { return C::MESSAGE_VERSION; }
	template <typename C>
	static constexpr uint32_t get(...) { return 0; }
public:
	static constexpr uint32_t m = get<R>(0);
};

template <typename T>
static constexpr uint32_t get_message_version() {
	return MessageVersionHelper<T>::m;
}

struct SendTopicDescriptor {
	const struct orb_metadata *orb_meta;
	const char* dds_type_name;
	const char* topic;
	uint32_t message_version;
	uint32_t topic_size;
	UcdrSerializeMethod ucdr_serialize_method;
	uint64_t publish_interval_ms;
	uint8_t orb_instance;
};

// Constant description of the messages to send; the per-session state is in SendTopicsSubs
static constexpr SendTopicDescriptor send_topics[@(len(publications))] = {
@[    for pub in publications]@
		{ ORB_ID(@(pub['topic_simple'])),
		  "@(pub['dds_type'])",
		  "@(pub['topic'])",
		  get_message_version<@(pub['simple_base_type'])_s>(),
		  ucdr_topic_size_@(pub['simple_base_type'])(),
		  &ucdr_serialize_@(pub['simple_base_type']),
		  @(pub['publish_interval_ms'] if pub['publish_interval_ms'] is not None else 'UXRCE_DEFAULT_POLL_INTERVAL_MS'), // ms; 0 = unlimited (rate limit disabled, queue drained)
		  @(pub['instance'])
		},
@[    end for]@
};

// Subscribers for messages to send
struct SendTopicsSubs {
	static constexpr unsigned num_topics = sizeof(send_topics) / sizeof(send_topics[0]);

	// Zero-initialized, which equals uxr_object_id(0, UXR_INVALID_ID)
	uxrObjectId data_writers[num_topics] {};

	// sample larger than the best-effort stream, reported once per topic
	bool too_large_reported[num_topics] {};

	// One entry per publication, plus a trailing slot the client uses for the
	// transport fd, so it can wait on uORB updates and incoming agent data together.
	px4_pollfd_struct_t fds[num_topics + 1] {};

	uint32_t num_payload_sent{};

	SendTopicsSubs()
	{
		// fd 0 is a valid handle, so mark every slot as not subscribed until init() runs
		for (auto &pfd : fds) {
			pfd.fd = ORB_SUB_INVALID;
		}
	}

	bool init(uxrSession *session, uxrStreamId reliable_out_stream_id, uxrStreamId reliable_in_stream_id, uxrObjectId participant_id, const char *client_namespace);
	void update(uxrSession *session, uxrStreamId reliable_out_stream_id, uxrStreamId best_effort_stream_id, uxrObjectId participant_id, const char *client_namespace);
	void reset();
};

bool SendTopicsSubs::init(uxrSession *session, uxrStreamId reliable_out_stream_id, uxrStreamId reliable_in_stream_id, uxrObjectId participant_id, const char *client_namespace) {
	for (unsigned idx = 0; idx < num_topics; ++idx) {
		if (fds[idx].events == 0) {
			fds[idx].fd = orb_subscribe_multi(send_topics[idx].orb_meta, send_topics[idx].orb_instance);

			if (orb_sub_valid(fds[idx].fd)) {
				fds[idx].events = POLLIN;
				orb_set_interval(fds[idx].fd, send_topics[idx].publish_interval_ms);
			}
		}

		if (!create_data_writer(session, reliable_out_stream_id, participant_id, static_cast<ORB_ID>(send_topics[idx].orb_meta->o_id), client_namespace, send_topics[idx].topic,
								   send_topics[idx].message_version, send_topics[idx].orb_instance,
								   send_topics[idx].dds_type_name, data_writers[idx])) {
			return false;
		}
	}
	return true;
}

void SendTopicsSubs::reset() {
	num_payload_sent = 0;
	for (unsigned idx = 0; idx < num_topics; ++idx) {
		data_writers[idx] = uxr_object_id(0, UXR_INVALID_ID);

		// only release handles this client owns: on POSIX the fd table is shared by all modules
		if (orb_sub_valid(fds[idx].fd)) {
			orb_unsubscribe(fds[idx].fd);
		}

		fds[idx].fd = ORB_SUB_INVALID;
		fds[idx].events = 0;  // force re-subscribe on reconnect (init() skips when events != 0)
	}
};

void SendTopicsSubs::update(uxrSession *session, uxrStreamId reliable_out_stream_id, uxrStreamId best_effort_stream_id, uxrObjectId participant_id, const char *client_namespace)
{
	int64_t time_offset_us = session->time_offset / 1000; // ns -> us

	alignas(sizeof(uint64_t)) char topic_data[max_topic_size];
	bool needs_flush = false;

	for (unsigned idx = 0; idx < num_topics; ++idx) {
		if (fds[idx].revents & POLLIN) {
			// Topics with an unlimited rate (publish_interval_ms == 0) drain the whole
			// uORB queue in one pass: the interval is already 0, so orb_check gates only
			// on the message generation and every queued sample is forwarded, so bursts
			// (e.g. CAN frames) are not dropped. The pass is bounded by the topic's queue
			// depth so a publisher producing faster than we drain cannot spin this loop.
			// Rate-limited topics forward only the latest sample per poll wakeup,
			// respecting the configured interval.
			const bool drain_queue = (send_topics[idx].publish_interval_ms == 0);
			unsigned remaining = drain_queue ? send_topics[idx].orb_meta->o_queue : 1;
			bool updated = true;

			while (updated) {
				// Topic updated, copy data and send
				orb_copy(send_topics[idx].orb_meta, fds[idx].fd, &topic_data);

				if (data_writers[idx].id != UXR_INVALID_ID) {

					ucdrBuffer ub;
					uint32_t topic_size = send_topics[idx].topic_size;
					uint16_t req_id = uxr_prepare_output_stream(session, best_effort_stream_id, data_writers[idx], &ub,
								   topic_size);

					if (req_id == UXR_INVALID_REQUEST_ID) {
						// The best-effort output buffer can fill up if multiple topics update at once.
						// Flush once to free space and retry.
						uxr_flash_output_streams(session);
						needs_flush = false;
						req_id = uxr_prepare_output_stream(session, best_effort_stream_id, data_writers[idx], &ub,
										   topic_size);
					}

					if (req_id != UXR_INVALID_REQUEST_ID) {
						send_topics[idx].ucdr_serialize_method(&topic_data, ub, time_offset_us);
						needs_flush = true;
						num_payload_sent += topic_size;

					} else if (!too_large_reported[idx]) {
						// sample is larger than the stream (report only once)
						PX4_ERR("%s (%" PRIu32 " B) does not fit into the best-effort stream",
							send_topics[idx].orb_meta->o_name, topic_size);
						too_large_reported[idx] = true;
					}

				} else {
					//PX4_ERR("Error UXR_INVALID_ID %s", send_topics[idx].orb_meta->o_name);
				}

				if (--remaining == 0) {
					// Latest sample only; leave the rest of the queue for the next cycle.
					break;
				}

				orb_check(fds[idx].fd, &updated);
			}
		}
	}

	if (needs_flush) {
		uxr_flash_output_streams(session);
	}
}

// Publishers for received messages
struct RcvTopicsPubs {
@[    for sub in subscriptions]@
	uORB::Publication<@(sub['simple_base_type'])_s> @(sub['topic_simple'])_pub{ORB_ID(@(sub['topic_simple']))};
@[    end for]@

@[    for sub in subscriptions_multi]@
@[        if sub.get('route_field')]@
	uORB::PublicationMulti<@(sub['simple_base_type'])_s> @(sub['topic_simple'])_pubs[@(sub['max_instances'])] {
@[            for idx in range(sub['max_instances'])]@
		{ORB_ID(@(sub['topic_simple']))}@('' if idx == sub['max_instances']-1 else ',')
@[            end for]@
	};
	// Maps route_field values (arbitrary, not bounded to [0, max_instances)) to uORB instance indices
	struct {
		uint32_t assigned_ids[@(sub['max_instances'])] {};
		uint8_t num_assigned {0};
	} @(sub['topic_simple'])_demux;
@[        else]@
	uORB::PublicationMulti<@(sub['simple_base_type'])_s> @(sub['topic_simple'])_pub{ORB_ID(@(sub['topic_simple']))};
@[        end if]@
@[    end for]@

	uint32_t num_payload_received{};

	bool init(uxrSession *session, uxrStreamId reliable_out_stream_id, uxrStreamId reliable_in_stream_id, uxrObjectId participant_id, const char *client_namespace);
	bool request_data(uxrSession *session, uxrStreamId reliable_out_stream_id, uxrStreamId best_effort_in_stream_id);
};

@[if subscriptions or subscriptions_multi]@
static void on_topic_update(uxrSession *session, uxrObjectId object_id, uint16_t request_id, uxrStreamId stream_id,
		     struct ucdrBuffer *ub, uint16_t length, void *args)
{
	RcvTopicsPubs *pubs = (RcvTopicsPubs *)args;
	pubs->num_payload_received += length;
	const int64_t time_offset_us = session->time_offset / 1000; // ns -> us

	switch (object_id.id) {
@[    for idx, sub in enumerate(subscriptions)]@
	case data_reader_id(@(idx)): {
			@(sub['simple_base_type'])_s data;

			if (ucdr_deserialize_@(sub['simple_base_type'])(*ub, data, time_offset_us)) {
				//print_message(ORB_ID(@(sub['simple_base_type'])), data);
				pubs->@(sub['topic_simple'])_pub.publish(data);
			}
		}
		break;

@[    end for]@
@[    for idx, sub in enumerate(subscriptions_multi)]@
	case data_reader_id(@(idx + len(subscriptions))): {
			@(sub['simple_base_type'])_s data;

			if (ucdr_deserialize_@(sub['simple_base_type'])(*ub, data, time_offset_us)) {
				//print_message(ORB_ID(@(sub['simple_base_type'])), data);
@[        if sub.get('route_field')]@
				int instance = -1;

				for (uint8_t i = 0; i < pubs->@(sub['topic_simple'])_demux.num_assigned; i++) {
					if (pubs->@(sub['topic_simple'])_demux.assigned_ids[i] == data.@(sub['route_field'])) {
						instance = i;
						break;
					}
				}

				if (instance < 0 && pubs->@(sub['topic_simple'])_demux.num_assigned < @(sub['max_instances'])) {
					instance = pubs->@(sub['topic_simple'])_demux.num_assigned++;
					pubs->@(sub['topic_simple'])_demux.assigned_ids[instance] = data.@(sub['route_field']);
				}

				if (instance >= 0) {
					pubs->@(sub['topic_simple'])_pubs[instance].publish(data);
				}
@[        else]@
				pubs->@(sub['topic_simple'])_pub.publish(data);
@[        end if]@
			}
		}
		break;

@[    end for]@

	default:
		PX4_ERR("unknown object id: %i", object_id.id);
		break;
	}
}
@[end if]@

@[if subscriptions or subscriptions_multi]@
struct RcvTopicDescriptor {
	const struct orb_metadata *orb_meta;
	const char* topic;
	const char* dds_type_name;
	uint32_t message_version;
	uint8_t queue_depth_factor;
};

// Constant description of the received messages, indexed by data reader id
static constexpr RcvTopicDescriptor rcv_topics[@(len(subscriptions) + len(subscriptions_multi))] = {
@[    for sub in subscriptions]@
	{ ORB_ID(@(sub['simple_base_type'])), "@(sub['topic'])", "@(sub['dds_type'])", get_message_version<@(sub['simple_base_type'])_s>(), 2 }, // use a bit larger queue size than internal
@[    end for]@
@[    for sub in subscriptions_multi]@
	{ ORB_ID(@(sub['topic_simple'])), "@(sub['topic'])", "@(sub['dds_type'])", get_message_version<@(sub['simple_base_type'])_s>(), @(sub.get('max_instances', 2)) }, // scale queue for multiple sources
@[    end for]@
};
@[end if]@

bool RcvTopicsPubs::init(uxrSession *session, uxrStreamId reliable_out_stream_id, uxrStreamId reliable_in_stream_id, uxrObjectId participant_id, const char *client_namespace)
{
@[    if subscriptions or subscriptions_multi]@
	for (uint16_t idx = 0; idx < sizeof(rcv_topics) / sizeof(rcv_topics[0]); ++idx) {
		const uint16_t queue_depth = orb_get_queue_size(rcv_topics[idx].orb_meta) * rcv_topics[idx].queue_depth_factor;

		if (!create_data_reader(session, reliable_out_stream_id, participant_id, idx, client_namespace, rcv_topics[idx].topic,
					rcv_topics[idx].message_version, rcv_topics[idx].dds_type_name, queue_depth)) {
			return false;
		}
	}

	uxr_set_topic_callback(session, on_topic_update, this);
@[    end if]@

	return true;
}

bool RcvTopicsPubs::request_data(uxrSession *session, uxrStreamId reliable_out_stream_id, uxrStreamId best_effort_in_stream_id)
{
@[    if subscriptions or subscriptions_multi]@
	uxrDeliveryControl delivery_control{};
	delivery_control.max_samples = UXR_MAX_SAMPLES_UNLIMITED;

	// For each data reader: build its ID, then buffer a READ_DATA request for it
	for (uint16_t index = 0; index < @(len(subscriptions) + len(subscriptions_multi)); ++index) {
		uxrObjectId datareader_id = uxr_object_id(data_reader_id(index), UXR_DATAREADER_ID);

		// Buffer is full: no slot for this request
		if (uxr_buffer_request_data(session, reliable_out_stream_id, datareader_id, best_effort_in_stream_id,
					    &delivery_control) == UXR_INVALID_REQUEST_ID) {
			// Flush and wait for the Agent's ACK: only that frees a history slot
			if (!uxr_run_session_until_confirm_delivery(session, UXRCE_REQUEST_DATA_TIMEOUT_MS)) {
				PX4_ERR("request data: delivery not confirmed at reader %u", index);
				return false;
			}

			// Retry: buffer the same request now that a slot is free
			if (uxr_buffer_request_data(session, reliable_out_stream_id, datareader_id, best_effort_in_stream_id,
						    &delivery_control) == UXR_INVALID_REQUEST_ID) {
				PX4_ERR("request data failed for reader %u", index);
				return false;
			}
		}
	}

	// Flush and wait for ack
	if (!uxr_run_session_until_confirm_delivery(session, UXRCE_REQUEST_DATA_TIMEOUT_MS)) {
		PX4_WARN("request data: delivery not confirmed for all readers");
	}
@[    end if]@

	return true;
}
