@###############################################
@#
@# EmPy template
@#
@###############################################
@# Generates default config fore Zenoh
@#
@# Context:
@#  - msgs (List) list of all RTPS messages
@#  - topics (List) list of all topic names
@#  - spec (msggen.MsgSpec) Parsed specification of the .msg file
@#
@# Publications are written as "topic;type;instance[;rate_limit][;options]",
@# with the optional rate_limit (Hz) and publisher options taken from
@# dds_topics.yaml. As for the uXRCE-DDS client, a topic without rate_limit
@# uses the default rate, and rate_limit 0 or 'unlimited' is written as 0
@# (rate limiting disabled).
@###############################################
@{
import os


}@

const char* default_pub_config =
@[    for pub in publications]@
	"@(pub['topic']);@(pub['topic_simple']);0@[if pub['publish_interval_ms'] is not None];@(pub['rate_limit'] if pub['publish_interval_ms'] > 0 else 0)@[end if]@[if pub.get('pub_options_str')];@(pub['pub_options_str'])@[end if]\n"
@[    end for]@
;

const char* default_sub_config =
@[    for sub in subscriptions]@
	"@(sub['topic']);@(sub['topic_simple']);0\n"
@[    end for]@
@[    for sub in subscriptions_multi]@
	"@(sub['topic']);@(sub['topic_simple']);-1\n"
@[    end for]@
;
