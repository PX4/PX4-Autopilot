#!/bin/sh
# Run after make px4_sitl_sih. Each invocation of failure must report its own
# result, even though every injection uses the same vehicle command ID.
set -eu
px4=${1:-build/px4_sitl_sih/bin/px4}
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

cat > "$work/rcS" <<'EOF'
set -e
px4-dataman --instance "$1" start
px4-simulator_sih --instance "$1" start
px4-param --instance "$1" set SYS_FAILURE_EN 1
px4-failure_injection_manager --instance "$1" start

px4-failure --instance "$1" gps off
if result=$(px4-failure --instance "$1" gps slow 2>&1); then
	echo "Unsupported failure accepted after a successful injection" >&2
	exit 1
fi
echo "$result"
echo "$result" | grep -q 'Result: 3'  # VEHICLE_CMD_RESULT_UNSUPPORTED
px4-failure --instance "$1" gps ok
px4-shutdown --instance "$1"
EOF

"$px4" -d -i "$$" -w "$work" -s "$work/rcS"
