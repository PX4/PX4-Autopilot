#!/usr/bin/env bash
# Format the given files in place with astyle 3.1 and the PX4 rules in astylerc.
#
# Prefers a natively installed astyle 3.1, which formats identically and ~6x
# faster than astyle-py (pip install astyle-py, see Tools/setup/requirements.txt)
# which bundles astyle 3.1 as WebAssembly independent of the OS. Falls back to
# a natively installed astyle of another supported version.
#
# Without file arguments it only checks that a usable astyle is available.

DIR=$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )
ASTYLE_PY_VERSION="3.1"
ASTYLE_NATIVE_VERSIONS=("2.06" "3.0" "3.0.1" "3.1")
ASTYLE_NATIVE=(astyle --options="${DIR}/astylerc" --suffix=none --lineend=linux --preserve-date --quiet)
ASTYLE_PY_ARGS=("--astyle-version=${ASTYLE_PY_VERSION}" --options="${DIR}/astylerc" --quiet)
NATIVE_VERSION=$(astyle --version 2>/dev/null | sed -n 's/^Artistic Style Version //p')

if [[ "$NATIVE_VERSION" == "$ASTYLE_PY_VERSION" ]]; then
	ASTYLE=("${ASTYLE_NATIVE[@]}")
elif command -v astyle_py >/dev/null 2>&1; then
	ASTYLE=(astyle_py "${ASTYLE_PY_ARGS[@]}")
elif python3 -c "import astyle_py" >/dev/null 2>&1; then
	ASTYLE=(python3 -m astyle_py "${ASTYLE_PY_ARGS[@]}")
else
	for v in "${ASTYLE_NATIVE_VERSIONS[@]}"; do
		if [[ "$NATIVE_VERSION" == "$v" ]]; then
			ASTYLE=("${ASTYLE_NATIVE[@]}")
		fi
	done
fi

if [[ -z "${ASTYLE[*]}" ]]; then
	echo "Error: no usable astyle found${NATIVE_VERSION:+ (installed astyle ${NATIVE_VERSION} is not supported)}." >&2
	echo "astyle-py (astyle 3.1) comes with the PX4 Python venv. Activate it, or rerun the setup script:" >&2
	echo "    source .venv/bin/activate  # in the PX4-Autopilot directory" >&2
	echo "See https://docs.px4.io/main/en/dev_setup/building_px4.html#failed-to-import-python-packages" >&2
	exit 1
fi

if [[ $# -eq 0 ]]; then
	exit 0
fi

"${ASTYLE[@]}" "$@" >/dev/null
