#!/usr/bin/env bash
# Backwards compatibility for copies of the git hook Tools/astyle/pre-commit,
# which predates prek and calls this script to list the files to check with
# astyle. Instead, run all prek checks and list no files. The hook ignores this
# script's exit code, so on failure terminate the hook to abort the commit.
# Remove once no maintained branch predates prek.

if ! command -v prek >/dev/null 2>&1; then
	echo "prek not found, install it with: pip install prek" >&2
elif prek run >&2; then
	exit 0
fi

pid=$$
while pid=$(ps -o ppid= -p "$pid" | tr -d ' ') && [ "${pid:-1}" -gt 1 ]; do
	case $(ps -ww -o args= -p "$pid") in
		*/pre-commit) kill "$pid" ;;
	esac
done

exit 1
