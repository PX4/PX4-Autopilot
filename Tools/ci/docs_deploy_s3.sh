#!/usr/bin/env bash
#
# docs_deploy_s3.sh - Publish a built VitePress site to S3 without breaking open pages
#
# Usage:
#   Tools/ci/docs_deploy_s3.sh <build_dir> <s3_bucket> <version>
#
# Example:
#   Tools/ci/docs_deploy_s3.sh ~/_book px4-docs main
#
# VitePress pages load hashed JS chunks (app, theme, search index, page
# modules) at runtime. If those chunks disappear while a reader still has a
# page from the previous build, or before the new HTML that references them
# lands, hydration fails: search, nav dropdowns and client-side navigation
# stop working. So the order is:
#
#   1. Upload every non-HTML file. Nothing is deleted, so pages from the
#      previous build keep finding their chunks.
#   2. Upload the HTML and delete HTML files that no longer exist. New pages
#      now point at chunks that are already in place.
#   3. Record this build's file list, then delete non-HTML files that no
#      build within the last GRACE_DAYS referenced.
#
# Pruning only starts once the manifests cover the full grace window, so the
# first deploys with this script delete nothing.
#
# Environment:
#   GRACE_DAYS  How long a file stays after the last build that shipped it (default 7)
#
set -euo pipefail

if [[ $# -ne 3 ]]; then
	echo "usage: $0 <build_dir> <s3_bucket> <version>" >&2
	exit 1
fi

build_dir="${1%/}"
bucket="$2"
version="$3"
grace_days="${GRACE_DAYS:-7}"

site="s3://${bucket}/${version}"
manifest_prefix="_deploy-manifests/${version}"

if [[ ! -f "${build_dir}/index.html" ]]; then
	echo "error: ${build_dir} does not look like a VitePress build (no index.html)" >&2
	exit 1
fi

workdir="$(mktemp -d)"
trap 'rm -rf "${workdir}"' EXIT

echo "==> 1/3 Uploading assets to ${site}/ (no delete)"
aws s3 sync "${build_dir}/" "${site}/" \
	--exclude "*.html" \
	--cache-control "public, max-age=86400, immutable"

echo "==> 2/3 Uploading HTML to ${site}/"
aws s3 sync "${build_dir}/" "${site}/" \
	--delete \
	--exclude "*" --include "*.html" \
	--cache-control "public, max-age=60"

echo "==> 3/3 Pruning assets unused for ${grace_days} days"
now="$(date -u +%s)"
cutoff=$((now - grace_days * 86400))

(cd "${build_dir}" && find . -type f ! -name '*.html' | sed 's|^\./||' | LC_ALL=C sort) > "${workdir}/manifest.txt"
aws s3 cp --only-show-errors "${workdir}/manifest.txt" "s3://${bucket}/${manifest_prefix}/${now}.txt"

aws s3api list-objects-v2 --bucket "${bucket}" --prefix "${manifest_prefix}/" \
	--query 'Contents[].Key' --output text | tr '\t' '\n' | grep -E '/[0-9]+\.txt$' > "${workdir}/manifest_keys.txt" || true

anchor=""
cp "${workdir}/manifest.txt" "${workdir}/keep_unsorted.txt"
while read -r key; do
	stamp="$(basename "${key}" .txt)"
	if (( stamp < cutoff )); then
		if [[ -z "${anchor}" ]] || (( stamp > anchor )); then
			anchor="${stamp}"
		fi
		continue
	fi
	aws s3 cp --only-show-errors "s3://${bucket}/${key}" - >> "${workdir}/keep_unsorted.txt"
done < "${workdir}/manifest_keys.txt"

if [[ -z "${anchor}" ]]; then
	echo "No manifest older than ${grace_days} days yet; skipping prune"
	exit 0
fi

# The newest manifest before the cutoff was live until the next deploy, which
# may be inside the grace window, so its files are kept too.
aws s3 cp --only-show-errors "s3://${bucket}/${manifest_prefix}/${anchor}.txt" - >> "${workdir}/keep_unsorted.txt"
LC_ALL=C sort -u "${workdir}/keep_unsorted.txt" > "${workdir}/keep.txt"

aws s3api list-objects-v2 --bucket "${bucket}" --prefix "${version}/" \
	--query 'Contents[].Key' --output text | tr '\t' '\n' \
	| grep -v -e '\.html$' -e '^None$' | sed "s|^${version}/||" | LC_ALL=C sort > "${workdir}/remote.txt"

LC_ALL=C comm -23 "${workdir}/remote.txt" "${workdir}/keep.txt" > "${workdir}/stale.txt"
stale_count="$(wc -l < "${workdir}/stale.txt" | tr -d ' ')"
echo "Deleting ${stale_count} stale files"

if (( stale_count > 0 )); then
	split -l 1000 "${workdir}/stale.txt" "${workdir}/batch."
	for batch in "${workdir}"/batch.*; do
		jq -R --arg prefix "${version}/" '{Key: ($prefix + .)}' "${batch}" \
			| jq -s '{Objects: ., Quiet: true}' > "${batch}.json"
		aws s3api delete-objects --bucket "${bucket}" --delete "file://${batch}.json" > /dev/null
	done
fi

# Drop manifests older than the one that anchors the grace window.
while read -r key; do
	stamp="$(basename "${key}" .txt)"
	if (( stamp < anchor )); then
		aws s3 rm --only-show-errors "s3://${bucket}/${key}"
	fi
done < "${workdir}/manifest_keys.txt"
