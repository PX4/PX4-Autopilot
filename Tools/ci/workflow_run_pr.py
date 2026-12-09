#!/usr/bin/env python3
"""Print, as a JSON array, the open PRs a workflow_run event's triggering run tested.

The workflow_run payload lists no PRs for a fork PR, and anything the
triggering pull_request run uploaded can be forged by the fork. So look the
PR up from the head repository, branch and commit, which GitHub sets. A PR
that closed or moved to a newer commit since the run is left out; the run for
the newer commit handles it.

Usage:
    workflow_run_pr.py

Requires GITHUB_TOKEN or GH_TOKEN, GITHUB_REPOSITORY and GITHUB_EVENT_PATH.
"""

import json
import os
import urllib.parse

from _github_helpers import GitHubClient, fail


def main():
    token = os.environ.get('GITHUB_TOKEN') or os.environ.get('GH_TOKEN')
    repo = os.environ.get('GITHUB_REPOSITORY')
    event_path = os.environ.get('GITHUB_EVENT_PATH')
    if not token or not repo or not event_path:
        fail('GITHUB_TOKEN or GH_TOKEN, GITHUB_REPOSITORY and GITHUB_EVENT_PATH are required')

    with open(event_path) as f:
        run = json.load(f).get('workflow_run')
    if not run:
        fail('not a workflow_run event')

    owner = ((run.get('head_repository') or {}).get('owner') or {}).get('login')
    branch = run.get('head_branch')
    sha = run.get('head_sha')
    numbers = []
    if owner and branch and sha:
        query = urllib.parse.urlencode({'state': 'open', 'head': f'{owner}:{branch}'})
        client = GitHubClient(token, user_agent='px4-workflow-run-pr')
        numbers = [pr['number'] for pr in client.paginated(f'repos/{repo}/pulls?{query}')
                   if pr['head']['sha'] == sha]
    print(json.dumps(numbers))


if __name__ == '__main__':
    main()
