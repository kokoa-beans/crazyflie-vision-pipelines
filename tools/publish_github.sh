#!/usr/bin/env bash
# Publish only the committed, reviewed snapshot. No force push or credential output.
set -euo pipefail
cd "$(dirname "$0")/.."
git diff --quiet
git diff --cached --quiet
owner="$(gh api user --jq .login)"
repo="$owner/crazyflie-vision-pipelines"
url="https://github.com/$repo.git"
if gh repo view "$repo" --json name >/dev/null 2>&1; then
  if [[ "$(gh repo view "$repo" --json isPrivate --jq .isPrivate)" != true ]]; then
    echo "Refusing to push: the requested repository name already exists and is public." >&2
    exit 1
  fi
else
  gh repo create "$repo" --private --description "Crazyflie AI-Deck person-following and external iPhone ArUco positioning pipelines"
fi
if existing="$(git remote get-url origin 2>/dev/null)"; then
  if [[ "$existing" != "$url" && "$existing" != "git@github.com:$repo.git" ]]; then
    echo "Refusing to change an unexpected origin remote." >&2
    exit 1
  fi
else
  git remote add origin "$url"
fi
git push --set-upstream origin main
local_sha="$(git rev-parse HEAD)"
remote_sha="$(git ls-remote origin refs/heads/main | awk '{print $1}')"
[[ "$local_sha" == "$remote_sha" ]]
gh repo view "$repo" --json url,isPrivate --jq '{url,isPrivate}'
echo "Verified remote main: $remote_sha"
