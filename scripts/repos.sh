#!/usr/bin/env bash
# Manage the package repositories cloned into src/. Each profile has its own list:
# steve_test.repos and steve_dev.repos.
#
# Usage: ./scripts/repos.sh [command] [dev|test]
#   sync     (default) clone missing repos, check out their branch, pull latest; packages
#            only the other profile lists are removed from src/, build/ and install/; folders no
#            profile lists are moved to .parked/ on test and back to src/ on dev. Submodules
#            of a package (steve_essentials) are put on the branch its .gitmodules names for
#            them (`branch = ...`) and pulled the same way. Given a
#            profile, sync first moves the workspace repo to the branch of the same name and
#            deletes the local branch it left (unless that has unpushed commits).
#   status   show branch, ahead/behind and local changes for every repo (and submodule)
#   push     push every repo (and submodule) that has local commits on its branch
#   mirror   copy all branches and tags of every repository (workspace, packages of both profiles,
#            steve_essentials' submodules) from the fetch host to the other one; branches that
#            diverged are reported, never overwritten. `mirror dev` copies GitLab -> GitHub (the
#            contributors' dev work), `mirror test` GitHub -> GitLab
# The profile defaults to the workspace's current branch. Shortcuts: git go-dev / git go-test
# (any run adds them to the clone's git config)
#
# Every repository is on GitLab (hrl_software/steve-moma, `url` in the .repos files) and on GitHub
# (`github`), except steve_wbc, steve_manipulation and steve_grasping, which are only on GitHub
# (`url`, no `github`). The dev profile (contributors) fetches from and pushes to GitLab only; the
# owner copies it to GitHub with `mirror dev`. The test profile fetches from $REPOS_HOST (gitlab or
# github, default github) and pushes to both. sync moves every clone to its profile's host.
#
# Only plain git is needed. The .repos files are also vcstool-compatible.

set -euo pipefail

# Run from a git alias, git exports GIT_DIR for the workspace (it is a submodule of Master_Thesis),
# which would make every `git -C src/<package>` act on the workspace repo instead.
unset GIT_DIR GIT_WORK_TREE GIT_INDEX_FILE GIT_PREFIX GIT_COMMON_DIR GIT_OBJECT_DIRECTORY

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SRC_DIR="$WS_DIR/src"
# The workspace repo itself; the packages' URLs are in the .repos files.
WS_GITLAB="git@gitlab.igg.uni-bonn.de:hrl_software/steve-moma/steve_ros2_ws.git"
WS_GITHUB="git@github.com:ItsShriks/steve_ros2_ws.git"

if [ -t 1 ]; then
  BOLD=$'\e[1m'; RED=$'\e[31m'; GREEN=$'\e[32m'; YELLOW=$'\e[33m'; RESET=$'\e[0m'
else
  BOLD=""; RED=""; GREEN=""; YELLOW=""; RESET=""
fi

info() { echo "${BOLD}== $*${RESET}"; }
ok()   { echo "   ${GREEN}$*${RESET}"; }
warn() { echo "   ${YELLOW}$*${RESET}"; }
err()  { echo "   ${RED}$*${RESET}"; }

# Prints "name url version github" per repository in $REPOS_FILE (or in the file given).
parse_repos() {
  awk '
    /^[[:space:]]*#/ { next }
    /^  [A-Za-z0-9_.-]+:[[:space:]]*$/ {
      if (name != "") print name, url, version, github
      name = $1; sub(/:$/, "", name); url = ""; version = ""; github = ""
    }
    /^    url:/     { url = $2 }
    /^    github:/  { github = $2 }
    /^    version:/ { version = $2 }
    END { if (name != "") print name, url, version, github }
  ' "${1:-$REPOS_FILE}"
}

# The URL of <gitlab-url> <github-url> on host <gitlab|github>.
host_url() {
  if [ "$1" = github ] && [ -n "$3" ]; then echo "$3"; else echo "$2"; fi
}

# Points origin of the clone <dir> at the fetch host and makes it push to both hosts.
set_remotes() {
  local dir=$1 gitlab=$2 github=$3 fetch
  # Plain git commands in a clone (pull, push) use the owner's key on test where it exists, and
  # the contributor's own keys on dev.
  if [ "$PROFILE" = test ] && [ -f "$(test_key)" ]; then
    git -C "$dir" config core.sshCommand "ssh -i $(test_key) -o IdentitiesOnly=yes"
  else
    git -C "$dir" config --unset core.sshCommand || true
  fi
  fetch=$(host_url "$HOST" "$gitlab" "$github")
  if [ "$(git -C "$dir" remote get-url origin 2>/dev/null)" != "$fetch" ]; then
    git -C "$dir" remote set-url origin "$fetch"
    warn "origin set to $fetch"
  fi
  if [ -z "$github" ] || [ "$PROFILE" = dev ]; then
    # Only on one host, or the dev profile (GitLab only): push where it fetches from.
    git -C "$dir" config --unset-all remote.origin.pushurl || true
    return 0
  fi
  if [ "$(git -C "$dir" config --get-all remote.origin.pushurl | tr '\n' ' ')" != "$gitlab $github " ]; then
    git -C "$dir" config --unset-all remote.origin.pushurl || true
    git -C "$dir" config --add remote.origin.pushurl "$gitlab"
    git -C "$dir" config --add remote.origin.pushurl "$github"
  fi
}

# Names of the packages listed in any profile's .repos file.
known_repos() {
  local f
  for f in "$WS_DIR"/steve_*.repos; do
    parse_repos "$f" | awk '{ print $1 }'
  done | sort -u
}

sync_repo() {
  local name=$1 url=$2 branch=$3 github=${4:-} dir="$SRC_DIR/$1"
  info "$name ($branch)"

  if [ ! -e "$dir/.git" ]; then
    git clone --recurse-submodules --branch "$branch" "$(host_url "$HOST" "$url" "$github")" "$dir"
    set_remotes "$dir" "$url" "$github"
    ok "cloned"
  else
    set_remotes "$dir" "$url" "$github"
    git -C "$dir" fetch --quiet origin
    sync_repo_dir "$dir" "$branch" || return 1
  fi
  sync_submodules "$dir" "$url" "$github"
}

# Prints "path branch" per submodule of the clone <dir> (branch empty if .gitmodules names none).
submodules() {
  local key path name
  [ -f "$1/.gitmodules" ] || return 0
  while read -r key path; do
    name=${key#submodule.}; name=${name%.path}
    echo "$path $(git config -f "$1/.gitmodules" "submodule.$name.branch" || true)"
  done < <(git config -f "$1/.gitmodules" --get-regexp '^submodule\..*\.path$')
}

# Submodules of the package <dir> (e.g. steve_essentials) follow the branch its .gitmodules names
# for them, like packages follow the .repos files: each is put on that branch and fast-forwarded
# to origin, so it is always the latest of that branch rather than the commit the package pins.
# A submodule without a branch stays at the pinned commit. Their URLs are relative
# (../<name>.git), so they come from the package's fetch host; they push to both hosts.
sync_submodules() {
  local dir=$1 url=$2 github=$3 path branch sub rel failed_sub=0
  [ -f "$dir/.gitmodules" ] || return 0
  git -C "$dir" submodule sync --quiet
  while read -r path branch; do
    sub="$dir/$path"
    if [ ! -e "$sub/.git" ] || [ -z "$branch" ]; then
      git -C "$dir" submodule update --init --quiet -- "$path" || { err "$path: could not check out"; failed_sub=1; continue; }
    fi
    [ -n "$branch" ] || { ok "$path at the pinned commit"; continue; }
    echo "   ${BOLD}$path ($branch)${RESET}"
    rel=$(git config -f "$dir/.gitmodules" "submodule.$path.url" || true)
    if [[ "$rel" == ../* ]]; then
      rel=${rel#../}; rel=${rel%.git}
      set_remotes "$sub" "$(sibling_url "$url" "$rel")" "${github:+$(sibling_url "$github" "$rel")}"
    fi
    git -C "$sub" fetch --quiet origin && sync_repo_dir "$sub" "$branch" || failed_sub=1
  done < <(submodules "$dir")
  return "$failed_sub"
}

# Python byte-code (__pycache__/, *.pyc) that a branch still tracks is rewritten by every run, so the
# clone always looked modified and sync refused to switch / fast-forward. Such changes are never
# work: throw them away (only tracked byte-code files, nothing else).
discard_bytecode_changes() {
  local dir=$1 files
  files=$(git -C "$dir" ls-files -m | grep -E '(^|/)__pycache__/|\.pyc$' || true)
  [ -z "$files" ] && return 0
  printf '%s\n' "$files" | git -C "$dir" checkout --quiet --pathspec-from-file=- --
  warn "discarded changes to $(printf '%s\n' "$files" | wc -l) tracked Python byte-code file(s)"
}

# Switches an existing clone to <branch> and fast-forwards it to origin/<branch>.
sync_repo_dir() {
  local dir=$1 branch=$2

  discard_bytecode_changes "$dir"
  local current
  current=$(git -C "$dir" branch --show-current)
  if [ "$current" != "$branch" ]; then
    # Submodules are not touched by a switch (sync puts them on their own branches).
    if [ -n "$(git -C "$dir" status --porcelain --untracked-files=no --ignore-submodules=all)" ]; then
      err "on '${current:-detached HEAD}' with uncommitted changes, not switching to '$branch'"
      return 1
    fi
    local create=()
    git -C "$dir" rev-parse --verify --quiet "refs/heads/$branch" >/dev/null \
      || create=(--create "$branch" --track "origin/$branch")
    if ! git -C "$dir" switch --quiet "${create[@]:-$branch}"; then
      err "could not switch to '$branch'"
      return 1
    fi
    warn "switched from '${current:-detached HEAD}' to '$branch'"
  fi

  if ! git -C "$dir" merge --ff-only --quiet "origin/$branch" 2>/dev/null; then
    err "local '$branch' has diverged from origin/$branch; pull/rebase it manually"
    return 1
  fi

  ok "up to date at $(git -C "$dir" log -1 --format='%h %s')"
}

status_repo() {
  local name=$1 branch=$3 dir="$SRC_DIR/$1" path sub_branch
  status_dir "$name" "$dir" "$branch"
  [ -e "$dir/.git" ] || return 0
  while read -r path sub_branch; do
    [ -n "$sub_branch" ] && status_dir "  $path" "$dir/$path" "$sub_branch"
  done < <(submodules "$dir")
}

# One status line for the clone <dir> (shown as <label>) that should be on <branch>.
# A package's submodule commits are not counted as changes (they follow their own branches).
status_dir() {
  local label=$1 dir=$2 branch=$3
  if [ ! -e "$dir/.git" ]; then
    printf "%-28s %s\n" "$label" "${RED}missing (run sync)${RESET}"
    return
  fi
  local current ahead behind changes=""
  current=$(git -C "$dir" branch --show-current)
  read -r ahead behind < <(git -C "$dir" rev-list --left-right --count "HEAD...origin/$branch" 2>/dev/null || echo "? ?")
  [ -n "$(git -C "$dir" status --porcelain --ignore-submodules=all)" ] && changes=" ${YELLOW}[modified]${RESET}"
  local where="${current:-detached}"
  [ "$where" != "$branch" ] && where="${RED}$where (expected $branch)${RESET}"
  printf "%-28s %-12s ahead %s, behind %s%s\n" "$label" "$where" "$ahead" "$behind" "$changes"
}

push_repo() {
  local name=$1 branch=$3 dir="$SRC_DIR/$1" path sub_branch
  [ -e "$dir/.git" ] || return 0
  push_dir "$name" "$dir" "$branch"
  while read -r path sub_branch; do
    [ -n "$sub_branch" ] && [ -e "$dir/$path/.git" ] && push_dir "$name/$path" "$dir/$path" "$sub_branch"
  done < <(submodules "$dir")
  return 0
}

push_dir() {
  local label=$1 dir=$2 branch=$3 ahead
  ahead=$(git -C "$dir" rev-list --count "origin/$branch..$branch" 2>/dev/null || echo 0)
  if [ "$ahead" -gt 0 ]; then
    info "$label: pushing $ahead commit(s) to origin/$branch (GitLab and GitHub)"
    git -C "$dir" push origin "$branch"
  fi
}

# Copies all branches and tags of one repository from <from> to <to> through a bare cache in
# ~/.cache/steve_repos_mirror, so later runs only download what is new.
mirror_one() {
  local name=$1 from=$2 to=$3 cache="${XDG_CACHE_HOME:-$HOME/.cache}/steve_repos_mirror/$1.git"
  info "$name: $from -> $to"
  [ -d "$cache" ] || git init --quiet --bare "$cache"
  if ! git -C "$cache" fetch --quiet --prune "$from" '+refs/heads/*:refs/heads/*' '+refs/tags/*:refs/tags/*'; then
    err "could not fetch $from"
    return 1
  fi
  if git -C "$cache" push --quiet "$to" 'refs/heads/*:refs/heads/*' 'refs/tags/*:refs/tags/*'; then
    ok "$(git -C "$cache" for-each-ref refs/heads | wc -l) branch(es), $(git -C "$cache" for-each-ref refs/tags | wc -l) tag(s)"
  else
    err "push to $to rejected (diverged branch, or the project does not exist / no access)"
    return 1
  fi
}

# <url> with its last path component replaced by <name>.git, for relative submodule URLs.
sibling_url() { echo "${1%/*}/$2.git"; }

mirror_all() {
  local other=gitlab name url version github sub rel
  [ "$HOST" = gitlab ] && other=github
  mirror_one steve_ros2_ws "$(host_url "$HOST" "$WS_GITLAB" "$WS_GITHUB")" "$(host_url "$other" "$WS_GITLAB" "$WS_GITHUB")" || failed=1
  while read -r name url version github; do
    [ -n "$github" ] || { warn "$name has no github URL, skipped"; continue; }
    mirror_one "$name" "$(host_url "$HOST" "$url" "$github")" "$(host_url "$other" "$url" "$github")" || failed=1
    [ -f "$SRC_DIR/$name/.gitmodules" ] || continue
    while read -r sub rel; do
      case "$rel" in ../*) ;; *) continue ;; esac
      sub=${rel#../}; sub=${sub%.git}
      mirror_one "$sub" "$(sibling_url "$(host_url "$HOST" "$url" "$github")" "$sub")" \
        "$(sibling_url "$(host_url "$other" "$url" "$github")" "$sub")" || failed=1
    done < <(git config -f "$SRC_DIR/$name/.gitmodules" --get-regexp '^submodule\..*\.url$')
  done < <(for f in "$WS_DIR"/steve_*.repos; do parse_repos "$f"; done | sort -u -k1,1)
}

# Deletes build/<pkg> and install/<pkg> of every ROS package in the clone <dir>, so a removed
# package is not still found in the overlay.
remove_builds() {
  local pkg
  for pkg in $(find "$1" -name package.xml -not -path '*/.git/*' \
      -exec sed -n '/<name>/{s|.*<name>\(.*\)</name>.*|\1|p;q}' {} \;); do
    rm -rf "$WS_DIR/build/$pkg" "$WS_DIR/install/$pkg"
  done
}

# Folders in src/ that no profile lists (e.g. a contributor's own clone) are never deleted. On test
# they are moved out of src/ to .parked/ (not built, not found by ROS; uncommitted work stays in
# them) and their build/ and install/ are removed; on dev they are moved back to src/.
PARK_DIR="$WS_DIR/.parked"
OLD_IGNORE_MARK="# added by scripts/repos.sh: not built on the test profile"
park_unlisted() {
  local known dir name
  known=$(known_repos)
  if [ "$PROFILE" = test ]; then
    for dir in "$SRC_DIR"/*/; do
      [ -d "$dir" ] || continue
      dir=${dir%/}; name=$(basename "$dir")
      grep -qx "$name" <<<"$known" && continue
      info "$name"
      if [ -e "$PARK_DIR/$name" ]; then
        err "not in the test profile, but .parked/$name already exists; not moved"
        failed=1
        continue
      fi
      remove_builds "$dir"
      [ "$(cat "$dir/COLCON_IGNORE" 2>/dev/null)" = "$OLD_IGNORE_MARK" ] && rm -f "$dir/COLCON_IGNORE"
      # colcon must not find the parked packages when building from the workspace root.
      mkdir -p "$PARK_DIR" && touch "$PARK_DIR/COLCON_IGNORE"
      mv "$dir" "$PARK_DIR/$name"
      warn "not in the test profile, moved to .parked/$name (moved back by git go-dev)"
    done
  else
    for dir in "$PARK_DIR"/*/; do
      [ -d "$dir" ] || continue
      dir=${dir%/}; name=$(basename "$dir")
      info "$name"
      if [ -e "$SRC_DIR/$name" ]; then
        err "parked in .parked/$name, but src/$name exists too; not moved back"
        failed=1
        continue
      fi
      mv "$dir" "$SRC_DIR/$name"
      ok "moved back to src/ from .parked/"
    done
    # Its COLCON_IGNORE stays while anything is still parked.
    if [ -d "$PARK_DIR" ] && [ -z "$(find "$PARK_DIR" -mindepth 1 -maxdepth 1 -type d)" ]; then
      rm -f "$PARK_DIR/COLCON_IGNORE"; rmdir "$PARK_DIR" 2>/dev/null || true
    fi
  fi
}

# A --symlink-install build links build/ and install/ to files in src/. Files only the other branch
# has leave dangling links after a switch, and colcon then fails ("can't copy ...: doesn't exist or not
# a regular file"); they are deleted, the next build recreates what the branch has.
remove_stale_links() {
  local d n
  for d in "$WS_DIR/build" "$WS_DIR/install"; do
    [ -d "$d" ] || continue
    n=$(find "$d" -xtype l -print -delete | wc -l)
    [ "$n" -eq 0 ] || warn "removed $n dangling link(s) from ${d#"$WS_DIR"/}/ (files of the other branch)"
  done
}

# Packages another profile lists but this one does not are deleted from src/; syncing that profile
# clones them again. Clones with uncommitted changes or unpushed commits are kept.
remove_repos() {
  local name listed dir
  listed=$(parse_repos | awk '{ print $1 }')
  for name in "$@"; do
    grep -qx "$name" <<<"$listed" && continue
    dir="$SRC_DIR/$name"
    [ -e "$dir" ] || continue
    info "$name"
    if [ -n "$(git -C "$dir" status --porcelain 2>/dev/null)" ] \
      || [ -n "$(git -C "$dir" log --branches --not --remotes --oneline 2>/dev/null)" ]; then
      err "not in the $PROFILE profile, but has uncommitted or unpushed work; commit/push it, then rerun"
      failed=1
      continue
    fi
    remove_builds "$dir"
    rm -rf "$dir"
    warn "not in the $PROFILE profile, removed (with its build/ and install/)"
  done
}

# The owner's key, $STEVE_TEST_KEY or ~/.ssh/id_shriks: only the test profile uses it (the private
# packages). On the robot, where everyone shares one account, the dev profile never touches it.
test_key() { echo "${STEVE_TEST_KEY:-$HOME/.ssh/id_shriks}"; }

# SSH keys for this run: $SSH_KEYS (space-separated); else on test the owner's key if this machine
# has it; else the IdentityFile(s) ssh picks for gitlab.igg.uni-bonn.de and github.com (on dev: the
# contributor's own keys, from ~/.ssh/config), never the owner's key on dev.
ssh_keys() {
  if [ -n "${SSH_KEYS:-}" ]; then
    echo "$SSH_KEYS"
    return
  fi
  if [ "$PROFILE" = test ] && [ -f "$(test_key)" ]; then
    test_key
    return
  fi
  for h in gitlab.igg.uni-bonn.de github.com; do
    ssh -G "$h" 2>/dev/null | awk '$1 == "identityfile" { print $2 }'
  done | sed "s|^~|$HOME|" | sort -u | grep -vxF "$(test_key)" || true
}

# Each run gets its own empty ssh-agent and asks for the key passphrases once (not per repository),
# so a key another agent already holds is not used. On test the owner's key must unlock. On dev a
# run with an agent that already holds keys (e.g. forwarded with ssh -A) uses that agent instead,
# and if no key unlocks, git falls back to ssh's own choice.
unlock_ssh_keys() {
  local key added=0
  if [ "$PROFILE" != test ] && [ -z "${SSH_KEYS:-}" ] && ssh-add -l >/dev/null 2>&1; then
    info "SSH keys from the running agent ($(ssh-add -l | wc -l))"
    return
  fi
  eval "$(ssh-agent -s)" >/dev/null
  trap 'ssh-agent -k >/dev/null' EXIT
  for key in $(ssh_keys); do
    [ -f "$key" ] || continue
    info "SSH key $key"
    ssh-add -q "$key" </dev/tty && added=1 || warn "not unlocked"
  done
  if [ "$added" -eq 0 ]; then
    if [ "$PROFILE" = test ]; then
      err "no SSH key unlocked; nothing pushed or pulled"
      exit 1
    fi
    ssh-agent -k >/dev/null; trap - EXIT; unset SSH_AUTH_SOCK SSH_AGENT_PID
    warn "no key unlocked; using ssh's own keys (~/.ssh/config)"
  fi
}

main() {
  local cmd=${1:-sync} failed=0
  case "$cmd" in
    sync|push|status|mirror) ;;
    -h|--help|help) awk 'NR > 1 && !/^#/ { exit } NR > 1 { sub(/^# ?/, ""); print }' "${BASH_SOURCE[0]}"; exit 0 ;;
    *) echo "Unknown command: $cmd (use sync, status, push or mirror)" >&2; exit 1 ;;
  esac

  PROFILE=${2:-$(git -C "$WS_DIR" branch --show-current)}
  [ -f "$WS_DIR/steve_$PROFILE.repos" ] || PROFILE=${2:-test}
  REPOS_FILE="$WS_DIR/steve_$PROFILE.repos"
  [ -f "$REPOS_FILE" ] || { echo "No repos file for profile '$PROFILE' at $REPOS_FILE" >&2; exit 1; }
  mkdir -p "$SRC_DIR"

  # The shortcuts live in the clone's own config, so each fresh clone gets them on its first run.
  git -C "$WS_DIR" config alias.go-dev '!./scripts/repos.sh sync dev'
  git -C "$WS_DIR" config alias.go-test '!./scripts/repos.sh sync test'

  # dev (contributors) works on GitLab only; the owner mirrors it to GitHub (mirror dev). test
  # fetches from $REPOS_HOST, default GitHub, and pushes to both.
  if [ "$PROFILE" = dev ]; then
    HOST=gitlab
  else
    HOST=${REPOS_HOST:-github}
  fi
  case "$HOST" in
    gitlab|github) ;;
    *) echo "REPOS_HOST must be gitlab or github, not '$HOST'" >&2; exit 1 ;;
  esac

  echo "${BOLD}Profile: $PROFILE${RESET} ($(basename "$REPOS_FILE")), fetching from $HOST, pushing to $([ "$PROFILE" = dev ] && echo "GitLab only" || echo both)"

  [ "$cmd" = status ] || unlock_ssh_keys

  if [ "$cmd" = mirror ]; then
    mirror_all
    [ "$failed" -eq 0 ] || { echo; err "Some repositories were not mirrored (see above)."; exit 1; }
    exit 0
  fi

  if [ "$cmd" = sync ]; then
    set_remotes "$WS_DIR" "$WS_GITLAB" "$WS_GITHUB"
  fi

  # The workspace branch follows the profile: dev settings live on dev, test settings on test.
  if [ "$cmd" = sync ] && [ "$(git -C "$WS_DIR" branch --show-current)" != "$PROFILE" ]; then
    local previous
    previous=$(git -C "$WS_DIR" branch --show-current)
    info "workspace ($PROFILE)"
    git -C "$WS_DIR" fetch --quiet origin
    sync_repo_dir "$WS_DIR" "$PROFILE" || exit 1
    # Drop the branch we left, so switching back creates it fresh from origin (even if origin was
    # rewritten). A branch with commits origin does not have is kept.
    if [ -n "$previous" ]; then
      if [ -z "$(git -C "$WS_DIR" rev-list "origin/$previous..$previous" 2>/dev/null)" ] \
        && git -C "$WS_DIR" rev-parse --verify --quiet "origin/$previous" >/dev/null; then
        git -C "$WS_DIR" branch --quiet -D "$previous"
        warn "deleted local '$previous' (on origin; recreated on switch back)"
      else
        warn "kept local '$previous': it has commits not on origin/$previous"
      fi
    fi
  fi

  while read -r name url version github; do
    "${cmd}_repo" "$name" "$url" "$version" "$github" || failed=1
  done < <(parse_repos)

  if [ "$cmd" = sync ]; then
    remove_repos $(known_repos)
    park_unlisted
    remove_stale_links
  fi

  if [ "$failed" -ne 0 ]; then
    echo; err "Some repositories need attention (see above)."
    exit 1
  fi
}

main "$@"
