#!/bin/sh
# start.sh <id>: a worker's first command, run in its new worktree. Switches to task/<id> and seeds the
# worktree's empty `target` with reflinked copies of the main checkout's compiled third-party crates, so the
# first build compiles our own crates only (third-party crates are 65 % of a cold build, docs/research/dev-cpu.md).
# A copy, never a shared directory: sharing one `target` between worktrees gives false passes. Our own crates
# are rebuilt whatever is copied, because cargo names their artifacts by the worktree's path.
set -eu
id=${1:?usage: sh xtask/start.sh <task id>}
top=$(git rev-parse --show-toplevel)
main=$(dirname "$(git rev-parse --path-format=absolute --git-common-dir)")
cd "$top"
[ "$top" != "$main" ] || { echo "start: this is the main checkout, not a worktree"; exit 1; }
git switch --quiet -c "task/$id" 2>/dev/null || git switch --quiet "task/$id"
if [ ! -d target/debug ] && [ -d "$main/target/debug/build" ]; then
  mkdir -p target/debug/build
  cp --reflink=auto "$main/target/CACHEDIR.TAG" target/ 2>/dev/null || true
  for unit in "$main"/target/debug/build/*; do
    case ${unit##*/} in apsis-* | xtask) ;; *) cp -a --reflink=auto "$unit" target/debug/build/ ;; esac
  done
  echo "start: target seeded from $main"
fi
echo "start: on task/$id in $top"
