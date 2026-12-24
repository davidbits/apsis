#!/bin/sh
# viewer.sh [arguments for the viewer]: run from the repository root by `cargo xtask viewer`, after the build.
# Opens the viewer under the user's rule for every window: only in the hidden Hyprland workspace
# special:apsis, never focused, closed afterwards. Fails if no window opens, if it opens anywhere else, if it
# has the focus or if the viewer exits within a second of opening. Only its own process is watched and killed.
# Limit: a window that opens elsewhere is seen and killed within a tenth of a second, after it has shown;
# keeping it hidden rests on Hyprland's own rule in the dispatch below, which is all this script can ask.
set -u
for tool in hyprctl jq sed sort; do
  command -v "$tool" >/dev/null || { echo "viewer: $tool is needed"; exit 1; }
done
case $PWD in *[!A-Za-z0-9/._-]*) echo "viewer: cannot quote the path $PWD for Hyprland"; exit 1 ;; esac
out=$PWD/target/xtask
pid=$out/viewer.pid launch=$out/viewer-launch.sh app=$out/viewer-app.log
rm -f "$pid"
quoted() { printf "'%s' " "$(printf %s "$1" | sed "s/'/'\\\\''/g")"; }
{
  printf '#!/bin/sh\ncd %s || exit 1\necho $$ > %s\nexec %s/target/debug/apsis-viewer ' "$PWD" "$pid" "$PWD"
  for a in "$@"; do quoted "$a"; done
  printf '> %s 2>&1\n' "$app"
} > "$launch"

running() { [ -n "$p" ] && kill -0 "$p" 2>/dev/null; }
close() {
  p=$(cat "$pid" 2>/dev/null)
  running && kill "$p"
  for _ in $(seq 50); do running || return 0; sleep 0.1; done
  kill -9 "$p"; sleep 0.2
  if running; then echo "viewer: process $p is still running"; exit 1; fi
}
trap close EXIT
trap 'exit 1' INT TERM
# The workspace of every window of the viewer, each once: two workspaces are two lines, not the hidden one.
spaces() { hyprctl clients -j | jq -r --argjson p "$p" '.[] | select(.pid == $p) | .workspace.name' | sort -u; }
focused() { [ "$(hyprctl activewindow -j | jq -r '.pid // empty')" = "$p" ]; }

# Hyprland with a Lua configuration takes the workspace rule in this form only (docs/research/spike-c.md).
hyprctl dispatch "hl.dsp.exec_cmd(\"sh $launch\", { workspace = \"special:apsis silent\" })" || exit 1
w=
for _ in $(seq 300); do
  if p=$(cat "$pid" 2>/dev/null) && [ -n "$p" ]; then
    w=$(spaces)
    [ -n "$w" ] && break
  fi
  sleep 0.1
done
echo "viewer: window in ${w:-no workspace}; its output is in $app"
[ "$w" = special:apsis ] || exit 1
for _ in $(seq 10); do
  if focused; then echo "viewer: the window has the focus"; exit 1; fi
  if ! running; then echo "viewer: exited after opening"; exit 1; fi
  # Hyprland's rule holds for a process's first window only (spike C): a later one is the one that would show.
  [ "$(spaces)" = special:apsis ] || { echo "viewer: a window opened elsewhere"; exit 1; }
  sleep 0.1
done
