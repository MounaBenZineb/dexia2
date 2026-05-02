# shellcheck shell=bash
# Resolve the MoveIt / colcon workspace root (directory containing src/ + install/ or known packages).
_colcon_workspace_root() {
  local start d i
  start="${1:-$PWD}"
  d="$(cd "$start" && pwd)" || return 1
  i=0
  while [[ $i -lt 28 ]]; do
    if [[ -d "$d/src" ]]; then
      if [[ -f "$d/install/setup.bash" ]] || [[ -f "$d/install/local_setup.bash" ]]; then
        printf '%s\n' "$d"
        return 0
      fi
    fi
    [[ "$d" == / ]] && break
    d="$(dirname "$d")"
    i=$((i + 1))
  done
  d="$(cd "$start" && pwd)" || return 1
  i=0
  while [[ $i -lt 28 ]]; do
    if [[ -d "$d/src/moveit_bridge" ]] && [[ -d "$d/src/mon_robot_description" ]]; then
      printf '%s\n' "$d"
      return 0
    fi
    [[ "$d" == / ]] && break
    d="$(dirname "$d")"
    i=$((i + 1))
  done
  return 1
}
