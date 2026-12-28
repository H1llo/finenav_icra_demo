#!/usr/bin/env bash
set -euo pipefail

do_build=true
target_arg=""

while (( $# > 0 )); do
  case "$1" in
    --no-build)
      do_build=false
      shift
      ;;
    -h|--help)
      echo "Usage: $0 [--no-build] [target_src_directory]"
      exit 0
      ;;
    -*)
      echo "Unknown option: $1" >&2
      echo "Usage: $0 [--no-build] [target_src_directory]" >&2
      exit 1
      ;;
    *)
      if [[ -n "$target_arg" ]]; then
        echo "Usage: $0 [--no-build] [target_src_directory]" >&2
        exit 1
      fi
      target_arg="$1"
      shift
      ;;
  esac
done

command -v git >/dev/null 2>&1 || { echo "Please install git first." >&2; exit 1; }
if [[ "$do_build" == true ]]; then
  command -v colcon >/dev/null 2>&1 || { echo "Please install colcon and source the ROS 2 environment first." >&2; exit 1; }
fi

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
target_dir="${target_arg:-$(dirname -- "$script_dir")}"
mkdir -p -- "$target_dir"
target_dir="$(cd -- "$target_dir" && pwd)"
workspace_dir="$(dirname -- "$target_dir")"

# Format: "<local_dir>|<branch>|<remote_url>"
repositories=(
  "FineNav-Engine|main|https://github.com/FineNav/FineNav-Engine.git"
  "finenav_map|main|https://github.com/FineNav/finenav_map.git"
  "Ndt_maps|feat/consecutive_hit|https://github.com/FineNav/Ndt_maps.git"
  "finenav_planner|test/mppi-command-anchor|https://github.com/FineNav/finenav_planner.git"
  "finenav_path_decorator|main|https://github.com/H1llo/finenav_path_decorator.git"
  "tomography_ndt_view|feat/astar-world-view|https://github.com/FineNav/tomography_ndt_view.git"
  "ndt_local_mppi_view|feat/sparse-coarse-to-fine|https://github.com/FineNav/ndt_local_mppi_view.git"
  "ndt_local_detour_view|feat/sparse-coarse-to-fine|https://github.com/FineNav/ndt_local_detour_view.git"
  "finenav_demo|feat/wheelchair-ndt-sparse-6stage|https://github.com/H1llo/finenav_icra_demo.git"
)

for entry in "${repositories[@]}"; do
  IFS='|' read -r name branch url <<< "$entry"
  destination="$target_dir/$name"

  if [[ ! -e "$destination" && ! -L "$destination" ]]; then
    echo "[clone] $name ($branch) <- $url"
    git clone --branch "$branch" -- "$url" "$destination"
    continue
  fi

  if ! git -C "$destination" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
    echo "[skip] Existing non-git directory: $destination" >&2
    continue
  fi

  current_branch="$(git -C "$destination" branch --show-current)"

  if ! git -C "$destination" diff --quiet || ! git -C "$destination" diff --cached --quiet; then
    echo "[error] $name has uncommitted changes on '${current_branch:-HEAD}'; cannot safely update or switch to '$branch'." >&2
    exit 1
  fi

  git -C "$destination" fetch origin "$branch"

  if [[ "$current_branch" != "$branch" ]]; then
    echo "[switch] $name: '${current_branch:-HEAD}' -> '$branch'"
    if git -C "$destination" show-ref --verify --quiet "refs/heads/$branch"; then
      git -C "$destination" checkout "$branch"
    else
      git -C "$destination" checkout -b "$branch" --track "origin/$branch"
    fi
  fi

  echo "[update] $name ($branch)"
  git -C "$destination" pull --ff-only origin "$branch"
done

if [[ "$do_build" == true ]]; then
  cd -- "$workspace_dir"
  echo "Building workspace: $workspace_dir"
  colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DTOMOGRAPHY_NDT_WITH_FINENAV=ON
fi
