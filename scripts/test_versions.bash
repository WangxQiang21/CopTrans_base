# Isolate the pinned solver binaries from the current ROS and controller stack.
solver_receipt() {
    local prefix="$1/ros2_ws/install"
    sha256sum "$prefix/fwis_hybrid_joint/lib/fwis_hybrid_joint/hybrid_joint_case" \
        "$prefix/fwis_hybrid_joint/lib/libfwis_hybrid_joint.so" \
        "$prefix/fwis_planning_core/lib/libfwis_planning_core.a" | sha256sum | cut -d' ' -f1
}

# Frozen paper baselines use separate source and Release install directories.
version_workspace() (
    local commit directory cache receipt current
    case "$1" in
        v3) commit=3bb5823c8cc761d0796143d4108d9ddbc9000fb8 ;;
        v4) commit=c79a0518dd7829314642f96e1eabdcaa65f5d044 ;;
        *) return 2 ;;
    esac
    cache="$workspace/build/coptrans-test-versions"
    mkdir -p "$cache"
    exec 8>"$cache/.lock"
    flock 8
    if [[ -r $cache/$1.path ]]; then
        IFS= read -r directory < "$cache/$1.path"
    else
        directory="$cache/$1"
    fi
    if [[ ! -f $directory/.git ]]; then
        git -C "$root" worktree add --no-checkout --detach "$directory" "$commit" >&2 || exit
    fi
    current=$(git -C "$directory" rev-parse HEAD)
    [[ $current == "$commit" ]] || case_error "$1 的独立工作区版本不符。"
    if [[ ! -f $directory/ros2_ws/src/fwis_hybrid_joint/CMakeLists.txt ]]; then
        git -C "$directory" restore --source=HEAD --staged --worktree \
            --ignore-skip-worktree-bits -- .gitignore scripts/source_fingerprint.py ros2_ws/src || exit
    fi
    git -C "$directory" diff --quiet HEAD -- ros2_ws/src ||
        case_error "$1 的求解器源码已被修改。"
    [[ -z $(git -C "$directory" ls-files --others --exclude-standard -- ros2_ws/src) ]] ||
        case_error "$1 的求解器工作区包含额外源码。"
    receipt="$directory/ros2_ws/install/.coptrans-solver-release"
    if [[ -r $receipt && -r $directory/ros2_ws/install/setup.bash ]]; then
        read -r checked_source checked_install checked_mode < "$receipt"
        current=$(python3 "$directory/scripts/source_fingerprint.py" "$directory")
        if [[ $checked_mode == Release && $checked_source == "$current" ]] &&
            current=$(solver_receipt "$directory") &&
            [[ $checked_install == "$current" ]]; then
            printf '%s\n' "$directory"
            return
        fi
    fi
    [[ ${2:-} != verify ]] || case_error "$1 的 Release 需要重新构建。请去掉 --no-build。"
    (
        source /opt/ros/humble/setup.bash
        setup_casadi
        cd -- "$directory/ros2_ws"
        export MAKEFLAGS="${MAKEFLAGS:--j4}"
        colcon build --packages-up-to fwis_hybrid_joint --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release >&2 || exit
        checked_source=$(python3 "$directory/scripts/source_fingerprint.py" "$directory") || exit
        checked_install=$(solver_receipt "$directory") || exit
        local temporary
        temporary=$(mktemp "$receipt.XXXXXXXX") || exit
        printf '%s %s Release\n' "$checked_source" "$checked_install" > "$temporary"
        mv -f -- "$temporary" "$receipt"
    ) || exit
    printf '%s\n' "$directory"
)

four_mount_prefix() (
    set -e -o pipefail
    local checkout=$1 mode=$2 commit signature base prefix binary
    commit=$(git -C "$checkout" rev-parse HEAD)
    signature=$(sha256sum "$root/scripts/baseline_four_mounts.patch" | cut -c1-16)
    base="$workspace/build/coptrans-test-versions/four-$commit-$signature"
    prefix="$base/install"
    binary="$prefix/lib/fwis_hybrid_joint/hybrid_joint_case"
    mkdir -p "$base"
    exec 8>"$base/.lock"
    flock 8
    if [[ ! -x $binary || ! -r $base/release.sha256 ]] ||
        ! (cd "$prefix" && sha256sum --status -c "$base/release.sha256"); then
        [[ $mode != verify ]] || case_error '四车版对照求解器需要编译，请去掉 --no-build。'
        mkdir -p "$base/src"
        git -C "$checkout" archive "$commit:ros2_ws/src/fwis_hybrid_joint" | tar -x -C "$base/src"
        patch -s --batch -F0 -p1 -d "$base/src" -i "$root/scripts/baseline_four_mounts.patch"
        source /opt/ros/humble/setup.bash
        source "$checkout/ros2_ws/install/setup.bash"
        setup_casadi
        cmake -S "$base/src" -B "$base/cmake" -DCMAKE_BUILD_TYPE=Release \
            -DBUILD_TESTING=OFF -DCMAKE_INSTALL_PREFIX="$prefix" >&2
        cmake --build "$base/cmake" --parallel 4 >&2
        cmake --install "$base/cmake" >&2
        (cd "$prefix" && sha256sum lib/fwis_hybrid_joint/hybrid_joint_case lib/libfwis_hybrid_joint.so) > "$base/release.sha256"
    fi
    printf '%s\n' "$prefix"
)

prepare_baseline_solver() {
    local directory
    directory=$(version_workspace "$version" "$1") || return
    export COPTRANS_BASELINE_PREFIX="$directory/ros2_ws/install"
    export COPTRANS_BASELINE_SOLVER="$root/scripts/coptrans_baseline_solver"
    COPTRANS_FOUR_PREFIX=$(four_mount_prefix "$directory" "$1") || return
    export COPTRANS_FOUR_PREFIX
    export COPTRANS_FOUR_SOLVER="$root/scripts/coptrans_four_solver"
}
