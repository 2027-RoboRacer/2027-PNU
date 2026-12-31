#!/usr/bin/env python3
"""Prepare a new map for the simulator, or switch the simulator between prepared maps.

    bringup/sim/new_map.py mytrack ~/maps/mytrack.yaml     # add the map, build its raceline, switch
    bringup/sim/new_map.py mytrack                         # switch to a map prepared before
    bringup/sim/new_map.py mytrack --raceline mytrack_v2   # switch to another raceline version
    bringup/sim/new_map.py map                             # back to the default track

The map is stored as resources/maps/maps/<name>/<name>.{png,yaml} and the raceline in
resources/raceline/sim_raceline/<name>_raceline/ (or the folder given with --raceline), so localization, the
obstacle detector, global planning and the gym all read the same map.
"""

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

import yaml
from PIL import Image

REPO = Path(__file__).resolve().parents[2]
MAPS = REPO / "resources" / "maps" / "maps"
RACELINES = REPO / "resources" / "raceline" / "sim_raceline"
GENERATOR_DIR = REPO / "src/app/planning/offline_trajectory_generator"
MAX_CURVATURE = 1.25  # lattice_planner max_curvature_radpm
MIN_WALL_DISTANCE = 0.25  # 차 반폭 0.155 m + 벽 여유 0.10 m
MIN_LAP_M = 24.0  # lattice_planner는 horizon_m(12 m)의 두 배보다 긴 트랙이 필요하다
OPPONENT_AHEAD_M = 20.0


def waypoints(bundle):
    data = json.loads((bundle / "global_waypoints.json").read_text())
    return data["global_traj_wpnts_iqp"]["wpnts"]


def add_map(name, source, map_dir):
    info = yaml.safe_load(source.read_text())
    map_dir.mkdir(parents=True)
    # gym은 PNG만 읽도록 설정돼 있으므로 PGM도 PNG로 바꾼다.
    image = Image.open(source.parent / info["image"]).convert("L")
    if Path(info["image"]).suffix.lower() in (".jpg", ".jpeg"):
        # JPG 압축으로 번진 값을 벽(0), 모름(205), 길(254)로 되돌린다. 생성기는 250 이상만 길로 본다.
        image = image.point([min((0, 205, 254), key=lambda c: abs(c - v)) for v in range(256)])
    image.save(map_dir / f"{name}.png")
    info["image"] = f"{name}.png"
    (map_dir / f"{name}.yaml").write_text(
        yaml.safe_dump(info, sort_keys=False, default_flow_style=None))


def build_raceline(map_yaml, bundle, reverse):
    command = [
        str(GENERATOR_DIR / "bin/generate_global_trajectory"),
        "--map-yaml", str(map_yaml), "--output-dir", str(bundle),
        "--waypoint-step", "0.25", "--raceline-smooth-sigma", "3",
        "--max-speed", "9", "--min-speed", "2",
        "--velocity-limits-csv", str(GENERATOR_DIR / "config/velocity_limits.csv"),
        "--debug-image",
    ]
    subprocess.run(command + (["--reverse"] if reverse else []), check=True)


def check(bundle):
    points = waypoints(bundle)
    lap = points[-1]["s_m"]
    wall = min(points, key=lambda p: min(p["d_left"], p["d_right"]))
    distance = min(wall["d_left"], wall["d_right"])
    curve = max(points, key=lambda p: abs(p["kappa_radpm"]))
    print(f"\n한 바퀴 {lap:.1f} m, 속도 {min(p['vx_mps'] for p in points):.1f}~"
          f"{max(p['vx_mps'] for p in points):.1f} m/s")
    print(f"벽과 가장 가까운 곳 {distance:.2f} m (s={wall['s_m']:.1f})")
    print(f"가장 급한 코너 {abs(curve['kappa_radpm']):.2f} rad/m (s={curve['s_m']:.1f})")
    problems = []
    if lap <= MIN_LAP_M:
        problems.append(f"트랙이 {MIN_LAP_M:.0f} m보다 짧아 lattice가 켜지지 않는다")
    if distance < MIN_WALL_DISTANCE:
        problems.append(f"벽과 {MIN_WALL_DISTANCE} m보다 가깝다")
    if abs(curve["kappa_radpm"]) > MAX_CURVATURE:
        problems.append(f"코너가 조향 한계({MAX_CURVATURE} rad/m)보다 급하다")
    for problem in problems:
        print(f"⚠️  {problem}")
    return points


def select_in_gym(gym, map_path, points):
    """Point the gym at the map and put both cars on the raceline."""
    start = points[0]
    ahead = min(points, key=lambda p: abs(p["s_m"] - OPPONENT_AHEAD_M % points[-1]["s_m"]))
    values = {
        "map_path": f"'{map_path}'", "map_img_ext": "'.png'",
        "sx": start["x_m"], "sy": start["y_m"], "stheta": start["psi_rad"],
        "sx1": ahead["x_m"], "sy1": ahead["y_m"], "stheta1": ahead["psi_rad"],
    }
    configs = [gym / folder / "config/sim.yaml" for folder in (
        "src/f1tenth_gym_ros", "f1tenth_gym_ros", "install/f1tenth_gym_ros/share/f1tenth_gym_ros")]
    paths = {path.resolve() for path in configs if path.is_file()}
    if not paths:
        sys.exit(f"{gym}에서 시뮬레이터 설정(sim.yaml)을 찾지 못했습니다. --gym으로 폴더를 알려 주세요.")
    for path in paths:
        text = path.read_text()
        for key, value in values.items():
            value = value if isinstance(value, str) else f"{value:.4f}"
            text, count = re.subn(
                rf"^(\s*{key}:[ \t]*)[^#\n]*", lambda m: m.group(1) + value, text, flags=re.M)
            if count != 1:
                sys.exit(f"{path}에서 {key}를 찾지 못해 시뮬레이터 설정을 바꾸지 않았습니다.")
        backup = path.with_suffix(".yaml.bak")
        if not backup.exists():
            shutil.copy2(path, backup)
        path.write_text(text)
        print(f"시뮬레이터 설정 변경: {path}")


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("name", help="맵 이름 (영문, 숫자, _, -)")
    parser.add_argument("map_yaml", nargs="?", type=Path, help="새 맵의 yaml. 없으면 전환만 한다")
    parser.add_argument("--raceline", help="resources/raceline/sim_raceline 아래 경로 폴더 이름 (기본: <맵 이름>_raceline)")
    parser.add_argument("--reverse", action="store_true", help="주행 방향을 반대로 만든다")
    parser.add_argument("--force", action="store_true", help="같은 이름으로 만든 맵과 경로를 다시 만든다")
    parser.add_argument("--gym", type=Path, help="f1tenth_gym_ros 워크스페이스",
                        default=Path(os.environ.get("F1SIM_WS", Path.home() / "sim_ws")))
    args = parser.parse_args()
    name_pattern = r"[A-Za-z0-9_-]+"
    if not re.fullmatch(name_pattern, args.name):
        parser.error("맵 이름은 영문, 숫자, _, -만 쓸 수 있습니다")
    raceline = args.raceline or f"{args.name}_raceline"
    if not re.fullmatch(name_pattern, raceline):
        parser.error("경로 폴더 이름은 영문, 숫자, _, -만 쓸 수 있습니다")

    map_dir = MAPS / args.name
    map_yaml = map_dir / f"{args.name}.yaml"
    bundle = RACELINES / raceline
    if args.map_yaml:
        if args.name == "map":
            parser.error("'map'은 기본 트랙 이름이라 새 맵에 쓸 수 없습니다")
        source = args.map_yaml.expanduser().resolve()
        if not source.is_file():
            parser.error(f"맵 파일이 없습니다: {source}")
        if map_dir.resolve() in source.parents:
            parser.error("이미 넣어 둔 맵입니다. yaml 없이 맵 이름만 주세요")
        for existing in (map_dir, bundle):
            if existing.exists() and not args.force:
                parser.error(f"이미 있습니다: {existing} (다시 만들려면 --force)")
        shutil.rmtree(map_dir, ignore_errors=True)
        try:
            add_map(args.name, source, map_dir)
        except (OSError, KeyError) as error:
            shutil.rmtree(map_dir, ignore_errors=True)
            sys.exit(f"맵을 넣지 못했습니다: {error}")
    elif not map_yaml.is_file():
        parser.error(f"준비된 맵이 아닙니다: {args.name}. 맵 yaml도 함께 주세요")

    # 맵만 있고 경로가 없으면(또는 --force) 경로를 만든다.
    if args.map_yaml or args.force or not (bundle / "global_waypoints.json").is_file():
        shutil.rmtree(bundle, ignore_errors=True)
        try:
            build_raceline(map_yaml, bundle, args.reverse)
        except (subprocess.CalledProcessError, OSError) as error:
            shutil.rmtree(bundle, ignore_errors=True)
            sys.exit(f"전역 경로를 만들지 못했습니다: {error}")

    points = check(bundle)
    select_in_gym(args.gym, map_yaml.with_suffix(""), points)
    for image in sorted(bundle.glob("*.png")):
        print(f"경로 확인용 그림: {image}")
    print("\n시뮬레이터를 껐다 켠 뒤 실행:")
    command = f"  ros2 launch ifac_bringup simulation_stack.launch.py map_name:={args.name}"
    print(command + (f" raceline:={raceline}" if args.raceline else ""))


if __name__ == "__main__":
    main()
