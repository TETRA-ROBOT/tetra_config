#!/usr/bin/env python3
"""녹화(rosbag2)로 Cartographer 지도를 다시 그린다 (오프라인 SLAM, 웹 관제 "녹화로 지도 만들기").

  offline_mapping.py --bag <녹화 폴더> --out <결과 경로(확장자 없이)> --scan-topic /scan_masked
                     [--odom-topic /odometry/filtered] [--config tetra_lds_2d_offline.lua] [--work <임시 폴더>]

결과: <out>.pgm·<out>.yaml (웹 관제·map_server 와 같은 trinary: 0 벽, 254 빈 곳, 205 모름) + <out>.pbstream (이어서 맵핑용 상태).
진행은 stdout 에 JSON 한 줄씩 낸다: {"stage": "prepare|slam|map|done", "progress": 0~1, ...}. 실패하면 {"stage": "error", "message": ...} + 종료 코드 1.

왜 실시간 매핑보다 정확한가: 녹화를 처음부터 끝까지 다 본 뒤 전체 포즈 그래프를 끝까지 최적화한다 (max_num_final_iterations).
실시간은 로봇이 움직이는 동안 계산할 수 있는 만큼만 루프 닫기를 찾고, 저장 순간까지의 최적화만 지도에 들어간다.

이름 바꾸기 단계가 필요한 이유: cartographer_offline_node(Jazzy)는 --ros-args -r 로 토픽 이름을 바꿔도 녹화에서 '/scan'·'/odom' 만 찾는다
(실기 녹화로 확인 2026-12-21: "Expected resolved topic /scan not found"). 그래서 쓰는 토픽만 그 이름으로 바꾼 사본을 만든다.
/tf 의 map→odom(녹화할 때 돌던 SLAM·AMCL 값)은 빼서 새 SLAM 결과와 섞이지 않게 한다.
"""

import argparse
import json
import os
import shutil
import subprocess
import sys
import tempfile

CARTOGRAPHER_LIB = '/opt/ros/jazzy/lib/cartographer_ros'
UNKNOWN, FREE, OCCUPIED = 205, 254, 0
# map_saver trinary 와 같은 기준 (웹 관제 occupancy-grid-file.ts)
OCCUPIED_THRESH = 0.65
FREE_THRESH = 0.25


def emit(stage: str, progress: float, **extra) -> None:
    print(json.dumps({'stage': stage, 'progress': round(progress, 3), **extra}), flush=True)


def rewrite_bag(source: str, target: str, renames: dict) -> int:
    """쓸 토픽만 남기고 이름을 바꾼 사본을 만든다. @returns 메시지 수."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message, serialize_message
    from tf2_msgs.msg import TFMessage

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=source), rosbag2_py.ConverterOptions('', ''))
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    missing = [name for name in renames if name not in topic_types]
    if missing:
        raise RuntimeError(f'recording has no {", ".join(missing)} (topics: {", ".join(sorted(topic_types))})')
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=target, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    for index, (old, new) in enumerate(renames.items()):
        writer.create_topic(rosbag2_py.TopicMetadata(id=index, name=new, type=topic_types[old], serialization_format='cdr'))
    count = 0
    while reader.has_next():
        name, data, stamp = reader.read_next()
        if name not in renames:
            continue
        if name == '/tf':
            message = deserialize_message(data, TFMessage)
            message.transforms = [t for t in message.transforms if t.header.frame_id.lstrip('/') != 'map']
            if not message.transforms:
                continue
            data = serialize_message(message)
        writer.write(renames[name], data, stamp)
        count += 1
    del writer
    return count


def run_offline_slam(bag: str, config_dir: str, config: str, state_file: str) -> None:
    command = [
        os.path.join(CARTOGRAPHER_LIB, 'cartographer_offline_node'),
        '-configuration_directory', config_dir, '-configuration_basenames', config,
        '-bag_filenames', bag, '-save_state_filename', state_file,
    ]
    process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    last = 0.0
    optimizing = False
    for line in process.stdout:
        # "Processed 12.3 of 120.0 seconds of the bag" (offline_node.cpp)
        if 'Processed' in line and 'seconds of the bag' in line:
            try:
                words = line.split('Processed', 1)[1].split()
                done, total = float(words[0]), float(words[2])
                progress = min(1.0, done / total) if total > 0 else 0.0
                if progress - last >= 0.02:
                    last = progress
                    emit('slam', 0.05 + progress * 0.85)
            except (ValueError, IndexError):
                pass
        elif not optimizing and ('Optimizing' in line or 'Finishing trajectory' in line):
            optimizing = True
            emit('slam', 0.9, detail='final_optimization')
    if process.wait() != 0:
        raise RuntimeError(f'cartographer_offline_node exited with {process.returncode}')
    if not os.path.exists(state_file) or os.path.getsize(state_file) < 1024:
        raise RuntimeError('no map was built from the recording (check the scan and odometry topics)')


def read_pgm(path: str):
    with open(path, 'rb') as handle:
        data = handle.read()
    tokens, offset = [], 0
    while len(tokens) < 4:
        while data[offset:offset + 1].isspace():
            offset += 1
        if data[offset:offset + 1] == b'#':
            offset = data.index(b'\n', offset) + 1
            continue
        end = offset
        while not data[end:end + 1].isspace():
            end += 1
        tokens.append(data[offset:end])
        offset = end
    return int(tokens[1]), int(tokens[2]), int(tokens[3]), data[offset + 1:]


# 벽 칸이 이보다 적으면 지도라고 보지 않는다 (서 있기만 한 녹화는 확률이 0.5 근처에 머물러 모두 '모름'이 된다)
MIN_OCCUPIED_CELLS = 20


def to_trinary(stem: str, out: str) -> None:
    """pbstream_to_ros_map 의 확률 그림(0 = 벽 … 254 = 빈 곳, 128 근처 모름)을 trinary 로 바꾼다."""
    width, height, max_value, pixels = read_pgm(stem + '.pgm')
    converted = bytearray(len(pixels))
    for index, value in enumerate(pixels):
        occupancy = (max_value - value) / max_value
        # cartographer 는 본 적 없는 칸을 128(확률 0.5 근처)로 그린다
        if value == 128:
            converted[index] = UNKNOWN
        elif occupancy > OCCUPIED_THRESH:
            converted[index] = OCCUPIED
        elif occupancy < FREE_THRESH:
            converted[index] = FREE
        else:
            converted[index] = UNKNOWN
    if converted.count(OCCUPIED) < MIN_OCCUPIED_CELLS:
        raise RuntimeError('the recording did not show enough walls: drive the robot around while recording')
    with open(out + '.pgm', 'wb') as handle:
        handle.write(f'P5\n# CREATOR: offline_mapping.py\n{width} {height}\n255\n'.encode() + bytes(converted))
    origin, resolution = [0.0, 0.0, 0.0], 0.05
    with open(stem + '.yaml') as handle:
        for line in handle:
            key, _, value = line.partition(':')
            if key.strip() == 'origin':
                origin = [float(part) for part in value.strip().strip('[]').split(',')]
            elif key.strip() == 'resolution':
                resolution = float(value)
    with open(out + '.yaml', 'w') as handle:
        handle.write(f'image: {os.path.basename(out)}.pgm\nmode: trinary\nresolution: {resolution:.3f}\n'
                     f'origin: [{origin[0]:.3f}, {origin[1]:.3f}, 0.000]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--bag', required=True)
    parser.add_argument('--out', required=True)
    parser.add_argument('--scan-topic', default='/scan')
    parser.add_argument('--odom-topic', default='/odometry/filtered')
    parser.add_argument('--config', default='tetra_lds_2d_offline.lua')
    parser.add_argument('--config-dir', default='')
    parser.add_argument('--resolution', type=float, default=0.05)
    parser.add_argument('--work', default='')
    args = parser.parse_args()

    config_dir = args.config_dir
    if not config_dir:
        from ament_index_python.packages import get_package_share_directory
        config_dir = os.path.join(get_package_share_directory('tetra_cartographer'), 'config')
    work = args.work or tempfile.mkdtemp(prefix='tetra_offline_map_')
    try:
        emit('prepare', 0.0)
        prepared = os.path.join(work, 'bag')
        shutil.rmtree(prepared, ignore_errors=True)
        renames = {args.scan_topic: '/scan', args.odom_topic: '/odom', '/tf': '/tf', '/tf_static': '/tf_static'}
        count = rewrite_bag(args.bag, prepared, renames)
        emit('prepare', 0.05, messages=count)
        state_file = args.out + '.pbstream'
        run_offline_slam(prepared, config_dir, args.config, state_file)
        emit('map', 0.92)
        stem = os.path.join(work, 'map')
        subprocess.run([os.path.join(CARTOGRAPHER_LIB, 'cartographer_pbstream_to_ros_map'), '-pbstream_filename', state_file,
                        '-map_filestem', stem, '-resolution', str(args.resolution)],
                       check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        to_trinary(stem, args.out)
        emit('done', 1.0, out=args.out)
        return 0
    except Exception as error:  # noqa: BLE001 - 어떤 실패든 관제에 이유를 알린다
        emit('error', 0.0, message=str(error))
        return 1
    finally:
        if not args.work:
            shutil.rmtree(work, ignore_errors=True)


if __name__ == '__main__':
    sys.exit(main())
