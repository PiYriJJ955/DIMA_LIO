#!/usr/bin/env python3
"""Pair already calibrated base_link CustomMsg scans by sensor timestamps.

Read the source bag without changing it. Preserve absolute acquisition time
for every point; sort the fused points; schedule scans after their last IMU.
The output is an ordinary ROS 2 Humble sqlite3 bag.
"""
import argparse
import collections
import json
from pathlib import Path
import sqlite3
import struct
import time

import numpy as np
import yaml

# NumPy 结构化类型按 CDR 字段偏移解析 Livox 点，itemsize 包含对齐填充。
POINT = np.dtype({'names': ['offset', 'x', 'y', 'z', 'intensity', 'tag', 'line'],
                  'formats': ['<u4', '<f4', '<f4', '<f4', 'u1', 'u1', 'u1'],
                  'offsets': [0, 4, 8, 12, 16, 17, 18], 'itemsize': 20})


# 以整数纳秒解析 ROS Header，保留配对和点时间偏移计算所需的精度。
def stamp_ns(data):
    if data[:2] != b'\x00\x01':
        raise ValueError('Expected CDR1 little endian')
    sec, nano = struct.unpack_from('<iI', data, 4)
    return sec * 1_000_000_000 + nano


# 定位帧名、点数、雷达编号和点数组起始位置。偏移需要符合 CDR 对齐规则。
def layout(data):
    timestamp = stamp_ns(data)
    size = struct.unpack_from('<I', data, 12)[0]
    frame = data[16:16+size-1].decode()
    pos = 4 + ((16+size-4+7)//8)*8
    count, lidar = struct.unpack_from('<IB', data, pos+8)
    sequence = struct.unpack_from('<I', data, pos+16)[0]
    if frame != 'base_link' or count != sequence:
        raise ValueError('Expected calibrated base_link CustomMsg')
    return timestamp, lidar, count, pos+20


# 两路点已在 base_link 下，此处按最早扫描起点建立共同时间基准。
def merge(first, second):
    arrays = []
    parsed = [layout(first), layout(second)]
    start = min(p[0] for p in parsed)
    for data, (timestamp, _, count, offset) in zip((first, second), parsed):
        if len(data) < offset+count*20:
            data += b'\0'
        if len(data) < offset+count*20:
            raise ValueError('Truncated points')
        points = np.frombuffer(data, POINT, count=count, offset=offset).copy()
        # 重算每点相对新起点的偏移，保持其绝对采集时间不变。
        adjusted = points['offset'].astype(np.uint64)+(timestamp-start)
        if len(adjusted) and adjusted.max() > np.iinfo(np.uint32).max:
            raise ValueError('Scans are too far apart')
        points['offset'] = adjusted
        arrays.append(points)
    # concatenate() promotes structured dtypes and drops the unnamed CDR
    # padding byte, turning the 20-byte wire stride into 19 bytes.
    points = np.zeros(sum(len(a) for a in arrays), dtype=POINT)
    points[:len(arrays[0])] = arrays[0]
    points[len(arrays[0]):] = arrays[1]
    # 按采集时间稳定排序，用最后一点计算合并扫描的结束时刻。
    points = points[np.argsort(points['offset'], kind='stable')]
    count = len(points)
    # Header(base_link): CDR alignment is relative to byte 4.
    prefix = bytearray(first[:parsed[0][3]])
    sec, nano = divmod(start, 1_000_000_000)
    struct.pack_into('<iI', prefix, 4, sec, nano)
    base = len(prefix)-20
    struct.pack_into('<QIB3xI', prefix, base, start, count, 255, count)
    end = start + (int(points['offset'][-1]) if count else 0)
    return bytes(prefix)+points.tobytes(), end, count


# 启用保留未配对扫描时，单雷达帧沿用同一套时间顺序和消息格式。
def solo(data):
    """Re-emit one unpaired scan unchanged, scheduled at its own scan end."""
    timestamp, _, count, offset = layout(data)
    if len(data) < offset+count*20:
        data += b'\0'
    points = np.frombuffer(data, POINT, count=count, offset=offset).copy()
    points = points[np.argsort(points['offset'], kind='stable')]
    prefix = bytearray(data[:offset])
    struct.pack_into('<QIB3xI', prefix, offset-20, timestamp, len(points), 255, len(points))
    end = timestamp + (int(points['offset'][-1]) if len(points) else 0)
    return bytes(prefix)+points.tobytes(), end, len(points)


# 读取已收尾的原始 SQLite bag，在单独目录生成供 LIO 回放的同步包。
def prepare(source, output, max_pair_ns=10_000_000, keep_unmatched=False):
    source, output = Path(source).resolve(), Path(output).resolve()
    info = yaml.safe_load((source/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    if info['storage_identifier'] != 'sqlite3' or len(info['relative_file_paths']) != 1:
        raise ValueError('Expected one finalized sqlite3 source bag')
    if output.exists():
        raise FileExistsError(output)
    src = sqlite3.connect('file:'+str(source/info['relative_file_paths'][0])+'?mode=ro', uri=True)
    topics = {r[1]: r for r in src.execute('SELECT id,name,type,serialization_format,offered_qos_profiles FROM topics')}
    lidar_id = topics['/livox/lidar'][0]
    index = collections.defaultdict(list)
    print('Indexing sensor timestamps...', flush=True)
    for ident, header in src.execute('SELECT id,substr(data,1,80) FROM messages WHERE topic_id=?', (lidar_id,)):
        stamp, lidar, _, _ = layout(header)
        if lidar not in (100, 123):
            raise ValueError(f'Unexpected lidar_id {lidar}')
        index[lidar].append((stamp, ident))
    # 先分别排序，再用双指针配对。时间差超过阈值时推进较早的一侧。
    front, rear = sorted(index[123]), sorted(index[100])
    pairs = []; unmatched = 0; a = b = 0
    solos = []
    while a < len(front) and b < len(rear):
        delta = front[a][0]-rear[b][0]
        if abs(delta) <= max_pair_ns:
            pairs.append((front[a], rear[b])); a += 1; b += 1
        elif delta < 0:
            unmatched += 1
            if keep_unmatched: solos.append(front[a])
            a += 1
        else:
            unmatched += 1
            if keep_unmatched: solos.append(rear[b])
            b += 1
    for tail, stream in ((front[a:], front), (rear[b:], rear)):
        unmatched += len(tail)
        if keep_unmatched: solos.extend(tail)
    if len(pairs) < .9 * min(len(front), len(rear)):
        raise ValueError('Fewer than 90% of scans can be paired')
    output.mkdir(parents=True)
    database = output/(output.name+'_0.db3')
    dst = sqlite3.connect(database)
    dst.execute('PRAGMA journal_mode=OFF'); dst.execute('PRAGMA synchronous=OFF')
    dst.execute('CREATE TABLE topics (id INTEGER PRIMARY KEY, name TEXT NOT NULL, type TEXT NOT NULL, serialization_format TEXT NOT NULL, offered_qos_profiles TEXT NOT NULL)')
    dst.execute('CREATE TABLE messages (id INTEGER PRIMARY KEY, topic_id INTEGER NOT NULL, timestamp INTEGER NOT NULL, data BLOB NOT NULL)')
    dst.execute('CREATE TABLE schema(schema_version INTEGER PRIMARY KEY,ros_distro TEXT NOT NULL)')
    dst.executemany('INSERT INTO schema VALUES(?,?)', src.execute('SELECT * FROM schema'))
    imu_row = (1, *topics['/livox/imu'][1:])
    lidar_row = (2, '/livox/lidar_sync', *topics['/livox/lidar'][2:])
    dst.executemany('INSERT INTO topics VALUES(?,?,?,?,?)', [imu_row, lidar_row])
    print(f'Paired {len(pairs):,} scans; unmatched source scans {unmatched};'
          f' solo kept {len(solos)}', flush=True)
    events = [(f[0], 'pair', f, r) for f, r in pairs]
    events += [(item[0], 'solo', item, None) for item in solos]
    events.sort(key=lambda event: (event[0], 0 if event[1] == 'pair' else 1))
    last_end = 0; points_total = 0; solo_emitted = 0; solo_skipped = 0; pair_skipped = 0; started = time.monotonic()
    # 确保输出扫描结束时间递增，避免和上一帧的 IMU 积分区间重叠。
    for i, (_, kind, first_item, second_item) in enumerate(events):
        data1 = src.execute('SELECT data FROM messages WHERE id=?', (first_item[1],)).fetchone()[0]
        if kind == 'pair':
            data2 = src.execute('SELECT data FROM messages WHERE id=?', (second_item[1],)).fetchone()[0]
            fused, end, count = merge(data1, data2)
        else:
            fused, end, count = solo(data1)
        if end <= last_end:
            # 个别扫描（常见于录包起止边界）结束时间不单调，跳过该帧；
            # 大面积出现说明时间戳乱序，仍然报错。
            if kind == 'pair':
                pair_skipped += 1
                if pair_skipped > 0.05 * len(pairs):
                    raise ValueError('Non-increasing paired scan end time')
            else:
                solo_skipped += 1
            continue
        # IMU at exactly scan end is delivered first during replay.
        dst.execute('INSERT INTO messages(topic_id,timestamp,data) VALUES(2,?,?)', (end+1, fused))
        last_end = end; points_total += count
        if kind == 'solo':
            solo_emitted += 1
        if (i+1) % 500 == 0:
            dst.commit()
            print(f'Fused {i+1:,}/{len(events):,} ({(i+1)/len(events):.1%}), {time.monotonic()-started:.0f} s', flush=True)
    dst.commit()
    print('Copying front IMU in sensor time order...', flush=True)
    imu_count = 0; last_imu = 0
    # Driver records a single front IMU. Sort first: bag arrival order can lag.
    # 按 IMU 采集时间排序和去除重复时刻，保留原始消息载荷。
    imu_index = [(stamp_ns(header), ident) for ident, header in src.execute('SELECT id,substr(data,1,12) FROM messages WHERE topic_id=?', (topics['/livox/imu'][0],))]
    for stamp, ident in sorted(imu_index):
        if stamp <= last_imu:
            continue
        data = src.execute('SELECT data FROM messages WHERE id=?', (ident,)).fetchone()[0]
        dst.execute('INSERT INTO messages(topic_id,timestamp,data) VALUES(1,?,?)', (stamp, data))
        last_imu = stamp; imu_count += 1
        if imu_count % 20000 == 0:
            dst.commit()
    dst.commit(); dst.execute('CREATE INDEX timestamp_idx ON messages(timestamp ASC)'); dst.commit()
    begin, end = dst.execute('SELECT MIN(timestamp),MAX(timestamp) FROM messages').fetchone()
    dst.close(); src.close()
    topic_info = []
    for row, count in [(imu_row, imu_count), (lidar_row, len(pairs))]:
        topic_info.append({'topic_metadata': dict(zip(['name','type','serialization_format','offered_qos_profiles'], row[1:])), 'message_count': count})
    total = imu_count + len(pairs)
    metadata = {'rosbag2_bagfile_information': {'version': 5, 'storage_identifier': 'sqlite3', 'duration': {'nanoseconds': end-begin}, 'starting_time': {'nanoseconds_since_epoch': begin}, 'message_count': total, 'topics_with_message_count': topic_info, 'compression_format': '', 'compression_mode': '', 'relative_file_paths': [database.name], 'files': [{'path': database.name,'starting_time': {'nanoseconds_since_epoch': begin},'duration': {'nanoseconds': end-begin},'message_count': total}]}}
    (output/'metadata.yaml').write_text(yaml.safe_dump(metadata, sort_keys=False))
    report = {'source':str(source), 'output':str(output), 'paired_scans':len(pairs), 'unmatched_scans':unmatched,
              'solo_scans_emitted':solo_emitted, 'solo_scans_skipped':solo_skipped,
              'pair_scans_skipped':pair_skipped,
              'points':points_total, 'imu_messages':imu_count,
              'pair_delta_max_ns':max(abs(x[0]-y[0]) for x,y in pairs), 'elapsed_seconds':time.monotonic()-started}
    (output/'preparation.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2),flush=True)


if __name__ == '__main__':
    p=argparse.ArgumentParser(); p.add_argument('source'); p.add_argument('output')
    p.add_argument('--keep-unmatched', action='store_true',
                   help='把配不上对的扫描按单雷达帧写入，而不是丢弃（转向时段掉帧明显时使用）')
    args=p.parse_args(); prepare(args.source,args.output,keep_unmatched=args.keep_unmatched)
