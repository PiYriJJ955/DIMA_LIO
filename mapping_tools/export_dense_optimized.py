#!/usr/bin/env python3
"""Apply final submap corrections to the full-rate recorded IMU trajectory.

Keep the timestamps and stopped frames. Inside each submap use exactly its
rigid correction; blend corrections only across gaps between submaps.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from map_editor.cleaning import CDR, PoseSeries, bag_messages


# 用每条位姿的时间找到所属子图，并施加这张子图的刚体修正。
def apply_submap_corrections(times, positions, quaternions, starts, ends,
                             correction_positions, correction_quaternions):
    times=np.asarray(times,float);starts=np.asarray(starts,float);ends=np.asarray(ends,float)
    index=np.clip(np.searchsorted(ends,times,side='left'),0,len(ends)-1)
    previous=np.maximum(index-1,0)
    translation=np.asarray(correction_positions)[index].copy()
    q=np.asarray(correction_quaternions)[index].copy()
    # 只有子图之间的时间空档才混合相邻修正。平移做线性插值，旋转沿相对旋转向量插值。
    gap=(index>0)&(times<starts[index])
    if gap.any():
        first=previous[gap];last=index[gap]
        span=starts[last]-ends[first]
        weight=np.clip((times[gap]-ends[first])/span,0,1)
        translation[gap]=np.asarray(correction_positions)[first]*(1-weight[:,None])+np.asarray(correction_positions)[last]*weight[:,None]
        r0=Rotation.from_quat(np.asarray(correction_quaternions)[first])
        r1=Rotation.from_quat(np.asarray(correction_quaternions)[last])
        q[gap]=(r0*Rotation.from_rotvec((r0.inv()*r1).as_rotvec()*weight[:,None])).as_quat()
    rotation=Rotation.from_quat(q)
    return rotation.apply(positions)+translation,(rotation*Rotation.from_quat(quaternions)).as_quat()


# 将后端子图修正传递给完整频率的 IMU 轨迹，保留停车期间的采样点。
def export(run, destination):
    run,destination=Path(run).resolve(),Path(destination).resolve()
    maps=sorted((run/'maps').glob('glim_backend_*'))
    maps=[p for p in maps if (p/'backend_summary.json').is_file()]
    if not maps:raise ValueError('No finalized backend map')
    backend=maps[-1]
    # 后端在相同采样时刻保存优化前、后的位姿，时间戳用于逐项配对。
    front = np.loadtxt(backend / 'trajectory_frontend.tum', ndmin=2)
    opt = np.loadtxt(backend / 'trajectory_optimized.tum', ndmin=2)
    if front.shape!=opt.shape or not np.allclose(front[:,0],opt[:,0],rtol=0,atol=1e-6):
        raise ValueError('Backend trajectories do not have matching timestamps')
    starts=[];ends=[];translations=[];quaternions=[]
    for folder in sorted((backend/'glim').glob('[0-9]'*6)):
        stamps=[float(l.split(':',1)[1]) for l in (folder/'data.txt').read_text().splitlines() if l.startswith('stamp:')]
        if not stamps:continue
        # 子图用中间帧作原点。同一时刻的优化后位姿乘优化前位姿的逆，得到子图修正。
        center=stamps[len(stamps)//2];k=int(np.argmin(abs(front[:,0]-center)))
        if abs(front[k,0]-center)>1e-5:raise ValueError('Submap center is absent from the frontend trajectory')
        rotation=Rotation.from_quat(opt[k,4:])*Rotation.from_quat(front[k,4:]).inv()
        translations.append(opt[k,1:4]-rotation.apply(front[k,1:4]));quaternions.append(rotation.as_quat())
        starts.append(stamps[0]);ends.append(stamps[-1])
    if (np.diff(starts)<=0).any() or (np.array(starts[1:])<=np.array(ends[:-1])).any():
        raise ValueError('Submap time intervals overlap or run backwards')
    times=[];poses=[]
    # 逐条解码另外录制的 /lio/odom，获取后端抽帧之前的完整轨迹。
    for _,kind,data in bag_messages(run/'trajectory',['/lio/odom']):
        if kind!='nav_msgs/msg/Odometry':raise ValueError('Unexpected odometry type')
        reader=CDR(data);stamp,frame=reader.header()
        if frame!='world':raise ValueError('Expected frontend odometry in world')
        reader.string();pose=reader.pose()
        if not times or stamp>times[-1]:times.append(stamp);poses.append(pose)
    times=np.array(times);poses=np.array(poses)
    positions,q=apply_submap_corrections(times,poses[:,:3],poses[:,3:],starts,ends,translations,quaternions)
    destination.mkdir(parents=True,exist_ok=True)
    tum=destination/'trajectory_optimized_dense_imu.tum'
    np.savetxt(tum,np.c_[times,positions,q],fmt='%.9f')
    # 用车辆外参将优化后的前雷达 IMU 位姿换算成车体 base_link 位姿。
    base=PoseSeries(times,np.c_[positions,q],'front_imu')
    csv_path=destination/'trajectory_optimized_dense_base.csv'
    yaw=Rotation.from_quat(base.quaternions).as_euler('xyz')[:,2]
    with csv_path.open('w') as f:
        writer=csv.writer(f);writer.writerow(['timestamp','x','y','z','qx','qy','qz','qw','yaw'])
        for row in np.c_[times,base.positions,base.quaternions,yaw]:writer.writerow([f'{x:.9f}' for x in row])
    # At every recorded keyframe the correction must reproduce the backend
    # result, including its full 3D rotation, to numerical precision.
    # 在后端采样时刻重算修正后的位姿，同时核对平移和旋转。
    ptest,qtest=apply_submap_corrections(front[:,0],front[:,1:4],front[:,4:],starts,ends,translations,quaternions)
    errors=np.linalg.norm(ptest-opt[:,1:4],axis=1)
    angular=np.linalg.norm((Rotation.from_quat(qtest).inv()*Rotation.from_quat(opt[:,4:])).as_rotvec(),axis=1)
    if errors.max()>1e-4 or angular.max()>1e-5:raise ValueError('Export does not reproduce the final backend poses')
    report={'map':str(backend/'map.pcd'),'source_pose_bag':str(run/'trajectory'),
            'imu_tum':str(tum),'base_csv':str(csv_path),'poses':len(times),
            'duration_seconds':float(np.ptp(times)),'submaps':len(starts),
            'maximum_backend_keyframe_error_m':float(errors.max()),
            'maximum_backend_keyframe_rotation_error_rad':float(angular.max()),
            'method':'Final rigid submap corrections; SLERP/translation blend only between submap intervals; first/last correction held at recording tails'}
    (destination/'trajectory_export.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    print(json.dumps(report,ensure_ascii=False,indent=2),flush=True)
    return tum,csv_path


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('run');parser.add_argument('destination')
    args=parser.parse_args();export(args.run,args.destination)
