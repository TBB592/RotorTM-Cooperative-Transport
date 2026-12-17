"""Decompose a lift's thrust request at archived feedback sample times."""
import argparse
import csv
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from assess_mountain_validation import matching, read, records, require
from large_ground_cycle import Motion
from mountain_pickup import StagedPickup
from spread_formation import hover_configuration


def decompose(folder):
    cfg = json.loads(read(folder/'输入参数.json'))
    result = json.loads(read(folder/'结果摘要.json'))
    profile = cfg['起吊轨迹']
    require(profile in ('direct', 'staged') and cfg['全程匹配增益']
            and profile == result['起吊轨迹'], '要求全程匹配增益和一致的起吊轨迹')
    model = ET.parse(folder/'模型.xml')
    bodies = model.findall('worldbody/body')[1:]
    starts = np.array([np.fromstring(b.get('pos'), sep=' ') for b in bodies])
    masses = np.array([float(b.find('inertial').get('mass')) for b in bodies])
    gravity = -float(model.find('option').get('gravity').split()[-1])
    geometry = cfg['参数快照']['几何']
    load = cfg['参数对照']['控制器名义对象']
    rho = np.asarray(geometry['吊点相对质心_米']).T
    hover, _ = hover_configuration(rho, load['绳长_米'], load['质量_千克'], masses,
                                   geometry['名义绳索张开角_度'], gravity)
    origin = np.asarray(cfg['路线快照']['路径点_米'][0])
    if profile == 'staged':
        center = np.r_[origin[:2], cfg['出发坪表面_米']+geometry['箱体尺寸_米'][2]/2]
        reference = StagedPickup(starts, hover+origin, center+rho.T, load['绳长_米'])
        require(cfg['起吊参考时长_秒'] == reference.duration
                and cfg['起吊分段时刻_秒'] == list(reference.times)
                and cfg['松紧转换缓冲_米'] == reference.clearance, '分段起吊参数不符')
    else:
        reference = Motion(starts, hover+origin, cfg['起吊参考时长_秒'])
    dt = cfg['控制步_秒']
    times = result['事件']
    start = times['四体初始承重_秒']
    commands = records(folder, '执行器请求与实际.csv')
    tensions = records(folder, '绳力测量.csv')
    feedback = records(folder, '飞控反馈采样.csv')
    count = round(times['起飞交接_秒']/dt)
    require(commands.shape[1] == 37 and tensions.shape[1] == 10 and feedback.shape[1] == 168,
            '起吊记录列数错误')
    matching(commands[:count, 0], np.arange(count)*dt, '起吊执行器时钟不完整')
    matching(commands[:count, 0], tensions[:count, 0], '执行器与张力时钟不匹配')
    # The project logs the delivered feedback every fifth 100 Hz tick.
    packets = feedback[feedback[:, 0] < times['起飞交接_秒']]
    matching(packets[:, 0], commands[:count:5, 0], '起吊反馈采样时钟不完整')
    rows = []
    for packet in packets:
        t = packet[0]
        if not start <= t < times['起飞交接_秒']:
            continue
        index = round(t/dt)
        matching(t, commands[index, 0], '反馈时间不符')
        # Last block is the packet delivered to the controller. Do not use
        # the simulator truth or the undelayed measurement for this audit.
        sent = packet[112:164].reshape(4, 13)
        attitude = Rotation.from_quat(sent[:, [7, 8, 9, 6]]).as_matrix()
        anchors = sent[0, :3]+(attitude[0]@rho).T
        target, velocity, acceleration = reference.sample(t-start)
        for i, gains in enumerate(cfg['起飞机体增益']):
            axis = attitude[i+1, :, 2]
            delta = sent[i+1, :3]-anchors[i]
            direction = delta/np.linalg.norm(delta)
            components = np.array([
                masses[i]*gravity*axis[2],
                masses[i]*acceleration[i]@axis,
                masses[i]*(np.asarray(gains['位置比例'])@(target[i]-sent[i+1, :3]))@axis,
                masses[i]*(np.asarray(gains['速度反馈'])@(velocity[i]-sent[i+1, 3:6]))@axis,
                tensions[index, 7+i]*direction@axis,
            ])
            command = commands[index]
            matching(components.sum(), command[1+i], '实际反馈重算推力请求不符')
            rows.append([t, i+1, *components, command[1+i], command[4+i], command[7+i],
                         tensions[index, 1+i], tensions[index, 4+i], tensions[index, 7+i]])
    require(rows, '记录中没有起吊阶段飞控样本')
    return np.asarray(rows)


def export(folder, output):
    data = decompose(folder)
    with output.open('w', encoding='utf-8-sig', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['时间_秒', '机号', '重力补偿_牛', '加速度前馈_牛', '位置反馈_牛',
                         '速度反馈_牛', '绳力补偿_牛', '推力请求_牛', '限幅后推力_牛', '实际推力_牛',
                         '绳张力真值_牛', '绳张力测量_牛', '绳张力滤波_牛'])
        for row in data:
            writer.writerow([row[0], int(row[1]), *row[2:]])
    print('本表最大推力请求所在行', data[data[:, 7].argmax()])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='按实际送达反馈时刻核对起吊推力分量')
    parser.add_argument('folder', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    export(args.folder, args.output)
