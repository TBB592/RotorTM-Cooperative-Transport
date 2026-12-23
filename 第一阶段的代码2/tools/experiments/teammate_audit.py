"""Read data blobs from a pinned Git object without loading any peer code."""
import csv
import hashlib
import json
from pathlib import Path
from statistics import mean
import subprocess

REPO=Path(__file__).resolve().parents[3]
OUT=REPO/'报告/角冲量抗噪_20261217'
REV='4b3fb6a964fdb39284473309605089f014509a44'
BASE='报告/山地队形配对_20261215/'

def audit():
    digests={}
    def rows(name):
        raw=subprocess.check_output(['git','-C',str(REPO),'show',REV+':'+BASE+name])
        digests[name]=hashlib.sha256(raw).hexdigest()
        return list(csv.DictReader(raw.decode('utf-8-sig').splitlines()))
    grouped={}
    records=rows('双线对照/空中补核.csv')
    if len(records)!=140:raise ValueError('批次数量不符')
    for row in records:
        group=row['批次']+'_'+row['方案']
        by_seed=grouped.setdefault(group,{})
        seed=int(row['种子'])
        if seed in by_seed:raise ValueError((group,seed))
        by_seed[seed]=row
    summary={}
    for group,by_seed in grouped.items():
        peaks=[float(r['运输位置峰值_m']) for r in by_seed.values()]
        summary[group]=dict(种子范围=[min(by_seed),max(by_seed)],次数=len(peaks),
            原11项通过=sum(r['原11项通过']=='True' for r in by_seed.values()),
            位置通过=sum(p<=.5 for p in peaks),最大误差_米=max(peaks),
            两项同时通过=sum(r['原11项通过']=='True' and float(r['运输位置峰值_m'])<=.5 for r in by_seed.values()))
    def pairs(a,b):
        if grouped[a].keys()!=grouped[b].keys():raise ValueError('配对种子不符')
        return [float(grouped[a][k]['运输位置峰值_m'])-float(grouped[b][k]['运输位置峰值_m']) for k in grouped[a]]
    matched=pairs('变风场_formation_matched','变风场_preview_matched')
    pickup=pairs('起吊分段_direct','起吊分段_staged')
    lifts=rows('起吊分段/逐次指标.csv')
    clips={}
    for mode in ['direct','staged']:
        sample=[r for r in lifts if 6700<=int(r['种子'])<=6709 and r['起吊轨迹']==mode]
        if sorted(int(r['种子']) for r in sample)!=list(range(6700,6710)):raise ValueError(mode)
        frames=rows('起吊分段/推力裁剪_6707/'+mode+'/执行器请求与实际.csv')
        peak=0.
        events=[]
        for frame in frames:
            for i in range(1,4):
                a,b,c=[float(frame[f'无人机{i}{label}总推力_牛']) for label in ('请求','限幅后','实际')]
                peak=max(peak,a)
                if abs(a-b)>1e-7:
                    events.append(dict(时间=float(frame['物理时间_秒']),机号=i,请求=a,限幅=b,实际=c))
        clips[mode]=dict(帧数=len(frames),截取段推力请求峰值_牛=peak,裁剪=events,
            单绳峰值均值_牛=mean(float(x['最大单绳张力_牛']) for x in sample),
            首次承力时差均值_秒=mean(float(x['三绳首次承力时差_秒']) for x in sample),
            箱体峰值倾角均值_度=mean(float(x['起吊箱体峰值倾角_度']) for x in sample))
    return dict(提交=REV,数据摘要=digests,空中复核=summary,预览优于固定次数=sum(x>0 for x in matched),
                分段与连续空中位置峰值最大差_米=max(map(abs,pickup)),起吊十对及6707回放=clips)

if __name__=='__main__':
    OUT.mkdir(parents=True,exist_ok=True)
    data=json.dumps(audit(),ensure_ascii=False,indent=2)
    (OUT/'队友提交复核.json').write_text(data,encoding='utf8')
    print(data)
