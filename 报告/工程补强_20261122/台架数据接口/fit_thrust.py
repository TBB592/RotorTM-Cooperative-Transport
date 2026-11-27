"""Offline thrust fit. Input must be independently measured, not simulated."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

def fit(path):
    with path.open(encoding='utf-8-sig',newline='') as f:
        rows=list(csv.DictReader(f))
    if not rows:
        raise ValueError('没有实测样本')
    identities={r['标识'].strip() for r in rows}
    if len(identities)!=1 or '' in identities:
        raise ValueError('每次拟合只能输入同一套动力配置的记录')
    groups={'拟合':[], '验证':[]}
    for row in rows:
        label=row['批次'].strip()
        if not label or row['用途'] not in groups:
            raise ValueError('批次不能为空，且用途应为拟合或验证')
        rpm2,force,voltage=(float(row[k]) for k in ('总平方转速_rpm²','净推力_N','电池端电压_V'))
        if not all(math.isfinite(v) for v in (rpm2,force,voltage)) or rpm2<0 or force<0 or voltage<=0:
            raise ValueError('转速平方、净推力和电压超出格式范围')
        groups[row['用途']].append((label,rpm2,force,voltage))
    train,validation=groups['拟合'],groups['验证']
    if len({r[1] for r in train if r[1]>0})<4 or len({r[1] for r in validation if r[1]>0})<2:
        raise ValueError('需至少四个正转速拟合工况和两个正转速独立验证工况')
    if {r[0] for r in train}&{r[0] for r in validation}:
        raise ValueError('拟合与验证批次须独立')
    lo,hi=min(r[1] for r in train),max(r[1] for r in train)
    if any(not lo<=r[1]<=hi for r in validation):
        raise ValueError('验证工况须在拟合转速平方范围内')
    k=sum(x*y for _,x,y,_ in train)/sum(x*x for _,x,_,_ in train)
    if k<=0:
        raise ValueError('拟合系数无效，核对推力单位和零点')
    errors=[k*x-y for _,x,y,_ in validation]
    voltage=[r[3] for r in train+validation]
    return {'机型配置标识':next(iter(identities)),'输入CSV_SHA256':hashlib.sha256(path.read_bytes()).hexdigest(),
            '模型':'T=kF × 所有旋翼转速平方之和','kF_牛每转速平方':k,
            '拟合转速平方区间_rpm²':[lo,hi],'观测电压区间_V':[min(voltage),max(voltage)],
            '拟合数':len(train),'验证数':len(validation),
            '验证RMSE_N':math.sqrt(sum(e*e for e in errors)/len(errors)),'验证最大绝对误差_N':max(abs(e) for e in errors),
            '限制':'仅估计该装机和观测工况下静态系数，不外推最大推力，不估计执行器延迟，也不写回飞控参数'}

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('csv',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    try:
        result=fit(args.csv)
        with args.output.open('x',encoding='utf-8') as f:
            json.dump(result,f,ensure_ascii=False,indent=2)
    except (ValueError,OSError,KeyError) as exc:
        parser.exit(2,str(exc)+'\n')

if __name__=='__main__':
    main()
