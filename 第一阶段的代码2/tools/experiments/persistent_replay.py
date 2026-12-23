"""Offline only. Freeze estimates and masks before loading the simulation truth."""
import csv
import hashlib
import json
from pathlib import Path
import numpy as np
from independent_trial import OUT,DATA,ROOT,groups
from persistent_bias import BiasConsensus


def table(p,name,cols=None):
    return np.loadtxt(p/(name+'.csv'),skiprows=1,delimiter=',',encoding='utf-8-sig',usecols=cols,ndmin=2)


def replay(d,accepted):
    algorithm=BiasConsensus(65.,.02)
    return np.array([algorithm.update(row[0],int(row[1]),*row[2:5],row[9],valid)
                    for row,valid in zip(d,accepted)])


def audit(p):
    d=table(p,'双侧动量')
    entry=table(p,'单绳重建')
    ix=np.rint(d[:,0]*100).astype(int)
    sample=entry[ix+4]
    assert np.allclose(sample[:,1],d[:,0],rtol=0.,atol=1e-7)
    accepted=sample[:,2]==d[:,1]
    assert np.allclose(sample[accepted,3],d[accepted,9])
    est,bias=replay(d,accepted).T
    assert np.array_equal(np.isfinite(est),accepted)
    for n in (1,40,41,110,160):
        np.testing.assert_allclose(est[:n],replay(d[:n],accepted[:n])[:,0],equal_nan=True)
    truth=table(p,'挂点测力反馈',range(10))
    np.testing.assert_allclose(truth[ix,0],d[:,0],atol=1e-7,rtol=0.)
    target=np.linalg.norm(truth[ix,4:7],axis=1)
    def score(y):
        return round(float(np.sqrt(np.mean((y[accepted]-target[accepted])**2))),6)
    result=dict(工况=p.parent.name,接纳帧数=int(accepted.sum()),修正启用帧数=int(np.sum(abs(est[accepted]-d[accepted,9])>1e-9)),
                E14张力RMSE_牛=score(d[:,9]),回放张力RMSE_牛=score(est),
                E14绝对峰值_牛=float(np.max(abs(d[accepted,9]-target[accepted]))),
                回放绝对峰值_牛=float(np.max(abs(est[accepted]-target[accepted]))))
    return result,[[p.parent.name,*line] for line in zip(d[:,0],accepted,target,sample[:,3],est,bias)]


def main():
    out=OUT/'持续偏差离线回放'
    out.mkdir(exist_ok=True)
    lines=[]
    rows=[]
    for g in groups:
        if g['版本']!=14 or not g['缺测']:continue
        p,=(DATA/g['名称']).glob('第*')
        result,data=audit(p)
        print(*list(result.values())[:5])
        rows.append(result)
        lines.extend(data)
    for name,header,values in [('配对结果',list(rows[0]),[row.values() for row in rows]),
                    ('逐帧记录',['工况','采样物理秒','接纳','真值_牛','E14_牛','回放_牛','估计偏差_牛'],lines)]:
        with (out/(name+'.csv')).open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.writer(f)
            w.writerow(header)
            w.writerows(values)
    sources=[ROOT/'src/control/persistent_bias.py',Path(__file__)]
    (out/'代码摘要.json').write_text(json.dumps({p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sources},indent=2))

if __name__=='__main__':main()
