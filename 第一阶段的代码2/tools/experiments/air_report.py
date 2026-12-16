"""Read saved experiments. Check dissipative work and align offline replay."""
import csv
import json
from pathlib import Path
import sys
import numpy as np
from matplotlib import rc_context
from matplotlib.figure import Figure
from matplotlib.backends.backend_agg import FigureCanvasAgg

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
import project_paths
from large_transport_replay import write_replay
from core_charts import columns


def evaluate(folder):
    def read(name):
        return json.loads((folder/name).read_text(encoding="utf8"))
    cfg=read("初始参数与来源.json")
    stage=read("阶段统一验收.json")
    run=read("结果摘要.json")
    case=folder.parent.name
    conf=cfg["研究实验配置"]
    spec=conf["全系统气动"]
    records=columns(folder/"分部气动.csv")
    samples=columns(folder/"中文采样数据.csv")
    t=records["任务时间_秒"]
    if not np.all(np.diff(t)>0):
        raise ValueError("气动记录时钟异常")
    idx=np.searchsorted(t,samples["任务时间_秒"])
    np.testing.assert_allclose(t[idx],samples["任务时间_秒"],rtol=0,atol=1e-7)
    names=["箱体","机体1","机体2","机体3","绳1","绳2","绳3"]
    def block(key,unit):
        return np.stack([np.column_stack([records[obj+key+a+unit][idx] for a in "XYZ"]) for obj in names],axis=1)
    wind=block("风速","_米每秒")
    vel=block("速度","_米每秒")
    force=block("气动力","_牛")
    if not np.isfinite(np.stack([wind,vel,force])).all():
        raise ValueError("气动数据非有限")
    loss=((vel-wind)*force).sum(axis=2)
    if np.max(loss)>1e-8:
        raise ValueError("气动力对相对运动做正功")
    if not spec["风廊风速倍率"] and not any(spec["背景风世界系_米每秒"]):
        np.testing.assert_equal(wind,0.)
    if not spec["风廊附加力矩"]:
        for a in "XYZ":
            np.testing.assert_equal(records["附加力矩"+a+"_牛米"],0.)
    f=np.linalg.norm(force,axis=2)
    v=np.linalg.norm(wind,axis=2)
    still=np.max(v,axis=1)<1e-10
    if not np.any(still):
        still_peak=[None]*3
    else:
        still_peak=[float(np.max(f[still,i:j])) for i,j in [(0,1),(1,4),(4,7)]]
    ref=np.column_stack([samples["载荷参考"+a+"_米"] for a in "XYZ"])
    pos=np.column_stack([samples["载荷实际"+a+"_米"] for a in "XYZ"])
    err=np.linalg.norm(pos-ref,axis=1)
    np.testing.assert_allclose(np.max(err),run["最大位置误差_米"],atol=1e-8)
    write_replay(folder)
    summary=dict(工况=case,风速倍率=spec["风廊风速倍率"],先验横风=conf.get("风区预瞄",{}).get("先验横风_米每秒"),
                 记录末秒=t[idx][-1],实遇最大局部风速=float(v.max()),峰值箱体阻力牛=f[:,0].max(),
                 峰值单机阻力牛=f[:,1:4].max(),峰值单绳阻力牛=f[:,4:].max(),
                 全部位无风时箱体峰值牛=still_peak[0],全部位无风时单机峰值牛=still_peak[1],全部位无风时单绳峰值牛=still_peak[2],
                 正相对功率样本=int((loss>1e-8).sum()),记录数=len(idx),最大误差米=err.max(),
                 位置RMSE米=run["位置RMSE_米"],倾角峰值度=run["载荷倾角峰值_度"],
                 推力裁剪次数=run["总推力裁剪次数"],验收=stage["通过"],
                 未通过项="、".join(k for k,v in stage["各项"].items() if not v),记录=folder.name)
    return summary,np.column_stack([t[idx],v[:,0],f[:,0],f[:,1:4].max(axis=1),f[:,4:].max(axis=1),err,ref]),cfg


def report(folders,out):
    out.mkdir(parents=True,exist_ok=True)
    rows=[]
    series={}
    same=None
    for d in folders:
        row,data,config=evaluate(d)
        key=d.parent.name
        if key in series:
            raise ValueError("单次汇总的工况名应唯一")
        rows.append(row)
        series[key]=data
        if "风区预瞄" in config["研究实验配置"]:
            ref=data[:,[0,6,7,8]]
            inputs=[config["统一基准"],config["随机种子"],config["任务"]["环境"]["廊道扰动"]["随机阵风"]]
            if same is not None:
                n=min(len(ref),len(same[0]))
                np.testing.assert_allclose(ref[:n],same[0][:n],rtol=0,atol=1e-7)
                if inputs!=same[1]:
                    raise ValueError("基准或随机种子不同")
            if same is None or len(ref)>len(same[0]):
                same=(ref,inputs)
        print(*list(row.values())[:10],row["最大误差米"],row["验收"],row["未通过项"])
    with (out/"分部气动核查.csv").open("w",encoding="utf-8-sig",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    with rc_context({"font.family":["Microsoft YaHei","DejaVu Sans"],"axes.unicode_minus":False}):
        fig=Figure(figsize=(11,8),layout="constrained")
        FigureCanvasAgg(fig)
        axes=fig.subplots(5,2,sharex="col")
        panels=[("静风",),("静风同预瞄","风廊","强风")]
        colors={"静风":"#006d77","静风同预瞄":"#738294","风廊":"#1963a8","强风":"#ba441e"}
        labels=["箱体处风速 (m/s)","箱体气动力 (N)","最大单机气动力 (N)","最大单绳气动力 (N)","跟踪误差 (m)"]
        for c,panel in enumerate(panels):
            for i,title in enumerate(labels):
                ax=axes[i,c]
                for key in panel:
                    if key not in series:
                        continue
                    data=series[key]
                    keep=(data[:,0]>=105)&(data[:,0]<=141) if c else slice(None)
                    ax.plot(data[keep,0],data[keep,i+1],color=colors[key],label=key,lw=1.45)
                if i==4:
                    ax.axhline(.5,color="#5f495b",ls="--",lw=.9)
                ax.set_ylim(bottom=0)
                if c==0:
                    ax.set_ylabel(title)
                ax.grid(alpha=.17)
            if c==0:
                axes[0,c].set_ylim(-.1,1)
            axes[0,c].legend(ncol=3,fontsize=9,frameon=False)
            axes[4,c].set_xlabel("任务时间 (s)")
        axes[0,0].set_title("静风基准  ·  全程  ·  控制器先验为零")
        axes[0,1].set_title("同一参考、同一横风先验  ·  放大 105 至 141 秒")
        fig.suptitle("三机山地仿真    |    气动力与箱体位置误差")
        fig.savefig(out/"阻力与跟踪.png",dpi=130)


if __name__=="__main__":
    report([Path(d) for d in sys.argv[2:]],Path(sys.argv[1]))
