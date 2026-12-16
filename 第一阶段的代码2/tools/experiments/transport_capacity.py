"""Offline screening only. No aircraft commands or approval of real flight."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT.parent / "数据/05_其他实验"


def read(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def equilibrium(cfg, mass):
    """Static lower bound and symmetric, level, outward-spread reference."""
    base = cfg["统一基准"]
    geo = cfg["真实参数组"]["几何"]
    air = np.array(base["机重_千克"], float)
    g = float(base["重力"])
    angle = np.deg2rad(geo["名义绳索张开角_度"])
    radius = np.asarray(base["吊点_米"])[:, :2]
    ropes = np.asarray(base["绳长_米"])
    limits = np.asarray(base["单机预算_牛"])
    if not np.isclose(base["载荷质量_千克"], cfg["真实载荷质量_千克"]):
        raise ValueError("实际与基准质量不符")
    points = np.asarray(base["吊点_米"])
    if points.shape != (3,3) or not np.allclose(points[:,2],points[0,2]):
        raise ValueError("仅适用于等高吊点")
    if (not np.isfinite([mass, g, angle]).all() or mass <= 0 or g <= 0 or
            not 0 <= angle < np.pi/2 or air.shape != (3,) or
            radius.shape != (3, 2) or limits.shape != air.shape or ropes.shape != air.shape or
            not np.isfinite(np.r_[air, limits, ropes, radius.ravel()]).all() or
            np.any(np.r_[air, limits, ropes] <= 0) or
            not np.allclose(radius.sum(axis=0), 0) or
            not np.allclose(radius @ radius.T, (1.5*np.eye(3)-.5)*np.dot(radius[0],radius[0])) or
            np.linalg.norm(radius[0]) < 1e-6 or not np.allclose(ropes, ropes[0])):
        raise ValueError("仅接受等边对称、等长三绳和有限正值")
    z = mass*g/3
    thrust = np.hypot(air*g + z, z*np.tan(angle))
    r = np.linalg.norm(radius[0])
    return dict(悬吊总质量千克=mass,单绳静张力牛=z/np.cos(angle),
                每机静推力牛=thrust.tolist(),每机预算差额牛=(limits-thrust).tolist(),
                名义机距米=np.sqrt(3)*(r+ropes[0]*np.sin(angle)),
                同形张开机距上界米=np.sqrt(3)*(r+ropes[0]),
                仅竖直平衡每机平均需牛=(air.sum()+mass)*g/3,
                竖直总预算不足=bool((air.sum()+mass)*g > limits.sum()),
                等分斜绳超预算=bool(np.any(thrust > limits)))


def series(path, labels):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        header = next(csv.reader(stream))
        a = np.loadtxt(stream, delimiter=",", usecols=[header.index(x) for x in labels], ndmin=2)
    if len(a)<2 or not np.isfinite(a).all():
        raise ValueError(f"记录过短或缺少有效数据 {path}")
    return a


def measure(d):
    cfg = read(d/"初始参数与来源.json")
    stage = read(d/"阶段统一验收.json")
    result = read(d/"结果摘要.json")
    base = cfg["统一基准"]
    if not cfg["执行器模型"]["启用"] or cfg["真实参数组"]["构型"]["n"] != 3:
        raise ValueError("仅支持三机聚合执行器记录")
    limits = np.array(base["单机预算_牛"])
    ratios = np.array(cfg["研究实验配置"]["执行器"].get("可用推力比例",[1.]*3))
    if ratios.shape != (3,) or not np.all((ratios>0)&(ratios<=1)):
        raise ValueError("逐机折减比例无效")
    caps = limits*ratios
    if not np.allclose(caps, cfg["执行器模型"].get("逐机可用推力上限_牛",limits)):
        raise ValueError("折减参数与执行器快照不一致")
    a = series(d/"执行器请求与实际.csv", ["物理时间_秒"]+[
        f"无人机{i}{k}总推力_牛" for k in ("请求","限幅后","实际") for i in range(1,4)])
    b = series(d/"挂点测力反馈.csv", ["物理时间_秒"]+[
        f"吊点{i}仿真真值受力{x}_牛" for i in range(1,4) for x in "XYZ"])
    if (a.shape != b.shape or not np.allclose(a[:,0],b[:,0],rtol=0,atol=1e-6)
            or not np.allclose(np.diff(a[:,0]),cfg["控制周期_秒"],rtol=0,atol=1e-6)
            or not np.allclose(np.clip(a[:,1:4],0,caps),a[:,4:7],rtol=0,atol=1e-6)
            or np.any(a[:,7:] > caps+1e-6)):
        raise ValueError("时钟、限幅或实加推力核验失败")
    # Keep preflight telemetry (including waiting time) separate from task peaks.
    native = series(d/"原生物理状态.csv", ["任务时间_秒","物理时间_秒"])
    start = native[np.isclose(native[:,0],0.,atol=1e-7),1]
    if len(start)!=1 or not np.any(np.isclose(a[:,0],start[0],rtol=0,atol=1e-6)):
        raise ValueError("未能对齐运输起始时间")
    mask = a[:,0] >= start[0] - 1e-7
    a,b = a[mask],b[mask]
    forces = b[:,1:].reshape(-1,3,3)
    seed = cfg["随机种子"]
    wind = cfg["任务"]["环境"]["廊道扰动"]["随机阵风"]["种子"]
    rows = []
    for i in range(3):
        raw = a[:,1+i]
        peak = int(np.argmax(raw))
        rows.append(dict(记录=d.as_posix(),测量种子=seed,风种子=wind,机号=i+1,
            可用比例=ratios[i],上限牛=caps[i],请求峰值牛=raw[peak],任务时刻秒=a[peak,0]-start[0],
            实加峰值牛=max(a[:,7+i]),请求余量百分比=100*(1-raw[peak]/caps[i]),
            推力裁剪周期数=int(np.sum(abs(raw-a[:,4+i])>1e-8)),
            吊点合力峰值牛=max(np.linalg.norm(forces[:,i],axis=1)),
            吊点竖向峰值牛=max(forces[:,i,2]),控制周期数=len(a),
            末任务时刻秒=a[-1,0]-start[0],完整记录=stage["终点验收"]["记录覆盖完整任务"],
            位置峰值米=result["最大位置误差_米"],仿真通过=stage["通过"],
            未通过项="、".join(k for k,v in stage["各项"].items() if not v)))
    return cfg,rows


def plot_limits(folder, out):
    """Show measured simulation clipping for the selected trial only."""
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib import rc_context
    from matplotlib.font_manager import fontManager
    cfg=read(folder/"初始参数与来源.json")
    caps=cfg["执行器模型"]["逐机可用推力上限_牛"]
    native=series(folder/"原生物理状态.csv",["任务时间_秒","物理时间_秒"])
    zero=native[np.isclose(native[:,0],0.,atol=1e-7),1].item()
    x=series(folder/"执行器请求与实际.csv",["物理时间_秒"]+[
        f"无人机{i}{k}总推力_牛" for k in ("请求","实际") for i in range(1,4)])
    t=x[:,0]-zero
    clip=np.any(x[:,1:4]>np.asarray(caps)+1e-8,axis=1)
    if not clip.any():
        raise ValueError("所选记录未发生上限裁剪")
    span=(max(t.min(),t[clip].min()-2),min(t.max(),t[clip].max()+2))
    font=next((f for f in ["Microsoft YaHei","SimHei","Noto Sans CJK SC"] if any(k.name==f for k in fontManager.ttflist)),None)
    if not font:
        raise ValueError("绘图需要中文字体")
    with rc_context({"font.family":font,"axes.unicode_minus":False}):
        fig=Figure(figsize=(10,6.4),layout="constrained")
        FigureCanvasAgg(fig)
        axes=fig.subplots(3,1,sharex=True,sharey=True)
        for i,ax in enumerate(axes):
            ax.plot(t,x[:,i+1],c="#28669a",lw=1,label="控制器请求")
            ax.plot(t,x[:,i+4],c="#008479",lw=1.6,label="仿真实加推力")
            ax.axhline(caps[i],ls="--",color="#bc361b",lw=1.4,label="折减后上限")
            ax.fill_between(t,caps[i],x[:,i+1],where=x[:,i+1]>caps[i],color="#e45a35",alpha=.42)
            ax.set_ylabel(f"{i+1} 号机推力  (N)")
            ax.grid(axis="y",alpha=.2)
            ax.set_xlim(*span)
        axes[0].legend(loc="upper left",ncol=3,frameon=False)
        axes[-1].set_xlabel("任务时间（秒）  ·  放大首次至末次超限前后各 2 秒，纵轴局部放大")
        fig.suptitle(f"三机吊运  ·  {cfg['真实载荷质量_千克']:g} kg  |  红色区域表示推力请求超过仿真预算")
        fig.savefig(out/"推力超限.png",dpi=140)


def main():
    parser=argparse.ArgumentParser(description="三机研究代理离线核查，不作生产放行")
    parser.add_argument("folders", type=Path, nargs="+")
    parser.add_argument("--mass", type=float, default=600., help="假设单次总悬挂质量 kg")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--plot", type=Path, help="指定需放大查看限幅的记录目录")
    args=parser.parse_args()
    data=[]
    ref=None
    for d in args.folders:
        cfg,rows=measure(d)
        equilibrium(cfg,cfg["真实载荷质量_千克"])
        if ref is None:
            ref=cfg
        if cfg["统一基准"] != ref["统一基准"]:
            raise ValueError("机型或物理基准不一致，禁止混表")
        data.extend(rows)
        print(d.parent.name,cfg["随机种子"],round(max(x["请求峰值牛"] for x in rows),2),
              round(min(x["请求余量百分比"] for x in rows),3),
              sum(x["推力裁剪周期数"] for x in rows),rows[0]["位置峰值米"],rows[0]["未通过项"])
    summary={"研究平台":ref["真实参数组"]["构型"]["label"],
             "原任务":equilibrium(ref,ref["真实载荷质量_千克"]),
             "同构型质量对照":equilibrium(ref,args.mass),
             "边界":"质量对照只检查静力。未模拟塔材气动、吊索具或 FC200 真机。"}
    args.output.mkdir(parents=True,exist_ok=True)
    (args.output/"构型静力核查.json").write_text(json.dumps(summary,ensure_ascii=False,indent=2,allow_nan=False),encoding="utf8")
    with (args.output/"逐机动力核查.csv").open("w",encoding="utf-8-sig",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=list(data[0]))
        writer.writeheader()
        writer.writerows(data)
    if args.plot:
        if args.plot not in args.folders:
            raise ValueError("绘图输入须包含在本次核查中")
        plot_limits(args.plot,args.output)


if __name__ == "__main__":
    main()
