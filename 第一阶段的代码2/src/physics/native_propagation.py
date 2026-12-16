"""Execute the frozen RotorTM cooperative propagation block with a thin clock adapter.

No equations or collision law are reimplemented. The upstream block lives inside
simulation_base.__init__; callbacks are bound per cable, grouped guard slots are
mapped back to physical IDs, and terminal-event states finish the requested span.
"""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import ast,contextlib,hashlib,io,textwrap,json,csv
from functools import lru_cache
from pathlib import Path
import numpy as np
import scipy
import scipy.integrate

@lru_cache(maxsize=1)
def native_block(path):
    source=Path(path).read_text(encoding='utf-8')
    start=source.index('                    ## first, we check for collision')
    stop=source.index('\n            end = time.time()',start)
    block=textwrap.dedent(source[start:stop]);tree=ast.parse(block)
    class Bind(ast.NodeTransformer):
        def visit_Lambda(self,node):
            class Index(ast.NodeTransformer):
                def visit_Name(self,n):
                    return ast.copy_location(ast.Name(id='_event_index',ctx=n.ctx),n) if n.id=='i' else n
            node.body=Index().visit(node.body)
            node.args.args.append(ast.arg(arg='_event_index'))
            node.args.defaults.append(ast.Name(id='i',ctx=ast.Load()))
            return node
        def visit_While(self,node):
            self.generic_visit(node)
            node.body.insert(0,ast.Expr(value=ast.Call(func=ast.Name(id='_collision_budget',ctx=ast.Load()),args=[],keywords=[])))
            return node
        def visit_Attribute(self,node):
            self.generic_visit(node)
            if node.attr=='hybrid_cooperative_rigidbody_pl_transportationEOM':
                return ast.copy_location(ast.Name(id='_consistent_rhs',ctx=ast.Load()),node)
            return node
        def visit_Call(self,node):
            self.generic_visit(node)
            if isinstance(node.func,ast.Attribute) and node.func.attr=='rigidbody_quad_inelastic_cable_collision':
                node.func=ast.Name(id='_native_collision',ctx=ast.Load())
            return node
    tree=ast.fix_missing_locations(Bind().visit(tree))
    return compile(tree,str(path)+'::native_cooperative_step','exec'),hashlib.sha256(block.encode()).hexdigest()

class NativePropagation:
    def __init__(self,model):
        import inspect,simulation_base as upstream
        self.model=model;self.upstream=upstream
        self.path=Path(inspect.getfile(type(model)))
        self.code,self.block_hash=native_block(str(self.path))
        self.time=0.;self.events=[];self.samples=[];self.calls=0;self.segments=0;self.last_solver=None

    def consistent_rhs(self,t,x):
        # Original payload solve does not read these cached accelerations, but
        # original UAV tension does. First call synchronizes the cache at this
        # exact state/input; second call returns the algebraically consistent RHS.
        if hasattr(self.model,'physical_payload_wrench'):
            from native_wrench import physical_to_native_wrench
            from types import SimpleNamespace
            target_force,target_torque=self.model.physical_payload_wrench
            self.model.ext_force,self.model.ext_torque=physical_to_native_wrench(SimpleNamespace(model=self.model,state=x),target_force,target_torque,air=getattr(self.model,'air_force',None))
        f=self.model.hybrid_cooperative_rigidbody_pl_transportationEOM
        f(t,x)
        dx=f(t,x)
        if getattr(self.model,'air_force',None) is not None:
            dx.reshape(-1,13)[1:,3:6]+=self.model.air_acceleration
        return dx

    def metadata(self):
        return {'积分器':'RotorTM原生协同推进段 / scipy.integrate.solve_ivp / RK23',
                '上游文件':str(self.path),'上游文件SHA256':hashlib.sha256(self.path.read_bytes()).hexdigest(),
                '原生推进段SHA256':self.block_hash,'相对容差':1e-3,'绝对容差':1e-6,
                '接口适配':['同状态双调用原生EOM同步载荷加速度缓存（未改原方程）','物理外力经耦合质量矩阵换算原生加速度注入字段，每次RHS随状态更新','逐索绑定事件闭包','松索优先的原生guard槽位映射为实际机号','事件末状态与剩余物理时间连续推进','有界事件/冲击循环与失败退出'],
                '原生复用':['协同EOM','cooperativeGuard','cooperative_check_inelastic','rigidbody_quad_inelastic_cable_collision','isslack_multi','istaut'],
                '限制':'原生绳松紧判据是几何阈值，不是严格张力互补求解；无地面接触、真实绳弹性或松绳恢复控制保证'}

    def classify(self,x):
        from rotor_tm_utils import utilslib
        m=self.model;n=m.nquad
        anchors=x[:3,None]+utilslib.QuatToRot(x[6:10])@m.pl_params.rho_vec_list
        robots=x[13*np.arange(1,n+1)+np.array([[0],[1],[2]])]
        return m.isslack_multi(anchors,robots,m.pl_params.cable_length)

    def step(self,t,dt,x):
        if not np.isfinite(t+dt) or dt<=0:raise ValueError('物理时间与步长必须有限且步长为正')
        if abs(t-self.time)>1e-9:raise ValueError('物理时间不连续，不允许跳过未积分区间')
        end=float(t+dt);current=float(t);x=x.copy();m=self.model
        m.cable_is_slack=self.classify(x).astype(float)
        # A previous event owns its mode until the next native event; avoid
        # reclassifying a newly taut/slack boundary using a different threshold.
        if hasattr(self,'last_mask') and np.array_equal(x,self.last_state):m.cable_is_slack=self.last_mask.copy()
        for segment in range(64):
            if current>=end-1e-13:break
            mask=m.cable_is_slack.copy();budget=[0]
            def collision_budget():
                budget[0]+=1
                if budget[0]>32:raise RuntimeError('原生重张紧冲击循环未收敛，停止保留')
            def collision(state,flags):
                result=m.rigidbody_quad_inelastic_cable_collision(state,flags)
                self.events.append({'物理时间_秒':current,'类型':'重张紧冲击','机号':[int(i+1) for i in np.flatnonzero(flags)],'原生速度重置':True})
                return result
            def guard(time,state,n,slack,rho,length,physical_id):
                order=np.r_[np.flatnonzero(slack==1),np.flatnonzero(slack==0)]
                slot=int(np.flatnonzero(order==physical_id)[0])
                return self.upstream.cooperativeGuard(time,state,n,slack,rho,length,slot)
            context={'self':m,'x':x,'t_span':(current,end),'np':np,'scipy':scipy,
                     'utilslib':self.upstream.utilslib,'cooperativeGuard':guard,
                     '_native_collision':collision,'_collision_budget':collision_budget,'_consistent_rhs':self.consistent_rhs}
            with contextlib.redirect_stdout(io.StringIO()):exec(self.code,context)
            sol=context['sol'];self.last_solver=sol;self.segments+=1
            if not sol.success:raise RuntimeError('RotorTM原生积分失败：'+str(sol.message))
            if sol.status==1:
                hits=[(float(ts[0]),i) for i,ts in enumerate(sol.t_events) if len(ts)]
                if not hits:raise RuntimeError('原生积分报告事件但无事件状态')
                when=min(z[0] for z in hits)
                ids=[i for tm,i in hits if abs(tm-when)<1e-10]
                x=sol.y_events[ids[0]][0].copy()
                m.cable_is_slack=mask.copy()
                for i in ids:m.cable_is_slack[i]=1.-mask[i]
                self.events.append({'物理时间_秒':when,'类型':'松紧事件','机号':[i+1 for i in ids],
                                    '切换前松索':mask.tolist(),'切换后松索':m.cable_is_slack.tolist()})
                if when<current-1e-12:raise RuntimeError('原生事件时间倒退')
                current=when
            else:
                if abs(sol.t[-1]-end)>1e-10:raise RuntimeError('原生积分未到指定末时刻')
                x=sol.y[:,-1].copy();current=end
            if not np.isfinite(x).all():raise RuntimeError('原生积分出现非有限状态')
        else:raise RuntimeError('原生事件切换次数过多，停止而不虚假推进时间')
        self.time=end;self.calls+=1;self.last_mask=m.cable_is_slack.copy();self.last_state=x.copy()
        return x

    def geometry_error(self,x):
        from rotor_tm_utils import utilslib
        m=self.model
        anchors=x[:3,None]+utilslib.QuatToRot(x[6:10])@m.pl_params.rho_vec_list
        robots=x[13*np.arange(1,m.nquad+1)+np.array([[0],[1],[2]])]
        difference=np.linalg.norm(robots-anchors,axis=0)-m.pl_params.cable_length
        # A shorter slack rope is physically allowed; stretch is not.
        error=np.where(m.cable_is_slack,difference.clip(min=0),abs(difference))
        return float(max(error))

    def sample(self,task_time,x):
        m=self.model
        self.samples.append([float(task_time),self.time,*x,*m.cable_is_slack,*m.uav_F,*np.asarray(m.uav_M).T.ravel()])

    def write(self,folder):
        folder=Path(folder);n=self.model.nquad
        (folder/'原生物理推进记录.json').write_text(json.dumps({**self.metadata(),'累计推进时间_秒':self.time,'控制区间数':self.calls,'原生求解段数':self.segments,'事件':self.events},ensure_ascii=False,indent=2),encoding='utf-8')
        with (folder/'原生物理状态.csv').open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.writer(f);w.writerow(['任务时间_秒','物理时间_秒']+['原版状态向量第%d项'%i for i in range(13*(n+1))]+['无人机%d绳索松弛'%(i+1) for i in range(n)]+['无人机%d实际总推力_牛'%(i+1) for i in range(n)]+['无人机%d实际总力矩%s_牛米'%(i+1,a) for i in range(n) for a in 'XYZ']);w.writerows(self.samples)
