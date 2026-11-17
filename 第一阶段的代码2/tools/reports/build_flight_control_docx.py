from pathlib import Path
import json,re,math
from docx import Document
from docx.shared import Inches,Pt,RGBColor
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from PIL import Image

R=Path('F:/空中合力/Git工作副本');O=R/'报告/飞控实现与逐图分析_20261111'
D=json.loads((O/'报告证据与数值.json').read_text(encoding='utf-8'));cases=D['案例'];main=cases['主实验理想两圈'];cfg=main['参数'];result=main['结果']
doc=Document();section=doc.sections[0];section.page_width=Inches(8.5);section.page_height=Inches(11)
section.top_margin=section.bottom_margin=Inches(.75);section.left_margin=section.right_margin=Inches(.8)
section.header_distance=section.footer_distance=Inches(.32)
for sty in ['Normal','Title','Subtitle','Heading 1','Heading 2','Heading 3','Caption']:
    s=doc.styles[sty];s.font.name='SimSun';s._element.get_or_add_rPr().rFonts.set(qn('w:eastAsia'),'宋体');s.font.color.rgb=RGBColor(0,0,0)
doc.styles['Normal'].font.size=Pt(11)
doc.styles['Normal'].paragraph_format.line_spacing=1.25;doc.styles['Normal'].paragraph_format.space_after=Pt(6)
doc.styles['Title'].font.size=Pt(23)
for sty,size in [('Heading 1',17),('Heading 2',13),('Heading 3',11.5)]:
    doc.styles[sty].font.size=Pt(size);doc.styles[sty].font.bold=True;doc.styles[sty].paragraph_format.keep_with_next=True
    doc.styles[sty].paragraph_format.space_before=Pt(12);doc.styles[sty].paragraph_format.space_after=Pt(6)
doc.styles['Caption'].font.size=Pt(9.5)
header=section.header.paragraphs[0];header.text='空中合力  飞控实现与逐图分析';header.style='Caption'
footer=section.footer.paragraphs[0];footer.alignment=WD_ALIGN_PARAGRAPH.CENTER
run=footer.add_run();field=OxmlElement('w:fldSimple');field.set(qn('w:instr'),'PAGE');run._r.addnext(field)
tex=[];blocks=[];equation_number=0
def esc(s):
    for a,b in [ ('\\',r'\textbackslash{}'),('&',r'\&'),('%',r'\%'),('$',r'\$'),('#',r'\#'),('_',r'\_')]:s=s.replace(a,b)
    return s
def h(s,level=1):doc.add_heading(s,level);tex.append('\\'+('section' if level==1 else 'subsection')+'{'+esc(s)+'}');blocks.append(s)
def p(s,bold=False):
    para=doc.add_paragraph();para.add_run(s).bold=bold;tex.append(esc(s)+'\n');blocks.append(s);return para
def eq(native,latex):
    global equation_number
    equation_number+=1
    para=doc.add_paragraph();para.alignment=WD_ALIGN_PARAGRAPH.CENTER
    picture=O/'公式'/('eq-%02d.png'%equation_number)
    pixels=Image.open(picture).size[0]
    para.add_run().add_picture(str(picture),width=Inches(min(6.15,pixels/330*1.02)))
    para.add_run('  ('+str(equation_number)+')').font.size=Pt(9)
    para.paragraph_format.space_after=Pt(7)
    tex.append('\\begin{equation}\n'+latex+'\n\\end{equation}');blocks.append(native)
def table(headers,rows,widths=None):
    t=doc.add_table(rows=1,cols=len(headers));t.autofit=False
    for c,s in zip(t.rows[0].cells,headers):c.text=str(s)
    for row in rows:
        for c,s in zip(t.add_row().cells,row):c.text=str(s)
    for i,row in enumerate(t.rows):
        for j,c in enumerate(row.cells):
            if widths:c.width=Inches(widths[j])
            tcpr=c._tc.get_or_add_tcPr();borders=OxmlElement('w:tcBorders')
            for edge in ['top','left','bottom','right']:
                e=OxmlElement('w:'+edge);e.set(qn('w:val'),'single');e.set(qn('w:sz'),'4');e.set(qn('w:color'),'D9D9D9');borders.append(e)
            tcpr.append(borders)
            if i==0:
                shade=OxmlElement('w:shd');shade.set(qn('w:fill'),'EAF0F6');tcpr.append(shade)
            for para in c.paragraphs:
                para.paragraph_format.space_after=Pt(4);para.paragraph_format.space_before=Pt(4);para.paragraph_format.line_spacing=1.15
                for run in para.runs:run.font.size=Pt(9);run.bold=i==0
        props=row._tr.get_or_add_trPr();keep=OxmlElement('w:cantSplit');props.append(keep)
    repeat=OxmlElement('w:tblHeader');t.rows[0]._tr.get_or_add_trPr().append(repeat)
    for cell in t.rows[0].cells:
        for para in cell.paragraphs:para.paragraph_format.keep_with_next=True
    tex.append('\\begin{longtable}{'+('p{'+str(round(15/len(headers),2))+'cm}')*len(headers)+'}\n'+ ' & '.join(esc(str(x)) for x in headers)+r'\\\hline'+'\n'+'\n'.join(' & '.join(esc(str(x)) for x in row)+r'\\' for row in rows)+'\n\\end{longtable}')
    doc.add_paragraph().paragraph_format.space_after=Pt(0)
def page():doc.add_page_break();tex.append('\\clearpage')

title='三机协同吊运飞控实现与逐图分析报告'
doc.add_paragraph(title,'Title');p('基于当前RotorTM工程的代码核查与已有实验记录',True)
p('编写日期  2026年11月11日\n报告对象  第一阶段的代码2\n主要图例  2026年11月10日11时36分13秒理想两圈实验')
p('当前系统采用载荷与绳索耦合NMPC、快速单机轨迹跟踪、原版几何姿态控制和扰动增广补偿。本文解释每个模块实际计算什么、如何连接、参数从哪里来，并结合整体轨迹及三架无人机独立数据图逐图分析。所有数值来自已有记录，本次没有重跑运输或修改飞控性能。')
p('阅读结论：理想两圈与一组未知增重实验已得到可复查结果；噪声与40毫秒时延仍有求解失败。无人机为有明确来源的代理参数集，尚非完整实机标定；当前同步仿真不等于硬实时部署或真机精度。',True)
h('阅读顺序',2)
p('第1至3章说明对象、坐标和闭环；第4至8章详细说明NMPC、执行接口与补偿；第9章说明实验和指标；第10章逐图分析；第11至13章补充单机误差、边界、下一步和复查入口。')
page()
h('1 研究对象和当前版本')
p('研究任务是三架四旋翼通过三根绳索共同运输一个刚性箱体，使载荷沿参考轨迹运动并稳定保持姿态。当前从空中悬停开始，用户点击开始运输后执行两圈八字，返回初始质心位置并保持5秒。地面挂载、离地接触和着陆不在当前代码2闭环范围。')
table(['对象','当前数值','依据与边界'],[
('无人机','3架，每架0.6 kg，最大总推力20 N','质量与总能力参考Sun等科研平台；20 N不是持续额定能力'),
('无人机惯量','diag(0.003168,0.003168,0.005952) kg·m²','原版Hummingbird惯量乘0.6/0.5，固定几何同比质量假设'),
('机臂与旋翼','机臂0.17 m，4桨','上游代理，未核验完整旋翼包络'),
('箱体','0.6×0.5×0.3 m，标称1.4 kg','本项目均匀刚体设计，不是论文原物品CAD'),
('箱体惯量','diag(0.0396667,0.0525,0.0711667) kg·m²','均匀长方体惯量，配重变化用平行轴定理'),
('绳索','3根，各1 m','原生无质量不可伸长模型，含松紧/冲击机制；不是弹性绳材')],[1.0,2.2,3.5])
p('research600是工程内部配置名，不是商品型号。0.6 kg与20 N参考改装Agilicious科研平台；惯量、机臂、网格及部分旋翼参数来自Hummingbird代理。旧旋翼系数与7500 rpm反算四桨约12.49 N，因此当前20 N通过独立总能力接口使用，不能称逐电机参数已统一。[1][2]')
p('当前主图使用11月10日的理想两圈改进版记录，早于初始状态不等式口径的后续修正；最终代码另有理想单圈回归。两者必须区分。本次11月11日只改善绘图和报告，没有生成新飞行结果。')
h('2 坐标和吊点的实际定义')
p('世界系为右手系，Z向上，重力沿负Z。原点为载荷初始质心；初始箱体长边沿X，宽边沿Y，高度沿Z。初始时正X朝1号吊点水平投影所在侧；正Y从3号吊点侧指向2号吊点侧。坐标没有绑定地理东、北，建立后不随箱体转动。')
table(['编号','吊点相对质心 XYZ 米','初始无人机 XYZ 米'],[('1','(0.20785,0,0.15)','(0.20785,0,1.15)'),('2','(−0.10392,0.18,0.15)','(−0.10392,0.18,1.15)'),('3','(−0.10392,−0.18,0.15)','(−0.10392,−0.18,1.15)')],[.55,3.0,3.15])
p('吊点构成边长约0.36 m的近似等边三角形，标称质心投影位于其中心附近，便于静力平衡和对称基线。0.18 m为几何设定，并非由载荷重量或实物承载试验求得；0.20785和0.10392来自等边关系。吊点强度、实际安装和桨盘干涉仍未完成校核。')
eq('aᵢ=p+Rρᵢ， ξᵢ=(aᵢ−xᵢ)/Lᵢ， xᵢ=p+Rρᵢ−Lᵢξᵢ',r'a_i=p+R\rho_i,\quad \xi_i=\frac{a_i-x_i}{L_i},\quad x_i=p+R\rho_i-L_i\xi_i')
p('这里p是载荷质心，R把载荷机体系向量转到世界系，ρ是固定吊点坐标，xᵢ是无人机质心。控制器绳向ξ从无人机指向载荷，静悬停约为(0,0,−1)；分析图使用相反的向上端点连线计算绳角。世界Z=0只是空中计算原点，不表示地面。')
h('3 原生对象和飞控的分工')
p('真实对象调用冻结RotorTM的hybrid_cooperative_rigidbody_pl_transportationEOM，实际推进沿原生solve_ivp/RK23路径。载荷与3架无人机各13个位置、速度、四元数、角速度分量，共52个数值状态。外部封装修正事件绑定、事件后剩余时间和导数缓存一致性，没有把真实状态设为参考。')
eq('mₗp̈=−mₗge₃−ΣᵢTᵢξᵢ， mᵢẍᵢ=fᵢ−mᵢge₃+Tᵢξᵢ',r'm_l\ddot p=-m_lge_3-\sum_i T_i\xi_i,\quad m_i\ddot x_i=f_i-m_ige_3+T_i\xi_i')
eq('Jω̇+ω×Jω=Σᵢρᵢ×Rᵀ(−Tᵢξᵢ)',r'J\dot\omega+\omega\times J\omega=\sum_i\rho_i\times R^T(-T_i\xi_i)')
p('上述方程用于解释张紧阶段受力方向。实际原生对象还处理松紧和冲击；预测器则以张紧条件为主。绳只能拉不能推。当前成功工况事件数为零，只验证了张紧运输，不能据模块存在就称松绳恢复控制已验证。[1]')
table(['模块','输入','输出'],[('任务参考','时间、轨迹幅值、圈数和限制','载荷位置、速度、加速度、jerk'),('NMPC','估计状态、参考、名义参数、估计扰动力','未来三机世界合力与状态计划'),('单机快速跟踪','计划插值参考与各机反馈','修正后的请求合力'),('几何姿态控制','期望合力方向、实际姿态和角速度','总推力与机体系力矩'),('原生对象','三机总推力与力矩','实际载荷和无人机运动'),('分析模块','保存的状态、参考、指令','表格、图和统计，不反馈改写真值')],[1.15,2.65,2.9])
p('标称理想模式将仿真状态作为反馈，不额外加入噪声时延；噪声工况才走指定的误差与估计通道。当前没有真实吊点力传感器接入。预测张力、推力指令和扰动力估计属于不同变量，不能相互冒充。')
h('4 耦合NMPC的预测模型')
h('4.1 状态与控制量',2)
eq('x=[pᵀ vᵀ qᵀ ωᵀ ξ₁ᵀ ξ̇₁ᵀ ξ₂ᵀ ξ̇₂ᵀ ξ₃ᵀ ξ̇₃ᵀ]ᵀ',r'x=[p^T,v^T,q^T,\omega^T,\xi_1^T,\dot\xi_1^T,\xi_2^T,\dot\xi_2^T,\xi_3^T,\dot\xi_3^T]^T')
eq('u=[f₁ᵀ f₂ᵀ f₃ᵀ]ᵀ， x∈ℝ³¹， u∈ℝ⁹',r'u=[f_1^T,f_2^T,f_3^T]^T,\quad x\in\mathbb{R}^{31},\quad u\in\mathbb{R}^9')
p('四元数和绳向满足单位长度约束，因此31是参数分量数，不是31个独立自由度。每个fᵢ是无人机请求世界总推力向量，不是绳拉力。预测器假设姿态能理想跟踪该方向，真实对象仍计算姿态动态；这是模型简化和实际执行差异的重要来源。')
h('4.2 从绳索约束到张力',2)
p('固定长度张紧绳的几何关系求导可得到无人机加速度。令a_g=p̈+ge₃，ω为载荷机体系角速度，α=ω̇，帽算子表示叉乘矩阵。单位绳向还满足ξᵀξ̇=0和ξᵀξ̈=−‖ξ̇‖²。将无人机受力方程沿绳向投影即可消去绳向横向加速度，得到预测张力。')
eq('ẍᵢ+ge₃=a_g+R(α̂+ω̂²)ρᵢ−Lᵢξ̈ᵢ',r'\ddot x_i+ge_3=a_g+R(\widehat\alpha+\widehat\omega^2)\rho_i-L_i\ddot\xi_i')
eq('Tᵢ=mᵢ[Lᵢ‖ξ̇ᵢ‖²+ξᵢᵀa_attach,ᵢ]−ξᵢᵀfᵢ',r'T_i=m_i\left(L_i\|\dot\xi_i\|^2+\xi_i^Ta_{\mathrm{attach},i}\right)-\xi_i^Tf_i')
p('a_attach,ᵢ=a_g+R(α̂+ω̂²)ρᵢ。实现中用‖ξ×ξ̇‖²表达切向速度平方，在单位且切向约束成立时等价。由此可见某机出力会通过同一载荷的加速度与角加速度影响所有绳索，不能把三架飞机作为完全独立系统。')
h('4.3 耦合质量矩阵的求解',2)
p('令Pᵢ=ξᵢξᵢᵀ、Hᵢ=ρ̂ᵢ；将各根张力代回载荷平动和转动方程，整理成六维加速度耦合块。下列记号与coupled_prediction.py相同，F、M是整理后的广义力项，不能直接误认为总推力和实测力矩。')
eq('M_L=mₗI+ΣmᵢPᵢ， C=ΣmᵢHᵢRᵀPᵢ， D=−Cᵀ',r'M_L=m_lI+\sum_i m_iP_i,\quad C=\sum_i m_iH_iR^TP_i,\quad D=-C^T')
eq('E=ΣmᵢHᵢRᵀPᵢRHᵢ， M_La_g−Dα=F',r'E=\sum_i m_iH_iR^TP_iRH_i,\quad M_La_g-D\alpha=F')
eq('Ca_g+(J−E)α=M−ω×Jω',r'Ca_g+(J-E)\alpha=M-\omega\times J\omega')
p('先从平动块得到a_g=M_L⁻¹(F+Dα)，再代入转动块，使用Schur补只求三个维度的逆；这个消元与原耦合方程等价，没有用独立质点替代真实载荷模型。')
eq('α=(J+CM_L⁻¹D−E)⁻¹(M−CM_L⁻¹F−ω×Jω)',r'\alpha=(J+CM_L^{-1}D-E)^{-1}(M-CM_L^{-1}F-\omega\times J\omega)')
eq('a_g=M_L⁻¹(F+Dα)， p̈=a_g−ge₃',r'a_g=M_L^{-1}(F+D\alpha),\quad \ddot p=a_g-ge_3')
p('F中包含投影推力、绳向运动项、吊点转动项以及估计广义扰动力d̂；M按吊点力臂组成。d̂加入载荷合力，再通过相同矩阵求加速度，而不是直接把载荷位置往目标修正。')
h('4.4 离散预测与实际积分的区别',2)
p('每次优化预测未来1秒，5个0.2秒输入区间，包含6个状态节点。预测模型用RK4离散，随后归一化预测四元数和绳向，并投影绳向导数到切平面；这只作用于优化器内部状态。真实对象仍使用原生RK23，不把回投影后的预测状态写入真实对象。')
eq('xₖ₊₁=F_h(xₖ,uₖ,d̂)， h=0.2 s， N=5',r'x_{k+1}=F_h(x_k,u_k,\hat d),\quad h=0.2\;\mathrm{s},\quad N=5')
p('NMPC的基本思想与合作吊运预测控制研究相符，但本项目31维预测、时域、权重、几何执行和观测器为当前实现，不能称完整复现Li与Loianno的轻量参数化方案或其全部实机结果。[3]')
h('5 优化目标和约束')
h('5.1 当前实际代价',2)
p('每个预测节点惩罚位置、速度、载荷姿态、角速度、绳向和绳向变化。位置和速度的末端节点权重乘4，其余节点权重保持不变。姿态项直接惩罚单位期望姿态下四元数的向量部分，不是完整SO(3)对数距离。')
eq('ℓₓ=200‖p−pᵣ‖²+20‖v−vᵣ‖²+20‖qᵥ‖²+‖ω‖²',r'\ell_x=200\|p-p_r\|^2+20\|v-v_r\|^2+20\|q_v\|^2+\|\omega\|^2')
eq('ℓξ=Σ[0.5‖ξᵢ−ξᵣ‖²+0.05‖ξ̇ᵢ‖²]',r'\ell_\xi=\sum_i\left(0.5\|\xi_i-\xi_r\|^2+0.05\|\dot\xi_i\|^2\right)')
eq('ℓᵤ=0.02Σ‖fᵢ−fᵣ,ᵢ‖²+‖uₖ−uₖ₋₁‖²',r'\ell_u=0.02\sum_i\|f_i-f_{r,i}\|^2+\|u_k-u_{k-1}\|^2')
p('ξᵣ=−(aᵣ+ge₃)/‖aᵣ+ge₃‖，是期望加速合力对应的向下绳向。各机前馈合力fᵣ,ᵢ按名义静力分担及参考加速度构造。权重体现当前取舍，并非已有文献证明的唯一最优值；单纯加大位置权重可能增加输入或可行性压力。')
h('5.2 约束怎样落到代码',2)
table(['约束','实际设置','不应扩大的含义'],[('请求合力','‖fᵢ‖≤20 N，fᵢz≥0.1 N','总量预测，不是每个电机已可实现'),('力方向','fᵢx²+fᵢy²≤3fᵢz²','合力锥半角60°，不是实际机体全程严格限制'),('绳索','Tᵢ≥0.05 N','预测张紧要求，非传感器实测'),('载荷倾角','R₃₃≥cos20°','未来节点姿态，不覆盖所有节点间行为'),('机间距','中心距离≥0.35 m','未来节点中心约束，不是完整旋翼/绳索碰撞'),('出力变化','‖Δfᵢ‖≤2h=0.4 N','相邻规划节点变化，后级修正不自动受同一约束')],[1.0,2.45,3.25])
p('当前实测初始状态由反馈固定。对其位置/姿态越界单独检查，不再同时施加互相矛盾的“初值等式＋已违背的不等式”；未来节点仍保留原限制。噪声条件下未来可行性仍可能失败，这项改动不构成完善恢复策略。')
h('5.3 求解和滚动更新',2)
p('CasADi构建非线性优化，IPOPT最多80次迭代，tol=10⁻⁶，acceptable_tol=10⁻⁵；解后独立检查有限值和原尺度约束越界≤10⁻⁴。该残差混合不同约束的原单位，不能把10⁻⁴统一理解为位置精度。')
p('当前配置启用符号展开、关闭JIT。曲率近似字段名为gauss-newton，实际给出目标函数Hessian并略去非线性约束曲率，不是精确Lagrangian Hessian。滚动热启动移位上次输入，从新反馈状态重新积分生成初始轨迹，并复用上次约束乘子作近似对偶初值。IPOPT是局部非线性求解，不能据此声称找到了全局最优算法。[5]')
p('每0.2秒取得新状态重新优化，只执行当前计划的一段。优化失败时现有离线验证停止并保留失败现场；尚未完成一般情况下安全恢复或稳定保持的保证。')
h('6 从NMPC计划到单机飞控')
h('6.1 快速插值和位置速度修正',2)
p('规划节点之间采用三次Hermite插值，利用两端位置和速度同时构造连续参考。令s为当前区间内归一化时间，h为规划步长；插值速度为下式对时间的解析导数，而不是对实际位置做数值差分。')
eq('pᵣ(s)=(2s³−3s²+1)p₀+(s³−2s²+s)hv₀',r'p_r(s)=(2s^3-3s^2+1)p_0+(s^3-2s^2+s)hv_0')
eq('　　　 +(−2s³+3s²)p₁+(s³−s²)hv₁',r'\phantom{p_r(s)=}+(-2s^3+3s^2)p_1+(s^3-s^2)hv_1')
eq('f_req,ᵢ=f_plan,ᵢ+mᵢ[Kp(pᵣ,ᵢ−xᵢ)+Kd(vᵣ,ᵢ−vᵢ)]',r'f_{\mathrm{req},i}=f_{\mathrm{plan},i}+m_i[K_p(p_{r,i}-x_i)+K_d(v_{r,i}-v_i)]')
p('当前Kp=diag(7.1,7.1,11.9)，Kd=diag(2.4,2.4,6.7)。这些增益直接参与当前快速位置速度跟踪，不是NMPC权重。该修正应对理想方向预测与真实机体动态之间的差异；但修正后请求不保证仍满足NMPC的全部预测限制。')
h('6.2 合力怎样变成姿态和标量推力',2)
eq('b₃d=f_req/‖f_req‖， b₁d=(e₂×b₃d)/‖e₂×b₃d‖',r'b_{3d}=\frac{f_{\rm req}}{\|f_{\rm req}\|},\quad b_{1d}=\frac{e_2\times b_{3d}}{\|e_2\times b_{3d}\|}')
eq('R_d=[b₁d, b₃d×b₁d, b₃d]， F=f_reqᵀRe₃',r'R_d=[b_{1d},b_{3d}\times b_{1d},b_{3d}],\quad F=f_{\rm req}^TR e_3')
p('期望机体竖轴对准请求合力方向，机头方向通过固定世界Y轴构造，不是自动对准八字切线。标量推力由请求力投影到当前真实机体竖轴，随后裁剪到0～20 N。当前期望角速度设置为零，未实现完整期望角速度/角加速度前馈；不能把它写成全量精确姿态前馈控制。')
h('6.3 原版几何姿态控制律',2)
eq('e_R=½(R_dᵀR−RᵀR_d)∨， e_ω=ω−RᵀR_dω_d',r'e_R=\frac{1}{2}(R_d^TR-R^TR_d)^\vee,\quad e_\omega=\omega-R^TR_d\omega_d')
eq('M=ω×Jω−K_R e_R−K_ω e_ω',r'M=\omega\times J\omega-K_Re_R-K_\omega e_\omega')
p('K_R即读入的Kpe=diag(1.8,1.8,1.2)，K_ω即Kde=diag(0.156,0.156,0.12)。叉乘项补偿刚体陀螺耦合，姿态误差和角速度误差反馈提供纠偏和阻尼；计算在旋转矩阵上进行，图中欧拉角只是展示。[4]')
p('真实执行接口为总推力加机体系力矩，未建立逐桨转速分配、电机动态和完整力矩上限。当前代码可以请求一组力矩，不代表某款实际电机一定能实现。配置中的omg、最小转速、max_angle和某些旧积分参数也不能仅因存在就认定当前分支使用。')
h('7 扰动观测与补偿')
p('控制器的质量、惯量与吊点来自名义配置，真实对象可使用不同配置。观测器不读取真实增重量，只用运动反馈、上一控制周期实际下发的标量推力和反馈姿态，重建名义模型输入。当前对象没有电机动态，因此指令可用于这一接口；实机需要可信的执行器模型或反馈。')
eq('a_meas,ₖ=(vₖ−vₖ₋₁)/Δt， eₐ=a_meas−a_model(d̂ₖ₋₁)',r'a_{\rm meas,k}=\frac{v_k-v_{k-1}}{\Delta t},\quad e_a=a_{\rm meas}-a_{\rm model}(\hat d_{k-1})')
eq('G=∂a_model/∂d， β=1−exp(−Δt/τ)， τ=1 s',r'G=\frac{\partial a_{\rm model}}{\partial d},\quad \beta=1-\exp(-\Delta t/\tau),\quad\tau=1\;\mathrm{s}')
eq('d̂ₖ=clip(d̂ₖ₋₁+βG⁻¹eₐ, −3 N, +3 N)',r'\hat d_k=\mathrm{clip}(\hat d_{k-1}+\beta G^{-1}e_a,-3\,\mathrm{N},3\,\mathrm{N})')
p('clip按XYZ各轴限幅。模型加速度已经包含前次估计，因此创新用于进一步修正，不是每步重复累加全部未知重量。估计值作为预测器的三维常值广义力参数，在一个预测窗口内保持不变；预测状态仍是31维。')
p('未知增重工况真实质量1.61 kg、控制器仍用1.4 kg，真实惯量也随质量同比增15%。末段估计Z广义力约−2.0601 N，与离线计算的额外重力相符；它估计的是总模型失配，不是直接测出0.21 kg或真实风。')
p('这属于文献支持的扰动增广思路，但未实现完整稳态目标优化，也未证明所需可观测性、递归可行性和一般稳定条件。因此不能宣称任意扰动下严格零静差。[6] 有可靠质量数据时应当输入控制器，补偿只处理剩余误差。')
h('8 八字参考和时间基准')
eq('pᵣ(θ)=[2.5sinθ, 2sin2θ, 0]ᵀ， 0≤θ≤4π',r'p_r(\theta)=[2.5\sin\theta,2\sin2\theta,0]^T,\quad0\leq\theta\leq4\pi')
eq('θ=4πS(t/T)， S(u)=10u³−15u⁴+6u⁵',r'\theta=4\pi S(t/T),\quad S(u)=10u^3-15u^4+6u^5')
p('从中心静止出发，随后沿正X、正Y方向离开，初始运动切线相对正X约58°；俯视右叶顺时针、左叶逆时针。完成两圈回到中心，期望载荷姿态始终为单位旋转。')
p('参考上限为速度1 m/s、加速度0.5 m/s²、jerk0.25 m/s³。总时长取三项连续保守界要求的最大值，当前运动约111.1415秒，终点保持5秒，总任务约116.1415秒；预热另计。这不是恒速，也不是最短时间规划。参考限速不直接保证实际运动绝不超限，五次相位首尾速度加速度为零但jerk与保持段不保证连续。')
table(['时间环节','当前物理时间间隔','解释'],[('外部物理推进','0.005 s','原生RK23内部可自适应细分'),('快速跟踪与姿态','0.01 s','按同步仿真物理时间调度'),('NMPC','0.2 s','每次优化未来1秒'),('主要状态CSV','通常0.05 s','只能观察记录带宽内变化')],[1.35,1.6,3.75])
p('求解时同步物理时间等待，离线结果可以正确反映模型闭环，但不是姿态环在墙钟独立100 Hz运行。不能拿可视化播放快慢推断速度，也不能把求解低于0.2秒直接称硬实时通过。')
h('9 实验结果与评价方法')
eq('e=p−pᵣ， RMSE=√[(1/N)Σₖ‖eₖ‖²]',r'e=p-p_r,\quad\mathrm{RMSE}=\sqrt{\frac{1}{N}\sum_k\|e_k\|^2}')
p('这里RMSE按记录样本计算，与时间加权统计名称应区分。最大误差定位最差瞬间，末点误差仅看最后一次采样，末3秒最大值检验持续保持。误差偏正某轴不固定等于超前，必须结合该时刻速度方向。')
rows=[]
for label in ['改进前理想两圈','主实验理想两圈','改进前未知增重','改进后未知增重','噪声时延初次','噪声时延修正后','最终理想单圈']:
    if label not in cases:continue
    r=cases[label]['结果'];a=cases[label]['验收'] or {};rm=r.get('位置RMSE_米');end=r.get('末段位置误差_米')
    rows.append((label,'%.4f'%(1000*rm) if rm is not None else '缺记录','%.4g'%(1000*end) if end is not None else '缺记录','失败片段' if r.get('异常') else ('终点条件通过' if a.get('终点条件通过') else '未记录验收')))
table(['案例','位置RMSE 毫米','末点误差 毫米','状态'],rows,[2.25,1.25,1.35,1.85])
p('两圈理想改进组位置RMSE约0.725 mm，略高于改进前约0.672 mm；未知增重单圈RMSE从约91.213 mm降到3.768 mm，终点从91.311 mm降到0.323 mm。不能说所有指标都改善，也不能将理想仿真末点数值当成硬件亚毫米能力。')
p('本轮同时加入扰动补偿和热启动，现有对照说明整体改进有效。补偿减小静差具有机制依据，但要严格区分模块贡献，还需补偿开关×热启动开关的四组消融；不能将整体差异严格归因于单一模块。')
timing=[]
for label in ['改进前理想两圈','主实验理想两圈','改进后未知增重','最终理想单圈']:
    rr=cases.get(label,{}).get('NMPC统计') or {};tt=rr.get('分阶段求解耗时') or {}
    if tt:timing.append((label,'%.4f'%tt['运输中位数_秒'],'%.4f'%tt['运输最大_秒'],tt['运输超周期次数']))
table(['案例','运输求解中位 秒','最大 秒','超过0.2秒次数'],timing,[2.4,1.5,1.2,1.6])
p('初始化另列，不能混入运输统计后夸大超时，也不能隐藏。表中只是优化器耗时，不含全部传感、执行、渲染和调度开销；不同机器负载会影响结果。')
p('噪声与本地姿态即时反馈工况在任务4.4秒失败，修正初始几何不等式冲突后延长到12.4秒仍失败。失败片段的5～6 mm RMSE不是完成整个任务的表现。默认仍使用理想条件，噪声工况作为研究压力测试保留。')
p('当前终点验收为任务覆盖完整、无异常，最后3秒位置≤0.1 m、完整姿态误差≤5°、速度≤0.05 m/s。改进前9.13 cm静差也可能满足宽松位置门槛，因此验收通过不等于误差优秀，必须同时报告数值。')
h('10 整体与每架无人机的逐图分析')
p('下面九张图来自同一次理想两圈记录，读取同一原始CSV。整体图看协同空间关系，单机图看各自状态和输入；共同任务导致曲线接近是可能的物理现象，不应人为偏移曲线来制造差别。')
analyses=D['逐图分析']['图片分析'];lookup={x['图片']:x for x in analyses}
order=['整体07_载荷与各机平面轨迹.png','整体08_三维协同轨迹.png','核心01_载荷运输路线.png','核心02_载荷位置误差.png','核心03_载荷稳定与速度.png','单机1_状态与控制.png','单机2_状态与控制.png','单机3_状态与控制.png','核心06_绳向与机间距.png']
for idx,name in enumerate(order,1):
    page();row=lookup[name];h('图'+str(idx)+' '+name.replace('.png','').split('_',1)[1],2)
    image=O/'图表'/name;w,hp=Image.open(image).size;width=min(6.55,5.15*w/hp)
    para=doc.add_paragraph();para.alignment=WD_ALIGN_PARAGRAPH.CENTER;para.add_run().add_picture(str(image),width=Inches(width))
    para.paragraph_format.space_after=Pt(3)
    caption=doc.add_paragraph('图'+str(idx)+'  '+name.replace('.png',''),'Caption');caption.alignment=WD_ALIGN_PARAGRAPH.CENTER
    p('看什么  '+row['看什么']);p('数据说明  '+row['本次数据']);p('分析边界  '+row['如何解释与边界'])
    tex+=['\\begin{figure}[htbp]\\centering','\\includegraphics[width=.95\\linewidth]{图表/'+name+'}','\\caption{'+esc(name.replace('.png',''))+'}\\end{figure}']
    if name.startswith('单机'):
        uid=name.split('_')[0].replace('单机','');u=D['单机摘要']['单机摘要'][uid]
        p('本机推力波动幅值为%.5f N；三机推力峰值时刻并不相同。当前结果表明三机姿态响应接近，但受力分担并非每时刻完全相同，不能把后两架更明显的推力变化直接判断为故障。'%(u['总推力最大_牛']-u['总推力最小_牛']))
        p('与其他飞机的比较应使用各自数据峰值及相同单位，不比较单个子图的视觉高度。位置和姿态是实际状态；要看相对NMPC计划的跟踪能力，还需对应专用计划CSV和诊断统计。')
page();h('11 单机跟踪误差与没有画出的数据')
p('单机位置曲线本身不能说明跟踪误差。NMPC各机轨迹跟踪.csv另存计划经Hermite插值后的各机位置与速度参考，按时间对齐后与实际状态比较。该参考不是从真实运动倒造的。')
tracking=main['NMPC统计'].get('各机相对规划轨迹的误差',{})
table(['无人机','相对计划位置RMSE 毫米','相对计划速度RMSE 毫米每秒'],[(i,'%.5f'%(v['位置样本RMSE_米']*1000),'%.5f'%(v['速度样本RMSE_米每秒']*1000)) for i,v in tracking.items()],[1.0,2.8,2.9])
p('这些数值衡量实际对象对当次滚动计划的跟踪，不等于载荷误差，也不是对固定编队偏置的误差。原始计划和指令日志继续保留；需要排查原因时可按需画跟踪误差、预测误差、扰动估计和求解耗时，不应为每个CSV字段都默认生成一张图。')
p('原始表格保持SI单位。图片为阅读方便把位置误差乘1000显示毫米、机间距乘100显示厘米、角速度乘180/π显示度每秒、力矩乘1000显示毫牛米。这只是显示换算，不改变真实数据。')
h('12 当前不足与后续实施顺序')
table(['优先级','任务','验收依据'],[('1','补偿与热启动独立消融','同模型轨迹限制下四组对照，同时报告失败和计算代价'),('2','解决已复现的噪声时延失败','估计不确定性、未来约束、初始化和安全退出逐项定位'),('3','参数覆盖与多种子','质量、质心、绳长、惯量、速度先单因素后少量组合'),('4','真实硬件参数与几何','统一机体惯量、旋翼、电机、吊点强度与旋翼/绳干涉'),('5','执行与实时性','逐电机与力矩限制、独立调度、全链路延迟和计算预算'),('6','环境与任务扩展','在控制与几何验证后加入路径避障和实际运输场景')],[.65,2.5,3.55])
p('现在尚未证明一般参数变化下稳定性、噪声鲁棒性、松绳恢复、完整环境碰撞、真实风场或10 m/s运输。RotorTM继续承担适用范围内的动力学对象；是否增加环境仿真应由缺失能力决定。')
page();h('13 文件与复查入口')
table(['文件','实际职责'],[('src/control/coupled_prediction.py','31维预测与耦合质量消元'),('src/control/coupled_nmpc.py','目标约束、求解、热启动与扰动接口'),('src/control/nmpc_policy.py','插值、快速跟踪与几何姿态调用'),('src/control/disturbance_observer.py','有界创新力估计'),('src/physics/native_propagation.py','原生对象推进与缓存/事件适配'),('src/analysis/individual_charts.py','单机状态控制图和整体轨迹'),('src/analysis/figure_commentary.py','按当次数值写逐图说明')],[3.5,3.2])
p('主实验的简洁目录：'+D['简洁目录'])
p('原始记录目录：'+D['主目录'])
p('每次运行详细记录中的初始参数与来源.json用于复查当次真值/名义参数，中文采样数据.csv保存主要状态，逐图分析.md与逐图分析.json保存自动生成的说明。当前JSON与入口优先于历史注释，旧候选说明不代表今天默认控制器。')
p('主实验原始CSV SHA256：'+main['原始CSV_SHA256'])
p('本报告同目录的报告证据与数值.json保存七组案例摘要、参数、源码哈希与图表来源。作者对正文作了机制解释，自动逐图说明仅提供描述性证据，不能替代消融或稳定性证明。')
page();h('参考资料与应用边界')
references=[
'[1] RotorTM开源项目与冻结源码。https://github.com/arplaboratory/RotorTM 。原生对象与基础控制来源；当前外部NMPC不是原版默认控制器。',
'[2] Sun等论文作者补充材料。https://sihaosun.github.io/ScienceRoboticsCAMLs/assets/scirobotics.adu8015_sm.pdf 。质量、总能力与低速任务量级依据；未据此获得完整机体惯量标定。',
'[3] Li G, Loianno G. Nonlinear Model Predictive Control for Cooperative Transportation and Manipulation of Cable Suspended Payloads with Multiple Quadrotors. IROS 2023. https://arxiv.org/abs/2303.06165 。耦合运输预测控制背景，不宣称逐式复现。',
'[4] Lee T. Geometric Control of Multiple Quadrotor UAVs Transporting a Cable-Suspended Rigid Body. 2014. https://arxiv.org/abs/1403.3684 。几何控制背景，文献理想刚性无质量连接假设不等于当前原生混合绳索全部行为。',
'[5] IPOPT官方Options文档。https://coin-or.github.io/Ipopt/OPTIONS.html ；CasADi官方文档。https://web.casadi.org/docs/ 。求解器、容差与热启动设置依据。',
'[6] Pannocchia G. A tutorial overview on theory and design of offset-free MPC algorithms. 2015. https://www.syscop.de/files/2015ws/events/ScientificTalk_Pannocchia.pdf 。扰动增广与观测背景；当前未证明其完整零静差条件。']
for s in references:p(s)
for style in doc.styles:
    for element in list(style.element.iter(qn('w:pBdr'))):element.getparent().remove(element)
for para in doc.paragraphs:
    for element in list(para._p.iter(qn('w:pBdr'))):element.getparent().remove(element)
docx=O/'三机协同吊运飞控实现与逐图分析报告.docx';doc.save(docx)
texhead=r'''\documentclass[UTF8,11pt]{ctexart}
\usepackage[a4paper,margin=23mm]{geometry}
\usepackage{amsmath,amssymb,graphicx,longtable,hyperref}
\setlength{\parskip}{5pt}
\title{三机协同吊运飞控实现与逐图分析报告}
\date{2026年11月11日}
\begin{document}\maketitle
'''
(O/'报告LaTeX源码.tex').write_text(texhead+'\n'.join(tex)+'\n\\end{document}',encoding='utf-8')
(O/'报告正文核对.txt').write_text('\n\n'.join(blocks),encoding='utf-8')
print(json.dumps({'Word':str(docx),'公式数':equation_number,'图片数':len(order),'段落数':len(doc.paragraphs),'表格数':len(doc.tables)},ensure_ascii=False))
