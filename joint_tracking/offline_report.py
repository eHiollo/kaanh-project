"""Build inspectable offline-only figures, tables and a Chinese engineering report."""
import argparse
import csv
import gzip
import html
import io
import json
from pathlib import Path
import shutil
import subprocess
import tarfile
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from offline_optimize import ROOT,PRESETS,read,write,sha,vector,load_trace,pack_trace,audit

LABELS={'baseline':'原基线 ω30 / 零前馈','legacy_rough':'旧全前馈（粗糙对照）','omega35_only':'仅提高 ω35','direct_partial':'直接速度前馈 0.6','band_only':'带限前馈 / 无末点淡出','balanced':'B：ω22 / 前馈0.8 / 4Hz','fast':'C：ω20 / 前馈0.9 / 4Hz','endpoint':'A：ω25 / 前馈0.8 / 3Hz'}
CASES={'timed_raw30':'真实模型单块20点','timed_blocks3':'构造：位置连续3块60点','timed_bounded10':'构造：有界200点','timed_bounded50':'构造：有界1000点','timed_jitter':'真实点 + 原记录到达抖动','reversal':'构造：原样例往返换向58点','noisy_points':'构造：0.01°量级噪声','gap':'构造：缺失8–10号点','stall20ms':'构造：8、9号点到达晚20ms','stop_restart':'构造：运动中停止、重启运动、停止','constant_velocity':'构造：单轴4°/s匀速'}
COLORS={'baseline':'#666666','endpoint':'#0077b6','balanced':'#e69f00','fast':'#009e73','legacy_rough':'#cc79a7','band_only':'#d55e00'}
MAIN=['baseline','endpoint','balanced','fast']
AXES=[f'右{j+1}' if j<6 else f'左{j-5}' for j in range(12)]
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,'font.size':10,'figure.dpi':120,'savefig.dpi':150})

def table(headers,rows):
    return '<div class="scroll"><table><thead><tr>'+''.join('<th>'+html.escape(str(h))+'</th>' for h in headers)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+html.escape(str(c))+'</td>' for c in row)+'</tr>' for row in rows)+'</tbody></table></div>'
def fmt(x,n=3):return '—' if x is None else f'{x:.{n}f}'
def export_csv(path,headers,rows):
    with path.open('w',newline='') as out:w=csv.writer(out,lineterminator="\n");w.writerow(headers);w.writerows(rows)

def report(root,dest):
    dest.mkdir(parents=True,exist_ok=True);figures=dest/'figures';figures.mkdir(exist_ok=True)
    audit(root)
    names=sorted(x.name for x in (root/'inputs').iterdir())
    metrics={tag:{n:read(root/'runs'/tag/n/'metrics.json') for n in names} for tag in PRESETS}
    def trace(tag,name):
        d=load_trace(root/'runs'/tag/name/'trace.bin');m=read(root/'inputs'/name/'scenario.json');return (d[:,0]-m['origin_ns'])*1e-9,d
    def truth(name):return np.load(root/'inputs'/name/'truth.npz')
    def save(fig,name):fig.savefig(figures/(name+'.png'),bbox_inches='tight');plt.close(fig)
    def style(ax):ax.grid(alpha=.22);ax.set_axisbelow(True)
    def pos(ax,name,j,tags=MAIN,xlim=None):
        tr=truth(name);q=tr['q'];knots=tr['knots'];end=len(q)/30
        ax.step(np.r_[knots,end],np.r_[q[:,j],q[-1,j]],where='post',color='black',alpha=.7,lw=1.1,label='原始30Hz目标')
        for tag in tags:
            t,d=trace(tag,name);ax.plot(t,np.rad2deg(vector(d,'p')[:,j]),label=LABELS[tag],c=COLORS.get(tag),lw=1.3)
        if xlim:ax.set_xlim(*xlim)
        ax.set_ylabel(AXES[j]+' / °');style(ax)
    name='timed_raw30';tr=truth(name);j=int(np.argmax(np.ptp(tr['q'],axis=0)))
    fig,axs=plt.subplots(4,3,figsize=(16,12),sharex=True)
    for k,ax in enumerate(axs.flat):pos(ax,name,k,xlim=(-.03,1.12))
    axs[0,0].legend(fontsize=7,loc='best');fig.supxlabel('原始时间轴 / s（不平移）');fig.suptitle('真实模型单块：十二轴位置对照；A/B/C均保持40 ms缓冲、每点一次');fig.tight_layout();save(fig,'single_12axes')
    def dynamic(name,filename,end):
        fig,axs=plt.subplots(4,1,figsize=(13,12),sharex=True)
        pos(axs[0],name,j,xlim=(-.03,end));axs[0].legend(ncol=2,fontsize=9)
        for tag in MAIN:
            t,d=trace(tag,name);v=np.rad2deg(vector(d,'v'));a=np.rad2deg(vector(d,'a'));jerk=np.diff(a,axis=0)/.004
            for ax,tt,y in [(axs[1],t,v[:,j]),(axs[2],t,a[:,j]),(axs[3],t[1:],jerk[:,j])]:ax.plot(tt,y,label=LABELS[tag],c=COLORS[tag],lw=1)
        for ax,label in zip(axs[1:],['速度 / °/s','加速度 / °/s²','jerk / °/s³']):ax.set_ylabel(label);style(ax)
        axs[-1].set_xlabel('原始时间轴 / s');fig.suptitle(CASES[name]+'：'+AXES[j]+'的命令动态（不是电机反馈）');fig.tight_layout();save(fig,filename)
    dynamic(name,'single_dynamics',1.12);dynamic('reversal','reversal',2.5)
    fig,axs=plt.subplots(3,1,figsize=(13,10))
    pos(axs[0],'timed_blocks3',j,xlim=(0,2.35));axs[0].legend(ncol=2,fontsize=8)
    for boundary in [20/30,40/30]:axs[0].axvline(boundary,c='#999',ls='--')
    pos(axs[1],'timed_bounded50',j,xlim=(0,34))
    for tag in MAIN:
        m=metrics[tag]['timed_bounded50'];axs[2].plot([x['start_s']+1 for x in m['segment_lag_ms']],[x['lag_ms'] for x in m['segment_lag_ms']],'.-',label=LABELS[tag],c=COLORS[tag])
    axs[2].set(xlabel='原始时间轴 / s',ylabel='每2s窗口延后诊断 / ms');style(axs[2]);axs[2].legend(ncol=2,fontsize=8)
    fig.suptitle('构造连续块与1000点：观察块边界和固定相位延迟，模型时钟始终30Hz');fig.tight_layout();save(fig,'continuous')
    fig,axs=plt.subplots(2,1,figsize=(13,8),sharex=True)
    pos(axs[0],name,j,tags=['baseline','band_only','balanced','endpoint'],xlim=(.5,1.15));axs[0].legend(ncol=2,fontsize=8)
    for tag in ['band_only','balanced','endpoint']:
        t,d=trace(tag,name);axs[1].plot(t,np.rad2deg(vector(d,'v')[:,j]),label=LABELS[tag],c=COLORS[tag])
    axs[1].axhline(0,color='black',lw=.7);axs[1].set(xlabel='原始时间轴 / s',ylabel='速度 / °/s');style(axs[1]);fig.suptitle('明确末点后的前馈淡出：减少继续冲向末点的残余速度；不是在每块边界停下');fig.tight_layout();save(fig,'endpoint')
    fig,axs=plt.subplots(2,2,figsize=(15,9))
    for ax,n in zip(axs.flat,['timed_jitter','noisy_points','gap','stall20ms']):pos(ax,n,j,tags=['baseline','endpoint','balanced'],xlim=(0,1.5));ax.set_title(CASES[n]);ax.set_xlabel('原始时间轴 / s')
    axs[0,0].legend(fontsize=8);fig.suptitle('传输及输入扰动：缺点和20ms迟到会触发制动，不能用后续到达的点追赶');fig.tight_layout();save(fig,'disturbances')
    fig,axs=plt.subplots(3,1,figsize=(13,9),sharex=True)
    for tag in MAIN:
        t,d=trace(tag,'stop_restart');axs[0].plot(t,np.rad2deg(vector(d,'p')[:,j]),label=LABELS[tag],c=COLORS[tag]);axs[1].plot(t,np.rad2deg(vector(d,'v')[:,j]),c=COLORS[tag]);axs[2].step(t,d[:,2],where='post',c=COLORS[tag])
    for ax in axs:
        for time in [.3,1.8,2.8]:ax.axvline(time,c='black',ls='--',lw=.8)
        style(ax)
    axs[0].legend(ncol=2,fontsize=8);axs[0].set_ylabel(AXES[j]+' / °');axs[1].set_ylabel('速度 / °/s');axs[2].set(xlabel='原始时间轴 / s',ylabel='核心状态（2跟踪/3保持/4制动/5停止）');fig.suptitle('构造停止重启：0.3s停止、1.8s新流、停下姿态上回放原形状、2.8s停止');fig.tight_layout();save(fig,'restart')
    grids=read(root/'screen.json')+read(root/'terminal_screen.json')+read(root/'fine_screen.json')
    fig,ax=plt.subplots(figsize=(11,7));points=ax.scatter([x['lag'] for x in grids],[x['jerk'] for x in grids],c=[x['overshoot'] for x in grids],s=14,cmap='viridis_r',alpha=.6,vmin=0,vmax=.6)
    for tag in MAIN:
        m=metrics[tag][name];ax.scatter(m['lag_ms'],m['jerk_rms_all_axes_deg_s3'],marker='*',s=230,c=COLORS[tag],edgecolors='black');ax.annotate(LABELS[tag],(m['lag_ms'],m['jerk_rms_all_axes_deg_s3']),xytext=(6,7),textcoords='offset points',fontsize=9)
    ax.set(xlabel='单块延后诊断 / ms',ylabel='jerk RMS / °/s³',title='560组单块筛选：延后、jerk与末点过冲需要一起看');ax.set_ylim(150,1800);style(ax);fig.colorbar(points,ax=ax,label='末点方向过冲 / °（颜色在0.6°封顶）');fig.tight_layout();save(fig,'tradeoff')

    headers=['profile','case','constructed','normal','lag_ms_diagnostic','RMS_original_ZOH_deg','peak_original_ZOH_deg','jerk_RMS_deg_s3','HF_velocity_RMS_deg_s','overshoot_deg','settled_s','duration_s','J_limited_cycles','A_limited_cycles','V_limited_cycles','bounds_respected']
    rows=[];axis_rows=[];summary={}
    for tag,byname in metrics.items():
        summary[tag]={}
        for n,m in byname.items():
            duration=read(root/'inputs'/n/'scenario.json')['duration_s'];rows.append([tag,n,m['constructed'],m['normal'],m['lag_ms'] if m['normal'] else '',m['rms_all_axes_deg'],m['peak_all_axes_deg'],m['jerk_rms_all_axes_deg_s3'],m['high_frequency_velocity_rms_all_axes_deg_s'],m['endpoint_overshoot_max_deg'],m['settled_s'],duration,*[m['counters'][k] for k in ['jerk','acceleration','velocity']],m['bounds_respected']])
            summary[tag][n]=m
            for k in range(12):axis_rows.append([tag,n,AXES[k],m['original_timeline']['rms_deg'][k],m['original_timeline']['peak_deg'][k],m['original_linear_timeline']['rms_deg'][k],m['delayed_reference_timeline']['rms_deg'][k],m['delayed_reference_timeline']['peak_deg'][k],m['jerk_rms_deg_s3'][k],m['high_frequency_velocity_rms_deg_s'][k],m['endpoint_overshoot_deg'][k] if m['endpoint_overshoot_deg'] is not None else ''])
    export_csv(dest/'metrics.csv',headers,rows);export_csv(dest/'per_axis.csv',['profile','case','physical_axis','original_ZOH_RMS_deg','original_ZOH_peak_deg','original_linear_RMS_deg','delayed_reference_RMS_deg','delayed_reference_peak_deg','jerk_RMS_deg_s3','HF_velocity_RMS_deg_s','overshoot_deg'],axis_rows)
    write(dest/'metrics.json',summary);write(dest/'presets.json',PRESETS);shutil.copy2(root/'audit.json',dest/'audit.json')
    screening=dest/'screening';screening.mkdir(exist_ok=True)
    for f in ['screen.json','terminal_screen.json','fine_screen.json','startup_screen.json']:shutil.copy2(root/f,screening/f)
    # Endpoint and startup fields have their own complete JSON files; preserve them in CSV too.
    fields=sorted(set().union(*(set(x) for x in grids)));export_csv(screening/'single_block.csv',fields,[[x.get(k,0) for k in fields] for x in grids])

    delay_rows=[];delay_data={}
    for tag in ['baseline','balanced']:
        for n in ['timed_raw30','constant_velocity','timed_bounded50']:
            m=metrics[tag][n];u=read(root/'runs'/('unlimited_'+tag)/n/'metrics.json')
            td,d=trace(tag,n);ud=load_trace(root/'runs'/('unlimited_'+tag)/n/'trace.bin')
            difference=float(np.rad2deg(np.abs(vector(d,'p')-vector(ud,'p'))).max())
            decomposition=dict(fixed_buffer_ms=40,reference_residual_ms=m['reference_lag_ms']-40,tracker_diagnostic_ms=u['lag_ms']-m['reference_lag_ms'],limiter_diagnostic_delta_ms=m['lag_ms']-u['lag_ms'],bounded_lag_ms=m['lag_ms'],unlimited_lag_ms=u['lag_ms'],bounded_unlimited_peak_difference_deg=difference,counters=m['counters'])
            delay_data[tag+'_'+n]=decomposition
            delay_rows.append([LABELS[tag],CASES[n],40,decomposition['reference_residual_ms'],decomposition['tracker_diagnostic_ms'],decomposition['limiter_diagnostic_delta_ms'],m['lag_ms'],fmt(difference,6)])
    write(dest/'delay_ablations.json',delay_data)
    def metric_table(tags,n):
        rr=[]
        for tag in tags:
            m=metrics[tag][n];rough=metrics['legacy_rough'][n]
            rr.append([LABELS[tag],m['lag_ms'] if m['normal'] else '—',fmt(m['rms_all_axes_deg'],4),fmt(m['peak_all_axes_deg'],4),fmt(m['jerk_rms_all_axes_deg_s3'],1),fmt(m['high_frequency_velocity_rms_all_axes_deg_s'],4),fmt(m['endpoint_overshoot_max_deg'],4),fmt(m['settled_s'],4),fmt(100*(1-m['jerk_rms_all_axes_deg_s3']/rough['jerk_rms_all_axes_deg_s3']),1)+'%',fmt(100*(1-m['high_frequency_velocity_rms_all_axes_deg_s']/rough['high_frequency_velocity_rms_all_axes_deg_s']),1)+'%'])
        return table(['配置','延后ms','原时轴RMS°','峰值°','jerk RMS','≥10Hz速度RMS','末点过冲°','停稳s','jerk改善*','高频改善*'],rr)
    paramrows=[[LABELS[tag],cfg['omega'],cfg['velocity_ff'],cfg['acceleration_ff'],cfg['bandwidth_hz'],int(cfg.get('terminal_ff_s',0)*1000)] for tag,cfg in PRESETS.items()]
    peraxis=table(['轴','基线 RMS°','A RMS°','B RMS°','C RMS°','基线峰值°','A峰值°'],[[AXES[k],*[fmt(metrics[tag][name]['original_timeline']['rms_deg'][k],4) for tag in MAIN],fmt(metrics['baseline'][name]['original_timeline']['peak_deg'][k],4),fmt(metrics['endpoint'][name]['original_timeline']['peak_deg'][k],4)] for k in range(12)])
    stress=[]
    for tag in MAIN:
        for n in ['gap','stall20ms','stop_restart']:
            m=metrics[tag][n];stress.append([LABELS[tag],CASES[n],m['last_state'],m['last_reason'],m['restarts'],m['rejected'],m['bounds_respected']])
    longrows=[]
    for tag in MAIN:
        m=metrics[tag]['timed_bounded50'];lags=[x['lag_ms'] for x in m['segment_lag_ms']];longrows.append([LABELS[tag],lags[0],lags[-1],min(lags),max(lags),m['available_future_points_minmax'],fmt(m['clock_stretch_peak_s'],10)])
    img=lambda f,caption:'<figure><a href="figures/'+f+'.png"><img src="figures/'+f+'.png" loading="lazy"></a><figcaption>'+caption+'</figcaption></figure>'
    sections=''
    for n in ['timed_blocks3','timed_bounded10','timed_bounded50','reversal','timed_jitter','noisy_points','constant_velocity']:
        sections+='<details><summary>'+CASES[n]+'</summary>'+metric_table(MAIN+['legacy_rough'],n)+'</details>'
    body='''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>40 ms 跟踪器离线优化</title><style>body{font:16px/1.7 system-ui,sans-serif;color:#172635;background:#f8fafc;margin:0 auto;padding:35px 4%;max-width:1500px}h1,h2,h3{line-height:1.35}h2{margin-top:2.4em}p,li{max-width:1000px}.note{background:#e9f3fb;border-left:5px solid #0077b6;padding:14px 22px}table{border-collapse:collapse;background:white;font-size:14px;white-space:nowrap}td,th{border:1px solid #d9e1e7;padding:9px;text-align:right}td:first-child,th:first-child{text-align:left}th{background:#ecf1f5}.scroll{overflow:auto;margin:18px 0}img{width:100%;height:auto;background:white}figure{margin:28px 0}figcaption{color:#526477;font-size:14px}pre{overflow:auto;background:#eaf0f5;padding:18px}summary{cursor:pointer;font-weight:600;padding:12px}a{color:#006faa}code{background:#eaf0f5;padding:2px 4px}</style><h1>40 ms缓冲＋三阶受限跟踪：离线对照</h1>
<p class="note">最终以实机的平顺、跟手、换向和停止表现选择参数。这里交付的是实际C++核心的离线回放，未启动控制器、未连接真实总线；新参数还没有实机或新一轮SDK验证。保留ω30、零前馈为默认和可复现基线，A/B/C作为待实机对照配置。jerk改善比例是参考，不是硬门槛。</p>
<h2>先看结果与取舍</h2><p>A在本组单块数据中兼顾较低延后和较小末点过冲，可优先进入下一轮虚拟SDK复核和实机比较；B的jerk较低；C在单块与连续块更跟手，但末点收敛并不总更快。没有一个配置在所有输入上都最好，不据此保证实机不会振动。</p>
'''+metric_table(MAIN+['omega35_only','direct_partial','band_only','legacy_rough'],name)+'''
<p>* 改善比例统一相对于“旧全前馈”在<strong>完全相同输入和消费时刻</strong>的独立离线回放计算。原基线本来已经很平滑；A/B/C相对原基线增加了jerk来换取更小运动误差和延后。不能把“比粗糙旧版改善约80%”说成“比当前基线更平滑”。</p>
'''+img('single_dynamics','点击图片看原图；所有位置、速度、加速度、jerk都沿同一原始时钟，曲线没有事后平移。')+img('single_12axes','物理右臂在前六轴、左臂在后六轴。黑阶梯是原始30Hz目标；没有重复补发。')+'''
<h2>实际方程与133 ms从哪里来</h2><pre>j_des = ω³(r − p) + 3ω²(β g v̂ − v) + 3ω(α(g â + ġ v̂) − a)
p_next = p + v·dt + a·dt²/2 + j_cmd·dt³/6
v_next = v + a·dt + j_cmd·dt²/2 ; a_next = a + j_cmd·dt
j_cmd：jerk约束 + 下一周期加速度约束 + 速度可制动余量约束；dt=4 ms
r：原30Hz节点间的五次Hermite参考，共用节点p/v/a；不改模型时钟。</pre>
<p>β=α=0时，未饱和连续近似 H(s)=ω³/(s+ω)³，是三个低通极点；ω30的低频群延迟约3/ω=100 ms。加上40 ms缓冲，原来的133 ms主要是零动态前馈的跟踪相位滞后，而不是UDP队列不断积压。本样例原基线实际输出没有触及J/A/V约束，关闭这些约束的诊断回放得到完全相同的位置。</p>
'''+table(['配置','输入','固定缓冲ms','参考拟合残差ms','无约束跟踪拟合差ms','限幅拟合差ms','总延后ms','有/无限幅最大位置差°'],delay_rows)+'''
<p>上述是<strong>按顺序的诊断分解</strong>：参考残差=参考延后拟合−40；跟踪差=无限幅输出拟合−参考拟合；限幅差=有界输出拟合−无限幅拟合。不是唯一物理分解。133 ms单块由40+1+92+0 ms组成；92与理论100的差异包含有限频率、非匀速输入及4ms离散命令更新的影响。限幅差为0 ms只代表1ms分辨率的相位拟合相同，不代表所有样例中位置都相同。无限幅只用于解释，绝不作为可用候选。</p>
<h2>改了什么，哪些仍是取舍</h2><p>前馈速度来自连续参考速度的二阶临界阻尼带限估计，使用精确ZOH状态更新；带宽是整个两极点滤波器的−3dB频率。状态在新点和块边界保留，不把有噪声的点间差分直接叠到输出。参考生成p/v/a不变，新点到达不会重置当前段；单位、物理映射、接收端绕过无关TG的路径也保持不变。</p>
<p>α固定为0；有限速度前馈降低运动相位误差。在线性近似下，β&gt;0时 H(s)=[ω³+3ω²βsF(s)]/(s+ω)³；低频跟踪延迟约3(1−β)/ω，滤波器在更高频率限制补偿强度。仅提高ω35仍约120 ms；不带限的部分前馈虽然约77 ms，但jerk和高频速度明显增加。带限前馈改善了这一取舍，但仍不是免费的精度提升。</p>
<p>无淡出的带限前馈残余速度会推过末点。只有收到并消费<strong>整个流最终点</strong>后，采用五次smoothstep把前馈权重连续降到0（g=1−10u³+15u⁴−6u⁵）。不是预测未发送的点，也不在每个动作块末尾淡出。输入持续时保持完整前馈；末点淡出改善收尾，同时有意牺牲末段一点前馈能力。可选启动渐入在单块增加延后、对长时jerk帮助有限，A/B/C均关闭；没有为了达成某个百分比再增加启动等待。</p>
'''+table(['配置','ω','速度β','加速度α','带宽Hz','末点淡出ms'],paramrows)+img('endpoint','无淡出与有淡出对照。曲线展现的是命令动态，不是机械结构振动。')+img('tradeoff','240组粗筛＋32组末点筛选＋288组细筛；另有15组启动渐入×3输入。筛选主要使用单块，独立验证另覆盖11种场景，不能泛化为全部真实动作。')+'''
<h2>需要实机重点评判的代价</h2><ul><li>单块A/B/C末段jerk均会达到既有5000°/s³上限；原基线该块峰值约2693°/s³。A单块最大加速度约146°/s²，原基线约85°/s²。更跟手伴随更强收尾制动，实机是否会激发结构振动仍未知。</li><li>1000点原基线33.5777s停稳，A/B/C分别约33.6378/33.6537/33.6737s，晚约60/76/96ms。运动中相位与误差改善，并不等于最终停稳也更快；末点超调和回收仍有代价。</li><li>构造换向的峰值误差：原基线1.3638°，A/B/C约1.7779/1.7586/1.8981°，尽管合并RMS降低。必须看换向瞬间，不能只看平均值。下方完整曲线保留了这些差异。</li></ul><h2>连续输入、换向与断流</h2><p>连续块、200/1000点、换向和带噪输入都是明确标注的构造数据，不冒充连续真实模型输出。单块真实数据只采用模型已选择的前20点，未发送后10点；夹爪未执行。A/B/C在1000点上的总延后约80/83/80 ms，换向约86/88/86 ms，未全部达到60–80 ms参考目标。1000点末端过冲仍约0.19–0.22°量级，需要实机判断。所有正常输入都完成、所有配置均满足原运动上限。</p>
'''+img('continuous','3块边界只保持位置连续，输入斜率未必连续；输出继续使用同一跟踪状态。每2s延后拟合用于判断有无持续积压。')+table(['配置','首2s窗ms','末2s窗ms','最小ms','最大ms','可用未来点数范围','模型时钟漂移范围s'],longrows)+'''
<p>这里未来点数约1–2，不随运行时长增加；核心缓存保留历史窗口不等于尚未执行的命令队列。没有在块边界重置或等待到位。接收线程、总线时序和真实电机动态不在这个离线范围内，不能据此推断硬件总时延。</p>
'''+sections+img('reversal','换向使前馈补偿与受限制动相互作用，应重点看速度是否反复回摆、加速度是否来回拉扯。')+img('disturbances','40ms缓冲只比一个30Hz点间隔多约6.7ms；20ms额外到达延迟可能耗尽可用前瞻，会按既有策略制动，不改时钟等待。')+table(['配置','场景','最终状态','原因','重启次数','拒绝包数','运动上限满足'],stress)+img('restart','重启使用递增stream_id；旧流包被拒绝。在各自停止姿态上平移同一原始形状再运动，明确是构造重启，不与初始单块误差混算。')+'''
<h2>如何读这些数值</h2><ul><li>主验收误差：原始时间轴0≤t&lt;N/30内，目标按原30Hz点保持（ZOH），12轴等权合并RMS；逐轴峰值取绝对误差最大值。辅助列另给原始节点线性插值的RMS，以及输出相对“已经延后40ms的当前参考”的误差。后者不能替代原始时间轴指标。</li><li>延后仅作诊断：对原节点线性插值，在0.15s至D−0.05s范围扫描0–300ms、1ms分辨率，取位置均方差最小值。拟合只输出一个数，所有验收误差和图均没有平移。缺点/断流/主动停止不拟合有效跟踪延后。</li><li>jerk由相邻4ms命令加速度差获得，RMS固定窗口[0,D+0.8s)。高频速度在[0,D)去均值、Hann窗、单边谱能量归一化，合并≥10Hz部分。窗口与定义跨配置完全相同，短块与1000点绝对RMS仍受启动/末端占比影响。</li><li>末点过冲从末节点名义时刻+40ms起，沿最后一段运动方向统计；另给逐轴值。停稳是所有轴位置距末点≤0.1°、速度≤0.5°/s连续40ms的起始时刻，起点为第一个模型点的原发送时刻。20点名义窗口0.666667s，最后节点在0.633333s。该阈值只是对照标尺，不是新硬性精度要求。</li><li>1000点名义33.333s；停止主动制动、断流和重启时不把未执行目标的误差当跟踪精度排名。状态5=停止，原因1=主动停止，2=断流，3=序号缺口。速度、加速度、jerk与位置上限检查包含第二个流。</li><li>记录是实际C++核心的命令p/v/a，不是虚拟反馈、更不是真电机反馈。不修改生产记录器虚拟反馈无效值定义，也不把无效反馈填零统计。</li></ul>
<h2>逐轴结果与可复现证据</h2>'''+peraxis+'''
<p><a href="metrics.csv">全场景参数对照CSV</a> · <a href="per_axis.csv">全部逐轴RMS/峰值/jerk/高频/过冲CSV</a> · <a href="metrics.json">完整指标JSON</a> · <a href="presets.json">参数配置</a> · <a href="delay_ablations.json">延后消融</a> · <a href="audit.json">88次对照与SDK基线一致性检查</a> · <a href="records.tar.gz">原始输入、核心轨迹和源码快照归档</a> · <a href="manifest.json">SHA256与复现命令</a> · <a href="screening/single_block.csv">560组单块筛选</a> · <a href="screening/startup_screen.json">启动渐入筛选</a></p>
<p>五组已存SDK基线（单块、3块、200点、1000点、抖动）的p/v/a/参考均与离线回放逐行一致，最大差为0。只是证明离线工具重建了旧核心路径，不能替代新参数的SDK或实机验证。</p>
<p>代码编译通过、核心单元测试与Python工具测试通过；接收模型覆盖序号、停止和重启，但不模拟实际线程竞争或UDP丢包机制。实机最终重点观察：持续动作是否跟手、手臂和末端是否抖、换向是否回摆、末点是否冲过、断流和主动停止是否可控。比较时保留同样输入、初始姿态、负载与速度倍率；先做新参数SDK复核，再按现场条件逐项比较，不自动部署或启动硬件。</p></html>'''
    (dest/'index.html').write_text(body)

    # Archive only selected independent runs and ablations, never the hundreds of screening traces.
    files=[]
    for folder in [root/'inputs',*[root/'runs'/tag for tag in PRESETS],root/'runs/unlimited_baseline',root/'runs/unlimited_balanced']:
        files += [(f,'offline/'+str(f.relative_to(root))) for f in sorted(folder.rglob('*')) if f.is_file() and not (f.suffix=='.shuffle8' and f.with_suffix('.bin').exists())]
    sources=['timed_core.hpp','offline_tracking.cpp','offline_optimize.py','offline_report.py','verify_offline.py','timed_plan.cpp','timed_core_test.cpp','timed_client.py','timed_replay.py','timed_suite.py','CMakeLists.txt']
    files += [(ROOT/'joint_tracking'/f,'source/'+f) for f in sources]
    archived=dest/'records.tar.gz'
    trace_hashes={}
    with archived.open('wb') as raw:
        with gzip.GzipFile(filename='',mode='wb',fileobj=raw,mtime=0) as gz:
            with tarfile.open(fileobj=gz,mode='w') as tar:
                for source,target in files:
                    if source.name=='trace.bin':
                        values=load_trace(source);packed=pack_trace(values);target=str(Path(target).with_suffix('.shuffle8'))
                        info=tarfile.TarInfo(target);info.size=len(packed);tar.addfile(info,io.BytesIO(packed))
                        trace_hashes[target]=sha(source)
                    else:
                        info=tar.gettarinfo(str(source),arcname=target);info.uid=info.gid=0;info.uname=info.gname='';info.mtime=0
                        with source.open('rb') as stream:tar.addfile(info,stream)
                old=subprocess.check_output(['git','show','fc1101f:joint_tracking/timed_core.hpp'],cwd=ROOT)
                info=tarfile.TarInfo('source/baseline_fc1101f_timed_core.hpp');info.size=len(old);tar.addfile(info,io.BytesIO(old))
    manifest=dict(scope='offline only; no SDK/controller started',baseline_commit='fc1101f',code_parent_commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        raw_archive_sha256=sha(archived),raw_archive_members=len(files)+1,trace_codec='shuffle8: uint64 little-endian row count, then [column][byte][row] IEEE754 byte planes; exact lossless restoration by load_trace',trace_original_bin_sha256=trace_hashes,source_sha256={f:sha(ROOT/'joint_tracking'/f) for f in sources},
        runner_sha256=sha(ROOT/'build/joint-tracking/offline_tracking'),sdk_plan_sha256=sha(ROOT/'build/joint-tracking/libtimed_aj_plan.so'),
        input_zip_sha256=sha(ROOT/'joint_tracking/data/model_action_sample.zip'),selected_profiles=list(PRESETS),independent_cases=len(PRESETS)*len(names),
        screening_single_cases=len(grids),screening_startup_configurations=15,screening_startup_cases=45,
        reproduce=['cmake -S joint_tracking -B build/joint-tracking','cmake --build build/joint-tracking -j4','ctest --test-dir build/joint-tracking --output-on-failure',
                   'mkdir -p build/offline-reproduced && tar -xzf joint_tracking/results/offline-tracking-v1/records.tar.gz -C build/offline-reproduced',
                   'build/joint-tracking-venv/bin/python joint_tracking/offline_optimize.py build/offline-reproduced/offline --validate --ablations',
                   '# report regeneration also requires the four screening JSON files copied into the offline folder',
                   'cp joint_tracking/results/offline-tracking-v1/screening/*.json build/offline-reproduced/offline/',
                   'build/joint-tracking-venv/bin/python joint_tracking/offline_report.py build/offline-reproduced/offline build/offline-report-reproduced'])
    write(dest/'manifest.json',manifest)
    print('report',dest,'archive MB',archived.stat().st_size/1e6,flush=True)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('input',type=Path);p.add_argument('output',type=Path);a=p.parse_args();report(a.input.resolve(),a.output.resolve())
