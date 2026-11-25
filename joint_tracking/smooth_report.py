"""Compare fixed-frequency software smoothness, lag and endpoint behavior."""
import argparse
import html
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from report import configure_plot
from smoothness import evaluate


def read(path):return json.loads(path.read_text())
def write(path,value):path.write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n')
def trace(folder):
    run=read(folder/'run.json');rec=folder.parent/run['recording_directory']
    data=np.genfromtxt(rec/'stream_1_cycles.csv',delimiter=',',names=True)
    t=(data['monotonic_ns']-run['origin_monotonic_ns'])*1e-9
    values=[np.rad2deg(np.column_stack([data[key+str(j)] for j in range(12)])) for key in ('target','velocity','acceleration')]
    jerk=np.diff(values[2],axis=0)/.004;values.append(np.vstack([jerk,jerk[-1]]))
    with np.load(folder/'trajectory.npz') as tr:knots,q=tr['knots'].copy(),tr['q'].copy()
    return run,t,values,knots,q


def generate(root,baseline,screen):
    root,baseline,screen=map(lambda p:Path(p).resolve(),(root,baseline,screen))
    output=root/'report';output.mkdir(exist_ok=True);configure_plot()
    current={}
    for p in sorted(root.glob('*/run.json')):
        assert read(p.parent/'metrics.json')['verified']
        current[p.parent.name]=evaluate(p.parent);write(p.parent/'smoothness.json',current[p.parent.name])
    assert len(current)==9
    old={name:evaluate(baseline/name) for name in ('timed_raw30','timed_bounded10','timed_bounded50','timed_jitter','timed_blocks3')}
    write(root/'baseline_smoothness.json',old)
    candidates={p.parent.name:read(p) for p in sorted(screen.glob('*/smoothness.json'))}
    labels=['位置（°）','速度（°/s）','加速度（°/s²）','jerk（°/s³）']
    colors=['#bd755c','#138b87']
    fig,axes=plt.subplots(4,2,figsize=(16,13),sharex='col',layout='constrained')
    for col,name,title in [(0,'timed_raw30','20点原样例'),(1,'timed_bounded10','200点有界构造连续轨迹')]:
        run,t,pva,knots,q=trace(root/name);axis=int(np.argmax(np.ptp(q,axis=0)))
        for folder,color,label in [(baseline/name,colors[0],'此前40ms / 完整导数前馈'),(root/name,colors[1],'调整后40ms / 位置参考跟踪')]:
            r,tt,values,_,_=trace(folder)
            for ax,y in zip(axes[:,col],values):ax.plot(tt,y[:,axis],color=color,lw=1,label=label)
        axes[0,col].step(np.r_[knots,run['duration_s']+.8],np.r_[q[:,axis],q[-1,axis]],where='post',c='#526578',ls='--',lw=.8,label='原始30Hz目标')
        axes[0,col].set_title(f'{title} · ee{axis//6}_j{axis%6+1}');axes[0,col].legend(fontsize=8)
        for row,ax in enumerate(axes[:,col]):
            ax.set_ylabel(labels[row]);ax.grid(alpha=.15);ax.set_xlim(-.02,run['duration_s']+.8)
            ax.axvline(run['duration_s'],c='#89939c',lw=.8,ls=':')
        axes[-1,col].set_xlabel('原始发送时间轴（s）；未平移曲线')
    fig.suptitle('平滑性调整｜固定40ms缓冲｜30Hz每点一次｜同轴、同时间窗、相同动态记录方法',fontsize=16)
    fig.savefig(output/'smoothness_comparison.png',dpi=145);plt.close(fig)
    fig,axes=plt.subplots(2,2,figsize=(15,8),layout='constrained')
    choices=[('此前40ms',old['timed_raw30']),('去前馈ω35',candidates['ff_off_w35']),('均衡ω30',candidates['balanced_w30']),('柔和ω25/J2500',candidates['smooth_w25'])]
    for ax,key,title,unit in [
        (axes[0,0],'jerk_rms_all_axes_deg_s3','jerk RMS：十二轴合并','°/s³'),
        (axes[0,1],'velocity_above_10hz_rms_all_axes_deg_s','10Hz以上速度波动：诊断频段','°/s'),
        (axes[1,0],'lag_estimate_ms','运动中跟随延后估计：仅诊断','ms'),
        (axes[1,1],'settled_s','单块低速停稳总时间','s')]:
        values=[s[key] for _,s in choices];x=np.arange(len(values));ax.bar(x,values,color=[colors[0],'#7da6aa',colors[1],'#8194ae'])
        ax.set_xticks(x,[name for name,_ in choices],fontsize=9);ax.set(title=title,ylabel=unit);ax.grid(axis='y',alpha=.15)
        for i,y in enumerate(values):ax.text(i,y+max(values)*.025,f'{y:.3f}' if max(values)<10 else f'{y:.1f}',ha='center',fontsize=9)
        ax.set_ylim(0,max(values)*1.2)
    fig.suptitle('三组候选均经过独立SDK虚拟实例验证｜曲线误差仍按原始时间轴计算',fontsize=16)
    fig.savefig(output/'tradeoffs.png',dpi=145);plt.close(fig)
    a,b=old['timed_raw30'],current['timed_raw30'];long=current['timed_bounded50']
    summary=dict(selected=dict(omega=30,velocity_ff=0,acceleration_ff=0,delay_s=.04,jerk_deg_s3=5000),
        raw20=dict(before=a,after=b),bounded1000=long,
        jerk_rms_reduction_percent=(1-b['jerk_rms_all_axes_deg_s3']/a['jerk_rms_all_axes_deg_s3'])*100,
        high_frequency_velocity_reduction_percent=(1-b['velocity_above_10hz_rms_all_axes_deg_s']/a['velocity_above_10hz_rms_all_axes_deg_s'])*100,
        candidates=candidates,note='virtual software commands only; lag and unshifted tracking error increase')
    write(root/'comparison.json',summary)
    esc=lambda x:html.escape(str(x))
    rows=[]
    for name,s in current.items():
        overshoot=max(s['endpoint_overshoot_deg']) if s['endpoint_overshoot_deg'] is not None else None
        fmt=lambda v:'—' if v is None else f'{v:.4f}'
        rows.append('<tr>'+''.join('<td>'+v+'</td>' for v in [esc(name),fmt(s['settled_s']),fmt(overshoot),fmt(s['jerk_rms_all_axes_deg_s3']),fmt(s['original_timeline_rms_all_axes_deg']),
            f'<a href="../{name}/tracking.png">十二轴位置</a> · <a href="../{name}/dynamics.png">动态</a> · <a href="../{name}/metrics.json">核验</a> · <a href="../{name}/smoothness.json">平滑指标</a>'])+'</tr>')
    per_axis=[]
    raw_before=read(baseline/'timed_raw30/metrics.json')['original_timeline_unshifted']
    raw_after=read(root/'timed_raw30/metrics.json')['original_timeline_unshifted']
    long_after=read(root/'timed_bounded50/metrics.json')['original_timeline_unshifted']
    for j in range(12):
        per_axis.append('<tr>'+''.join('<td>'+value+'</td>' for value in [f'ee{j//6}_j{j%6+1}',
            f'{raw_before["rms_deg"][j]:.3f}',f'{raw_after["rms_deg"][j]:.3f}',f'{raw_after["peak_deg"][j]:.3f}',
            f'{long_after["rms_deg"][j]:.3f}',f'{long_after["peak_deg"][j]:.3f}'])+'</tr>')
    page=f'''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>40ms平滑性调整</title><style>
body{{margin:0;background:#f3f6f7;color:#263544;font:15px/1.85 system-ui,"Noto Sans CJK SC",sans-serif}}main{{max-width:1500px;margin:auto;padding:30px}}a{{color:#087d80}}figure,.table{{background:white;padding:18px;border-radius:10px;margin:24px 0}}img{{width:100%}}.notice{{padding:18px;border-left:4px solid #138b87;background:#e4f2ed}}table{{border-collapse:collapse;white-space:nowrap;width:100%;font-size:12px}}th,td{{padding:9px;border-bottom:1px solid #ddd;text-align:left}}.table{{overflow:auto}}p{{max-width:1200px}}</style><main>
<small>SDK 2.5.10.6 · 全虚拟轴 · 每点一次 · 保留原始时间轴</small><h1>40ms缓冲：平滑性改善，运动中的跟随延后增加</h1>
<p class="notice">单块jerk RMS降低 <b>{summary['jerk_rms_reduction_percent']:.1f}%</b>，10Hz以上速度波动降低 <b>{summary['high_frequency_velocity_reduction_percent']:.1f}%</b>；此前约0.61°末点过冲降到小于0.001°的数值量级。单块低速停稳约 <b>{b['settled_s']:.3f} s</b>。这些是虚拟软件目标的结果，不是真实电机无振动证明。</p>
<p>默认选用ω=30，保留40ms、30Hz、225°/s²与5000°/s³约束。将参考速度、参考加速度的前馈权重从1降为0，使三阶受限跟踪主要响应位置参考，避免直接追逐相邻模型点差分产生的动态波动。接收不经过原生TG，模型时钟不放慢，上层无需重复发点或计算插值。</p>
<p><b>代价明确保留：</b>单块运动中跟随延后诊断估计从 {a['lag_estimate_ms']} ms增至 <b>{b['lag_estimate_ms']} ms</b>；原始时间轴十二轴合并RMS误差从 {a['original_timeline_rms_all_axes_deg']:.3f}°增至 <b>{b['original_timeline_rms_all_axes_deg']:.3f}°</b>。40ms仅是固定缓存，滤波产生的额外跟随延后也计入实际位置和时序。没有移动曲线来降低验收误差。</p>
<figure><a href="smoothness_comparison.png"><img src="smoothness_comparison.png" alt="位置速度加速度jerk对照"></a><figcaption>同一代表关节：四项动态统一对照；竖线为名义动作结束。</figcaption></figure>
<figure><a href="tradeoffs.png"><img src="tradeoffs.png" alt="三组参数取舍"></a><figcaption>三组候选独立SDK回放；选择均衡组继续九组验证。ω25更柔和，跟随延后也更大。</figcaption></figure>
<p>1000点有界构造轨迹名义33.333s，低速停稳约 <b>{long['settled_s']:.3f}s</b>，末点过冲最大 <b>{max(long['endpoint_overshoot_deg']):.4f}°</b>。构造连续块均明确标注，不能作为模型真实连续输出。各组还核对SDK目标与Plan一致、速度/加速度/jerk边界、4ms周期、断流制动和重启。</p>
<div class="table"><table><thead><tr><th>组</th><th>停稳 s</th><th>末点过冲 °</th><th>jerk RMS °/s³</th><th>原始时间轴RMS °</th><th>证据</th></tr></thead><tbody>{''.join(rows)}</tbody></table></div>
<h2>逐轴原始时间轴误差（°）</h2><p>运动窗口内相对原始30Hz零阶保持目标计算；没有扣除跟随延后。峰值是绝对跟踪误差，和末点过冲是不同指标。</p><div class="table"><table><thead><tr><th>轴</th><th>单块此前RMS</th><th>单块调整后RMS</th><th>单块调整后峰值</th><th>1000点调整后RMS</th><th>1000点调整后峰值</th></tr></thead><tbody>{''.join(per_axis)}</tbody></table></div>
<p>停稳观察口径：末点误差均≤0.1°且速度均≤0.5°/s，持续40ms。jerk RMS与加速度总变差使用原始0～名义时长+0.8s固定窗口；10Hz指标使用运动窗口内Hann窗FFT。断流/主动停止组窗口可能截断，其指标不用于平滑性排名。延后估计用原始点的线性参考做诊断拟合，不用于重算误差，也不能等同于严格时延上界。</p>
<p>原始时间轴误差、逐轴动态、采样一致性、参数及指纹均保存。高频速度波动降低只能说明软件指令更平缓；尚未做真实电机、负载和结构振动验收。</p>
<p><a href="../comparison.json">完整对照指标</a> · <a href="../verification.json">核验结果</a> · <a href="../manifest.json">原始记录校验</a> · <a href="../records.tar.gz">原始记录</a> · <a href="../client_api_smoke.json">上层客户端实测</a> · <a href="../../{screen.name}/manifest.json">候选组记录</a> · <a href="../../{baseline.name}/report/index.html">此前40ms报告</a> · <a href="../../../平滑性调整结论.txt">中文结论与复现</a></p></main></html>'''
    (output/'index.html').write_text(page)
    return summary


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('results',type=Path);p.add_argument('--baseline',type=Path,default=Path('joint_tracking/results/timed40-v1'));p.add_argument('--screen',type=Path,default=Path('joint_tracking/results/smooth-scan-v1'));a=p.parse_args()
    result=generate(a.results,a.baseline,a.screen);print(json.dumps({k:result[k] for k in ['selected','jerk_rms_reduction_percent','high_frequency_velocity_reduction_percent']},ensure_ascii=False,indent=2))
