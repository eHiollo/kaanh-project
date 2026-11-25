"""Chinese static report for the virtual custom Plan, with native comparisons."""
import argparse
import html
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from report import configure_plot, load_trace


def read(path):return json.loads(path.read_text())
def number(x):return '—' if x is None else f'{x:.3f}'


def trace(root,name):
    folder=root/name;run=read(folder/'run.json');rec=root/run['recording_directory']
    data=np.genfromtxt(rec/'stream_1_cycles.csv',delimiter=',',names=True)
    t=(data['monotonic_ns']-run['origin_monotonic_ns'])*1e-9
    p=np.rad2deg(np.column_stack([data['target'+str(j)] for j in range(12)]))
    with np.load(folder/'trajectory.npz') as tr:knots,q=tr['knots'].copy(),tr['q'].copy()
    return run,data,t,p,knots,q


def native_trace(root,name):
    folder=root/name
    row=dict(folder=folder,name=name,run=read(folder/'run.json'))
    return load_trace(row)


def delays(root,name,custom):
    folder=root/name;run=read(folder/'run.json')
    rec=root/run['recording_directory']
    if custom:
        ev=np.genfromtxt(rec/'stream_1_events.csv',delimiter=',',names=True)
    else:
        ev=np.genfromtxt(rec/'events.csv',delimiter=',',names=True)
        times=(ev['monotonic_ns']-run['origin_monotonic_ns'])*1e-9
        ev=ev[(ev['kind']==0)&(times>=0)&(times<run['main_end_s'])]
    sent=[json.loads(x) for x in (folder/'sent.jsonl').read_text().splitlines()]
    assert len(ev)==len(sent)
    return np.array([x['scheduled_s'] for x in sent]),(ev['monotonic_ns']-np.array([x['send_start_ns'] for x in sent]))*1e-6


def figures(root,native,output,buffer_reference=None):
    configure_plot();new='#198b85';old='#c27d38';reference='#344254'
    buffer_ms=round(read(root/'timed_raw30/run.json')['delay_s']*1000)
    fig=plt.figure(figsize=(16,11),layout='constrained');grid=fig.add_gridspec(2,2)
    for place,name,previous,title,limit in [
        (grid[0,0],'timed_raw30','absolute_raw30_p100','原样例：20点，每点一次',1.3),
        (grid[0,1],'timed_bounded10','absolute_raw30_bounded_blocks10','构造有界连续轨迹：200点，每点一次',13.2)]:
        ax=fig.add_subplot(place);run,data,t,p,knots,q=trace(root,name)
        nt,np_,_,_,_=native_trace(native,previous);axis=int(np.argmax(np.ptp(q,axis=0)))
        ax.step(np.r_[knots,limit],np.r_[q[:,axis],q[-1,axis]],where='post',color=reference,lw=1,ls='--',label='原始30Hz目标')
        ax.plot(nt,np_[:,axis],color=old,lw=1.4,label='原生Absolute2')
        ax.plot(t,p[:,axis],color=new,lw=1.4,label='自有定时Plan')
        if buffer_reference:
            _,_,bt,bp,_,_=trace(buffer_reference,name)
            ax.plot(bt,bp[:,axis],color='#8f78ad',lw=1,alpha=.85,label='此前100ms / 双点前瞻')
        ax.axvline(run['duration_s'],color='#c7524b',ls=':',label='名义动作时间结束')
        ax.set(title=title+f' · ee{axis//6}_j{axis%6+1}',xlabel='原始动作时间（s）',ylabel='角度（°）',xlim=(-.03,limit))
        ax.grid(alpha=.15);ax.legend(fontsize=8)
    ax=fig.add_subplot(grid[1,0]);labels=['20点原样例','三块平移构造','十块有界构造','五十块有界构造'];x=np.arange(4)
    choices=[('timed_raw30','absolute_raw30_p100'),('timed_blocks3','absolute_raw30_blocks3'),
             ('timed_bounded10','absolute_raw30_bounded_blocks10'),('timed_bounded50',None)]
    for i,(name,previous) in enumerate(choices):
        m=read(root/name/'metrics.json');duration=m['duration_s'];value=m['completion']['0.1']['settled_s']
        ax.bar(i+.17,value-duration,width=.3,color=new,label='自有Plan' if i==0 else None)
        ax.text(i+.17,value-duration+.04,f'{value:.2f}s',ha='center',fontsize=8)
        if previous:
            old_m=read(native/previous/'metrics.json');value=old_m['completion']['0.1']['settled_s']
            ax.bar(i-.17,value-duration,width=.3,color=old,label='原生Absolute2' if i==0 else None)
            ax.text(i-.17,value-duration+.04,f'{value:.2f}s',ha='center',fontsize=8)
        else:ax.text(i-.17,.08,'未测原生',rotation=90,ha='center',fontsize=8)
    ax.set_xticks(x,labels,fontsize=9);ax.set(title='名义时长之外的收敛时间 · 数字为总用时',ylabel='额外时间（s）；0.1° / 0.5°/s辅助观测')
    ax.grid(axis='y',alpha=.15);ax.legend(fontsize=8)
    small=grid[1,1].subgridspec(2,1)
    for place,base,name,is_custom,title,color in [
        (small[0,0],native,'absolute_raw30_bounded_blocks10',False,'原生：200点，接收延迟累积',old),
        (small[1,0],root,'timed_bounded50',True,'自有Plan：1000点，接收延迟保持毫秒以下',new)]:
        ax=fig.add_subplot(place);t,lag=delays(base,name,is_custom);ax.plot(t,lag,color=color,lw=1)
        ax.set(title=title,xlabel='名义发送时间（s）',ylabel='接收延迟（ms）');ax.grid(alpha=.15)
    fig.suptitle(f'自有定时Plan与原生接口｜统一原始时间轴｜固定{buffer_ms}ms缓冲全部计入',fontsize=17)
    fig.savefig(output/'comparison.png',dpi=150);plt.close(fig)

    run,data,t,p,knots,q=trace(root,'timed_raw30');nt,np_,_,_,_=native_trace(native,'absolute_raw30_p100')
    axis=int(np.argmax(np.ptp(q,axis=0)))
    fig,axes=plt.subplots(3,1,figsize=(14,10),sharex=True,layout='constrained')
    for tt,pp,color,label in [(nt,np_,old,'原生Absolute2'),(t,p,new,'自有定时Plan')]:
        values=pp[:,axis].copy();times=tt.copy()
        for order,ax in enumerate(axes,1):
            values=np.diff(values)/.004;times=(times[:-1]+times[1:])/2
            ax.plot(times,values,color=color,lw=1,label=label)
    for ax,label in zip(axes,['速度（°/s）','加速度（°/s²）','jerk（°/s³）']):ax.set_ylabel(label);ax.grid(alpha=.15);ax.set_xlim(-.02,1.3)
    axes[0].legend();axes[-1].set_xlabel('原始动作时间（s）；均按4ms电机目标差分，无曲线平移')
    fig.suptitle(f'代表关节 ee{axis//6}_j{axis%6+1} 的动态对照｜软件目标，非真实电机反馈',fontsize=16)
    fig.savefig(output/'dynamics_compare.png',dpi=150);plt.close(fig)

    run,data,t,p,knots,q=trace(root,'timed_bounded50');axis=int(np.argmax(np.ptp(q,axis=0)))
    v=np.rad2deg(data['velocity'+str(axis)])
    fig,axes=plt.subplots(2,2,figsize=(16,7),layout='constrained')
    for col,limits,title in [(0,(-.03,2.4),'前几块：块边界继续运动'),(1,(run['duration_s']-.9,run['duration_s']+.9),'最终结束：按动态限制收敛')]:
        axes[0,col].step(knots,q[:,axis],where='post',ls='--',lw=.9,c=reference,label='30Hz构造目标')
        axes[0,col].plot(t,p[:,axis],c=new,lw=1.2,label='SDK电机目标（与Plan核对一致）')
        axes[1,col].plot(t,v,c=new,lw=1)
        for boundary in np.arange(1,50)*20/30+run['delay_s']:
            if limits[0]<boundary<limits[1]:
                for ax in axes[:,col]:ax.axvline(boundary,c='#b6bec6',ls=':',lw=.8)
        axes[0,col].set(title=title,ylabel='角度（°）');axes[1,col].set(ylabel='速度（°/s）',xlabel='原始动作时间（s）')
        for ax in axes[:,col]:ax.set_xlim(limits);ax.grid(alpha=.15)
        axes[0,col].legend(fontsize=8)
    fig.suptitle('1000点 / 50块有界合成轨迹｜竖线为控制器模型时钟的块边界',fontsize=16)
    fig.savefig(output/'continuity.png',dpi=150);plt.close(fig)


def generate(root,native=None,buffer_reference=None):
    root=Path(root).resolve();native=Path(native).resolve() if native else root.parent/'fresh-v1'
    buffer_reference=Path(buffer_reference).resolve() if buffer_reference else None
    output=root/'report';output.mkdir(exist_ok=True)
    rows=[]
    for p in sorted(root.glob('*/metrics.json')):rows.append((p.parent.name,read(p),read(p.parent/'run.json')))
    assert len(rows)==9 and all(m['verified'] for _,m,_ in rows),'all nine cases must verify before publication'
    figures(root,native,output,buffer_reference)
    esc=lambda s:html.escape(str(s))
    table=[]
    for name,m,r in rows:
        c=m['completion']['0.1'];transport=m['transport']
        overshoot=max(m['endpoint_overshoot_deg']) if m.get('endpoint_overshoot_deg') is not None else None
        table.append('<tr>'+''.join('<td>'+x+'</td>' for x in [esc(name),str(transport['sent']),number(m['duration_s']),number(c['position_s']),number(c['settled_s']),number(overshoot),
            number(transport['wire_to_receiver_ms']['max']),number(transport['receiver_to_rt_ms']['max']),number(m['execution_cost_us']['max']),str(m['before_stop']['reason']),
            f'<a href="../{name}/tracking.png">十二轴</a> · <a href="../{name}/dynamics.png">动态</a> · <a href="../{name}/metrics.json">指标</a> · <a href="../{name}/run.json">参数</a>'])+'</tr>')
    a=read(root/'timed_raw30/metrics.json');b=read(root/'timed_bounded50/metrics.json')
    images=''.join(f'<figure><a href="{p}"><img src="{p}" alt="{title}"></a><figcaption>{title}</figcaption></figure>' for p,title in [('comparison.png','原生接口与新Plan：时序和接收延迟'),('dynamics_compare.png','速度、加速度和jerk：同一关节、同一差分方法'),('continuity.png','连续块边界与最终收敛')])
    page='''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>自有定时Plan虚拟验证</title><style>
body{margin:0;background:#f3f6f7;color:#263544;font:15px/1.8 system-ui,"Noto Sans CJK SC",sans-serif}main{max-width:1550px;margin:auto;padding:32px}h1{font-size:30px}a{color:#087d80}p{max-width:1150px}.notice{padding:15px 20px;background:#e6f3ef;border-left:4px solid #198b85}figure,.table{margin:25px 0;background:white;padding:18px;border-radius:10px}img{width:100%;display:block}figcaption{font-weight:600;padding-top:10px}table{border-collapse:collapse;font-size:12px;white-space:nowrap;width:100%}th,td{padding:10px;border-bottom:1px solid #e8edef;text-align:left}th{background:#e8f2f2}.table{overflow:auto}small{color:#687c88}code{background:#e5eded;padding:2px 5px}</style><main>
<small>SDK 2.5.10.6 · 全虚拟轴 · 每个模型点只发送一次</small><h1>自有定时Plan：连续输入不再积成秒级延迟</h1>
<p class="notice">九组正式回放通过软件一致性、运动限制、时钟和预期停止行为检查。20点原样例低速停稳约 <b>SINGLE s</b>；1000点有界构造轨迹名义33.33 s，低速停稳约 <b>LONG s</b>。用户已放宽0.70 s硬性到位要求，当前保留全部实际延迟，不把曲线平移成“跟上”。</p>
<p>新入口接收数据后直接进入有界RT缓存，主动作期间原厂TG插入调用数均为零。控制器以4 ms周期做五次插补和受限跟踪，本轮固定BUFFER ms缓冲、225°/s²加速度上限、5000°/s³ jerk上限。限制造成的误差与尾部收敛均计入；原生接口在单块样例上仍可能更快，新Plan解决的是连续流积压和动态约束。</p>
BUFFER_NOTE
<p><b>末点过冲仍需改进：</b>20点原样例沿末段运动方向的最大过冲为 <b>OVERSHOOT°</b>。降低缓冲后仍存在末尾越过目标再收敛，不能把本轮软件检查通过解释成“振动问题已解决”或“可放心上实机”。本轮先确认固定频率单次输入与连续时序，后续需要继续改进末点制动和跟踪动态。</p>
<p>● 表中0.1°到位：十二轴末点误差均≤0.1°、持续40 ms。低速停稳另要求速度≤0.5°/s，持续40 ms。这些是辅助观测阈值，metrics另有0.01/0.3/0.5/1°结果。参考进入Holding后，输出仍可能处于收敛过程；全部点进入RT缓存也不等于已经执行到末点。</p>
<p><b>验证仅针对虚拟轴软件链路。</b>原型在代码中拒绝真实轴，没有修改现场XML或部署到现场启动脚本，不能用本报告证明真实电机无振动。三块平移、十块/五十块正弦及相同位置独立帧均是明确标注的构造数据。</p>
IMAGES<h2>全部正式测试</h2><p>断流和运行中停止组的“—”表示主动制动后未执行到原动作末点；该结果验证的是中止行为。原因0=正常，1=手动停止，2=前瞻窗口下溢，3=序号缺口。没有final的结束按断流制动处理。每组另验证了重启和拒绝旧流数据；不同index的位置相等仍是独立帧，每帧只发送一次。</p>
<div class="table"><table><thead><tr><th>组</th><th>发送帧</th><th>名义 s</th><th>0.1°到位 s</th><th>低速停稳 s</th><th>末点过冲 °</th><th>最大接收 ms</th><th>接收→RT ms</th><th>最大RT计算 μs</th><th>停止前原因</th><th>证据</th></tr></thead><tbody>ROWS</tbody></table></div>
<p>每组SDK实际电机目标与Plan记录一致，采样周期连续，无SDK错误，速度/加速度/jerk均在声明限制内。所有误差保留原始模型时间轴；曲线差分统一使用4 ms控制周期。原始CSV与校验见<a href="../manifest.json">manifest</a>、<a href="../records.tar.gz">记录压缩包</a>。</p>
<p><a href="../../../定时Plan原型说明.txt">实现、协议与复现命令</a> · <a href="../../fresh-v1/report/index.html">此前38组原生接口报告</a> · <a href="../client_api_smoke.json">上层客户端验证</a></p></main></html>'''
    note=''
    if buffer_reference:
        previous=read(buffer_reference/'timed_raw30/metrics.json')
        note=f'<p>40 ms版本使用单点前瞻和后向节点导数，保持相邻插补段C²连续；此前100 ms版本使用双点前瞻和中心导数。因此是两种可运行设置的比较，不能把差异全部归因于缓冲参数。此前20点低速停稳为{number(previous["completion"]["0.1"]["settled_s"])} s。<a href="../../{buffer_reference.name}/report/index.html">100 ms报告</a>保留原始结果与二进制。</p>'
    page=page.replace('OVERSHOOT',number(max(a['endpoint_overshoot_deg']))).replace('BUFFER_NOTE',note).replace('BUFFER',str(round(a['configured_buffer_s']*1000))).replace('SINGLE',number(a['completion']['0.1']['settled_s'])).replace('LONG',number(b['completion']['0.1']['settled_s'])).replace('IMAGES',images).replace('ROWS',''.join(table))
    (output/'index.html').write_text(page)
    return dict(cases=len(rows),verified=True,report=str(output/'index.html'))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('results',type=Path);p.add_argument('--native',type=Path);p.add_argument('--buffer-reference',type=Path)
    a=p.parse_args();print(json.dumps(generate(a.results,a.native,a.buffer_reference),ensure_ascii=False,indent=2))
