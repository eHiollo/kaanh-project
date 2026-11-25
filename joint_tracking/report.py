"""Read-only Chinese timing report. No controller or network connection is made.

Usage: python report.py RESULTS --output REPORT_DIRECTORY
"""
import argparse
import html
import json
import os
from pathlib import Path
from urllib.parse import quote

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager


COLORS = {'follower_aj': '#2479a8', 'follower_aj_tg': '#d18b24',
          'follower_aj_direct': '#718154'}
NAMES = {'follower_aj': 'Absolute2', 'follower_aj_tg': 'TG',
         'follower_aj_direct': 'Direct'}


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


def collect(root):
    """Include uncreated suite cases, without constructing a controller Session."""
    expected = {}
    try:
        from suite import cases
        expected = {c.name: vars(c) for c in cases()}
    except ImportError:
        pass
    names = set(expected)
    names.update(p.name for p in root.iterdir() if p.is_dir()
                 and any((p / f).exists() for f in ('run.json', 'metrics.json', 'trajectory.npz')))
    rows = []
    for name in names:
        folder = root / name
        row = dict(name=name, folder=folder, case=expected.get(name, {}),
                   status='pending', run={}, metrics={}, issue='')
        try:
            if (folder / 'run.json').exists():
                row['run'] = read_json(folder / 'run.json')
                row['case'] = row['run'].get('case', row['case'])
            if (folder / 'metrics.json').exists():
                row['metrics'] = read_json(folder / 'metrics.json')
                row['case'] = row['metrics'].get('case', row['case'])
            if row['run'].get('run_status') == 'failed' or row['metrics'].get('run_status') == 'failed':
                row['status'] = 'failed'
                row['issue'] = row['run'].get('failure') or row['metrics'].get('failure', '')
            elif (folder / 'analysis_error.txt').exists():
                row['status'] = 'failed'
                row['issue'] = (folder / 'analysis_error.txt').read_text(encoding='utf-8')
            elif row['metrics'].get('run_status') == 'recorded':
                row['status'] = 'recorded'
        except (ValueError, OSError) as error:
            row['issue'] = '文件尚未完整写入或读取失败：' + str(error)
        rows.append(row)
    order = {name: i for i, name in enumerate(expected)}
    return sorted(rows, key=lambda row: (order.get(row['name'], 10000), row['name']))


def configure_plot():
    font = Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
    if font.exists():
        font_manager.fontManager.addfont(str(font))
        plt.rcParams['font.family'] = font_manager.FontProperties(fname=str(font)).get_name()
    plt.rcParams.update({'axes.spines.top': False, 'axes.spines.right': False,
                         'axes.unicode_minus': False, 'font.size': 10,
                         'axes.titleweight': 'bold', 'figure.facecolor': '#f7f8fa',
                         'axes.facecolor': '#ffffff', 'savefig.facecolor': '#f7f8fa'})


def number(value, digits=3):
    return f'{value:.{digits}f}' if isinstance(value, (float, int)) and np.isfinite(value) else '—'


def label(row):
    c = row['case']
    kind = NAMES.get(c.get('interface'), c.get('interface', '?'))
    suffix = f" · {c.get('mode', '?')} {c.get('hz', '?')} Hz"
    if c.get('interface') == 'follower_aj':
        suffix += f" · {c.get('percent', '?')}% / a{c.get('motor_acc_deg_s2', '?')}"
    if c.get('filtered'):
        suffix += ' · filter'
    if c.get('disturbance', 'none') != 'none':
        suffix += ' · ' + c['disturbance']
    if c.get('blocks', 1) > 1:
        suffix += f" · {c['blocks']}块"
    if c.get('planner_params'):
        suffix += ' · 参数覆盖'
    if c.get('mode') in ('historical','repeat60'):suffix+=' · 历史对照'
    elif c.get('mode')=='spline':suffix+=' · 插值对照'
    return kind + suffix


def scalar(row, key):
    if row['status'] != 'recorded':
        return np.nan
    value = row['metrics'].get(key)
    return float(value) if isinstance(value, (int, float)) and np.isfinite(value) else np.nan


def load_trace(row):
    meta = row['run']
    if 'origin_monotonic_ns' not in meta:
        raise ValueError('缺少原始时间原点')
    recording = Path(meta.get('recording_directory', row['name']))
    if not recording.is_absolute():
        recording = row['folder'].parent / recording
    fields = ['monotonic_ns', 'cycle'] + [p + str(j) for p in ('target', 'model') for j in range(12)]
    data = np.genfromtxt(recording / 'cycles.csv', delimiter=',', names=True, usecols=fields)
    data = np.atleast_1d(data)
    t = (data['monotonic_ns'] - meta['origin_monotonic_ns']) * 1e-9
    end = min(meta.get('analysis_end_s', np.inf),
              meta.get('main_end_s', meta.get('duration_s', 2 / 3) + 1.5))
    use = (t >= -.05) & (t < end)
    t, data = t[use], data[use]
    if len(t) < 3 or not np.all(np.diff(t) > 0):
        raise ValueError('缺少样本或时间不单调')
    target = np.rad2deg(np.column_stack([data['target' + str(j)] for j in range(12)]))
    model = np.rad2deg(np.column_stack([data['model' + str(j)] for j in range(12)]))
    if not np.isfinite(target).all() or not np.isfinite(model).all():
        raise ValueError('无效位置样本，禁止填零')
    with np.load(row['folder'] / 'trajectory.npz', allow_pickle=False) as tr:
        knots, q = tr['knots'].copy(), tr['q'].copy()
    return t, target, model, knots, q


def bar_panels(fig, axes, rows):
    y = np.arange(len(rows))
    colors = [COLORS.get(r['case'].get('interface'), '#758390') for r in rows]
    errors = [scalar(r, 'endpoint_error_at_deadline_deg') for r in rows]
    axes[0].barh(y, errors, color=colors, height=.66)
    axes[0].set_yticks(y, [label(r) for r in rows], fontsize=8)
    axes[0].invert_yaxis()
    axes[0].set_xlabel('截止时十二轴最大末点误差（°；辅助指标）')
    axes[0].set_title('原参考时刻 D + 33 ms 的末点状态', loc='left')
    for i, r in enumerate(rows):
        if r['status'] != 'recorded':
            axes[0].text(0, i, r['status'], va='center', color='#9b3e35')
    reached = [r['metrics'].get('completion', {}).get('0.1', {}).get('first_sustained_s') for r in rows]
    settled = [r['metrics'].get('completion', {}).get('0.1', {}).get('settled_s') for r in rows]
    deadlines = [r['metrics'].get('deadline_s', r['run'].get('primary_deadline_s', .699666667)) for r in rows]
    for i, (a, b, deadline) in enumerate(zip(reached, settled, deadlines)):
        axes[1].plot([deadline, deadline], [i-.32, i+.32], color='#cc5145', lw=2)
        if a is not None:
            axes[1].scatter(a, i-.12, color=colors[i], s=30, zorder=3)
        if b is not None:
            axes[1].scatter(b, i+.12, color=colors[i], marker='s', s=26, zorder=3)
        if a is None and rows[i]['status'] == 'recorded':
            axes[1].text(.015, i, '观察窗口内未到位', fontsize=8, va='center', color='#7b8793')
    axes[1].set_ylim(axes[0].get_ylim())
    axes[1].set_yticks([])
    axes[1].set_xlim(left=0)
    axes[1].set_xlabel('原始动作起点后的时间（s）；红线为原参考时刻')
    axes[1].set_title('● 0.1°到位　■ 同时速度≤0.5°/s', loc='left')
    for ax in axes:
        ax.grid(axis='x', alpha=.18)
        ax.set_axisbelow(True)


def figures(rows, output, issues):
    configure_plot()
    main = [r for r in rows if r['case'].get('disturbance', 'none') == 'none'
            and r['case'].get('blocks', 1) == 1]
    # Keep the main figure readable; remaining groups receive category figures.
    preferred=['absolute_raw30_p10',
               'absolute_raw30_p100','absolute_raw30_acc1000',
               'absolute_raw30_acc2500_after_init','absolute_raw30_params40',
               'tg_raw30_unfiltered','direct_raw30','absolute_spline60_p100',
               'absolute_spline125_p100','absolute_spline250_p100','direct_spline250']
    primary=[r for name in preferred for r in main if r['name']==name]
    if not primary:
        primary = rows[:12]
    h = max(7, len(primary) * .36 + 4)
    fig = plt.figure(figsize=(16, h), layout='constrained')
    grid = fig.add_gridspec(2, 2, height_ratios=[max(3, len(primary)*.36), 2.7])
    bar_panels(fig, [fig.add_subplot(grid[0, 0]), fig.add_subplot(grid[0, 1])], primary)
    trace_ax = fig.add_subplot(grid[1, :])
    picks=[r for name in ['absolute_raw30_p10','absolute_raw30_p100',
                          'tg_raw30_unfiltered','direct_raw30']
           for r in rows if r['name']==name and r['status']=='recorded']
    for i, row in enumerate(picks):
        try:
            t, target, model, knots, q = load_trace(row)
            axis = int(np.argmax(np.ptp(q, axis=0)))
            line, = trace_ax.plot(t, target[:, axis], lw=1.5, label=label(row) + ' 电机目标')
            trace_ax.plot(t, model[:, axis], ls=':', lw=.8, alpha=.7, color=line.get_color())
            if i == 0:
                trace_ax.step(np.r_[knots, 1.8], np.r_[q[:, axis], q[-1, axis]],
                              where='post', color='#202b38', lw=1.5,
                              ls='--', label='30 Hz 原始目标')
                trace_ax.set_title(f'代表关节 ee{axis//6}_j{axis%6+1} · 实线电机目标 / 点线模型位置 · 无时间平移', loc='left')
                trace_ax.axvline(row['metrics'].get('deadline_s', .699666667), color='#cc5145', ls='--', lw=1)
        except (ValueError, OSError, KeyError) as error:
            issues.append(row['name'] + ' 曲线读取失败：' + str(error))
    trace_ax.set(xlabel='原始 CLOCK_MONOTONIC 动作时间（s）', ylabel='绝对角度（°）', xlim=(-.03, 1.8))
    trace_ax.grid(alpha=.18)
    if picks:
        trace_ax.legend(fontsize=8, ncol=2, loc='upper left')
    else:
        trace_ax.text(.5, .5, '等待已完成的原始记录', ha='center', transform=trace_ax.transAxes)
    fig.suptitle('30 Hz 动作执行时序｜固定频率发送，由 kaanhbin 处理', fontsize=18, fontweight='bold')
    fig.savefig(output / 'overview.png', dpi=150)
    plt.close(fig)
    assets = [('总览', 'overview.png')]
    groups = [('absolute', 'Absolute2 全部测试', [r for r in rows if r['case'].get('interface') == 'follower_aj']),
              ('tg', 'TG 全部测试', [r for r in rows if r['case'].get('interface') == 'follower_aj_tg']),
              ('direct', 'Direct 全部测试', [r for r in rows if r['case'].get('interface') == 'follower_aj_direct'])]
    for slug, title, group in groups:
        if not group:
            continue
        fig, axes = plt.subplots(1, 2, figsize=(16, max(4, len(group)*.43+1.6)),
                                 layout='constrained', gridspec_kw={'width_ratios': [1.1, 1]})
        bar_panels(fig, axes, group)
        fig.suptitle(title + '｜原时间轴 / 虚拟轴', fontsize=16)
        name = 'overview_' + slug + '.png'
        fig.savefig(output / name, dpi=150)
        plt.close(fig)
        assets.append((title, name))
    pipeline=pipeline_figure(rows,output,issues)
    if pipeline:assets.append(('接收回调与TG插入耗时',pipeline))
    return assets


def pipeline_figure(rows,output,issues):
    selected=[r for name in ['absolute_raw30_p100','absolute_raw30_bounded_blocks10','tg_raw30_bounded_blocks10',
                            'absolute_spline60_p100','absolute_spline125_p100',
                            'absolute_spline250_p100']
              for r in rows if r['name']==name and (r['folder']/'run.json').exists()]
    if not selected:return None
    fig,axes=plt.subplots(len(selected),2,figsize=(15,len(selected)*2.5),layout='constrained',squeeze=False)
    for row,ax in zip(selected,axes):
        try:
            meta=row['run'];folder=row['folder']
            recording=folder.parent/meta['recording_directory']
            events=np.genfromtxt(recording/'events.csv',delimiter=',',names=True,
                                 usecols=('monotonic_ns','end_ns','kind'))
            times=(events['monotonic_ns']-meta['origin_monotonic_ns'])*1e-9
            end=meta.get('main_end_s',meta.get('analysis_end_s',meta['duration_s']+1.5))
            events=events[(times>=0)&(times<end)]
            sent=[json.loads(x) for x in (folder/'sent.jsonl').read_text().splitlines()]
            n=len(sent)
            schedule=[x['scheduled_s'] for x in sent]
            ax[0].plot(np.arange(1,n+1),schedule,'--',c='#35465a',label='名义发送时间')
            for kind,color,name in [(0,'#3486ac','SDK回调开始'),(1,'#d27a37','普通队列加入')]:
                e=events[events['kind']==kind]
                ax[0].plot(np.arange(1,len(e)+1),(e['monotonic_ns']-meta['origin_monotonic_ns'])*1e-9,
                           c=color,label=name)
            ax[0].axhline(meta['primary_deadline_s'],c='#c94c40',lw=1,ls=':',label='原D+33ms参考')
            ax[0].set(title=label(row),ylabel='原时间轴（s）',xlabel=f'已发送帧序号（共{n}帧）')
            tg=events[events['kind']==3]
            cost=(tg['end_ns']-tg['monotonic_ns'])*1e-6
            ax[1].plot(np.arange(1,len(tg)+1),cost,c='#8c629f',label='同步TG插入耗时')
            ax[1].axhline(1000/row['case'].get('hz',30),c='#c94c40',ls=':',label='输入帧间隔')
            ax[1].set(xlabel='SDK已处理帧序号',ylabel='毫秒',title='时间花在何处：逐帧实测')
            for a in ax:a.grid(alpha=.15);a.legend(fontsize=8)
        except (ValueError,OSError,KeyError) as error:
            issues.append(row['name']+' pipeline图失败：'+str(error))
    fig.suptitle('固定频率发完 ≠ 控制器及时处理｜无时间平移',fontsize=16)
    fig.savefig(output/'pipeline.png',dpi=140);plt.close(fig)
    return 'pipeline.png'


def generate(root, output):
    root, output = Path(root).resolve(), Path(output).resolve()
    if not root.is_dir():
        raise ValueError('结果目录不存在：' + str(root))
    output.mkdir(parents=True, exist_ok=True)
    rows, issues = collect(root), []
    assets = figures(rows, output, issues)
    esc = lambda s: html.escape(str(s), quote=True)
    def link(path, title):
        if not path.exists():
            return ''
        return f'<a href="{quote(os.path.relpath(path, output), safe="/.")}">{esc(title)}</a>'
    records = []
    for row in rows:
        c, m, run = row['case'], row['metrics'], row['run']
        completion = m.get('completion', {}).get('0.1', {})
        valid = m.get('sampling_acceptance_valid')
        validity = '有效' if valid is True else '无效' if valid is False else '未知'
        errors = m.get('controller_errors')
        status = row['status']
        note = row['issue']
        if note:
            issues.append(row['name'] + '：' + note)
        acc = c.get('motor_acc_deg_s2')
        effective = m.get('effective_amax_rad')
        if effective:
            finite = np.asarray(effective, dtype=float)
            finite = finite[np.isfinite(finite)]
            if len(finite):
                acc = f'{number(acc, 0)} / {number(float(np.rad2deg(finite).max()), 1)}有效'
        folder = row['folder']
        links = ' · '.join(filter(None, [link(folder / f, title) for f, title in
                                         [('tracking.png', '十二轴曲线'), ('dynamics.png', '动态/队列'),
                                          ('metrics.json', '指标'), ('run.json', '参数/运行')]]))
        deadline = m.get('deadline_s', run.get('primary_deadline_s'))
        records.append('<tr>' + ''.join('<td>' + str(x) + '</td>' for x in [
            esc(row['name']), f'<span class="{status}">{status}</span>',
            esc('单次发送' if c.get('mode')=='raw30' else '历史重复对照' if c.get('mode') in ('repeat60','historical') else '外插对照'),
            esc(c.get('hz', '—')), esc(c.get('percent', '—') if c.get('interface') == 'follower_aj' else '—'),
            esc(acc if acc is not None else '—'), number(deadline),
            number(m.get('endpoint_error_at_deadline_deg')), number(completion.get('first_sustained_s')),
            number(completion.get('settled_s')), esc(errors if errors is not None else '未知'),
            esc(validity), links]) + '</tr>')
    counts = {s: sum(r['status'] == s for r in rows) for s in ('recorded', 'failed', 'pending')}
    sections = ''.join(f'<figure><figcaption>{esc(title)}</figcaption><a href="{asset}"><img src="{asset}" alt="{esc(title)}"></a></figure>' for title, asset in assets)
    issue_html = '<ul>' + ''.join('<li>' + esc(i) + '</li>' for i in issues) + '</ul>' if issues else '<p>本次报告读取未发现文件错误。</p>'
    document = '''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>30 Hz 关节动作时序报告</title><style>
body{margin:0;background:#f3f5f7;color:#243144;font:15px/1.7 system-ui,"Noto Sans CJK SC",sans-serif}main{max-width:1600px;margin:auto;padding:36px}h1{font-size:30px;line-height:1.3}p{max-width:1100px}.lead{font-size:18px}.notice{border-left:4px solid #cf6655;background:#fff4ef;padding:14px 20px}.stats{display:flex;gap:22px;flex-wrap:wrap}.stats span,figure,.table{background:white;border-radius:10px;padding:16px}figure{margin:24px 0}figcaption{font-size:18px;font-weight:700;margin-bottom:10px}img{width:100%;display:block}.table{overflow:auto}table{border-collapse:collapse;width:100%;font-size:12px;white-space:nowrap}th,td{padding:11px 10px;text-align:left;border-bottom:1px solid #e8edf2}th{background:#edf2f6}td:first-child{font-weight:600}a{color:#176b99}.failed{color:#b34538}.pending{color:#a27d28}.recorded{color:#357a63}code{background:#edf1f5;padding:2px 5px}small{color:#64748b}h2{margin-top:34px}@media(max-width:700px){main{padding:15px}h1{font-size:24px}}
</style><main><small>厂商 SDK 虚拟轴 · 原始时间轴 · 可追溯记录</small><h1>20 个模型点，执行能否跟上 0.67 秒？</h1>
<p class="lead">最终要求：每个模型点只发送一次，按固定频率送入 kaanhbin，由控制器处理时序与平滑。用户已放宽0.70秒硬性到位要求；主要比较实际用时、连续输入是否积压和动态平顺性。重复发送仅为历史对照，外部样条仅为诊断对照。位置精度作为辅助观察。</p>
<p class="notice">虚拟轴结果仅证明控制软件链路表现，不能证明真实电机的跟踪精度、稳定性或不振动。本报告不建议将任一接口直接上线。</p>
<div class="stats">COUNTS</div><p><small>recorded 仅表示完成采样，不表示时序通过。failed 表示测试异常或接收处理超时；pending 表示尚未测试。</small></p>
<p>时间从每组保存的 <code>origin_monotonic_ns</code> 起算；不使用曲线事后平移。20 点时间窗 D = 20/30 = 0.666667 s。原 D + 0.033 = <b>0.699667 s（图表约为0.700 s）</b>现在仅为诊断参考，<b>不作为当前硬性通过条件</b>。构造三块D = 2 s，十块D = 6.666667 s；各图红线均为自己的原D+33ms参考。</p>
<p>● 到位：十二轴末点误差均≤0.1°，持续40 ms。■ 停稳：同样满足误差条件且十二轴速度均≤0.5°/s，持续40 ms。两者都是辅助观测阈值，metrics另有0.01/0.3/0.5/1°结果。未观测到的时间显示“—”，不当作零。末点误差取该组原D+33ms参考时刻；位置接近不等于全部目标已处理，详见all_targets_available_s。出现控制器错误或sampling无效时，仅供诊断。</p>
SECTIONS<h2>全部测试与原始证据</h2><p>加速度列单位°/s²；“设定 / 有效”为电机配置上限与截获的规划器最大有效上限（若可用）。输入倍率只适用于 Absolute2；TG / Direct 的“—”不表示零倍率。recorded 表示记录及指标已生成，不表示达到时序目标；pending 包含尚未开始、运行中及待分析的组。</p>
<div class="table"><table><thead><tr><th>名称</th><th>状态</th><th>用途</th><th>输入 Hz</th><th>倍率 %</th><th>加速度</th><th>截止 s</th><th>末点误差 ° @≈0.700*</th><th>0.1°到位 s</th><th>停稳 s</th><th>controller_errors</th><th>sampling</th><th>证据</th></tr></thead><tbody>ROWS</tbody></table></div>
<p><small>* 多块组以表中自己的截止时间为准。模型位置与电机目标从原始弧度转换为度；代表曲线仅截取 main_end_s 与 analysis_end_s 的共同范围，停止重启后的样本不回填到原动作验收。分类图覆盖全部组。构造多块不是实际连续模型输出。旧组的末尾重启探针曾重复保持目标；三个原生接口主对照已按每点一次重新采集，详见README。</small></p>
<h2>读取与完整性记录</h2>ISSUES<p><small>数据目录：SOURCE。生成器仅读取已有文件，未运行控制器或连接端口。自然三次样条内部 C²；末点接保持可能存在速度跳变，详见各组 metrics.json 的 spline_boundary。</small></p></main></html>'''
    document = document.replace('COUNTS', ''.join(f'<span>{esc(k)} <b>{v}</b></span>' for k, v in counts.items()))
    document = document.replace('SECTIONS', sections).replace('ROWS', ''.join(records))
    document = document.replace('ISSUES', issue_html).replace('SOURCE', esc(root))
    (output / 'index.html').write_text(document, encoding='utf-8')
    return dict(output=str(output), cases=len(rows), **counts, read_issues=issues)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('results', type=Path)
    parser.add_argument('--output', type=Path, help='默认写入结果目录/report；不会改写已有原始记录')
    args = parser.parse_args()
    print(json.dumps(generate(args.results, args.output or args.results / 'report'), ensure_ascii=False, indent=2))
