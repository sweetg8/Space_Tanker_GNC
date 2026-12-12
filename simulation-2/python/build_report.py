"""Build a local results gallery from completed, validated simulation outputs."""
import argparse
import csv
import json
import math
from pathlib import Path


def build(folder):
    folder = Path(folder)
    cfg = json.loads((folder/'config.json').read_text())
    cross = json.loads((folder/'cross_validation.json').read_text())
    with (folder/'monte_carlo.csv').open() as f:
        mc = list(csv.DictReader(f))
    labels = ['正常接近與 Capture Ready', '接近途中感測器失效', '最終接近光學感測器失效']
    interpretations = [
        'Camera 與 LiDAR 約束對接埠的方向與距離；GNSS 提供相對位置／速度，IMU 連續傳播，星象儀校正姿態與協助估測陀螺儀零偏。零偏仍有殘差。',
        '星象儀 450–550 s 中斷期間姿態不確定度增大，恢復後收斂。光學導航逾時觸發撤退；GNSS 在 800 s 失效後，IMU 推算的平移誤差逐漸累積。',
        'GNSS 與 IMU 可維持撤退導航，但無法取代近距離光學安全條件；失去 Camera／LiDAR 後仍中止最終接近。撤退加速度由推進器提供，並計入 ΔV。']
    rows, sections = [], []
    for i, (name, label) in enumerate(zip(cfg['scenarios'], labels)):
        summary = json.loads((folder/name/'mission_summary.json').read_text())
        runs = [row for row in mc if int(float(row['scenario_id'])) == i]
        passed = sum(int(float(row['success'])) for row in runs)
        capture, abort = summary['capture_time_s'], summary['abort_time_s']
        event = f'Capture Ready {capture:.1f} s' if capture is not None else f'Abort {abort:.1f} s'
        rows.append(f'<tr><td>{label}</td><td>{event}</td><td>{summary["proximity_used_mps"]:.4f}</td>'
                    f'<td>{summary["remaining_mps"]:.4f}</td><td>{passed}/{len(runs)}</td></tr>')
        cards = ''.join(f'<figure><a href="{name}/{file}.png"><img loading="lazy" src="{name}/{file}.png" alt="{title}"></a>'
                        f'<figcaption>{title}</figcaption></figure>' for file, title in [
                            ('overview','軌跡、姿態與任務模式'),('sensor_fusion','感測器融合與零偏估測'),
                            ('capture_envelope','捕獲門檻：真值與估測'),('delta_v_budget','ΔV 預算與各階段消耗')])
        envelope = ''
        if capture is not None:
            values = summary['capture_dwell_worst_truth_SI']
            titles = ['橫向誤差 (m)','相對姿態 (deg)','軸向速度 (m/s)','橫向速度 (m/s)','相對角速度 (deg/s)']
            scales = [1,180/math.pi,1,1,180/math.pi]
            erows = ''.join(f'<tr><td>{title}</td><td>{value*scale:.6g}</td><td>{limit*scale:.6g}</td></tr>'
                            for title,value,limit,scale in zip(titles,values,cfg['captureLimits'],scales))
            envelope = '<p>Capture Ready 前連續 5 秒的最差真值：</p><table><tr><th>指標</th><th>最差值</th><th>門檻</th></tr>'+erows+'</table>'
        sections.append(f'<section><h2>{label}</h2><p>{interpretations[i]}</p>{envelope}<video controls preload="metadata" src="{name}/rendezvous.mp4"></video>'
                        f'<p><a href="{name}/trajectory.csv">10 Hz 狀態 CSV</a> · '
                        f'<a href="{name}/capture_envelope.csv">100 Hz 捕獲檢查 CSV</a> · '
                        f'<a href="{name}/mission_summary.json">任務摘要</a></p><div class="grid">{cards}</div></section>')
    maximum = max(v['max_absolute_error'] for v in cross['scenarios'].values())
    body = f'''<!doctype html><html lang="zh-Hant"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Space Tanker GNC 模擬結果</title>
<style>body{{font:17px/1.65 system-ui,sans-serif;max-width:1250px;margin:auto;padding:28px;color:#173246;background:#f4f7fa}}
h1,h2{{line-height:1.3}}section,header{{background:white;border-radius:12px;padding:24px;margin:20px 0}}
table{{border-collapse:collapse;width:100%;font-size:15px}}td,th{{padding:10px;text-align:left;border-bottom:1px solid #dce4e9}}
video{{width:100%;max-height:650px;background:#142c40}}img{{width:100%;height:auto}}figure{{margin:0}}a{{color:#0968a8}}
.grid{{display:grid;grid-template-columns:1fr 1fr;gap:24px}}figcaption{{font-size:14px}}.note{{background:#eaf2f7;padding:16px}}
@media(max-width:800px){{.grid{{grid-template-columns:1fr}}body{{padding:10px}}section{{padding:12px}}table{{font-size:12px}}}}</style>
<header><h1>Space_Tanker_GNC 模擬結果</h1><p>500 km · 350 kg · 任務 ΔV 250 m/s · IMU 100 Hz / 控制 10 Hz</p>
<p>Infinity Leo2MP · μRVS LiDAR · LEORIX GNSS · Auriga dual heads · LN-200S IMU</p>
<p class="note">設備名稱與頻率採已確認配置；精度與零偏仍為暫定模型。Capture Ready 是預接觸條件通過，尚未模擬機械對接。
加熱器不納入；功率只做配置紀錄，不模擬電池。其他任務階段的 200 m/s 是預留額，非本段實際消耗。</p>
<table><tr><th>情境</th><th>事件</th><th>本段 ΔV (m/s)</th><th>剩餘 (m/s)</th><th>Monte Carlo 通過</th></tr>{''.join(rows)}</table>
<p>Python 100 Hz 獨立重算：{'通過' if cross['passed'] else '未通過'}；最大逐欄絕對差 {maximum:.3e}，門檻 {cfg['crossTolerance']:.1e}。
每情境 30 次 Monte Carlo；樣本通過率不等於飛行可靠度認證。</p>
<p><a href="config.json">完整設定</a> · <a href="cross_validation.json">Python 驗證</a> · <a href="monte_carlo.csv">Monte Carlo CSV</a> ·
<a href="equipment_budget.csv">設備預算 CSV</a></p></header>{''.join(sections)}
<section><h2>Monte Carlo 與設備預算</h2><img src="monte_carlo.png" alt="Monte Carlo 統計">
<img src="equipment_budget.png" alt="設備功率與資料流量"><p>感測器配置合計 68.5 W；1400 s 全開配置能量 26.6389 Wh。
導航產品 23.68 kbps，不含原始影像及封包額外負擔。未知峰值保留待定。</p></section></html>'''
    (folder/'index.html').write_text(body, encoding='utf-8')
    print('Built local results gallery:', folder/'index.html')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--results', type=Path, required=True)
    build(parser.parse_args().results)
