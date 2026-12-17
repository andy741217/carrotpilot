#!/usr/bin/env python3
"""Standalone, offline illustrative vehicle simulation. No vehicle or CAN I/O."""
import argparse
import html
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path


@dataclass(frozen=True)
class Vehicle:
  # Hypothetical single-track vehicle, not a Kia or Panda calibration.
  mass: float = 1600.0
  wheelbase: float = 2.8
  front_cg: float = 1.25
  yaw_inertia: float = 2700.0
  front_stiffness: float = 85000.0
  rear_stiffness: float = 90000.0
  friction: float = 0.85
  steering_ratio: float = 15.0
  motor_tau: float = 0.18
  wheel_rate_deg_s: float = 100.0
  wheel_accel_deg_s2: float = 450.0


@dataclass(frozen=True)
class Response:
  name: str
  filter_tau: float


BASELINE = Response('基準', 0.35)
VARIANT = Response('較短濾波延遲', 0.12)
DT = 0.01


def clamp(x, low, high):
  return min(max(x, low), high)


def smoothstep(x):
  x = clamp(x, 0.0, 1.0)
  return x * x * x * (10 + x * (-15 + 6 * x))


def turn(t, sign, speed_kph=20, curvature=.025):
  envelope = smoothstep((t - 1.5) / 1.5) * (1 - smoothstep((t - 5.5) / 1.5))
  return speed_kph / 3.6, sign * curvature * envelope


def s_curve(t):
  u = clamp((t - 1) / 6, 0, 1)
  return 50 / 3.6, 0.008 * math.sin(2 * math.pi * u) * math.sin(math.pi * u) ** 2


def forces(state, speed, delta, car):
  vy, yaw = state[:2]
  lf, lr = car.front_cg, car.wheelbase - car.front_cg
  front_load = car.mass * 9.81 * lr / car.wheelbase
  rear_load = car.mass * 9.81 * lf / car.wheelbase
  af = delta - math.atan2(vy + lf * yaw, speed)
  ar = -math.atan2(vy - lr * yaw, speed)
  fmax, rmax = car.friction * front_load, car.friction * rear_load
  fyf = fmax * math.tanh(car.front_stiffness * af / fmax)
  fyr = rmax * math.tanh(car.rear_stiffness * ar / rmax)
  return fyf, fyr, max(abs(fyf / fmax), abs(fyr / rmax))


def derivative(state, speed, delta, car):
  vy, yaw, heading = state[:3]
  fyf, fyr, _ = forces(state, speed, delta, car)
  front = fyf * math.cos(delta)
  vy_dot = (front + fyr) / car.mass - speed * yaw
  yaw_dot = (car.front_cg * front - (car.wheelbase - car.front_cg) * fyr) / car.yaw_inertia
  return (vy_dot, yaw_dot, yaw, speed * math.cos(heading) - vy * math.sin(heading),
          speed * math.sin(heading) + vy * math.cos(heading))


def integrate(state, speed, delta, car, dt):
  def shifted(k, h):
    return tuple(x + h * y for x, y in zip(state, k))

  k1 = derivative(state, speed, delta, car)
  k2 = derivative(shifted(k1, dt / 2), speed, delta, car)
  k3 = derivative(shifted(k2, dt / 2), speed, delta, car)
  k4 = derivative(shifted(k3, dt), speed, delta, car)
  return tuple(x + dt / 6 * (a + 2 * b + 2 * c + d) for x, a, b, c, d in zip(state, k1, k2, k3, k4))


def simulate(profile, duration, response, car=Vehicle(), dt=DT):
  if dt <= 0 or response.filter_tau <= 0 or duration <= 0:
    raise ValueError('Positive duration, time step and filter time required')
  state = (0.0,) * 5  # lateral velocity, yaw rate, heading, x, y
  wheel = rate = filtered = ref_heading = ref_x = ref_y = 0.0
  samples = []
  count = round(duration / dt)
  for i in range(count + 1):
    t = i * dt
    speed, target = profile(min(t, duration))
    if speed < 2 or not all(map(math.isfinite, (speed, target))):
      raise ValueError('Simulation requires finite inputs and speed >= 2 m/s')
    delta = math.radians(wheel / car.steering_ratio)
    fyf, fyr, tire_usage = forces(state, speed, delta, car)
    curvature = state[1] / speed
    cross_track = -(state[3] - ref_x) * math.sin(ref_heading) + (state[4] - ref_y) * math.cos(ref_heading)
    samples.append({'t': t, 'target': target, 'curvature': curvature, 'wheel': wheel, 'rate': rate,
                    'cross_track': cross_track, 'lateral_accel': (fyf * math.cos(delta) + fyr) / car.mass,
                    'tire_usage': tire_usage})
    if i == count:
      break
    filtered += (target - filtered) * (1 - math.exp(-dt / response.filter_tau))
    lf, lr = car.front_cg, car.wheelbase - car.front_cg
    effective_length = car.wheelbase + car.mass / car.wheelbase * (lr / car.front_stiffness - lf / car.rear_stiffness) * speed ** 2
    wheel_target = math.degrees(math.atan(effective_length * filtered)) * car.steering_ratio
    desired_rate = clamp((wheel_target - wheel) / car.motor_tau, -car.wheel_rate_deg_s, car.wheel_rate_deg_s)
    rate = clamp(desired_rate, rate - car.wheel_accel_deg_s2 * dt, rate + car.wheel_accel_deg_s2 * dt)
    wheel += rate * dt
    delta = math.radians(wheel / car.steering_ratio)
    state = integrate(state, speed, delta, car, dt)
    mid_heading = ref_heading + speed * target * dt / 2
    ref_x += speed * math.cos(mid_heading) * dt
    ref_y += speed * math.sin(mid_heading) * dt
    ref_heading += speed * target * dt
  return samples


def metrics(samples):
  errors = [r['curvature'] - r['target'] for r in samples]
  rms = lambda xs: math.sqrt(sum(x * x for x in xs) / len(xs))
  return {'curvature_rmse_per_m': rms(errors), 'cross_track_rmse_m': rms([r['cross_track'] for r in samples]),
          'peak_wheel_rate_deg_s': max(abs(r['rate']) for r in samples),
          'peak_lateral_accel_m_s2': max(abs(r['lateral_accel']) for r in samples),
          'peak_tire_usage_fraction': max(r['tire_usage'] for r in samples)}


def chart(series, field, scale, title, unit, extras=()):
  width, height = 900, 250
  left, right, top, bottom = 72, 20, 14, 34
  pw, ph = width - left - right, height - top - bottom
  curves = []
  for label, color, key, dash in extras:
    values = [(r['t'], r[key] * scale) for r in series[0] if r[key] is not None]
    if values:
      curves.append((label, color, dash, values))
  for data, label, color in zip(series, ('基準', '較短濾波延遲'), ('#2870c7', '#d96821')):
    curves.append((label, color, '', [(r['t'], r[field] * scale) for r in data]))
  vals = [v for _, _, _, points in curves for _, v in points] + [0]
  lo, hi = min(vals), max(vals)
  if hi - lo < 1e-9:
    lo, hi = lo - 1, hi + 1
  pad = (hi - lo) * .08
  lo, hi = lo - pad, hi + pad
  end = series[0][-1]['t']
  x = lambda t: left + t / end * pw
  y = lambda v: top + (hi - v) / (hi - lo) * ph
  parts = [f'<svg viewBox="0 0 {width} {height}" role="img" aria-label="{html.escape(title)}">']
  for i in range(5):
    value = lo + (hi - lo) * i / 4
    yy = y(value)
    parts.append(f'<path d="M {left} {yy:.2f} H {width-right}" class="grid"/><text x="{left-8}" y="{yy+4:.2f}" text-anchor="end">{value:.2f}</text>')
  for i in range(7):
    t = end * i / 6
    xx = x(t)
    parts.append(f'<path d="M {xx:.2f} {top} V {height-bottom}" class="grid"/><text x="{xx:.2f}" y="{height-10}" text-anchor="middle">{t:.1f}s</text>')
  for _, color, dash, points in curves:
    d = ' '.join(('M' if i == 0 else 'L') + f'{x(t):.2f},{y(v):.2f}' for i, (t, v) in enumerate(points))
    parts.append(f'<path d="{d}" fill="none" stroke="{color}" stroke-width="2" stroke-dasharray="{dash}"/>')
  parts.append('<line class="cursor" y1="14" y2="216" visibility="hidden"/></svg>')
  legend = ' '.join(f'<span><i style="background:{color}"></i>{html.escape(label)}</span>' for label, color, _, _ in curves)
  points = [(label, [[round(t, 2), round(v, 4)] for t, v in values[::5]] + [[round(values[-1][0], 2), round(values[-1][1], 4)]])
            for label, _, _, values in curves]
  data = html.escape(json.dumps(points, ensure_ascii=False), quote=True)
  return f'<div class="chart" data-unit="{html.escape(unit)}" data-end="{end}" data-series="{data}"><h3>{html.escape(title)} <small>{html.escape(unit)}</small></h3><div class="legend">{legend}</div>{"".join(parts)}<div class="readout">滑過圖表查看數值</div></div>'


def report(scenarios, result, car):
  sections = []
  for name, runs in scenarios.items():
    base, variant = runs
    extras = [('目標', '#343e4b', 'target', '6 4')]
    charts = chart(runs, 'curvature', 1000, '曲率追蹤', 'km⁻¹', extras)
    charts += chart(runs, 'wheel', 1, '模擬方向盤角度', '度')
    charts += chart(runs, 'cross_track', 1, '同時間橫向位置誤差', 'm')
    a, b = result[name]
    rows = ''.join(f'<tr><td>{label}</td><td>{a[key]*scale:.3f}</td><td>{b[key]*scale:.3f}</td></tr>' for key, scale, label in (
      ('curvature_rmse_per_m', 1000, '曲率 RMSE（km⁻¹）'), ('cross_track_rmse_m', 1, '橫向位置 RMSE（m）'),
      ('peak_wheel_rate_deg_s', 1, '方向盤峰值速率（度/s）'), ('peak_lateral_accel_m_s2', 1, '峰值側向加速度（m/s²）'),
      ('peak_tire_usage_fraction', 100, '輪胎峰值力比例（%）')))
    sections.append(f'<section class="scenario" hidden><h2>{html.escape(name)}</h2><table><tr><th>指標</th><th>基準</th><th>較短濾波延遲</th></tr>{rows}</table>{charts}</section>')
  options = ''.join(f'<option>{html.escape(name)}</option>' for name in scenarios)
  return '''<!doctype html><html lang="zh-Hant"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>離線轉向響應模擬</title><style>
*{box-sizing:border-box}body{font:16px/1.55 system-ui,sans-serif;color:#17212d;background:#f3f5f8;margin:0}main{max-width:1000px;margin:auto;padding:24px}
h1,h2,h3{line-height:1.25}section,.chart,.intro{background:white;border-radius:12px;padding:18px;margin:16px 0}section{padding:20px}.chart{border:1px solid #dce1e7}
select{font:inherit;padding:8px;max-width:100%}table{border-collapse:collapse;width:100%;font-variant-numeric:tabular-nums}td,th{text-align:right;border-bottom:1px solid #dce1e7;padding:8px}td:first-child,th:first-child{text-align:left}
svg{width:100%;display:block;touch-action:pan-y}svg text{font:12px system-ui;fill:#536170}.grid{stroke:#e1e6ec;stroke-width:1;fill:none}.cursor{stroke:#17212d;stroke-width:1;stroke-dasharray:3 3}
.legend{display:flex;flex-wrap:wrap;gap:14px;font-size:14px}.legend i{display:inline-block;width:18px;height:3px;vertical-align:middle;margin-right:5px}.muted,.readout,small{color:#566477}.readout{font-size:13px;min-height:1.5em}details{margin:12px 0}code{overflow-wrap:anywhere}
</style><main><h1>離線轉向響應模擬</h1><div class="intro"><p>比較兩種假設的目標濾波延遲，使用相同的虛構車輛與致動器限制。結果僅適用於此模型。</p>
<p><strong>未校準 Kia EV6、EPS 或 Panda。</strong> 此報告無法判定實車安全性，也不會連線或控制車輛。</p>
<details><summary>模型假設</summary><p>固定或指定車速、單軌車輛模型、平滑飽和輪胎力、簡化方向盤速率與加速度限制。無駕駛、路面起伏及真實 EPS。目標採開迴路輸入。</p>
<p>假設濾波時間常數為 0.35 秒與 0.12 秒，兩組使用相同致動器。這些數值不代表車輛或安全限值。</p></details></div>
<label>選擇場景 <select id="scenario">''' + options + '</select></label>' + ''.join(sections) + '''
<p class="muted">曲率為模擬偏航角速度除以車速。橫向位置誤差依相同時間的參考軌跡計算，會累積。</p>
<script>
const sections=[...document.querySelectorAll('.scenario')], select=document.querySelector('#scenario');
function show(){sections.forEach((s,i)=>s.hidden=i!==select.selectedIndex)}select.addEventListener('change',show);show();
document.querySelectorAll('.chart').forEach(c=>{const svg=c.querySelector('svg'),line=c.querySelector('.cursor'),out=c.querySelector('.readout');
const end=Number(c.dataset.end),series=JSON.parse(c.dataset.series);
function nearest(points,t){let lo=0,hi=points.length-1;while(lo<hi){const mid=(lo+hi)>>1;if(points[mid][0]<t)lo=mid+1;else hi=mid;}
return lo>0 && t-points[lo-1][0]<points[lo][0]-t?points[lo-1][1]:points[lo][1];}
svg.addEventListener('pointermove',e=>{const box=svg.getBoundingClientRect(),x=Math.max(72,Math.min(880,(e.clientX-box.left)/box.width*900));
const t=(x-72)/808*end;line.setAttribute('x1',x);line.setAttribute('x2',x);line.setAttribute('visibility','visible');
out.textContent=t.toFixed(2)+' 秒 · '+series.map(([name,points])=>name+' '+nearest(points,t).toFixed(3)+' '+c.dataset.unit).join(' · ')});
svg.addEventListener('pointerleave',()=>{line.setAttribute('visibility','hidden');out.textContent='滑過圖表查看數值'})});
</script></main></html>'''


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--output', type=Path, default=Path(__file__).resolve().parent / 'results')
  args = parser.parse_args()
  car = Vehicle()
  profiles = {'低速左彎（10 km/h）': (lambda t: turn(t, 1, 10, .04), 9),
              '左彎（20 km/h）': (lambda t: turn(t, 1), 9), '右彎（20 km/h）': (lambda t: turn(t, -1), 9),
              'S 彎（50 km/h）': (s_curve, 9)}
  scenarios, result = {}, {}
  for name, (profile, duration) in profiles.items():
    runs = [simulate(profile, duration, response, car) for response in (BASELINE, VARIANT)]
    scenarios[name] = runs
    result[name] = [metrics(run) for run in runs]
  args.output.mkdir(parents=True, exist_ok=True)
  (args.output / 'report.html').write_text(report(scenarios, result, car), encoding='utf-8')
  (args.output / 'metrics.json').write_text(json.dumps({'vehicle_assumptions': asdict(car), 'responses': [asdict(BASELINE), asdict(VARIANT)],
    'dt_seconds': DT, 'scenarios': result}, indent=2, ensure_ascii=False), encoding='utf-8')
  print(json.dumps(result, indent=2, ensure_ascii=False))


if __name__ == '__main__':
  main()
