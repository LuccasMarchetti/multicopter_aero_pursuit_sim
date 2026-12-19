// Kalman tab: the Kalman filter and the latency of the perception -> control chain, live.
//
//   Kalman filter      parameters of /target_estimator_node (applied on the fly; a change rebuilds
//                      the filter, which shows up as a MODEL reset below)
//   Consistency        /monitor/kf (chain_monitor.py): estimate - simulator truth, against ±2σ of
//                      the filter's own covariance, with window statistics (simulation only)
//   Surprise (NIS)     /target_estimator/innovation: each measurement's NIS against the filter's own
//                      expectation, with the window mean and its 95 % band (real flights too)
//   Resets             /target_estimator/events: every (re)start of the filter and every rejected
//                      measurement, with the reason
//   Latency            /monitor/latency (chain_monitor.py): age of the information at each stage,
//                      from the camera to the control law
//
// Data comes through the generic subscription of the GCS (`sub`: latest message at a fixed rate).

import { h, section, hint, select, stat, grade } from './ui.js';
import { ParamBinding } from './params.js';
import { TimePlot } from './plots.js';

const ESTIMATOR = '/target_estimator_node';
const KF_PARAMS = ['kf_model', 'process_noise_std', 'measurement_noise_std', 'initial_velocity_std',
  'singer.accel_std', 'singer.accel_tau', 'gating_chi2', 'max_gate_rejections', 'reset_timeout'];
const STAGE_NAMES = {
  camera: 'camera (image)', detection: 'detection (tracker)', position_3d: '3D position',
  estimate: 'estimate (filter)', control: 'control law',
};

const fmt = (v, d = 2) => (v === null || v === undefined || !Number.isFinite(v) ? '—' : v.toFixed(d));
const nowS = () => performance.now() / 1000;

export function monitorPanel(ctl) {
  // --- Kalman filter parameters -------------------------------------------------------------
  const kf = new ParamBinding(ctl, ESTIMATOR);
  const kfBox = h('div', {}, hint('Waiting for /target_estimator_node...'));
  async function loadParams() {
    try {
      await kf.load();
      kf.controls.clear();
      kfBox.replaceChildren(...KF_PARAMS.filter((n) => kf.params.has(n)).map((n) => kf.control(n)));
      kf.refreshOptions();
    } catch {
      kfBox.replaceChildren(hint('Estimator not running (start the simulation).'));
    }
  }

  // --- Consistency against the truth ----------------------------------------------------------
  // Position and velocity are recorded all the time, each in its own plots; the selector only
  // chooses which ones are shown (switching does not restart anything). One plot per axis (x, y, z
  // at once) and one that unifies them: the mean NEES, with and without the window bias.
  let quantity = 'p';
  const AXES = ['x', 'y', 'z'];
  const plotBox = (height) => h('div', { style: { height, position: 'relative' } });
  function makeSet(q) {
    const unit = q === 'p' ? 'm' : 'm/s';
    const axes = AXES.map((name) => {
      const box = plotBox('150px');
      const tp = new TimePlot(box);
      tp.window = 30;
      tp.add('e', `${name}: error [${unit}]`); tp.add('up', '+2σ'); tp.add('lo', '−2σ'); tp.add('bias', 'bias (window mean)');
      return tp;
    });
    const neesBox = plotBox('170px');
    const nees = new TimePlot(neesBox);
    nees.window = 30;
    nees.add('mean', 'mean NEES'); nees.add('unb', 'mean NEES without the bias'); nees.add('ref', 'ideal 3');
    const el = h('div', { style: { display: q === quantity ? '' : 'none' } },
      ...axes.map((tp) => tp.container),
      hint('All axes together: NEES = errorᵀ P⁻¹ error (ideal 3). "Without the bias" takes out the mean error ' +
        'of the window first: if only that one is near 3, the filter is fine and the excess is a constant ' +
        'offset of the measurement (like the camera depth bias), which the filter cannot see.'),
      neesBox);
    return { axes, nees, el };
  }
  const sets = { p: makeSet('p'), v: makeSet('v') };
  const sRmse = stat('RMS error (window)'), sIn = stat('inside ±2σ (all axes)'), sNees = stat('mean NEES (ideal 3)');
  const sUnb = stat('mean NEES without the bias'), sBias = stat('bias (x y z)'), sAxes = stat('error / σ now (x y z)');
  let lastKf = null, lastKfKey = '';
  function showStats(m) {
    const q = quantity, u = q === 'p' ? 'm' : 'm/s';
    const e = m[`e_${q}`], s = m[`sigma_${q}`], inside = m[`in_2sigma_${q}`];
    const nees = m[`mean_nees_${q}`], unb = m[`mean_nees_${q}_unbiased`], bias = m[`bias_${q}`] || [];
    const g = (v) => grade(Math.abs(Math.log((v || 1e-9) / 3)), 0.4, 1.0);
    sRmse.set(`${fmt(m[`rmse_${q}`])} ${u}`);
    // ~95 % is what a consistent filter gives; 85-99 % is close enough to read as fine.
    sIn.set(`${fmt(100 * inside, 0)} %`, inside >= 0.85 && inside <= 0.99 ? 'good' : inside >= 0.7 ? 'ok' : 'bad');
    sNees.set(fmt(nees, 1), g(nees));
    sUnb.set(fmt(unb, 1), Number.isFinite(unb) ? g(unb) : undefined);
    sBias.set(bias.length ? bias.map((v) => fmt(q === 'p' ? 100 * v : v, q === 'p' ? 0 : 2)).join('  ') + (q === 'p' ? ' cm' : ' m/s') : '—');
    sAxes.set([0, 1, 2].map((i) => fmt(e[i] / (s[i] || NaN), 1)).join('  '));
  }
  const choose = h('div', { class: 'row' },
    select({ label: 'quantity', options: [['p', 'position [m]'], ['v', 'velocity [m/s]']], value: 'p',
      onChange: (v) => {
        quantity = v;
        for (const [k, set] of Object.entries(sets)) set.el.style.display = k === v ? '' : 'none';
        if (lastKf) showStats(lastKf);
      } }));

  function onKf(m) {
    const key = `${m.header.stamp.sec}.${m.header.stamp.nanosec}`;
    if (key === lastKfKey) return;   // the subscription repeats the latest message
    lastKfKey = key;
    lastKf = m;
    const t = nowS();
    for (const [q, set] of Object.entries(sets)) {
      const e = m[`e_${q}`], s = m[`sigma_${q}`], bias = m[`bias_${q}`];
      set.axes.forEach((tp, i) => {
        tp.push('e', t, e[i]); tp.push('up', t, 2 * s[i]); tp.push('lo', t, -2 * s[i]);
        if (bias) tp.push('bias', t, bias[i]);
      });
      set.nees.push('mean', t, m[`mean_nees_${q}`]); set.nees.push('unb', t, m[`mean_nees_${q}_unbiased`]);
      set.nees.push('ref', t, 3);
    }
    showStats(m);
  }

  // --- Surprise at each measurement (NIS) -------------------------------------------------------
  const plotNis = h('div', { style: { height: '200px', position: 'relative' } });
  const np = new TimePlot(plotNis);
  np.window = 30;
  np.add('nis', 'NIS (each measurement)'); np.add('mean', 'mean NIS (window)');
  np.add('lo', 'honest band (low)'); np.add('hi', 'honest band (high)'); np.add('ref', 'ideal 3');
  const plotAxes = h('div', { style: { height: '170px', position: 'relative' } });
  const ap = new TimePlot(plotAxes);
  ap.window = 30;
  ap.add('x', 'x: y/σ'); ap.add('y', 'y: y/σ'); ap.add('z', 'z: y/σ'); ap.add('up', '+2'); ap.add('lo', '−2');
  const sNis = stat('mean NIS (ideal 3)'), sBand = stat('honest band'), sSurp = stat('surprise / expected (x y z)');
  let lastNisKey = '';
  function onNis(m) {
    const key = `${m.header.stamp.sec}.${m.header.stamp.nanosec}`;
    if (key === lastNisKey) return;   // the subscription repeats the latest message
    lastNisKey = key;
    const t = nowS();
    np.push('nis', t, Math.min(m.nis, 30)); np.push('mean', t, m.mean_nis);
    np.push('lo', t, m.mean_nis_lo); np.push('hi', t, m.mean_nis_hi); np.push('ref', t, 3);
    AXES.forEach((a, i) => ap.push(a, t, Math.max(-6, Math.min(6, m.innovation[i] / (m.sigma[i] || NaN)))));
    ap.push('up', t, 2); ap.push('lo', t, -2);
    const inside = m.mean_nis >= m.mean_nis_lo && m.mean_nis <= m.mean_nis_hi;
    sNis.set(`${fmt(m.mean_nis, 1)} (${m.samples} in ${fmt(m.window, 0)} s)`,
      inside ? 'good' : Math.abs(Math.log((m.mean_nis || 1e-9) / 3)) < 1.0 ? 'ok' : 'bad');
    sBand.set(`${fmt(m.mean_nis_lo, 1)} – ${fmt(m.mean_nis_hi, 1)}`);
    sSurp.set([0, 1, 2].map((i) => `${fmt(100 * m.innovation[i], 0)}/${fmt(100 * m.sigma[i], 0)}`).join('  ') + ' cm');
  }

  // --- Resets -----------------------------------------------------------------------------------
  const sResets = stat('filter (re)starts'), sRej = stat('rejected measurements');
  const events = h('div', { class: 'list mono', style: { maxHeight: '160px', overflowY: 'auto' } });
  let lastEventKey = '';
  function onEvent(m) {
    sResets.set(String(m.resets)); sRej.set(String(m.rejections));
    const key = `${m.header.stamp.sec}.${m.header.stamp.nanosec}.${m.kind}`;
    if (key === lastEventKey) return;   // the subscription repeats the latest message
    lastEventKey = key;
    const t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9;
    const extra = [Number.isFinite(m.gap) ? `gap ${fmt(m.gap)} s` : '', Number.isFinite(m.nis) ? `NIS ${fmt(m.nis, 1)}` : '']
      .filter(Boolean).join(', ');
    events.prepend(h('div', { class: m.kind === 3 ? 'muted' : '' }, `t=${t.toFixed(2)}  ${m.kind_name}  ${extra}`));
    while (events.children.length > 50) events.lastChild.remove();
  }

  // --- Latency --------------------------------------------------------------------------------
  const latTable = h('table', { class: 'mono' });
  const plotLat = h('div', { style: { height: '180px', position: 'relative' } });
  const lp = new TimePlot(plotLat);
  lp.window = 120;
  lp.add('est', 'estimate age p99 [ms]'); lp.add('ctl', 'control age p99 [ms]'); lp.add('ctlmax', 'control age max [ms]');
  function onLatency(m) {
    const head = h('tr', {}, ...['stage', 'last', 'mean', 'p99', 'max', 'Hz', 'max gap'].map((x) => h('th', {}, x)));
    const rows = m.stage.map((s, i) => h('tr', {},
      h('td', {}, STAGE_NAMES[s] || s),
      ...[m.age_last[i], m.age_mean[i], m.age_p99[i], m.age_max[i]].map((v) => h('td', {}, fmt(v, 0))),
      h('td', {}, fmt(m.rate[i], 1)),
      h('td', { 'data-grade': grade(m.max_gap[i], 100, 300) }, h('span', { class: 'v' }, fmt(m.max_gap[i], 0)))));
    latTable.replaceChildren(head, ...rows);
    const t = nowS(), at = (s) => m.stage.indexOf(s);
    lp.push('est', t, m.age_p99[at('estimate')]);
    lp.push('ctl', t, m.age_p99[at('control')]);
    lp.push('ctlmax', t, m.age_max[at('control')]);
  }

  // --- Subscriptions ----------------------------------------------------------------------------
  // The types are given, so the GCS can subscribe before the simulation (and its publishers) exist;
  // a subscription that fails anyway is tried again every 3 s until it works.
  const SUBS = [
    ['mon-kf', '/monitor/kf', 'aero_pursuit/msg/KfMonitor', 30, onKf],
    ['mon-ev', '/target_estimator/events', 'aero_pursuit/msg/EstimatorEvent', 20, onEvent],
    ['mon-nis', '/target_estimator/innovation', 'aero_pursuit/msg/KfInnovation', 30, onNis],
    ['mon-lat', '/monitor/latency', 'aero_pursuit/msg/LatencyMonitor', 2, onLatency],
  ];
  const subscribed = new Set();
  let retry = null;
  function subscribeAll() {
    clearTimeout(retry);
    for (const [sid, topic, type, rate] of SUBS) {
      if (subscribed.has(sid)) continue;
      ctl.req('sub', { sid, topic, type, rate }).then(() => subscribed.add(sid)).catch(() => {
        clearTimeout(retry);
        retry = setTimeout(subscribeAll, 3000);
      });
    }
  }
  ctl.on('msg', (m) => { const s = SUBS.find((x) => x[0] === m.sid); if (s) s[4](m.data); });
  ctl.on('open', () => { subscribed.clear(); subscribeAll(); loadParams(); });

  const el = h('div', {},
    section('Filter parameters',
      hint('Target estimator parameters. A change rebuilds the filter (MODEL reset below).'),
      kfBox),
    section('Consistency (simulator truth)',
      hint('Estimate − truth with ±2σ of the filter covariance. Consistent: ~95 % inside 2σ and NEES ≈ 3. ' +
        'Lower NEES: σ too large (filter too cautious); higher: the filter trusts itself too much.'),
      choose, sets.p.el, sets.v.el, sRmse, sIn, sNees, sUnb, sBias, sAxes),
    section('Surprise at each measurement (NIS)',
      hint('NIS = (measurement − prediction)² over the surprise the filter expected (its own doubt + R), ' +
        'summed over x, y, z. Works with real measurements. Honest filter: the window mean stays inside the band ' +
        'around 3. Above: it trusts itself too much (raise process_noise_std, or R is too small); below: too ' +
        'little. Blind to a constant bias of the measurement.'),
      plotNis,
      hint('Per axis: innovation over its expected size (y/σ). Honest: mostly within ±2; a lasting offset ' +
        'on one axis is a measurement bias or a lag on that axis.'),
      plotAxes, sNis, sBand, sSurp),
    section('Filter resets',
      hint('init: first measurement · timeout: gap > reset_timeout · gating: max_gate_rejections in a row · ' +
        'rejected: one measurement outside the gate (grey) · source / model: source or parameters changed.'),
      sResets, sRej, events),
    section('Latency (camera → control)',
      hint('Age of the information when it reaches each stage: time since the camera took the picture [ms], ' +
        'over the last 10 s. "control" is the age of the estimate when the control law ran.'),
      latTable, plotLat));
  // Reloads the parameters when the tab opens (the estimator may have restarted with the simulation).
  return { el, onShow: () => { loadParams(); subscribeAll(); } };
}
