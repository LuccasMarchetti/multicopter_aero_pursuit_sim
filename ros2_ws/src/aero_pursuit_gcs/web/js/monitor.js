// Monitor tab: the Kalman filter and the latency of the perception -> control chain, live.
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
  let quantity = 'p', axis = 0;
  const plotKf = h('div', { style: { height: '220px', position: 'relative' } });
  const tp = new TimePlot(plotKf);
  tp.window = 30;
  const resetSeries = () => {
    tp.series = [];
    tp.add('e', 'error'); tp.add('up', '+2σ'); tp.add('lo', '−2σ');
  };
  resetSeries();
  const sRmse = stat('RMS error (window)'), sIn = stat('inside ±2σ (all axes)'), sNees = stat('mean NEES (ideal 3)');
  const choose = h('div', { class: 'row' },
    select({ label: 'quantity', options: [['p', 'position [m]'], ['v', 'velocity [m/s]']], value: 'p',
      onChange: (v) => { quantity = v; resetSeries(); } }),
    select({ label: 'axis', options: [['0', 'x'], ['1', 'y'], ['2', 'z']], value: '0',
      onChange: (v) => { axis = Number(v); resetSeries(); } }));

  function onKf(m) {
    const e = quantity === 'p' ? m.e_p : m.e_v, s = quantity === 'p' ? m.sigma_p : m.sigma_v;
    const t = nowS();
    tp.push('e', t, e[axis]); tp.push('up', t, 2 * s[axis]); tp.push('lo', t, -2 * s[axis]);
    const rmse = quantity === 'p' ? m.rmse_p : m.rmse_v;
    const inside = quantity === 'p' ? m.in_2sigma_p : m.in_2sigma_v;
    const nees = quantity === 'p' ? m.mean_nees_p : m.mean_nees_v;
    sRmse.set(`${fmt(rmse)} ${quantity === 'p' ? 'm' : 'm/s'}`);
    // ~95 % is what a consistent filter gives; 85-99 % is close enough to read as fine.
    sIn.set(`${fmt(100 * inside, 0)} %`, inside >= 0.85 && inside <= 0.99 ? 'good' : inside >= 0.7 ? 'ok' : 'bad');
    sNees.set(fmt(nees, 1), grade(Math.abs(Math.log((nees || 1e-9) / 3)), 0.4, 1.0));
  }

  // --- Surprise at each measurement (NIS) -------------------------------------------------------
  const plotNis = h('div', { style: { height: '200px', position: 'relative' } });
  const np = new TimePlot(plotNis);
  np.window = 30;
  np.add('nis', 'NIS (each measurement)'); np.add('mean', 'mean NIS (window)');
  np.add('lo', 'honest band (low)'); np.add('hi', 'honest band (high)'); np.add('ref', 'ideal 3');
  const sNis = stat('mean NIS (ideal 3)'), sBand = stat('honest band'), sSurp = stat('surprise / expected (x y z)');
  let lastNisKey = '';
  function onNis(m) {
    const key = `${m.header.stamp.sec}.${m.header.stamp.nanosec}`;
    if (key === lastNisKey) return;   // the subscription repeats the latest message
    lastNisKey = key;
    const t = nowS();
    np.push('nis', t, Math.min(m.nis, 30)); np.push('mean', t, m.mean_nis);
    np.push('lo', t, m.mean_nis_lo); np.push('hi', t, m.mean_nis_hi); np.push('ref', t, 3);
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
  const SUBS = [
    ['mon-kf', '/monitor/kf', 30, onKf],
    ['mon-ev', '/target_estimator/events', 20, onEvent],
    ['mon-nis', '/target_estimator/innovation', 30, onNis],
    ['mon-lat', '/monitor/latency', 2, onLatency],
  ];
  ctl.on('msg', (m) => { const s = SUBS.find((x) => x[0] === m.sid); if (s) s[3](m.data); });
  ctl.on('open', () => {
    for (const [sid, topic, rate] of SUBS) ctl.req('sub', { sid, topic, rate }).catch(() => {});
    loadParams();
  });

  const el = h('div', {},
    section('Kalman filter',
      hint('Target estimator parameters. A change rebuilds the filter (MODEL reset below).'),
      kfBox),
    section('Consistency (simulator truth)',
      hint('Estimate − truth with ±2σ of the filter covariance. Consistent: ~95 % inside 2σ and NEES ≈ 3. ' +
        'Lower NEES: σ too large (filter too cautious); higher: the filter trusts itself too much.'),
      choose, plotKf, sRmse, sIn, sNees),
    section('Surprise at each measurement (NIS)',
      hint('NIS = (measurement − prediction)² over the surprise the filter expected (its own doubt + R), ' +
        'summed over x, y, z. Works with real measurements. Honest filter: the window mean stays inside the band ' +
        'around 3. Above: it trusts itself too much (raise process_noise_std, or R is too small); below: too ' +
        'little. Blind to a constant bias of the measurement.'),
      plotNis, sNis, sBand, sSurp),
    section('Filter resets',
      hint('init: first measurement · timeout: gap > reset_timeout · gating: max_gate_rejections in a row · ' +
        'rejected: one measurement outside the gate (grey) · source / model: source or parameters changed.'),
      sResets, sRej, events),
    section('Latency (camera → control)',
      hint('Age of the information when it reaches each stage: time since the camera took the picture [ms], ' +
        'over the last 10 s. "control" is the age of the estimate when the control law ran.'),
      latTable, plotLat));
  // Reloads the parameters when the tab opens (the estimator may have restarted with the simulation).
  return { el, onShow: loadParams };
}
