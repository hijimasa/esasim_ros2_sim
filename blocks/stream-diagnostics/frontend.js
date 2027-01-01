/* Stream diagnostics: how live values reach this browser. */
function render(ctx) {
  var P = ctx.params, CH = String(P.channel == null ? '' : P.channel).trim(), PERIOD = Math.max(1, +P.period || 5);
  ctx.el.innerHTML = '<div class="viz-pad"><pre class="d" style="font-size:12px;line-height:1.5;margin:0;white-space:pre-wrap"></pre></div>';
  var out = ctx.el.querySelector('.d'), lines = [];
  var seen = 0, newestT = null, lastArrive = null, lastFrame = null, n = 0;
  var W = null, sendState = 'nothing sent yet', sentOk = 0, calls = 0;
  function fresh() { return { updates: 0, items: 0, gapMax: 0, jumpMax: 0, ageMin: null, ageMax: null, burstMax: 0, frames: 0, frameMax: 0, slow: 0, back: 0, t0: Date.now() }; }
  W = fresh();
  function r(x, d) { return x == null ? null : +x.toFixed(d == null ? 2 : d); }
  function items() {
    var s = [];
    ctx.ports().forEach(function (p) { s = s.concat(ctx.input(p).stream || []); });
    return s.filter(function (it) { return it && typeof it.t === 'number' && (!CH || it.channel === CH); });
  }
  function onUpdate() {
    calls++;
    var now = Date.now() / 1000, S = items();
    if (!S.length) return;
    var top = newestT, added = 0;
    S.forEach(function (it) { if (newestT == null || it.t > newestT) { added++; if (top == null || it.t > top) top = it.t; } else if (it.seq && it.seq > seen) W.back++; if (it.seq && it.seq > seen) seen = it.seq; });
    W.len = S.length; W.span = S[S.length - 1].t - S[0].t;
    if (!added) return;
    W.updates++; W.items += added; W.burstMax = Math.max(W.burstMax, added);
    if (lastArrive != null) W.gapMax = Math.max(W.gapMax, now - lastArrive);
    if (newestT != null) W.jumpMax = Math.max(W.jumpMax, top - newestT);
    var age = now - top;
    W.ageMin = W.ageMin == null ? age : Math.min(W.ageMin, age); W.ageMax = W.ageMax == null ? age : Math.max(W.ageMax, age);
    lastArrive = now; newestT = top;
  }
  function frame() {
    requestAnimationFrame(frame);
    var now = performance.now();
    if (lastFrame != null) { var d = (now - lastFrame) / 1000; W.frames++; W.frameMax = Math.max(W.frameMax, d); if (d > 0.05) W.slow++; }
    lastFrame = now;
  }
  function report() {
    var secs = (Date.now() - W.t0) / 1000;
    var R = { n: ++n, secs: r(secs, 1), arrivals: W.updates, items: W.items, longest_wait_s: r(W.gapMax), data_per_arrival_max_s: r(W.jumpMax), items_per_arrival_max: W.burstMax,
      age_min_s: r(W.ageMin), age_max_s: r(W.ageMax), stream_items: W.len || 0, stream_span_s: r(W.span, 1), late_items: W.back,
      fps: r(W.frames / secs, 1), frame_max_s: r(W.frameMax), frames_over_50ms: W.slow, hidden: document.hidden };
    if (lastArrive != null && !W.updates) R.since_last_arrival_s = r(Date.now() / 1000 - lastArrive, 1);
    lines.push(JSON.stringify(R)); if (lines.length > 12) lines.shift();
    function show() { out.textContent = 'send: ' + sendState + '\n' + (newestT == null ? 'no live items yet (updates seen: ' + calls + ')\n' : '') + lines.join('\n'); }
    if (newestT != null && (W.updates || R.since_last_arrival_s < 30)) {
      try { var p = ctx.send('diagnostics', R); if (p && p.then) p.then(function () { sendState = 'ok (' + (++sentOk) + ')'; show(); }, function (e) { sendState = 'failed: ' + (e && e.message || e); show(); }); }
      catch (e) { sendState = 'failed: ' + (e && e.message || e); }
    }
    show();
    W = fresh();
  }
  ctx.on('update', onUpdate);
  onUpdate();
  requestAnimationFrame(frame);
  setInterval(report, PERIOD * 1000);
  ctx.status('');
}
