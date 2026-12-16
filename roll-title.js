// Home title animation: the curled sheet robot rolls left to right and the title appears behind it,
// then it rolls back right to left, wiping the title into the course name. Then the loop repeats.
(() => {
  const stage = document.getElementById("roll-stage");
  if (!stage || matchMedia("(prefers-reduced-motion: reduce)").matches) return;
  const main = stage.querySelector(".roll-main"), course = stage.querySelector(".roll-course");
  const bot = stage.querySelector(".roll-bot");
  const ease = (u) => (u < 0.5 ? 2 * u * u : 1 - 2 * (1 - u) * (1 - u));   // ease in and out
  // timeline [ms]: wait, roll right, hold, roll left, hold, fade out
  const T = { wait: 500, right: 3600, hold1: 1400, left: 3600, hold2: 1800, fade: 600 };
  const total = Object.values(T).reduce((a, b) => a + b, 0);
  let span = { x0: 0, x1: 0, w: 0, size: 30 };

  function measure() {
    const w = stage.clientWidth;
    main.style.bottom = "0px";
    const r = document.createRange(); r.selectNodeContents(main);
    const tb = r.getBoundingClientRect(), sb = stage.getBoundingClientRect();
    const size = Math.max(26, Math.min(64, tb.height * 0.8));
    bot.style.width = bot.style.height = size + "px";
    const lift = 6 + size + 8;                       // text sits just above the rolling robot
    main.style.bottom = lift + "px";
    course.style.bottom = lift + (tb.height - course.offsetHeight) / 2 + "px";
    stage.style.height = lift + tb.height + 18 + "px";
    const pad = size * 0.9;
    span = { x0: Math.max(size / 2, tb.left - sb.left - pad), x1: Math.min(w - size / 2, tb.right - sb.left + pad), w, size };
  }

  function clipLeftOf(el, x) { el.style.clipPath = `inset(0 ${Math.max(0, span.w - x)}px 0 0)`; }
  function clipRightOf(el, x) { el.style.clipPath = `inset(0 0 0 ${Math.max(0, x)}px)`; }
  function place(x) {
    const r = span.size / 2;
    bot.style.transform = `translateX(${x - r}px) rotate(${(x / r) * (180 / Math.PI)}deg)`;
  }

  function frame(now) {
    let t = now % total;
    const { x0, x1 } = span;
    let x, phase;
    if ((t -= T.wait) < 0) { x = x0; phase = 0; }
    else if ((t -= T.right) < 0) { x = x0 + (x1 - x0) * ease(1 + t / T.right); phase = 1; }
    else if ((t -= T.hold1) < 0) { x = x1; phase = 1; }
    else if ((t -= T.left) < 0) { x = x1 - (x1 - x0) * ease(1 + t / T.left); phase = 2; }
    else { x = x0; phase = 2; }
    // fade the course name and the robot out at the very end, so the loop starts clean
    const fadeStart = total - T.fade, nowT = now % total;
    const op = nowT > fadeStart ? 1 - (nowT - fadeStart) / T.fade : nowT < T.wait ? nowT / T.wait : 1;
    if (phase === 0) { clipLeftOf(main, 0); clipRightOf(course, span.w); }
    else if (phase === 1) { clipLeftOf(main, x); clipRightOf(course, span.w); }
    else { clipLeftOf(main, x); clipRightOf(course, x); }
    course.style.opacity = op; bot.style.opacity = op;
    place(x);
    requestAnimationFrame(frame);
  }
  const start = () => { measure(); requestAnimationFrame(frame); };
  addEventListener("resize", measure);
  (document.fonts ? document.fonts.ready : Promise.resolve()).then(start);
})();
