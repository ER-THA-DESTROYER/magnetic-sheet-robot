// Home hero: the title is revealed behind the real robot in the Experiment 1 video as it rolls right,
// and the course name as it rolls back left. Both stay up through the short back-and-forth at the start
// of the clip, then fade before the next long roll. Playback starts at that long roll.
(() => {
  const video = document.getElementById("hero-video");
  const words = document.querySelector(".hero-words");
  if (!video || !words) return;
  const title = words.querySelector(".hw-title"), course = words.querySelector(".hw-course");
  // Robot centre in the video (fraction of the 1280 px frame width), tracked every 0.1 s (dark blob on the
  // table line, magenta simulation excluded; running median then smoothing).
  const X = [0.4859,0.4859,0.4859,0.4859,0.4859,0.4859,0.4859,0.486,0.4862,0.4869,0.4888,0.4923,0.4967,0.501,0.5042,0.5064,0.5078,0.5089,0.5098,0.5109,0.5129,0.5163,0.5207,0.5249,0.5289,0.533,0.5369,0.54,0.5421,0.5435,0.5444,0.5452,0.5459,0.5471,0.5489,0.5521,0.5566,0.5617,0.5663,0.5695,0.5717,0.5733,0.5745,0.5758,0.5777,0.581,0.5857,0.5904,0.5942,0.5972,0.5993,0.6003,0.6007,0.6008,0.6008,0.6008,0.6007,0.6005,0.5999,0.5988,0.5977,0.5972,0.5971,0.5968,0.5956,0.593,0.5891,0.5841,0.579,0.5747,0.5715,0.5693,0.5672,0.5643,0.5599,0.5539,0.5478,0.5431,0.5403,0.5386,0.537,0.5346,0.5309,0.5268,0.5232,0.5206,0.5187,0.517,0.5146,0.5108,0.505,0.4982,0.4923,0.4882,0.4858,0.4842,0.4823,0.4793,0.4752,0.4711,0.4674,0.4642,0.4615,0.459,0.4562,0.452,0.4465,0.4409,0.4362,0.4328,0.4306,0.4289,0.4267,0.4233,0.419,0.4147,0.4107,0.4072,0.4042,0.4015,0.3982,0.3936,0.3881,0.3828,0.3786,0.3758,0.3743,0.3737,0.3735,0.3736,0.3739,0.3741,0.3742,0.3745,0.3753,0.377,0.3802,0.3845,0.3896,0.3945,0.3985,0.4013,0.4037,0.4064,0.4101,0.4147,0.4191,0.4226,0.4249,0.4267,0.4288,0.4322,0.4367,0.4417,0.4467,0.4512,0.4549,0.4578,0.4605,0.4636,0.4676,0.4721,0.4765,0.4802,0.4831,0.4855,0.4882,0.4916,0.4957,0.5004,0.5051,0.5092,0.5124,0.5151,0.5182,0.5222,0.5269,0.5315,0.5354,0.5386,0.5411,0.5436,0.5467,0.5506,0.5551,0.5596,0.5634,0.5665,0.5692,0.5723,0.5764,0.5812,0.586,0.5901,0.5934,0.5961,0.5987,0.6016,0.6055,0.61,0.6147,0.6189,0.6223,0.6252,0.6283,0.6322,0.6368,0.6415,0.6456,0.649,0.6515,0.6538,0.6565,0.6603,0.6651,0.6704,0.6753,0.6792,0.6823,0.6854,0.6894,0.6943,0.6993,0.7038,0.7073,0.7099,0.7121,0.7146,0.718,0.7225,0.7274,0.7319,0.7355,0.7385,0.7414,0.7452,0.75,0.7552,0.7598,0.7635,0.7662,0.7684,0.7706,0.7735,0.7772,0.7816,0.7861,0.7899,0.7927,0.7947,0.7965,0.7985,0.8012,0.8045,0.8079,0.8108,0.8126,0.8136,0.8146,0.8157,0.8169,0.818,0.8188,0.8194,0.8199,0.8204,0.8207,0.8211,0.8217,0.8225,0.8235,0.8248,0.8261,0.8274,0.8286,0.8295,0.8304,0.8312,0.8321,0.8331,0.8343,0.8356,0.8368,0.838,0.839,0.8399,0.8405,0.841,0.8412,0.8414,0.8414,0.8414,0.8414,0.8414,0.8414,0.8414,0.8414,0.8413,0.8411,0.8408,0.8407,0.8406,0.8406,0.8406,0.8406,0.8405,0.8403,0.8398,0.8391,0.838,0.8367,0.8353,0.8339,0.8328,0.8317,0.8307,0.8296,0.8287,0.828,0.8274,0.8269,0.8265,0.8261,0.8258,0.8254,0.825,0.8245,0.8238,0.8228,0.8215,0.8199,0.818,0.8159,0.8134,0.8103,0.807,0.8039,0.8014,0.7993,0.7975,0.7955,0.7928,0.7892,0.7848,0.7804,0.7766,0.7735,0.7711,0.7689,0.7662,0.7628,0.7589,0.7549,0.751,0.7475,0.7446,0.7417,0.7383,0.7339,0.7291,0.7246,0.7208,0.718,0.7157,0.7133,0.7103,0.7064,0.7022,0.6983,0.6947,0.6915,0.6886,0.6856,0.682,0.6777,0.6731,0.6689,0.6655,0.6628,0.6606,0.658,0.6549,0.651,0.6469,0.6427,0.6389,0.6357,0.633,0.6299,0.6261,0.6217,0.6172,0.6132,0.6098,0.6071,0.6048,0.6021,0.599,0.5953,0.5913,0.5875,0.5842,0.5815,0.5787,0.5753,0.5709,0.5661,0.5615,0.5577,0.5548,0.5525,0.5501,0.5471,0.5436,0.5403,0.5377,0.5362,0.5355,0.5352,0.5352];
  const VW = 1280, VH = 720, DT = 0.1;
  const T_RIGHT0 = 12.8, T_RIGHT1 = 29.1;   // long roll to the right, then back to the left until the loop ends
  const GAP = 18;                            // text edge this far behind the robot centre [video px]
  const box = { title: [492, 1062], course: [715, 1062], titleBottom: 245 };
  let s = 1, ox = 0, oy = 0;

  const robotX = (t) => {
    const i = Math.min(Math.max(t / DT, 0), X.length - 1), i0 = Math.floor(i), i1 = Math.min(i0 + 1, X.length - 1);
    return (X[i0] + (X[i1] - X[i0]) * (i - i0)) * VW;
  };
  const fit = (el, width) => {           // font size that makes el exactly width px wide
    el.style.fontSize = "100px";
    el.style.fontSize = (100 * width / el.scrollWidth) + "px";
  };

  function layout() {
    const W = words.clientWidth, H = words.clientHeight;
    s = Math.min(W / VW, H / VH); ox = (W - VW * s) / 2; oy = (H - VH * s) / 2;
    fit(title, (box.title[1] - box.title[0]) * s);
    fit(course, (box.course[1] - box.course[0]) * s);
    title.style.left = ox + box.title[0] * s + "px";
    title.style.top = oy + box.titleBottom * s - title.offsetHeight + "px";
    course.style.left = ox + box.course[0] * s + "px";
    course.style.top = parseFloat(title.style.top) - course.offsetHeight - 10 * s + "px";
  }

  // clip so only the part left (title) or right (course) of video x = edge shows
  const showLeftOf = (el, a, edge) => { el.style.clipPath = `inset(-20% ${Math.max(0, (box[a][1] - edge) * s)}px -20% -20%)`; };
  const showRightOf = (el, a, edge) => { el.style.clipPath = `inset(-20% -20% -20% ${Math.max(0, (edge - box[a][0]) * s)}px)`; };

  function tick() {
    const t = video.currentTime, x = robotX(t);
    let op = 1;
    if (t < T_RIGHT0) {                               // short wiggle at the start of the clip: hold, then fade
      showLeftOf(title, "title", 1e4); showRightOf(course, "course", -1e4);
      op = Math.min(1, Math.max(0, (T_RIGHT0 - 0.3 - t) / 1.0));
    } else if (t < T_RIGHT1) {                        // rolling right: title follows behind
      showLeftOf(title, "title", x - GAP); showRightOf(course, "course", 1e4);
    } else {                                          // rolling left: course name follows behind
      showLeftOf(title, "title", 1e4); showRightOf(course, "course", x + GAP);
    }
    words.style.opacity = op;
    requestAnimationFrame(tick);
  }

  if (matchMedia("(prefers-reduced-motion: reduce)").matches) {
    const go = () => layout(); addEventListener("resize", go);
    (document.fonts ? document.fonts.ready : Promise.resolve()).then(go);
    return;
  }
  const start = () => {
    layout();
    if (video.currentTime < T_RIGHT0 - 0.5) video.currentTime = T_RIGHT0 - 0.4;
    requestAnimationFrame(tick);
  };
  addEventListener("resize", layout);
  const ready = document.fonts ? document.fonts.ready : Promise.resolve();
  ready.then(() => (video.readyState >= 1 ? start() : video.addEventListener("loadedmetadata", start, { once: true })));
})();
