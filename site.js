// Shared by every page: keep the --header-h CSS variable equal to the real header height, so the sticky
// simulator and section anchors sit just below the header however the header wraps.
const header = document.querySelector(".site-header");
function setHeaderHeight() {
  if (header) document.documentElement.style.setProperty("--header-h", `${header.offsetHeight}px`);
}
setHeaderHeight();
addEventListener("resize", setHeaderHeight);
addEventListener("load", setHeaderHeight);

// Step-by-step slideshows (Design page assembly): arrows, numbered dots, and left/right keys.
document.querySelectorAll(".slideshow").forEach((show) => {
  const slides = [...show.querySelectorAll(".slide")];
  const dots = [...show.querySelectorAll("[data-to]")];
  let cur = 0;
  const go = (i) => {
    cur = (i + slides.length) % slides.length;
    slides.forEach((s, k) => s.classList.toggle("on", k === cur));
    dots.forEach((d, k) => d.classList.toggle("on", k === cur));
  };
  show.querySelectorAll("[data-go]").forEach((b) => b.addEventListener("click", () => go(cur + Number(b.dataset.go))));
  dots.forEach((d) => d.addEventListener("click", () => go(Number(d.dataset.to) - 1)));
  show.tabIndex = 0;
  show.addEventListener("keydown", (e) => {
    if (e.key === "ArrowRight") go(cur + 1);
    if (e.key === "ArrowLeft") go(cur - 1);
  });
});
