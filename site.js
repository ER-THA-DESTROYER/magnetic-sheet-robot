// Shared by every page: keep the --header-h CSS variable equal to the real header height, so the sticky
// simulator and section anchors sit just below the header however the header wraps.
const header = document.querySelector(".site-header");
function setHeaderHeight() {
  if (header) document.documentElement.style.setProperty("--header-h", `${header.offsetHeight}px`);
}
setHeaderHeight();
addEventListener("resize", setHeaderHeight);
addEventListener("load", setHeaderHeight);
