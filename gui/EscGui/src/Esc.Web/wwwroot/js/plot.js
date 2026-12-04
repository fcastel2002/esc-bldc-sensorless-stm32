// Client side of XYPlot: reports the container width to .NET, shows the nearest-marker tooltip
// without a server round trip, and exports the figure as PNG (download or clipboard).
const attachments = new WeakMap();

export function attach(container, dotNetReference) {
  const dot = container.querySelector(".plot-hover-dot");
  const tip = container.querySelector(".plot-tip");
  let lastWidth = 0;
  let frame = 0;
  let cache = null;
  let cacheVersion = null;

  const report = (width) => {
    width = Math.round(width);
    if (width <= 0 || Math.abs(width - lastWidth) < 1) return;
    lastWidth = width;
    cancelAnimationFrame(frame);
    frame = requestAnimationFrame(() =>
      dotNetReference.invokeMethodAsync("SetWidth", width).catch(() => {}),
    );
  };

  const observer = new ResizeObserver((entries) => report(entries[0].contentRect.width));
  observer.observe(container);
  report(container.getBoundingClientRect().width);

  const markers = (svg) => {
    const version = svg.getAttribute("data-version");
    if (cache && cacheVersion === version) return cache;
    cache = Array.from(svg.querySelectorAll("circle[data-tip]")).map((circle) => ({
      x: Number(circle.getAttribute("cx")),
      y: Number(circle.getAttribute("cy")),
      tip: circle.getAttribute("data-tip"),
      color: circle.style.fill,
    }));
    cacheVersion = version;
    return cache;
  };

  const hide = () => container.classList.remove("hovering");

  const move = (event) => {
    const svg = container.querySelector("svg");
    if (!svg) return;
    const rect = svg.getBoundingClientRect();
    const box = svg.viewBox.baseVal;
    if (!rect.width || !box || !box.width) return;
    const scaleX = box.width / rect.width;
    const scaleY = box.height / rect.height;
    const mouseX = (event.clientX - rect.left) * scaleX;
    const mouseY = (event.clientY - rect.top) * scaleY;

    let best = null;
    let bestDistance = Infinity;
    for (const marker of markers(svg)) {
      const dx = (marker.x - mouseX) / scaleX;
      const dy = (marker.y - mouseY) / scaleY;
      const distance = dx * dx + dy * dy;
      if (distance < bestDistance) {
        bestDistance = distance;
        best = marker;
      }
    }
    if (!best || bestDistance > 30 * 30) {
      hide();
      return;
    }

    const host = container.getBoundingClientRect();
    const px = rect.left - host.left + best.x / scaleX;
    const py = rect.top - host.top + best.y / scaleY;
    dot.style.left = `${px}px`;
    dot.style.top = `${py}px`;
    dot.style.borderColor = best.color;
    tip.textContent = best.tip;
    container.classList.add("hovering");

    let tx = px + 14;
    let ty = py - tip.offsetHeight - 10;
    if (tx + tip.offsetWidth > host.width - 4) tx = px - tip.offsetWidth - 14;
    if (ty < 4) ty = py + 14;
    tip.style.left = `${tx}px`;
    tip.style.top = `${ty}px`;
  };

  container.addEventListener("pointermove", move);
  container.addEventListener("pointerleave", hide);
  attachments.set(container, { observer, move, hide, frame: () => frame });
}

export function detach(container) {
  const attachment = attachments.get(container);
  if (!attachment) return;
  attachment.observer.disconnect();
  container.removeEventListener("pointermove", attachment.move);
  container.removeEventListener("pointerleave", attachment.hide);
  cancelAnimationFrame(attachment.frame());
  attachments.delete(container);
}

const inlined = [
  "fill",
  "stroke",
  "stroke-width",
  "stroke-dasharray",
  "stroke-linecap",
  "stroke-linejoin",
  "opacity",
  "font-family",
  "font-size",
  "font-weight",
  "shape-rendering",
];

export async function exportPng(container, fileName, copyToClipboard) {
  const svg = container.querySelector("svg");
  if (!svg) return;
  const box = svg.viewBox.baseVal;
  const clone = svg.cloneNode(true);
  const source = svg.querySelectorAll("*");
  const target = clone.querySelectorAll("*");
  for (let i = 0; i < source.length; i++) {
    const style = getComputedStyle(source[i]);
    target[i].setAttribute(
      "style",
      inlined.map((name) => `${name}:${style.getPropertyValue(name)}`).join(";"),
    );
    target[i].removeAttribute("class");
    target[i].removeAttribute("data-tip");
  }
  clone.setAttribute("xmlns", "http://www.w3.org/2000/svg");
  clone.setAttribute("width", box.width);
  clone.setAttribute("height", box.height);

  const image = new Image();
  image.src = "data:image/svg+xml;charset=utf-8," + encodeURIComponent(new XMLSerializer().serializeToString(clone));
  await image.decode();

  const scale = 2;
  const canvas = document.createElement("canvas");
  canvas.width = Math.round(box.width * scale);
  canvas.height = Math.round(box.height * scale);
  const context = canvas.getContext("2d");
  context.scale(scale, scale);
  context.fillStyle = getComputedStyle(container).backgroundColor || "#ffffff";
  context.fillRect(0, 0, box.width, box.height);
  context.drawImage(image, 0, 0, box.width, box.height);
  const blob = await new Promise((resolve) => canvas.toBlob(resolve, "image/png"));
  if (!blob) return;

  if (copyToClipboard && navigator.clipboard && window.ClipboardItem) {
    await navigator.clipboard.write([new ClipboardItem({ "image/png": blob })]);
    return;
  }

  const url = URL.createObjectURL(blob);
  const anchor = document.createElement("a");
  anchor.href = url;
  anchor.download = fileName;
  anchor.click();
  setTimeout(() => URL.revokeObjectURL(url), 2000);
}
