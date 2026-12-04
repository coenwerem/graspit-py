document.addEventListener("DOMContentLoaded", () => {
  const triggers = document.querySelectorAll(".viewer-demo-trigger[data-video-src]");
  if (!triggers.length) {
    return;
  }

  const dialog = document.createElement("dialog");
  dialog.className = "viewer-lightbox";
  dialog.setAttribute("aria-label", "Expanded grasp-viewer demonstration");

  const header = document.createElement("div");
  header.className = "viewer-lightbox-header";

  const titleEl = document.createElement("h2");
  titleEl.className = "viewer-lightbox-title";

  const closeBtn = document.createElement("button");
  closeBtn.type = "button";
  closeBtn.className = "viewer-lightbox-close";
  closeBtn.setAttribute("aria-label", "Close enlarged viewer demo");
  closeBtn.textContent = "\u00d7";

  header.append(titleEl, closeBtn);

  const body = document.createElement("div");
  body.className = "viewer-lightbox-body";

  const video = document.createElement("video");
  video.controls = true;
  video.autoplay = true;
  video.loop = true;
  video.muted = true;
  video.playsInline = true;

  const captionEl = document.createElement("p");
  captionEl.className = "viewer-lightbox-caption";

  body.append(video, captionEl);
  dialog.append(header, body);
  document.body.appendChild(dialog);

  const closeModal = () => {
    if (dialog.open) {
      dialog.close();
    }
  };

  dialog.addEventListener("close", () => {
    video.pause();
    video.removeAttribute("src");
    video.load();
  });

  dialog.addEventListener("click", (event) => {
    if (event.target === dialog) {
      closeModal();
    }
  });

  closeBtn.addEventListener("click", closeModal);

  triggers.forEach((btn) => {
    btn.addEventListener("click", () => {
      const src = btn.dataset.videoSrc;
      if (!src) {
        return;
      }
      titleEl.textContent = btn.dataset.title || "Grasp Viewer Demo";
      captionEl.textContent = btn.dataset.caption || "";
      video.poster = btn.dataset.poster || "";
      video.src = src;
      dialog.showModal();
      video.play().catch(() => {});
    });
  });
});
