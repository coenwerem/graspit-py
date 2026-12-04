document.addEventListener("DOMContentLoaded", () => {
  const triggers = document.querySelectorAll(".viewer-demo-trigger[data-video-src]");
  const darkQuery = window.matchMedia
    ? window.matchMedia("(prefers-color-scheme: dark)")
    : null;

  const isDarkTheme = () => {
    const mode = document.body ? document.body.dataset.theme : "";
    if (mode === "dark") {
      return true;
    }
    if (mode === "light") {
      return false;
    }
    return Boolean(darkQuery && darkQuery.matches);
  };

  const pickAssets = (trigger) => {
    const dark = isDarkTheme();
    const src = (dark && trigger.dataset.videoSrcDark) || trigger.dataset.videoSrc || "";
    const poster = (dark && trigger.dataset.posterDark) || trigger.dataset.poster || "";
    return { src, poster };
  };

  const swapVideoMedia = (videoEl, src, poster, shouldAutoplay) => {
    if (!videoEl || !src) {
      return;
    }
    if (poster && videoEl.getAttribute("poster") !== poster) {
      videoEl.setAttribute("poster", poster);
      videoEl.poster = poster;
    }
    const sourceEl = videoEl.querySelector("source");
    const currentSrc = sourceEl
      ? sourceEl.getAttribute("src")
      : videoEl.getAttribute("src");
    if (currentSrc === src) {
      return;
    }
    const resumeTime = Number.isFinite(videoEl.currentTime) ? videoEl.currentTime : 0;
    const wasPaused = videoEl.paused;
    if (sourceEl) {
      sourceEl.setAttribute("src", src);
    } else {
      videoEl.setAttribute("src", src);
      videoEl.src = src;
    }
    if (resumeTime > 0) {
      videoEl.addEventListener(
        "loadedmetadata",
        () => {
          if (Number.isFinite(videoEl.duration) && resumeTime < videoEl.duration) {
            videoEl.currentTime = resumeTime;
          }
          if (shouldAutoplay || !wasPaused) {
            videoEl.play().catch(() => {});
          }
        },
        { once: true }
      );
    }
    videoEl.load();
    if (shouldAutoplay || !wasPaused) {
      videoEl.play().catch(() => {});
    }
  };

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

  const modalVideo = document.createElement("video");
  modalVideo.controls = true;
  modalVideo.autoplay = true;
  modalVideo.loop = true;
  modalVideo.muted = true;
  modalVideo.playsInline = true;

  const captionEl = document.createElement("p");
  captionEl.className = "viewer-lightbox-caption";

  body.append(modalVideo, captionEl);
  dialog.append(header, body);
  document.body.appendChild(dialog);

  let activeTrigger = null;

  const applyThemeToDemos = () => {
    triggers.forEach((btn) => {
      const cardVideo = btn.querySelector("video");
      if (!cardVideo) {
        return;
      }
      const { src, poster } = pickAssets(btn);
      swapVideoMedia(cardVideo, src, poster, true);
    });
    if (dialog.open && activeTrigger) {
      const { src, poster } = pickAssets(activeTrigger);
      swapVideoMedia(modalVideo, src, poster, true);
    }
  };

  const closeModal = () => {
    if (dialog.open) {
      dialog.close();
    }
  };

  dialog.addEventListener("close", () => {
    activeTrigger = null;
    modalVideo.pause();
    modalVideo.removeAttribute("src");
    modalVideo.load();
  });

  dialog.addEventListener("click", (event) => {
    if (event.target === dialog) {
      closeModal();
    }
  });

  closeBtn.addEventListener("click", closeModal);

  triggers.forEach((btn) => {
    btn.addEventListener("click", () => {
      const { src, poster } = pickAssets(btn);
      if (!src) {
        return;
      }
      activeTrigger = btn;
      titleEl.textContent = btn.dataset.title || "Grasp Viewer Demo";
      captionEl.textContent = btn.dataset.caption || "";
      modalVideo.poster = poster;
      modalVideo.src = src;
      dialog.showModal();
      modalVideo.play().catch(() => {});
    });
  });

  applyThemeToDemos();

  if (darkQuery) {
    if (darkQuery.addEventListener) {
      darkQuery.addEventListener("change", applyThemeToDemos);
    } else if (darkQuery.addListener) {
      darkQuery.addListener(applyThemeToDemos);
    }
  }

  if (document.body && typeof MutationObserver !== "undefined") {
    const observer = new MutationObserver(() => {
      applyThemeToDemos();
    });
    observer.observe(document.body, {
      attributes: true,
      attributeFilter: ["data-theme"],
    });
  }
});
