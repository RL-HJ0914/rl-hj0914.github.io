(() => {
  "use strict";

  const root = document.documentElement;
  const body = document.body;
  const header = document.querySelector(".site-header");
  const themeToggle = document.querySelector(".theme-toggle");
  const menuToggle = document.querySelector(".menu-toggle");
  const mobileNav = document.querySelector(".mobile-nav");
  const publicationList = document.getElementById("publication-list");
  const dialog = document.getElementById("bibtex-dialog");
  const dialogTitle = document.getElementById("bibtex-title");
  const bibtexContent = document.getElementById("bibtex-content");
  const copyButton = document.getElementById("copy-bibtex");
  const closeDialogButton = document.querySelector(".dialog-close");
  const publications = Array.isArray(window.PUBLICATIONS) ? window.PUBLICATIONS : [];

  const safeStorage = {
    get(key) {
      try { return window.localStorage.getItem(key); } catch { return null; }
    },
    set(key, value) {
      try { window.localStorage.setItem(key, value); } catch { /* storage may be unavailable */ }
    }
  };

  const iconMap = {
    project: `<svg viewBox="0 0 24 24" aria-hidden="true"><path d="M14 3h7v7M10 14 21 3M21 14v5a2 2 0 0 1-2 2H5a2 2 0 0 1-2-2V5a2 2 0 0 1 2-2h5"/></svg>`,
    paper: `<svg viewBox="0 0 24 24" aria-hidden="true"><path d="M14 2H6a2 2 0 0 0-2 2v16a2 2 0 0 0 2 2h12a2 2 0 0 0 2-2V8Z"/><path d="M14 2v6h6M8 13h8M8 17h6"/></svg>`,
    doi: `<svg viewBox="0 0 24 24" aria-hidden="true"><path d="M10 13a5 5 0 0 0 7.5.5l3-3a5 5 0 0 0-7-7l-1.7 1.7"/><path d="M14 11a5 5 0 0 0-7.5-.5l-3 3a5 5 0 0 0 7 7l1.7-1.7"/></svg>`,
    video: `<svg viewBox="0 0 24 24" aria-hidden="true"><rect x="3" y="5" width="18" height="14" rx="2"/><path d="m10 9 5 3-5 3V9Z"/></svg>`,
    data: `<svg viewBox="0 0 24 24" aria-hidden="true"><ellipse cx="12" cy="5" rx="8" ry="3"/><path d="M4 5v6c0 1.7 3.6 3 8 3s8-1.3 8-3V5M4 11v6c0 1.7 3.6 3 8 3s8-1.3 8-3v-6"/></svg>`,
    bibtex: `<svg viewBox="0 0 24 24" aria-hidden="true"><path d="m8 9-3 3 3 3M16 9l3 3-3 3M14 6l-4 12"/></svg>`,
    play: `<svg viewBox="0 0 24 24" aria-hidden="true"><path d="m9 7 8 5-8 5V7Z"/></svg>`
  };

  const labelMap = {
    project: "Project",
    paper: "Paper",
    doi: "Publisher",
    video: "Video",
    data: "Data"
  };

  const escapeHtml = (value) => String(value)
    .replaceAll("&", "&amp;")
    .replaceAll("<", "&lt;")
    .replaceAll(">", "&gt;")
    .replaceAll('"', "&quot;")
    .replaceAll("'", "&#039;");

  const isSelf = (author) => /^Hyeongjun Kim\*?$/i.test(String(author).trim());
  /* first author, or sharing first authorship (a * on both the first name and mine) */
  const isFirstAuthor = (paper) => {
    const authors = paper.authors || [];
    return isSelf(authors[0]) || (String(authors[0]).includes("*") && authors.some((author) => isSelf(author) && author.includes("*")));
  };

  const formatAuthors = (authors) => authors.map((author) => {
    const safe = escapeHtml(author);
    return isSelf(author)
      ? `<strong class="author-self">${safe}</strong>`
      : safe;
  }).join(", ");

  const createLink = (type, href) => {
    if (!href) return "";
    return `<a class="paper-link" href="${escapeHtml(href)}" target="_blank" rel="noopener noreferrer">${iconMap[type] || ""}<span>${labelMap[type] || escapeHtml(type)}</span></a>`;
  };

  const bindImageFallbacks = (scope = document) => {
    scope.querySelectorAll("img[data-fallback]").forEach((image) => {
      image.addEventListener("error", () => {
        const alternate = image.dataset.alternate;
        if (alternate && image.dataset.triedAlternate !== "true") {
          image.dataset.triedAlternate = "true";
          image.src = alternate;
          return;
        }
        const fallback = image.dataset.fallback;
        if (fallback && image.src !== fallback) {
          image.src = fallback;
        }
      });
    });
  };

  /* small video still beside a paper; a link to the video when there is one */
  const thumbFor = (paper) => {
    const image = paper.image || paper.fallbackImage || "assets/images/paper-placeholder.svg";
    const alternate = image.includes("maxresdefault.jpg") ? image.replace("maxresdefault.jpg", "hqdefault.jpg") : "";
    const picture = `<img src="${escapeHtml(image)}" data-alternate="${escapeHtml(alternate)}" data-fallback="${escapeHtml(paper.fallbackImage || "assets/images/paper-placeholder.svg")}" alt="" loading="lazy" decoding="async" referrerpolicy="no-referrer">`;
    const video = paper.links?.video;
    return video
      ? `<a class="publication-thumb" href="${escapeHtml(video)}" target="_blank" rel="noopener noreferrer" aria-label="Watch the video for ${escapeHtml(paper.title)}">${picture}<span class="media-play" aria-hidden="true">${iconMap.play}</span></a>`
      : `<div class="publication-thumb" aria-hidden="true">${picture}</div>`;
  };

  const renderPublications = () => {
    if (!publicationList) return;
    /* newest first; `date` (YYYY-MM-DD) is optional and puts a paper ahead of the undated ones of its year */
    const when = (paper) => String(paper.date || paper.year);
    const sorted = [...publications].sort((a, b) => when(b).localeCompare(when(a)) || a.title.localeCompare(b.title));

    publicationList.innerHTML = sorted.map((paper) => {
      const links = Object.entries(paper.links || {})
        .filter(([type]) => ["project", "paper", "doi", "video", "data"].includes(type))
        .map(([type, href]) => createLink(type, href))
        .join("");
      const first = isFirstAuthor(paper);
      return `
        <article class="publication-item${first ? " is-first-author" : ""}">
          ${thumbFor(paper)}
          <div class="publication-main">
            <p class="publication-meta"><span>${paper.year}</span>${first ? `<span class="first-tag">First author</span>` : ""}</p>
            <h3>${escapeHtml(paper.title)}</h3>
            <p class="publication-authors">${formatAuthors(paper.authors)}</p>
            <p class="publication-venue">${escapeHtml(paper.venue)}</p>
          </div>
          <div class="publication-actions">
            ${links}
            <button class="bibtex-button" type="button" data-bibtex-id="${escapeHtml(paper.id)}">${iconMap.bibtex}<span>BibTeX</span></button>
          </div>
        </article>`;
    }).join("");
    bindImageFallbacks(publicationList);
  };

  const initTheme = () => {
    const saved = safeStorage.get("site-theme");
    const preferred = window.matchMedia("(prefers-color-scheme: dark)").matches ? "dark" : "light";
    const theme = saved || preferred;
    root.dataset.theme = theme;
    themeToggle?.setAttribute("aria-label", theme === "dark" ? "Switch to light theme" : "Switch to dark theme");
  };

  const toggleTheme = () => {
    const next = root.dataset.theme === "dark" ? "light" : "dark";
    root.dataset.theme = next;
    safeStorage.set("site-theme", next);
    themeToggle?.setAttribute("aria-label", next === "dark" ? "Switch to light theme" : "Switch to dark theme");
  };

  const setMenuState = (open) => {
    body.classList.toggle("menu-open", open);
    menuToggle?.setAttribute("aria-expanded", String(open));
    menuToggle?.setAttribute("aria-label", open ? "Close menu" : "Open menu");
  };

  /* looping project video: plays while on screen, never by itself when reduced motion is requested */
  const initLoopVideo = (figure) => {
    const video = figure.querySelector("video");
    const button = figure.querySelector(".loop-toggle");
    if (!video || !button) return;
    const narrow = window.matchMedia("(max-width: 680px)");
    const setPoster = () => { video.poster = narrow.matches ? video.dataset.posterMobile : video.dataset.poster; };
    let wanted = !window.matchMedia("(prefers-reduced-motion: reduce)").matches;
    let visible = false;
    const label = () => {
      figure.classList.toggle("is-playing", !video.paused);
      button.setAttribute("aria-label", video.paused ? "Play video" : "Pause video");
    };
    const update = () => {
      if (wanted && visible) video.play().catch(label);
      else video.pause();
    };
    setPoster();
    /* the two layouts are separate files, so reload when the breakpoint is crossed */
    narrow.addEventListener("change", () => { setPoster(); video.load(); update(); });
    video.addEventListener("play", label);
    video.addEventListener("pause", label);
    button.addEventListener("click", () => { wanted = video.paused; visible = true; update(); });
    new IntersectionObserver(([entry]) => { visible = entry.isIntersecting; update(); }, { threshold: 0.25 }).observe(video);
    label();
  };

  /* YouTube video: plays muted and looping while on screen. The still stays until it runs;
     when reduced motion is requested nothing loads until the still is clicked. */
  const initEmbed = (link) => {
    const frame = link.parentElement;
    const id = encodeURIComponent(link.dataset.youtube);
    const host = "https://www.youtube-nocookie.com";
    let player = null;
    let visible = false;
    let wanted = true;
    const end = Number(link.dataset.end) || Infinity; /* seconds; skips a black ending */
    const send = (message) => player?.contentWindow?.postMessage(JSON.stringify(message), host);
    const command = (func, args = []) => send({ event: "command", func, args });
    const reveal = () => frame.classList.add("is-live");
    const open = (clicked) => {
      player = document.createElement("iframe");
      player.src = `${host}/embed/${id}?autoplay=1&mute=${clicked ? 0 : 1}&controls=${clicked ? 1 : 0}&loop=1&playlist=${id}&rel=0&playsinline=1&enablejsapi=1&origin=${encodeURIComponent(window.location.origin)}`;
      player.title = link.dataset.title || "Video";
      player.allow = "autoplay; encrypted-media; picture-in-picture; fullscreen";
      player.allowFullscreen = true;
      player.referrerPolicy = "strict-origin-when-cross-origin";
      /* ask the player to report its state */
      player.addEventListener("load", () => send({ event: "listening", id: 1, channel: "widget" }));
      frame.append(player);
      if (clicked) reveal();
    };
    window.addEventListener("message", (event) => {
      if (!player || event.source !== player.contentWindow || event.origin !== host) return;
      let info;
      try { info = JSON.parse(event.data).info; } catch { return; }
      const state = info?.playerState;
      if (info?.currentTime > end) command("seekTo", [0, true]);
      if (state === 1) {
        wanted = true;
        reveal();
        if (!visible) command("pauseVideo");
      } else if (state === 2 && visible) {
        wanted = false; /* paused by the viewer */
      }
    });
    link.addEventListener("click", (event) => {
      if (event.ctrlKey || event.metaKey || event.shiftKey) return;
      event.preventDefault();
      if (!player) return open(true);
      reveal();
      command("playVideo");
    });
    if (window.matchMedia("(prefers-reduced-motion: reduce)").matches) wanted = false;
    new IntersectionObserver(([entry]) => {
      visible = entry.isIntersecting;
      if (!visible) command("pauseVideo");
      else if (wanted && player) command("playVideo");
      else if (wanted) open(false);
    }, { threshold: 0.25 }).observe(frame);
  };

  const openBibtex = (paperId) => {
    const paper = publications.find((item) => item.id === paperId);
    if (!paper || !dialog || !bibtexContent || !dialogTitle) return;
    dialogTitle.textContent = paper.title;
    bibtexContent.textContent = paper.bibtex || "BibTeX entry is not available.";
    if (copyButton) copyButton.textContent = "Copy BibTeX";
    dialog.showModal();
  };

  renderPublications();
  initTheme();
  document.querySelectorAll(".loop-video").forEach(initLoopVideo);
  document.querySelectorAll("a[data-youtube]").forEach(initEmbed);

  themeToggle?.addEventListener("click", toggleTheme);
  menuToggle?.addEventListener("click", () => setMenuState(!body.classList.contains("menu-open")));
  mobileNav?.addEventListener("click", (event) => {
    if (event.target.closest("a")) setMenuState(false);
  });
  window.addEventListener("scroll", () => {
    header?.classList.toggle("is-scrolled", window.scrollY > 8);
  }, { passive: true });

  publicationList?.addEventListener("click", (event) => {
    const button = event.target.closest("[data-bibtex-id]");
    if (button) openBibtex(button.dataset.bibtexId);
  });

  closeDialogButton?.addEventListener("click", () => dialog?.close());
  dialog?.addEventListener("click", (event) => {
    const box = dialog.getBoundingClientRect();
    const outside = event.clientX < box.left || event.clientX > box.right || event.clientY < box.top || event.clientY > box.bottom;
    if (outside) dialog.close();
  });

  copyButton?.addEventListener("click", async () => {
    try {
      await navigator.clipboard.writeText(bibtexContent?.textContent || "");
      copyButton.textContent = "Copied";
    } catch {
      copyButton.textContent = "Select and copy manually";
    }
  });

  const year = document.getElementById("current-year");
  if (year) year.textContent = new Date().getFullYear();
})();
