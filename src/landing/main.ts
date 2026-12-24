import './landing.css';

interface VideoChapter {
  startSec: number;
  timeLabel: string;
  name: string;
  badge: string;
}

interface WalkthroughVideo {
  id: string;
  src: string;
  metaTitle: string;
  dotClass: 'terracotta' | 'sage';
  simHref: string;
  simLabel: string;
  chapters: VideoChapter[];
}

const VIDEOS: WalkthroughVideo[] = [
  {
    id: 'framing',
    src: './dual_robot_framing_demo.mp4',
    metaTitle: 'WALKTHROUGH 01 / 02 // DUAL-ROBOT FREESTANDING ROOM FRAME',
    dotClass: 'terracotta',
    simHref: './framing.html',
    simLabel: 'Open Room Frame sim ↗',
    chapters: [
      { startSec: 0, timeLabel: '00:00', name: 'Gravity & Flat Apron', badge: '00:00 · Gravity & Flat Apron' },
      { startSec: 45, timeLabel: '00:45', name: 'Tilt-Up & 55 N·m Anchors', badge: '00:45 · Tilt-Up & 55 N·m Anchors' },
      { startSec: 69, timeLabel: '01:09', name: 'Window, Door & Corners', badge: '01:09 · Window, Door & Corners' },
      { startSec: 116, timeLabel: '01:56', name: 'Racking & 600 N Proof Test', badge: '01:56 · Racking & 600 N Proof Test' },
    ],
  },
  {
    id: 'flatpack',
    src: './bimanual_flatpack_autonomy_demo.mp4',
    metaTitle: 'WALKTHROUGH 02 / 02 // BIMANUAL 7-DOF FLAT-PACK CELL',
    dotClass: 'sage',
    simHref: './flatpack.html',
    simLabel: 'Open Flat-Pack sim ↗',
    chapters: [
      { startSec: 0, timeLabel: '00:00', name: 'Cell & DFAA Grasps', badge: '00:00 · Cell & DFAA Grasps' },
      { startSec: 32, timeLabel: '00:32', name: 'Bimanual Marriage', badge: '00:32 · Bimanual Marriage' },
      { startSec: 68, timeLabel: '01:08', name: '90° Corner & Faults', badge: '01:08 · 90° Corner & Faults' },
      { startSec: 102, timeLabel: '01:42', name: 'Live Shove Recovery', badge: '01:42 · Live Shove Recovery' },
    ],
  },
];

const THEME_KEY = 'colonize-op-theme';

function initTheme(): void {
  const html = document.documentElement;
  const btn = document.getElementById('btn-theme-toggle');
  const iconSun = document.getElementById('icon-sun');
  const iconMoon = document.getElementById('icon-moon');

  const applyTheme = (theme: 'light' | 'dark') => {
    html.dataset.theme = theme;
    try {
      localStorage.setItem(THEME_KEY, theme);
    } catch {
      // ignore storage errors in restricted contexts
    }
    if (iconSun && iconMoon) {
      iconSun.style.display = theme === 'dark' ? 'block' : 'none';
      iconMoon.style.display = theme === 'dark' ? 'none' : 'block';
    }
  };

  let initial: 'light' | 'dark' = 'light';
  try {
    const saved = localStorage.getItem(THEME_KEY);
    if (saved === 'dark' || saved === 'light') {
      initial = saved;
    } else if (window.matchMedia?.('(prefers-color-scheme: dark)').matches) {
      initial = 'dark';
    }
  } catch {
    initial = 'light';
  }
  applyTheme(initial);

  btn?.addEventListener('click', () => {
    const next = html.dataset.theme === 'dark' ? 'light' : 'dark';
    applyTheme(next);
  });
}

function initVideoPaginator(): void {
  const video = document.getElementById('hero-video') as HTMLVideoElement | null;
  const badge = document.getElementById('video-chapter-badge');
  const metaTitle = document.getElementById('video-meta-title');
  const metaDot = document.getElementById('video-meta-dot');
  const simLink = document.getElementById('video-sim-link') as HTMLAnchorElement | null;
  const downloadLink = document.getElementById('video-download-link') as HTMLAnchorElement | null;
  const counter = document.getElementById('video-counter');
  const prevBtn = document.getElementById('video-prev');
  const nextBtn = document.getElementById('video-next');
  const tabs = Array.from(document.querySelectorAll<HTMLButtonElement>('[data-video-idx]'));
  const chapButtons = Array.from(document.querySelectorAll<HTMLButtonElement>('[data-chap]'));
  if (!video || chapButtons.length === 0) return;

  let currentVideoIdx = 0;
  let manualSelection: { idx: number; targetSec: number } | null = null;
  let programmaticSeek = false;

  const setActiveChapter = (idx: number) => {
    const chaps = VIDEOS[currentVideoIdx].chapters;
    chapButtons.forEach((b, i) => b.classList.toggle('active', i === idx));
    if (badge && chaps[idx]) {
      badge.textContent = chaps[idx].badge;
    }
  };

  const selectVideo = (nextIdx: number, autoplay = false) => {
    const wrapped = ((nextIdx % VIDEOS.length) + VIDEOS.length) % VIDEOS.length;
    const item = VIDEOS[wrapped];
    const changed = wrapped !== currentVideoIdx;
    currentVideoIdx = wrapped;
    manualSelection = null;
    programmaticSeek = false;

    tabs.forEach((t, i) => {
      const active = i === currentVideoIdx;
      t.classList.toggle('active', active);
      t.setAttribute('aria-selected', String(active));
    });
    if (counter) counter.textContent = `${currentVideoIdx + 1} / ${VIDEOS.length}`;
    if (metaTitle) metaTitle.textContent = item.metaTitle;
    if (metaDot) {
      metaDot.className = `pill-dot ${item.dotClass}`;
    }
    if (simLink) {
      simLink.href = item.simHref;
      simLink.textContent = item.simLabel;
    }
    if (downloadLink) {
      downloadLink.href = item.src;
    }

    chapButtons.forEach((btn, i) => {
      const ch = item.chapters[i];
      if (!ch) return;
      const tEl = btn.querySelector('.chap-time');
      const nEl = btn.querySelector('.chap-name');
      if (tEl) tEl.textContent = ch.timeLabel;
      if (nEl) nEl.textContent = ch.name;
    });
    setActiveChapter(0);

    if (changed) {
      video.pause();
      try {
        video.currentTime = 0;
      } catch {
        // ignore if media not yet loaded
      }
      video.src = item.src;
      video.load();
      if (autoplay) {
        void video.play().catch(() => {});
      }
    }
  };

  tabs.forEach((tab) => {
    tab.addEventListener('click', () => {
      const idx = Number(tab.dataset.videoIdx ?? '0');
      selectVideo(idx, false);
    });
  });

  prevBtn?.addEventListener('click', () => selectVideo(currentVideoIdx - 1, false));
  nextBtn?.addEventListener('click', () => selectVideo(currentVideoIdx + 1, false));

  chapButtons.forEach((btn) => {
    btn.addEventListener('click', () => {
      const idx = Number(btn.dataset.chap ?? '0');
      const ch = VIDEOS[currentVideoIdx].chapters[idx];
      if (!ch) return;
      manualSelection = { idx, targetSec: ch.startSec };
      programmaticSeek = true;
      setActiveChapter(idx);
      video.currentTime = ch.startSec;
      void video.play().catch(() => {});
    });
  });

  video.addEventListener('seeking', () => {
    if (!programmaticSeek) {
      manualSelection = null;
    }
  });

  video.addEventListener('seeked', () => {
    if (programmaticSeek) {
      programmaticSeek = false;
      if (manualSelection && Math.abs(video.currentTime - manualSelection.targetSec) < 2.0) {
        manualSelection = null;
      }
    }
  });

  video.addEventListener('timeupdate', () => {
    if (programmaticSeek || video.seeking) return;
    const chaps = VIDEOS[currentVideoIdx].chapters;
    const t = video.currentTime;
    if (manualSelection) {
      if (
        Math.abs(t - manualSelection.targetSec) < 2.0 ||
        (chaps[1] && t >= chaps[1].startSec - 0.25)
      ) {
        manualSelection = null;
      } else {
        return;
      }
    }
    let activeIdx = 0;
    for (let i = chaps.length - 1; i >= 0; i--) {
      if (t >= chaps[i].startSec - 0.25) {
        activeIdx = i;
        break;
      }
    }
    setActiveChapter(activeIdx);
  });

  selectVideo(0, false);
}

initTheme();
initVideoPaginator();
