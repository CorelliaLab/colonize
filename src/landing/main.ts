import './landing.css';

interface VideoChapter {
  index: number;
  startSec: number;
  label: string;
}

const CHAPTERS: VideoChapter[] = [
  { index: 0, startSec: 0, label: '00:00 · Cell & DFAA Grasps' },
  { index: 1, startSec: 32, label: '00:32 · Bimanual Marriage' },
  { index: 2, startSec: 68, label: '01:08 · 90° Corner & Faults' },
  { index: 3, startSec: 102, label: '01:42 · Live Shove Recovery' },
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

function initVideoChapters(): void {
  const video = document.getElementById('hero-video') as HTMLVideoElement | null;
  const badge = document.getElementById('video-chapter-badge');
  const buttons = Array.from(document.querySelectorAll<HTMLButtonElement>('[data-chap]'));
  if (!video || buttons.length === 0) return;

  const setActive = (idx: number) => {
    buttons.forEach((b, i) => b.classList.toggle('active', i === idx));
    if (badge && CHAPTERS[idx]) {
      badge.textContent = CHAPTERS[idx].label;
    }
  };

  let manualSelection: { idx: number; targetSec: number } | null = null;
  let programmaticSeek = false;

  buttons.forEach((btn) => {
    btn.addEventListener('click', () => {
      const idx = Number(btn.dataset.chap ?? '0');
      const ch = CHAPTERS[idx];
      if (!ch) return;
      manualSelection = { idx, targetSec: ch.startSec };
      programmaticSeek = true;
      setActive(idx);
      video.currentTime = ch.startSec;
      void video.play().catch(() => {});
    });
  });

  video.addEventListener('seeking', () => {
    if (!programmaticSeek) {
      // User scrubbed the native timeline directly — immediately track live time.
      manualSelection = null;
    }
  });

  video.addEventListener('seeked', () => {
    if (programmaticSeek) {
      programmaticSeek = false;
      if (manualSelection && Math.abs(video.currentTime - manualSelection.targetSec) < 2.0) {
        // Server honored the byte-range seek; resume automatic timeupdate tracking.
        manualSelection = null;
      }
    }
  });

  video.addEventListener('timeupdate', () => {
    if (programmaticSeek || video.seeking) return;
    const t = video.currentTime;
    if (manualSelection) {
      if (
        Math.abs(t - manualSelection.targetSec) < 2.0 ||
        t >= CHAPTERS[1].startSec - 0.25
      ) {
        manualSelection = null;
      } else {
        return;
      }
    }
    let activeIdx = 0;
    for (let i = CHAPTERS.length - 1; i >= 0; i--) {
      if (t >= CHAPTERS[i].startSec - 0.25) {
        activeIdx = i;
        break;
      }
    }
    setActive(activeIdx);
  });
}

initTheme();
initVideoChapters();
