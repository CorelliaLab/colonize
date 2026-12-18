import 'katex/dist/katex.min.css';
import './monographs.css';
import katex from 'katex';
import { marked } from 'marked';
import mermaid from 'mermaid';

import md00 from '../docs/monographs/00-index.md?raw';
import md01 from '../docs/monographs/01-biology-hive-construction.md?raw';
import md02 from '../docs/monographs/02-robotics-swarm-construction.md?raw';
import md03 from '../docs/monographs/03-target-object-benchmark.md?raw';
import md04 from '../docs/monographs/04-construction-algorithms.md?raw';
import md05 from '../docs/monographs/05-robot-hardware-mvp.md?raw';
import md06 from '../docs/monographs/06-telemetry-and-threejs-ux.md?raw';
import md07 from '../docs/monographs/07-oss-repos-and-resources.md?raw';
import md08 from '../docs/monographs/08-system-architecture.md?raw';
import md09 from '../docs/monographs/09-workpiece-actuated-assembly.md?raw';
import md10 from '../docs/monographs/10-cranes-and-hanging-rigs.md?raw';
import md11 from '../docs/monographs/11-elevation-trade-study-and-v2-1-architecture.md?raw';

interface MonographEntry {
  id: string;
  series: 'foundations' | 'engineering' | 'elevation';
  code: string;
  shortTitle: string;
  fileName: string;
  markdown: string;
}

const VOLUMES: MonographEntry[] = [
  {
    id: '00-index',
    series: 'foundations',
    code: 'INDEX',
    shortTitle: 'Master Index, Reading Map & Glossary',
    fileName: '00-index.md',
    markdown: md00,
  },
  {
    id: '01-biology',
    series: 'foundations',
    code: 'VOL. 01',
    shortTitle: 'Hive Intelligences & Building in Biology',
    fileName: '01-biology-hive-construction.md',
    markdown: md01,
  },
  {
    id: '02-robotics',
    series: 'foundations',
    code: 'VOL. 02',
    shortTitle: 'Swarm Robotics Collective Construction',
    fileName: '02-robotics-swarm-construction.md',
    markdown: md02,
  },
  {
    id: '03-target',
    series: 'foundations',
    code: 'VOL. 03',
    shortTitle: 'Target Object Trade Study: Lunar Vault',
    fileName: '03-target-object-benchmark.md',
    markdown: md03,
  },
  {
    id: '04-algorithms',
    series: 'foundations',
    code: 'VOL. 04',
    shortTitle: 'Construction Algorithms & Ablations',
    fileName: '04-construction-algorithms.md',
    markdown: md04,
  },
  {
    id: '05-hardware',
    series: 'engineering',
    code: 'VOL. 05',
    shortTitle: 'Climbing Rover Hardware & Tabletop MVP',
    fileName: '05-robot-hardware-mvp.md',
    markdown: md05,
  },
  {
    id: '06-telemetry-ux',
    series: 'engineering',
    code: 'VOL. 06',
    shortTitle: 'Explainable Telemetry & Three.js UX',
    fileName: '06-telemetry-and-threejs-ux.md',
    markdown: md06,
  },
  {
    id: '07-oss-catalog',
    series: 'engineering',
    code: 'VOL. 07',
    shortTitle: 'Verified OSS GitHub Repos & Resources',
    fileName: '07-oss-repos-and-resources.md',
    markdown: md07,
  },
  {
    id: '08-architecture',
    series: 'engineering',
    code: 'VOL. 08',
    shortTitle: 'Colonize v2 System Architecture',
    fileName: '08-system-architecture.md',
    markdown: md08,
  },
  {
    id: '09-workpiece-rigs',
    series: 'elevation',
    code: 'VOL. 09',
    shortTitle: 'Workpiece-Actuated Rigs: Rotary, Jack-Up & Tilt-Up',
    fileName: '09-workpiece-actuated-assembly.md',
    markdown: md09,
  },
  {
    id: '10-cranes-hanging-rigs',
    series: 'elevation',
    code: 'VOL. 10',
    shortTitle: 'Cranes, Hanging CDPRs & Mobile Cable Swarms',
    fileName: '10-cranes-and-hanging-rigs.md',
    markdown: md10,
  },
  {
    id: '11-elevation-trade-study',
    series: 'elevation',
    code: 'VOL. 11',
    shortTitle: 'Elevation Trade Study, OSS & v2.1 Blueprint',
    fileName: '11-elevation-trade-study-and-v2-1-architecture.md',
    markdown: md11,
  },
];

interface RenderedResult {
  html: string;
  diagrams: { id: string; code: string }[];
}

/**
 * Renders Markdown containing Mermaid diagrams, LaTeX display ($$...$$) and inline ($...$)
 * math safely without corrupting code fences, inline code spans, or dollar currency prices.
 */
function renderMarkdown(rawMd: string): RenderedResult {
  const mathTokens: { key: string; tex: string; display: boolean }[] = [];
  const diagrams: { id: string; code: string }[] = [];
  const codeTokens: { key: string; raw: string }[] = [];

  // 1. Extract Mermaid fenced blocks first so they render as vector SVGs
  let text = rawMd.replace(/```mermaid\s*\n([\s\S]*?)```/g, (_m, code: string) => {
    const id = `mermaid-diag-${diagrams.length}`;
    const key = `@@MERMAID_${diagrams.length}@@`;
    diagrams.push({ id, code: code.trim() });
    return `\n\n${key}\n\n`;
  });

  // 2. Protect remaining fenced code blocks and inline code spans from math extraction
  text = text.replace(/```[\s\S]*?```/g, (m) => {
    const key = `@@CODEBLOCK_${codeTokens.length}@@`;
    codeTokens.push({ key, raw: m });
    return key;
  });
  text = text.replace(/`[^`\n]+`/g, (m) => {
    const key = `@@INLINECODE_${codeTokens.length}@@`;
    codeTokens.push({ key, raw: m });
    return key;
  });

  // 3. Extract display math blocks $$...$$
  text = text.replace(/\$\$([\s\S]+?)\$\$/g, (_m, tex: string) => {
    const key = `@@MATHBLOCK_${mathTokens.length}@@`;
    mathTokens.push({ key, tex: tex.trim(), display: true });
    return `\n\n${key}\n\n`;
  });

  // 4. Extract inline math $...$ while ignoring currency amounts like "$1.90 | **$152**"
  text = text.replace(/(?<!\\)\$(?!\s)([^$\n]+?)(?<!\s)(?<!\\)\$/g, (full, tex: string) => {
    const trimmed = tex.trim();
    // Never match across Markdown table column separators or plain prose/currency spans
    if (
      /\s\|\s/.test(trimmed) ||
      (/^\d[\d,.]*(\s|$)/.test(trimmed) && !/[\\^_=<>]/.test(trimmed)) ||
      /\.\s+[A-Z]/.test(trimmed)
    ) {
      return full;
    }
    const key = `@@MATHINLINE_${mathTokens.length}@@`;
    mathTokens.push({ key, tex: trimmed, display: false });
    return key;
  });

  // 5. Restore protected code spans before Markdown parsing
  for (const ct of codeTokens) {
    text = text.replace(ct.key, () => ct.raw);
  }

  let html = marked.parse(text, { gfm: true, breaks: false }) as string;

  // 6. Inject Mermaid containers
  for (let i = 0; i < diagrams.length; i++) {
    const key = `@@MERMAID_${i}@@`;
    const box = `<div class="mermaid-block" id="${diagrams[i].id}"></div>`;
    html = html.replace(`<p>${key}</p>`, () => box);
    html = html.replace(key, () => box);
  }

  // 7. Inject KaTeX rendered HTML
  for (const mt of mathTokens) {
    const rendered = katex.renderToString(mt.tex, {
      displayMode: mt.display,
      throwOnError: false,
      strict: false,
    });
    if (mt.display) {
      const wrapped = `<div class="math-block">${rendered}</div>`;
      html = html.replace(`<p>${mt.key}</p>`, () => wrapped);
      html = html.replace(mt.key, () => wrapped);
    } else {
      html = html.replace(mt.key, () => rendered);
    }
  }

  // 8. Wrap tables for horizontal responsiveness
  html = html.replace(/<table>/g, '<div class="table-scroll"><table>');
  html = html.replace(/<\/table>/g, '</table></div>');

  return { html, diagrams };
}

let mermaidSeq = 0;
async function renderMermaidDiagrams(diagrams: { id: string; code: string }[]): Promise<void> {
  if (diagrams.length === 0) return;
  const isPaper = document.documentElement.dataset.theme === 'paper';
  mermaid.initialize({
    startOnLoad: false,
    securityLevel: 'loose',
    theme: 'base',
    themeVariables: isPaper
      ? {
          background: '#f1efe9',
          primaryColor: '#e0f2fe',
          primaryBorderColor: '#0369a1',
          primaryTextColor: '#0f172a',
          secondaryColor: '#f8fafc',
          tertiaryColor: '#eef2f6',
          lineColor: '#475569',
          clusterBkg: '#ffffff',
          clusterBorder: '#94a3b8',
          edgeLabelBackground: '#f8f7f4',
          fontFamily: "'Inter', system-ui, sans-serif",
          fontSize: '13px',
        }
      : {
          background: '#111927',
          primaryColor: '#13233a',
          primaryBorderColor: '#38bdf8',
          primaryTextColor: '#e8edf5',
          secondaryColor: '#172133',
          tertiaryColor: '#0d1524',
          lineColor: '#94a3b8',
          clusterBkg: '#0b1220',
          clusterBorder: '#334155',
          edgeLabelBackground: '#0d131f',
          fontFamily: "'Inter', system-ui, sans-serif",
          fontSize: '13px',
        },
  });

  for (const d of diagrams) {
    const host = document.getElementById(d.id);
    if (!host) continue;
    try {
      const uid = `mmd-${++mermaidSeq}`;
      const { svg } = await mermaid.render(uid, d.code);
      host.innerHTML = svg;
    } catch {
      host.innerHTML = `<pre><code>${d.code.replace(/</g, '&lt;')}</code></pre>`;
    }
  }
}

function slugify(str: string): string {
  return str
    .toLowerCase()
    .replace(/[^a-z0-9\s-]/g, '')
    .trim()
    .replace(/\s+/g, '-');
}

const elVolList = document.getElementById('vol-list')!;
const elArticle = document.getElementById('monograph-article')!;
const elTocList = document.getElementById('toc-list')!;
const elPager = document.getElementById('pager-nav')!;
const elThemeBtn = document.getElementById('btn-theme-toggle')!;

let currentVolumeId = '00-index';
let currentDiagrams: { id: string; code: string }[] = [];

function resolveHashToVolume(): string {
  const hash = window.location.hash.replace(/^#/, '').trim();
  const match = VOLUMES.find((v) => v.id === hash || v.fileName === hash);
  return match ? match.id : '00-index';
}

function renderSidebar(): void {
  elVolList.innerHTML = '';

  const renderGroup = (title: string, items: MonographEntry[]) => {
    const label = document.createElement('div');
    label.className = 'sidebar-group-title';
    label.textContent = title;
    elVolList.appendChild(label);

    for (const vol of items) {
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = `vol-btn${vol.id === currentVolumeId ? ' active' : ''}`;
      btn.id = `nav-${vol.id}`;
      btn.innerHTML = `
        <span class="vol-code">${vol.code}</span>
        <span class="vol-name">${vol.shortTitle}</span>
      `;
      btn.addEventListener('click', () => selectVolume(vol.id, true));
      elVolList.appendChild(btn);
    }
  };

  renderGroup('Foundations & Benchmark', VOLUMES.filter((v) => v.series === 'foundations'));
  renderGroup('Hardware, UX, OSS & Architecture', VOLUMES.filter((v) => v.series === 'engineering'));
  renderGroup('Elevation Paradigms (Cranes & Rigs)', VOLUMES.filter((v) => v.series === 'elevation'));
}

function buildTocAndWireLinks(): void {
  elTocList.innerHTML = '';
  const headings = elArticle.querySelectorAll<HTMLHeadingElement>('h2, h3');
  const seen = new Map<string, number>();

  headings.forEach((h) => {
    const clone = h.cloneNode(true) as HTMLElement;
    clone.querySelectorAll('.katex-mathml').forEach((m) => m.remove());
    const cleanText = clone.textContent ?? 'section';

    const base = slugify(cleanText);
    const n = (seen.get(base) ?? 0) + 1;
    seen.set(base, n);
    const id = n === 1 ? base : `${base}-${n}`;
    h.id = id;

    const a = document.createElement('a');
    a.href = `#${id}`;
    a.className = `toc-link ${h.tagName === 'H3' ? 'depth-3' : 'depth-2'}`;
    a.innerHTML = h.innerHTML;
    a.addEventListener('click', (e) => {
      e.preventDefault();
      h.scrollIntoView({ behavior: 'smooth', block: 'start' });
    });
    elTocList.appendChild(a);
  });

  // Intercept relative monograph .md links to switch volumes smoothly inside the reader
  elArticle.querySelectorAll<HTMLAnchorElement>('a[href]').forEach((link) => {
    const href = link.getAttribute('href') ?? '';
    if (href.endsWith('.md')) {
      const target = VOLUMES.find((v) => href.endsWith(v.fileName));
      if (target) {
        link.addEventListener('click', (e) => {
          e.preventDefault();
          selectVolume(target.id, true);
        });
      }
    } else if (href.startsWith('http://') || href.startsWith('https://')) {
      link.target = '_blank';
      link.rel = 'noopener noreferrer';
    }
  });
}

function renderPager(): void {
  const idx = VOLUMES.findIndex((v) => v.id === currentVolumeId);
  const prev = idx > 0 ? VOLUMES[idx - 1] : null;
  const next = idx < VOLUMES.length - 1 ? VOLUMES[idx + 1] : null;

  elPager.innerHTML = '';

  if (prev) {
    const b = document.createElement('button');
    b.type = 'button';
    b.className = 'pager-btn prev';
    b.innerHTML = `<span class="pager-dir">← Previous (${prev.code})</span><span class="pager-title">${prev.shortTitle}</span>`;
    b.addEventListener('click', () => selectVolume(prev.id, true));
    elPager.appendChild(b);
  } else {
    elPager.appendChild(document.createElement('div'));
  }

  if (next) {
    const b = document.createElement('button');
    b.type = 'button';
    b.className = 'pager-btn next';
    b.innerHTML = `<span class="pager-dir">Next (${next.code}) →</span><span class="pager-title">${next.shortTitle}</span>`;
    b.addEventListener('click', () => selectVolume(next.id, true));
    elPager.appendChild(b);
  }
}

function selectVolume(id: string, pushHash: boolean): void {
  const vol = VOLUMES.find((v) => v.id === id) ?? VOLUMES[0];
  currentVolumeId = vol.id;

  if (pushHash && window.location.hash !== `#${vol.id}`) {
    history.replaceState(null, '', `#${vol.id}`);
  }

  const { html, diagrams } = renderMarkdown(vol.markdown);
  currentDiagrams = diagrams;
  elArticle.innerHTML = html;
  renderSidebar();
  buildTocAndWireLinks();
  renderPager();
  window.scrollTo({ top: 0, behavior: 'auto' });
  void renderMermaidDiagrams(diagrams);
}

// Theme toggle (Dark Aerospace Lab <-> Light Paper Print)
elThemeBtn.addEventListener('click', () => {
  const html = document.documentElement;
  const isPaper = html.dataset.theme === 'paper';
  html.dataset.theme = isPaper ? 'dark' : 'paper';
  elThemeBtn.textContent = isPaper ? 'Paper Theme' : 'Dark Theme';
  void renderMermaidDiagrams(currentDiagrams);
});

window.addEventListener('hashchange', () => {
  const id = resolveHashToVolume();
  if (id !== currentVolumeId) {
    selectVolume(id, false);
  }
});

selectVolume(resolveHashToVolume(), false);
