import 'katex/dist/katex.min.css';
import './monographs.css';
import katex from 'katex';
import { marked } from 'marked';
import mermaid from 'mermaid';

// Series IV (Version 4 — Active Multi-Robot HV Substation Transformer & Microgrid Energization)
import v4_00 from '../docs/v4-substation/00-index.md?raw';
import v4_01 from '../docs/v4-substation/01-power-triplets-and-substation-architecture.md?raw';
import v4_02 from '../docs/v4-substation/02-transformer-dressout-buswork-and-joining.md?raw';
import v4_03 from '../docs/v4-substation/03-loto-energization-and-commissioning-qa.md?raw';
import v4_04 from '../docs/v4-substation/04-substation-crews-and-the-hv-specialist-robot.md?raw';
import v4_05 from '../docs/v4-substation/05-system-design-and-demo-plan.md?raw';

// Series III (Version 3 — Cooperative Coarse-Fine Robotic Wall Framing & Room Assembly)
import v3_00 from '../docs/v3-framing/00-index.md?raw';
import v3_01 from '../docs/v3-framing/01-wall-framing-anatomy-and-slab-erection.md?raw';
import v3_02 from '../docs/v3-framing/02-fastening-anchoring-and-structural-qa.md?raw';
import v3_03 from '../docs/v3-framing/03-crew-collaboration-and-coarse-fine-mechanics.md?raw';
import v3_04 from '../docs/v3-framing/04-system-design-and-demo-plan.md?raw';
import v3_05 from '../docs/v3-framing/05-dual-robot-room-frame-demo-findings.md?raw';

// Series II (Version 2 — Industrialized Robotic Construction Collective & Flat-Pack 7-DOF Cell)
import v2_00 from '../docs/v2-collective/00-index.md?raw';
import v2_01 from '../docs/v2-collective/01-construction-industry-and-job-sites.md?raw';
import v2_02 from '../docs/v2-collective/02-manufacturing-ports-and-logistics.md?raw';
import v2_03 from '../docs/v2-collective/03-aerospace-and-newspace-construction.md?raw';
import v2_04 from '../docs/v2-collective/04-cross-domain-alignment-and-collective-architecture.md?raw';
import v2_05 from '../docs/v2-collective/05-system-design-and-specifications.md?raw';
import v2_06 from '../docs/v2-collective/06-bimanual-flatpack-cabinet-demo.md?raw';

// Series I (Version 1 Archive — Bio-Inspired Stigmergic Swarm Construction)
import v1_00 from '../docs/v1-swarm/00-index.md?raw';
import v1_01 from '../docs/v1-swarm/01-biology-hive-construction.md?raw';
import v1_02 from '../docs/v1-swarm/02-robotics-swarm-construction.md?raw';
import v1_03 from '../docs/v1-swarm/03-target-object-benchmark.md?raw';
import v1_04 from '../docs/v1-swarm/04-construction-algorithms.md?raw';
import v1_05 from '../docs/v1-swarm/05-robot-hardware-mvp.md?raw';
import v1_06 from '../docs/v1-swarm/06-telemetry-and-threejs-ux.md?raw';
import v1_07 from '../docs/v1-swarm/07-oss-repos-and-resources.md?raw';
import v1_08 from '../docs/v1-swarm/08-system-architecture.md?raw';
import v1_09 from '../docs/v1-swarm/09-workpiece-actuated-assembly.md?raw';
import v1_10 from '../docs/v1-swarm/10-cranes-and-hanging-rigs.md?raw';
import v1_11 from '../docs/v1-swarm/11-elevation-trade-study-and-v2-1-architecture.md?raw';

type SeriesVersion = 'v4' | 'v3' | 'v2' | 'v1';

interface MonographEntry {
  version: SeriesVersion;
  folder: string;
  id: string;
  group: string;
  code: string;
  shortTitle: string;
  fileName: string;
  markdown: string;
}

const V4_VOLUMES: MonographEntry[] = [
  {
    version: 'v4',
    folder: 'v4-substation',
    id: 'v4/00-index',
    group: 'Series IV Overview',
    code: 'INDEX',
    shortTitle: 'Series IV Index, Scope & Glossary',
    fileName: '00-index.md',
    markdown: v4_00,
  },
  {
    version: 'v4',
    folder: 'v4-substation',
    id: 'v4/01-power-triplets',
    group: 'Substation Power & Field Research',
    code: 'VOL. 01',
    shortTitle: 'Power Triplets & Substation Architecture',
    fileName: '01-power-triplets-and-substation-architecture.md',
    markdown: v4_01,
  },
  {
    version: 'v4',
    folder: 'v4-substation',
    id: 'v4/02-dressout-buswork',
    group: 'Substation Power & Field Research',
    code: 'VOL. 02',
    shortTitle: 'Transformer Dress-Out, Overhead & Joining',
    fileName: '02-transformer-dressout-buswork-and-joining.md',
    markdown: v4_02,
  },
  {
    version: 'v4',
    folder: 'v4-substation',
    id: 'v4/03-loto-neta-energization',
    group: 'Electrical Safety, QA & Crews',
    code: 'VOL. 03',
    shortTitle: 'LOTO, ANSI/NETA QA & Energization',
    fileName: '03-loto-energization-and-commissioning-qa.md',
    markdown: v4_03,
  },
  {
    version: 'v4',
    folder: 'v4-substation',
    id: 'v4/04-crews-volt-tech',
    group: 'Electrical Safety, QA & Crews',
    code: 'VOL. 04',
    shortTitle: 'Substation Crews & HV Robot (VOLT-TECH)',
    fileName: '04-substation-crews-and-the-hv-specialist-robot.md',
    markdown: v4_04,
  },
  {
    version: 'v4',
    folder: 'v4-substation',
    id: 'v4/05-system-design-plan',
    group: 'System Design & Demo Plan',
    code: 'VOL. 05',
    shortTitle: '3-Robot Substation System Design & Plan',
    fileName: '05-system-design-and-demo-plan.md',
    markdown: v4_05,
  },
];

const V3_VOLUMES: MonographEntry[] = [
  {
    version: 'v3',
    folder: 'v3-framing',
    id: 'v3/00-index',
    group: 'Series III Overview',
    code: 'INDEX',
    shortTitle: 'Series III Index, Scope & Glossary',
    fileName: '00-index.md',
    markdown: v3_00,
  },
  {
    version: 'v3',
    folder: 'v3-framing',
    id: 'v3/01-wall-framing-erection',
    group: 'Field Framing & Crew Research',
    code: 'VOL. 01',
    shortTitle: 'Wall Framing Anatomy & Slab Tilt-Up',
    fileName: '01-wall-framing-anatomy-and-slab-erection.md',
    markdown: v3_01,
  },
  {
    version: 'v3',
    folder: 'v3-framing',
    id: 'v3/02-fastening-anchoring-qa',
    group: 'Field Framing & Crew Research',
    code: 'VOL. 02',
    shortTitle: 'Fastening, Slab Anchoring, Tie-In & QA',
    fileName: '02-fastening-anchoring-and-structural-qa.md',
    markdown: v3_02,
  },
  {
    version: 'v3',
    folder: 'v3-framing',
    id: 'v3/03-crew-collaboration',
    group: 'Field Framing & Crew Research',
    code: 'VOL. 03',
    shortTitle: 'Crew Collaboration & Coarse-Fine Mechanics',
    fileName: '03-crew-collaboration-and-coarse-fine-mechanics.md',
    markdown: v3_03,
  },
  {
    version: 'v3',
    folder: 'v3-framing',
    id: 'v3/04-system-design-plan',
    group: 'System Design & Demo Plan',
    code: 'VOL. 04',
    shortTitle: 'Dual-Robot Room Frame System Design & Plan',
    fileName: '04-system-design-and-demo-plan.md',
    markdown: v3_04,
  },
  {
    version: 'v3',
    folder: 'v3-framing',
    id: 'v3/05-room-frame-demo-findings',
    group: 'Experimental Cell Findings',
    code: 'VOL. 05',
    shortTitle: 'Room Frame Demo Findings & Scaling Limits',
    fileName: '05-dual-robot-room-frame-demo-findings.md',
    markdown: v3_05,
  },
];

const V2_VOLUMES: MonographEntry[] = [
  {
    version: 'v2',
    folder: 'v2-collective',
    id: 'v2/00-index',
    group: 'Series II Overview',
    code: 'INDEX',
    shortTitle: 'Series II Index, Pivot & Glossary',
    fileName: '00-index.md',
    markdown: v2_00,
  },
  {
    version: 'v2',
    folder: 'v2-collective',
    id: 'v2/01-construction',
    group: 'Industry Domain Research',
    code: 'VOL. 01',
    shortTitle: 'Real-World Construction & Job Sites',
    fileName: '01-construction-industry-and-job-sites.md',
    markdown: v2_01,
  },
  {
    version: 'v2',
    folder: 'v2-collective',
    id: 'v2/02-manufacturing-logistics',
    group: 'Industry Domain Research',
    code: 'VOL. 02',
    shortTitle: 'Factories, Steel Mills, Ports & Logistics',
    fileName: '02-manufacturing-ports-and-logistics.md',
    markdown: v2_02,
  },
  {
    version: 'v2',
    folder: 'v2-collective',
    id: 'v2/03-aerospace-newspace',
    group: 'Industry Domain Research',
    code: 'VOL. 03',
    shortTitle: 'Aerospace & NewSpace Construction',
    fileName: '03-aerospace-and-newspace-construction.md',
    markdown: v2_03,
  },
  {
    version: 'v2',
    folder: 'v2-collective',
    id: 'v2/04-alignment-synthesis',
    group: 'Synthesis & System Spec',
    code: 'VOL. 04',
    shortTitle: 'Cross-Domain Alignment & Pipeline',
    fileName: '04-cross-domain-alignment-and-collective-architecture.md',
    markdown: v2_04,
  },
  {
    version: 'v2',
    folder: 'v2-collective',
    id: 'v2/05-system-spec',
    group: 'Synthesis & System Spec',
    code: 'VOL. 05',
    shortTitle: 'System Design, Specs & 2026 3D Engine',
    fileName: '05-system-design-and-specifications.md',
    markdown: v2_05,
  },
  {
    version: 'v2',
    folder: 'v2-collective',
    id: 'v2/06-flatpack-demo',
    group: 'Experimental Cell Findings',
    code: 'VOL. 06',
    shortTitle: 'Bimanual 7-DOF Flat-Pack Cabinet Demo',
    fileName: '06-bimanual-flatpack-cabinet-demo.md',
    markdown: v2_06,
  },
];

const V1_VOLUMES: MonographEntry[] = [
  {
    version: 'v1',
    folder: 'v1-swarm',
    id: 'v1/00-index',
    group: 'Foundations & Benchmark',
    code: 'INDEX',
    shortTitle: 'v1 Master Index & Glossary',
    fileName: '00-index.md',
    markdown: v1_00,
  },
  {
    version: 'v1',
    folder: 'v1-swarm',
    id: 'v1/01-biology',
    group: 'Foundations & Benchmark',
    code: 'VOL. 01',
    shortTitle: 'Hive Intelligences & Building in Biology',
    fileName: '01-biology-hive-construction.md',
    markdown: v1_01,
  },
  {
    version: 'v1',
    folder: 'v1-swarm',
    id: 'v1/02-robotics',
    group: 'Foundations & Benchmark',
    code: 'VOL. 02',
    shortTitle: 'Swarm Robotics Collective Construction',
    fileName: '02-robotics-swarm-construction.md',
    markdown: v1_02,
  },
  {
    version: 'v1',
    folder: 'v1-swarm',
    id: 'v1/03-target',
    group: 'Foundations & Benchmark',
    code: 'VOL. 03',
    shortTitle: 'Target Object Trade Study: Lunar Vault',
    fileName: '03-target-object-benchmark.md',
    markdown: v1_03,
  },
  {
    version: 'v1',
    folder: 'v1-swarm',
    id: 'v1/04-algorithms',
    group: 'Foundations & Benchmark',
    code: 'VOL. 04',
    shortTitle: 'Construction Algorithms & Ablations',
    fileName: '04-construction-algorithms.md',
    markdown: v1_04,
  },
  {
    version: 'v1',
    folder: 'v1-swarm',
    id: 'v1/05-hardware',
    group: 'Hardware, UX, OSS & Architecture',
    code: 'VOL. 05',
    shortTitle: 'Climbing Rover Hardware & Tabletop MVP',
    fileName: '05-robot-hardware-mvp.md',
    markdown: v1_05,
  },
  {
    version: 'v1',
    folder: 'v1-swarm',
    id: 'v1/06-telemetry-ux',
    group: 'Hardware, UX, OSS & Architecture',
    code: 'VOL. 06',
    shortTitle: 'Explainable Telemetry & Three.js UX',
    fileName: '06-telemetry-and-threejs-ux.md',
    markdown: v1_06,
  },
  {
    version: 'v1',
    folder: 'v1-swarm',
    id: 'v1/07-oss-catalog',
    group: 'Hardware, UX, OSS & Architecture',
    code: 'VOL. 07',
    shortTitle: 'Verified OSS GitHub Repos & Resources',
    fileName: '07-oss-repos-and-resources.md',
    markdown: v1_07,
  },
  {
    version: 'v1',
    folder: 'v1-swarm',
    id: 'v1/08-architecture',
    group: 'Hardware, UX, OSS & Architecture',
    code: 'VOL. 08',
    shortTitle: 'v1.1 System Architecture',
    fileName: '08-system-architecture.md',
    markdown: v1_08,
  },
  {
    version: 'v1',
    folder: 'v1-swarm',
    id: 'v1/09-workpiece-rigs',
    group: 'Elevation Paradigms (Cranes & Rigs)',
    code: 'VOL. 09',
    shortTitle: 'Workpiece-Actuated Rigs: Rotary & Jack-Up',
    fileName: '09-workpiece-actuated-assembly.md',
    markdown: v1_09,
  },
  {
    version: 'v1',
    folder: 'v1-swarm',
    id: 'v1/10-cranes-hanging-rigs',
    group: 'Elevation Paradigms (Cranes & Rigs)',
    code: 'VOL. 10',
    shortTitle: 'Cranes, Hanging CDPRs & Mobile Cable Swarms',
    fileName: '10-cranes-and-hanging-rigs.md',
    markdown: v1_10,
  },
  {
    version: 'v1',
    folder: 'v1-swarm',
    id: 'v1/11-elevation-trade-study',
    group: 'Elevation Paradigms (Cranes & Rigs)',
    code: 'VOL. 11',
    shortTitle: 'Elevation Trade Study & v1.1 Blueprint',
    fileName: '11-elevation-trade-study-and-v2-1-architecture.md',
    markdown: v1_11,
  },
];

const ALL_VOLUMES: MonographEntry[] = [...V4_VOLUMES, ...V3_VOLUMES, ...V2_VOLUMES, ...V1_VOLUMES];

interface RenderedResult {
  html: string;
  diagrams: { id: string; code: string }[];
}

function renderMarkdown(rawMd: string): RenderedResult {
  const mathTokens: { key: string; tex: string; display: boolean }[] = [];
  const diagrams: { id: string; code: string }[] = [];
  const codeTokens: { key: string; raw: string }[] = [];

  let text = rawMd.replace(/```mermaid\s*\n([\s\S]*?)```/g, (_m, code: string) => {
    const id = `mermaid-diag-${diagrams.length}`;
    const key = `@@MERMAID_${diagrams.length}@@`;
    diagrams.push({ id, code: code.trim() });
    return `\n\n${key}\n\n`;
  });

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

  text = text.replace(/\$\$([\s\S]+?)\$\$/g, (_m, tex: string) => {
    const key = `@@MATHBLOCK_${mathTokens.length}@@`;
    mathTokens.push({ key, tex: tex.trim(), display: true });
    return `\n\n${key}\n\n`;
  });

  text = text.replace(/(?<!\\)\$(?!\s)([^$\n]+?)(?<!\s)(?<!\\)\$/g, (full, tex: string) => {
    const trimmed = tex.trim();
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

  for (const ct of codeTokens) {
    text = text.replace(ct.key, () => ct.raw);
  }

  let html = marked.parse(text, { gfm: true, breaks: false }) as string;

  for (let i = 0; i < diagrams.length; i++) {
    const key = `@@MERMAID_${i}@@`;
    const box = `<div class="mermaid-block" id="${diagrams[i].id}"></div>`;
    html = html.replace(`<p>${key}</p>`, () => box);
    html = html.replace(key, () => box);
  }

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
          primaryColor: '#fef3c7',
          primaryBorderColor: '#b45309',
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
          primaryColor: '#17253b',
          primaryBorderColor: '#f59e0b',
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
const elBtnV4 = document.getElementById('btn-series-v4')!;
const elBtnV3 = document.getElementById('btn-series-v3')!;
const elBtnV2 = document.getElementById('btn-series-v2')!;
const elBtnV1 = document.getElementById('btn-series-v1')!;
const elBtnJumpV4 = document.getElementById('btn-jump-v4')!;
const elArchiveBanner = document.getElementById('archive-banner')!;
const elTopbarTitle = document.getElementById('topbar-series-title')!;
const elSidebarLabel = document.getElementById('sidebar-series-label')!;
const elSidebarNoteText = document.getElementById('sidebar-note-text')!;
const elSidebarLinks = document.getElementById('sidebar-sim-links')!;
const elGithubDocs = document.getElementById('link-github-docs') as HTMLAnchorElement;

let currentVolumeId = 'v4/00-index';
let currentDiagrams: { id: string; code: string }[] = [];

function getVolumesForVersion(ver: SeriesVersion): MonographEntry[] {
  if (ver === 'v4') return V4_VOLUMES;
  if (ver === 'v3') return V3_VOLUMES;
  return ver === 'v2' ? V2_VOLUMES : V1_VOLUMES;
}

function resolveHashToVolume(): string {
  const hash = window.location.hash.replace(/^#/, '').trim();
  if (!hash) return 'v4/00-index';
  const exact = ALL_VOLUMES.find((v) => v.id === hash);
  if (exact) return exact.id;
  // Backward compatibility for old v1 hashes like #01-biology or #00-index
  const legacyV1 = V1_VOLUMES.find((v) => v.id === `v1/${hash}` || v.fileName === hash);
  if (legacyV1) return legacyV1.id;
  return 'v4/00-index';
}

function renderSidebar(activeVer: SeriesVersion): void {
  elVolList.innerHTML = '';
  const list = getVolumesForVersion(activeVer);
  const groups = Array.from(new Set(list.map((v) => v.group)));

  for (const g of groups) {
    const label = document.createElement('div');
    label.className = 'sidebar-group-title';
    label.textContent = g;
    elVolList.appendChild(label);

    for (const vol of list.filter((v) => v.group === g)) {
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = `vol-btn${vol.id === currentVolumeId ? ' active' : ''}`;
      btn.id = `nav-${vol.id.replace('/', '-')}`;
      btn.innerHTML = `
        <span class="vol-code">${vol.code}</span>
        <span class="vol-name">${vol.shortTitle}</span>
      `;
      btn.addEventListener('click', () => selectVolume(vol.id, true));
      elVolList.appendChild(btn);
    }
  }

  // Update version tabs and metadata chrome
  elBtnV4.classList.toggle('active', activeVer === 'v4');
  elBtnV4.setAttribute('aria-selected', String(activeVer === 'v4'));
  elBtnV3.classList.toggle('active', activeVer === 'v3');
  elBtnV3.setAttribute('aria-selected', String(activeVer === 'v3'));
  elBtnV2.classList.toggle('active', activeVer === 'v2');
  elBtnV2.setAttribute('aria-selected', String(activeVer === 'v2'));
  elBtnV1.classList.toggle('active', activeVer === 'v1');
  elBtnV1.setAttribute('aria-selected', String(activeVer === 'v1'));
  elArchiveBanner.hidden = activeVer !== 'v1';

  if (activeVer === 'v4') {
    elTopbarTitle.textContent = 'Series IV · HV Substation Monographs';
    elSidebarLabel.textContent = 'Series IV · v4 Substation';
    elSidebarNoteText.innerHTML =
      'Rendered directly from <code>docs/v4-substation/*.md</code> covering 13.8 kV→480Y/277 V power triplets, IEEE C57.93 dress-out, LOTO/NETA commissioning, and our 3-robot substation design.';
    elSidebarLinks.innerHTML = `<a href="./substation.html">3-Robot HV Substation Sim →</a><a href="./framing.html">Series III Room Frame Sim →</a>`;
    elGithubDocs.href = 'https://github.com/CorelliaLab/colonize/tree/main/docs/v4-substation';
  } else if (activeVer === 'v3') {
    elTopbarTitle.textContent = 'Series III · Coarse-Fine Framing Monographs';
    elSidebarLabel.textContent = 'Series III · v3 Framing';
    elSidebarNoteText.innerHTML =
      'Rendered directly from <code>docs/v3-framing/*.md</code> covering real-world wall framing, slab anchoring, crew teamwork, our dual-robot room frame architecture &amp; retrospective (Vol. 05).';
    elSidebarLinks.innerHTML = `<a href="./framing.html">Dual-Robot Room Frame Sim →</a><a href="./flatpack.html">Flat-Pack 7-DOF Cell Sim →</a>`;
    elGithubDocs.href = 'https://github.com/CorelliaLab/colonize/tree/main/docs/v3-framing';
  } else if (activeVer === 'v2') {
    elTopbarTitle.textContent = 'Series II · Collective & Flat-Pack Monographs';
    elSidebarLabel.textContent = 'Series II · v2 Collective';
    elSidebarNoteText.innerHTML =
      'Rendered directly from <code>docs/v2-collective/*.md</code> covering construction trades, ports/manufacturing, aerospace, system specs &amp; the Flat-Pack 7-DOF demo.';
    elSidebarLinks.innerHTML = `<a href="./flatpack.html">Flat-Pack 7-DOF Cell Sim →</a><a href="./collective.html">v2 Collective Site Sim →</a>`;
    elGithubDocs.href = 'https://github.com/CorelliaLab/colonize/tree/main/docs/v2-collective';
  } else {
    elTopbarTitle.textContent = 'Series I · Bio-Swarm Archive';
    elSidebarLabel.textContent = 'Series I · v1 Swarm Archive';
    elSidebarNoteText.innerHTML =
      'Archived research from <code>docs/v1-swarm/*.md</code> documenting biological stigmergy, TERMES climbers, cranes, and the Corbelled Lunar Vault.';
    elSidebarLinks.innerHTML = `<a href="./v1/vault.html">v1.1 Corbelled Vault Sim →</a><a href="./v1/voxel.html">v1.0 Underground Voxel Sim →</a>`;
    elGithubDocs.href = 'https://github.com/CorelliaLab/colonize/tree/main/docs/v1-swarm';
  }
}

function resolveMarkdownHref(href: string, activeVer: SeriesVersion): MonographEntry | undefined {
  const clean = href.split('#')[0];
  if (!clean.endsWith('.md')) return undefined;
  // Cross-series relative paths like ../v2-collective/06-bimanual-flatpack-cabinet-demo.md
  const crossMatch = ALL_VOLUMES.find((v) => clean.includes(`${v.folder}/${v.fileName}`));
  if (crossMatch) return crossMatch;
  // Same-series relative paths like 01-wall-framing-anatomy-and-slab-erection.md
  const activeList = getVolumesForVersion(activeVer);
  return activeList.find((v) => clean === v.fileName || clean.endsWith(`/${v.fileName}`));
}

function buildTocAndWireLinks(activeVer: SeriesVersion): void {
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

  elArticle.querySelectorAll<HTMLAnchorElement>('a[href]').forEach((link) => {
    const href = link.getAttribute('href') ?? '';
    if (href.startsWith('#v1/') || href.startsWith('#v2/') || href.startsWith('#v3/') || href.startsWith('#v4/')) {
      const targetId = href.slice(1);
      if (ALL_VOLUMES.some((v) => v.id === targetId)) {
        link.addEventListener('click', (e) => {
          e.preventDefault();
          selectVolume(targetId, true);
        });
      }
    } else if (href.includes('.md')) {
      const target = resolveMarkdownHref(href, activeVer);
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

function renderPager(activeVer: SeriesVersion): void {
  const list = getVolumesForVersion(activeVer);
  const idx = list.findIndex((v) => v.id === currentVolumeId);
  const prev = idx > 0 ? list[idx - 1] : null;
  const next = idx < list.length - 1 ? list[idx + 1] : null;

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
  const vol = ALL_VOLUMES.find((v) => v.id === id) ?? V4_VOLUMES[0];
  currentVolumeId = vol.id;

  if (pushHash && window.location.hash !== `#${vol.id}`) {
    history.replaceState(null, '', `#${vol.id}`);
  }

  const { html, diagrams } = renderMarkdown(vol.markdown);
  currentDiagrams = diagrams;
  elArticle.innerHTML = html;
  renderSidebar(vol.version);
  buildTocAndWireLinks(vol.version);
  renderPager(vol.version);
  window.scrollTo({ top: 0, behavior: 'auto' });
  void renderMermaidDiagrams(diagrams);
}

elBtnV4.addEventListener('click', () => selectVolume('v4/00-index', true));
elBtnV3.addEventListener('click', () => selectVolume('v3/00-index', true));
elBtnV2.addEventListener('click', () => selectVolume('v2/00-index', true));
elBtnV1.addEventListener('click', () => selectVolume('v1/00-index', true));
elBtnJumpV4.addEventListener('click', () => selectVolume('v4/00-index', true));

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
