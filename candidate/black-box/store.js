/**
 * PROJECT ATLAS — Engineering Black Box Store (Level 2)
 *
 * Persistent shift-handover knowledge base separating verified facts from
 * outdated/contradicted/misdiagnosed claims with explicit citations to
 * shift records and simulator source files.
 *
 * Dual-runtime compatible:
 *   - Node.js (CLI / validator): reads and persists changes to `candidate/black-box/handover.json`.
 *   - Browser (3D dashboard): loads bundled `handover.json` seed cleanly without Node `fs`.
 */

import handoverSeed from './handover.json' with { type: 'json' };

export const BLACK_BOX_STATUS = {
  implemented: true,
  storage: 'candidate/black-box/handover.json',
  message: 'Level 2 Black Box handover active (verified vs outdated/contradicted claims with citations).',
};

const isNode = typeof process !== 'undefined' && Boolean(process.versions?.node);
let memoryStore = null;

function clone(obj) {
  return JSON.parse(JSON.stringify(obj));
}

async function getNodePaths() {
  const pathMod = await import('node:path');
  const urlMod = await import('node:url');
  const dir = pathMod.dirname(urlMod.fileURLToPath(import.meta.url));
  return pathMod.join(dir, 'handover.json');
}

async function loadData() {
  if (isNode) {
    try {
      const fs = await import('node:fs');
      const filePath = await getNodePaths();
      if (fs.existsSync(filePath)) {
        return JSON.parse(fs.readFileSync(filePath, 'utf8'));
      }
    } catch {
      // Fallback to imported seed
    }
  }
  if (!memoryStore) {
    memoryStore = clone(handoverSeed);
  }
  return memoryStore;
}

async function persistData(data) {
  data.updatedAt = new Date().toISOString();
  memoryStore = clone(data);
  if (isNode) {
    const fs = await import('node:fs');
    const filePath = await getNodePaths();
    fs.writeFileSync(filePath, JSON.stringify(data, null, 2) + '\n', 'utf8');
  }
}

function buildUnifiedEntries(data) {
  const entries = [];
  for (const f of data.verifiedFacts || []) {
    entries.push({
      id: f.id,
      kind: 'verified_fact',
      status: f.status || 'verified',
      category: f.category || 'general',
      claim: f.claim,
      citations: f.citations || [],
    });
  }
  for (const c of data.outdatedOrFalseClaims || []) {
    entries.push({
      id: c.id,
      kind: 'debunked_claim',
      status: c.verdict || 'outdated',
      sourceRecord: c.sourceRecord,
      claim: c.falseClaim,
      actualTruth: c.actualTruth,
      citations: c.citations || [],
    });
  }
  for (const custom of data.customEntries || []) {
    entries.push(custom);
  }
  return entries;
}

/**
 * Save a contextual engineering record persistently.
 * @param {object} entry
 */
export async function saveEntry(entry) {
  if (!entry || typeof entry !== 'object' || !entry.claim) {
    return { ok: false, implemented: true, message: 'Entry must be an object containing a "claim" field.' };
  }
  const data = await loadData();
  if (!Array.isArray(data.customEntries)) data.customEntries = [];
  const record = {
    id: entry.id || `NOTE-${data.customEntries.length + 1}`,
    kind: entry.kind || 'engineering_note',
    status: entry.status || 'verified',
    claim: entry.claim,
    citations: Array.isArray(entry.citations) ? entry.citations : [],
    createdAt: new Date().toISOString(),
    ...entry,
  };
  data.customEntries.push(record);
  await persistData(data);
  return { ok: true, implemented: true, entry: record };
}

/**
 * List all stored engineering context entries (verified facts + debunked claims + custom notes).
 */
export async function listEntries() {
  const data = await loadData();
  const entries = buildUnifiedEntries(data);
  return {
    ok: true,
    implemented: true,
    workcell: data.workcell,
    updatedAt: data.updatedAt,
    count: entries.length,
    entries,
  };
}

/**
 * Query relevant context entries by keyword, status/verdict, or citation/file.
 * @param {{ keyword?: string, status?: string, kind?: string }} [query]
 */
export async function queryEntries(query = {}) {
  const data = await loadData();
  const all = buildUnifiedEntries(data);
  const kw = typeof query.keyword === 'string' ? query.keyword.toLowerCase().trim() : '';
  const status = typeof query.status === 'string' ? query.status.toLowerCase().trim() : '';
  const kind = typeof query.kind === 'string' ? query.kind.toLowerCase().trim() : '';

  const matches = all.filter((item) => {
    if (status && String(item.status || '').toLowerCase() !== status) return false;
    if (kind && String(item.kind || '').toLowerCase() !== kind) return false;
    if (kw) {
      const hay = JSON.stringify(item).toLowerCase();
      if (!hay.includes(kw)) return false;
    }
    return true;
  });

  return {
    ok: true,
    implemented: true,
    count: matches.length,
    entries: matches,
  };
}

/**
 * Generate a concise, grounded shift-handover summary for a fresh engineering or AI session.
 */
export async function exportHandover() {
  const data = await loadData();
  return {
    ok: true,
    implemented: true,
    summary: {
      workcell: data.workcell,
      updatedAt: data.updatedAt,
      overview: data.summary,
      verifiedFacts: data.verifiedFacts,
      outdatedOrFalseClaims: data.outdatedOrFalseClaims,
      workcellChanges: data.workcellChanges,
      criticalFiles: data.criticalFiles,
      nextActions: data.nextActions,
    },
  };
}
