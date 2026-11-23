-- RSF RBR Recovery Map — Schema v1
-- Requires SQLite >= 3.38 (STRICT tables, generated columns, FTS5).
-- Always enable PRAGMA foreign_keys = ON on every connection.
-- Incorporates proven lessons from NBA 2K14 (F1-F6, F8-F9) and ATS (Schema 2):
--   - Multi-binary artifact provenance with SHA-256 identity
--   - Single canonical INTEGER virtual addresses across all layers (+ stored hex)
--   - First-class cross-binary binary_hooks table for NGP/RSF patches into RBR
--   - Normalized link tables (no JSON link lists)
--   - Built-in self-documenting ontology + FTS5 knowledge search
--   - Rebuild-resilient claim_support / claim_dependencies
--   - Planner statistics (ANALYZE) run at the end of every build

PRAGMA foreign_keys = ON;
BEGIN IMMEDIATE;

CREATE TABLE metadata (
    key TEXT PRIMARY KEY,
    value TEXT NOT NULL
) STRICT;
INSERT INTO metadata(key, value) VALUES ('schema_version', '1');

-- Shipped binaries, archives, and reference artifacts.
CREATE TABLE artifacts (
    id TEXT PRIMARY KEY,
    kind TEXT NOT NULL CHECK (kind IN ('executable', 'dll', 'archive', 'sdk_header', 'other')),
    rel_path TEXT NOT NULL CHECK (length(trim(rel_path)) > 0),
    size_bytes INTEGER NOT NULL CHECK (size_bytes >= 0),
    sha256 TEXT NOT NULL CHECK (length(sha256) = 64 AND sha256 NOT GLOB '*[^0-9a-f]*'),
    arch TEXT,
    bits INTEGER CHECK (bits IS NULL OR bits IN (32, 64)),
    image_base INTEGER CHECK (image_base IS NULL OR image_base >= 0),
    pdb_name TEXT,
    role TEXT NOT NULL,
    notes TEXT NOT NULL DEFAULT ''
) STRICT;

CREATE TABLE analysis_revisions (
    id TEXT PRIMARY KEY,
    artifact_id TEXT NOT NULL REFERENCES artifacts(id),
    tool TEXT NOT NULL,
    tool_version TEXT NOT NULL,
    profile_digest TEXT,
    notes TEXT NOT NULL DEFAULT '',
    created_at TEXT NOT NULL DEFAULT (strftime('%Y-%m-%dT%H:%M:%fZ', 'now')),
    UNIQUE (id, artifact_id)
) STRICT;

CREATE TABLE evidence (
    id TEXT PRIMARY KEY,
    artifact_id TEXT NOT NULL REFERENCES artifacts(id),
    revision_id TEXT,
    origin TEXT NOT NULL CHECK (origin IN ('rea', 'static_probe', 'manual_analysis', 'sdk_header', 'rerbr_reference')),
    rea_evidence_id TEXT UNIQUE,
    operation TEXT NOT NULL,
    locator TEXT NOT NULL CHECK (length(trim(locator)) > 0),
    basis TEXT NOT NULL CHECK (basis IN ('observed', 'derived', 'inferred')),
    coverage TEXT NOT NULL,
    limitations TEXT NOT NULL DEFAULT '',
    created_at TEXT NOT NULL DEFAULT (strftime('%Y-%m-%dT%H:%M:%fZ', 'now')),
    FOREIGN KEY (revision_id, artifact_id) REFERENCES analysis_revisions(id, artifact_id)
) STRICT;
CREATE INDEX evidence_artifact_op ON evidence(artifact_id, operation);

-- Memory segments / PE sections per binary (exclusive end_va).
CREATE TABLE segments (
    artifact_id TEXT NOT NULL REFERENCES artifacts(id),
    revision_id TEXT NOT NULL,
    name TEXT NOT NULL,
    address_space TEXT NOT NULL DEFAULT 'ram',
    start_va INTEGER NOT NULL CHECK (start_va >= 0),
    end_va INTEGER NOT NULL CHECK (end_va > start_va),
    length_bytes INTEGER GENERATED ALWAYS AS (end_va - start_va) STORED,
    start_hex TEXT GENERATED ALWAYS AS (printf('0x%08x', start_va)) STORED,
    end_hex TEXT GENERATED ALWAYS AS (printf('0x%08x', end_va)) STORED,
    readable INTEGER NOT NULL CHECK (readable IN (0, 1)),
    writable INTEGER NOT NULL CHECK (writable IN (0, 1)),
    executable INTEGER NOT NULL CHECK (executable IN (0, 1)),
    initialized INTEGER NOT NULL CHECK (initialized IN (0, 1)),
    PRIMARY KEY (artifact_id, revision_id, address_space, start_va),
    FOREIGN KEY (revision_id, artifact_id) REFERENCES analysis_revisions(id, artifact_id)
) STRICT;

-- Curated subsystems (loaded from analysis/knowledge/subsystems.jsonl).
CREATE TABLE subsystems (
    id TEXT PRIMARY KEY,
    title TEXT NOT NULL,
    slice_order INTEGER NOT NULL CHECK (slice_order >= 0),
    rerbr_reference TEXT NOT NULL DEFAULT '',
    description TEXT NOT NULL
) STRICT;

-- Canonical per-binary procedure table (integer entry_va; negative sentinel disallowed).
-- External imports use synthetic address_space='external' with ordinal/slot in entry_va.
CREATE TABLE functions (
    artifact_id TEXT NOT NULL REFERENCES artifacts(id),
    revision_id TEXT NOT NULL,
    address_space TEXT NOT NULL DEFAULT 'ram' CHECK (address_space IN ('ram', 'external')),
    entry_va INTEGER NOT NULL CHECK (entry_va >= 0),
    entry_hex TEXT GENERATED ALWAYS AS (
        CASE WHEN address_space = 'ram' THEN printf('0x%08x', entry_va)
             ELSE printf('EXTERNAL:0x%x', entry_va) END
    ) STORED,
    end_va INTEGER CHECK (end_va IS NULL OR end_va > entry_va),
    size_bytes INTEGER CHECK (size_bytes IS NULL OR size_bytes >= 0),
    name TEXT NOT NULL,
    classification TEXT NOT NULL CHECK (classification IN ('local', 'thunk', 'external')),
    thunk_target_va INTEGER,
    subsystem_id TEXT REFERENCES subsystems(id),
    decompile_status TEXT NOT NULL DEFAULT 'not_attempted'
        CHECK (decompile_status IN ('not_attempted', 'ok', 'timeout', 'failed', 'external')),
    coverage_level TEXT NOT NULL DEFAULT 'L0'
        CHECK (coverage_level IN ('L0', 'L1', 'L2', 'L3', 'L4', 'G')),
    notes TEXT NOT NULL DEFAULT '',
    PRIMARY KEY (artifact_id, address_space, entry_va),
    FOREIGN KEY (revision_id, artifact_id) REFERENCES analysis_revisions(id, artifact_id)
) STRICT;
CREATE INDEX functions_art_va ON functions(artifact_id, entry_va) WHERE address_space = 'ram';
CREATE INDEX functions_name ON functions(artifact_id, name);
CREATE INDEX functions_subsystem ON functions(subsystem_id);

CREATE TABLE pe_imports (
    artifact_id TEXT NOT NULL REFERENCES artifacts(id),
    dll_name TEXT NOT NULL,
    symbol_name TEXT,
    ordinal INTEGER,
    is_delay_load INTEGER NOT NULL DEFAULT 0 CHECK (is_delay_load IN (0, 1)),
    ilt_rva INTEGER,
    iat_rva INTEGER NOT NULL CHECK (iat_rva >= 0),
    iat_va INTEGER NOT NULL CHECK (iat_va >= 0),
    iat_hex TEXT GENERATED ALWAYS AS (printf('0x%08x', iat_va)) STORED,
    evidence_id TEXT REFERENCES evidence(id),
    PRIMARY KEY (artifact_id, iat_rva)
) STRICT;
CREATE INDEX pe_imports_dll_sym ON pe_imports(dll_name, symbol_name);

CREATE TABLE pe_exports (
    artifact_id TEXT NOT NULL REFERENCES artifacts(id),
    ordinal INTEGER NOT NULL,
    symbol_name TEXT,
    va INTEGER CHECK (va IS NULL OR va >= 0),
    va_hex TEXT GENERATED ALWAYS AS (CASE WHEN va IS NULL THEN NULL ELSE printf('0x%08x', va) END) STORED,
    forwarder TEXT,
    evidence_id TEXT REFERENCES evidence(id),
    PRIMARY KEY (artifact_id, ordinal)
) STRICT;

CREATE TABLE strings (
    artifact_id TEXT NOT NULL REFERENCES artifacts(id),
    revision_id TEXT NOT NULL,
    va INTEGER NOT NULL CHECK (va >= 0),
    va_hex TEXT GENERATED ALWAYS AS (printf('0x%08x', va)) STORED,
    value TEXT NOT NULL,
    encoding TEXT NOT NULL DEFAULT 'US-ASCII',
    byte_length INTEGER CHECK (byte_length IS NULL OR byte_length >= 0),
    PRIMARY KEY (artifact_id, va),
    FOREIGN KEY (revision_id, artifact_id) REFERENCES analysis_revisions(id, artifact_id)
) STRICT;

-- Observed intra-binary call edges (direct / caller-callee records).
CREATE TABLE call_edges (
    artifact_id TEXT NOT NULL REFERENCES artifacts(id),
    caller_va INTEGER NOT NULL CHECK (caller_va >= 0),
    callee_va INTEGER NOT NULL CHECK (callee_va >= 0),
    edge_kind TEXT NOT NULL CHECK (edge_kind IN ('direct', 'indirect', 'external', 'tail', 'vtable')),
    evidence_id TEXT REFERENCES evidence(id),
    PRIMARY KEY (artifact_id, caller_va, callee_va, edge_kind)
) STRICT;
CREATE INDEX call_edges_callee ON call_edges(artifact_id, callee_va);

-- First-class cross-binary hooks, runtime patches, and EXE variant diffs.
-- Captures NGP.dll / rbr_rx.dll patching and calling into RichardBurnsRally_SSE.exe and HedgeHog3D.dll.
CREATE TABLE binary_hooks (
    id TEXT PRIMARY KEY,
    source_artifact_id TEXT NOT NULL REFERENCES artifacts(id),
    source_func_va INTEGER CHECK (source_func_va IS NULL OR source_func_va >= 0),
    source_site_va INTEGER CHECK (source_site_va IS NULL OR source_site_va >= 0),
    source_module_label TEXT NOT NULL DEFAULT '',
    target_artifact_id TEXT NOT NULL REFERENCES artifacts(id),
    target_va INTEGER CHECK (target_va IS NULL OR target_va >= 0),
    target_hex TEXT GENERATED ALWAYS AS (
        CASE WHEN target_va IS NULL THEN NULL ELSE printf('0x%08x', target_va) END
    ) STORED,
    target_func_va INTEGER CHECK (target_func_va IS NULL OR target_func_va >= 0),
    target_func_hex TEXT GENERATED ALWAYS AS (
        CASE WHEN target_func_va IS NULL THEN NULL ELSE printf('0x%08x', target_func_va) END
    ) STORED,
    handler_va INTEGER CHECK (handler_va IS NULL OR handler_va >= 0),
    handler_hex TEXT GENERATED ALWAYS AS (
        CASE WHEN handler_va IS NULL THEN NULL ELSE printf('0x%08x', handler_va) END
    ) STORED,
    patch_len INTEGER CHECK (patch_len IS NULL OR patch_len >= 0),
    hook_kind TEXT NOT NULL CHECK (hook_kind IN (
        'patch_site', 'exe_ref', 'inline_jmp', 'call_patch', 'vtable_swap',
        'data_patch', 'code_patch', 'api_detour', 'exe_variant_diff', 'unresolved_dynamic'
    )),
    status TEXT NOT NULL CHECK (status IN ('observed', 'inferred', 'verified')),
    summary TEXT NOT NULL DEFAULT '',
    evidence_id TEXT REFERENCES evidence(id)
) STRICT;
CREATE INDEX binary_hooks_target ON binary_hooks(target_artifact_id, target_va);
CREATE INDEX binary_hooks_target_func ON binary_hooks(target_artifact_id, target_func_va);
CREATE INDEX binary_hooks_source ON binary_hooks(source_artifact_id, source_func_va);
CREATE INDEX binary_hooks_handler ON binary_hooks(source_artifact_id, handler_va) WHERE handler_va IS NOT NULL;

-- Unpacked RSF asset census tables.
CREATE TABLE asset_formats (
    id TEXT PRIMARY KEY,
    extension TEXT NOT NULL,
    container TEXT NOT NULL CHECK (container IN ('loose', 'rbz_inner', 'both')),
    family TEXT NOT NULL,
    file_count INTEGER NOT NULL CHECK (file_count >= 0),
    total_bytes INTEGER NOT NULL CHECK (total_bytes >= 0),
    parse_status TEXT NOT NULL CHECK (parse_status IN (
        'inventoried', 'structurally_parsed', 'semantically_verified', 'unknown'
    )),
    subsystem_id TEXT REFERENCES subsystems(id),
    rerbr_status TEXT NOT NULL DEFAULT '',
    notes TEXT NOT NULL DEFAULT ''
) STRICT;

CREATE TABLE asset_samples (
    id TEXT PRIMARY KEY,
    format_id TEXT NOT NULL REFERENCES asset_formats(id),
    rel_path TEXT NOT NULL,
    size_bytes INTEGER NOT NULL CHECK (size_bytes >= 0),
    sha256 TEXT CHECK (sha256 IS NULL OR (length(sha256) = 64 AND sha256 NOT GLOB '*[^0-9a-f]*')),
    notes TEXT NOT NULL DEFAULT ''
) STRICT;

-- Curated semantic claims (source of truth: analysis/knowledge/claims.jsonl).
CREATE TABLE claims (
    id TEXT PRIMARY KEY,
    subsystem_id TEXT NOT NULL REFERENCES subsystems(id),
    status TEXT NOT NULL CHECK (status IN ('proposed', 'supported', 'contradicted', 'superseded')),
    statement TEXT NOT NULL,
    prediction TEXT NOT NULL DEFAULT '',
    rerbr_comparison TEXT NOT NULL DEFAULT '',
    limitations TEXT NOT NULL DEFAULT ''
) STRICT;

-- Normalized link table: claim -> binary/address subjects (F3).
CREATE TABLE claim_subjects (
    claim_id TEXT NOT NULL REFERENCES claims(id),
    artifact_id TEXT NOT NULL REFERENCES artifacts(id),
    va INTEGER CHECK (va IS NULL OR va >= 0),
    va_hex TEXT GENERATED ALWAYS AS (
        CASE WHEN va IS NULL THEN NULL ELSE printf('0x%08x', va) END
    ) STORED,
    role TEXT NOT NULL DEFAULT 'subject',
    PRIMARY KEY (claim_id, artifact_id, va, role)
) STRICT;
CREATE INDEX claim_subjects_art_va ON claim_subjects(artifact_id, va);

-- Rebuild-resilient claim provenance links (F8).
CREATE TABLE claim_support (
    claim_id TEXT NOT NULL REFERENCES claims(id),
    fact_kind TEXT NOT NULL CHECK (fact_kind IN (
        'function', 'pe_import', 'pe_export', 'binary_hook', 'evidence',
        'asset_format', 'string', 'file'
    )),
    fact_key TEXT NOT NULL,
    role TEXT NOT NULL CHECK (role IN ('supports', 'contradicts', 'context')),
    resolved INTEGER NOT NULL CHECK (resolved IN (0, 1)),
    resolved_detail TEXT NOT NULL DEFAULT '',
    PRIMARY KEY (claim_id, fact_kind, fact_key, role)
) STRICT;
CREATE INDEX claim_support_unresolved ON claim_support(resolved, claim_id);

-- Claim dependency graph (F9).
CREATE TABLE claim_dependencies (
    claim_id TEXT NOT NULL REFERENCES claims(id),
    depends_on_id TEXT NOT NULL REFERENCES claims(id),
    dep_kind TEXT NOT NULL CHECK (dep_kind IN ('assumes', 'refines', 'supersedes', 'contrasts')),
    CHECK (claim_id <> depends_on_id),
    PRIMARY KEY (claim_id, depends_on_id, dep_kind)
) STRICT;

-- Curated recovery gaps & risks (source of truth: analysis/knowledge/gaps.jsonl).
CREATE TABLE gaps (
    id TEXT PRIMARY KEY,
    status TEXT NOT NULL CHECK (status IN ('open', 'narrowed', 'closed', 'deferred')),
    impact TEXT NOT NULL CHECK (impact IN ('blocker', 'high', 'medium', 'low')),
    title TEXT NOT NULL,
    description TEXT NOT NULL,
    next_check TEXT NOT NULL,
    rerbr_notes TEXT NOT NULL DEFAULT ''
) STRICT;

CREATE TABLE gap_subsystems (
    gap_id TEXT NOT NULL REFERENCES gaps(id),
    subsystem_id TEXT NOT NULL REFERENCES subsystems(id),
    PRIMARY KEY (gap_id, subsystem_id)
) STRICT;
CREATE INDEX gap_subsystems_sub ON gap_subsystems(subsystem_id);

CREATE TABLE gap_artifacts (
    gap_id TEXT NOT NULL REFERENCES gaps(id),
    artifact_id TEXT NOT NULL REFERENCES artifacts(id),
    va INTEGER NOT NULL DEFAULT 0 CHECK (va >= 0),
    va_hex TEXT GENERATED ALWAYS AS (CASE WHEN va = 0 THEN NULL ELSE printf('0x%08x', va) END) STORED,
    PRIMARY KEY (gap_id, artifact_id, va)
) STRICT;

-- Built-in ontology tables (F4, F6) — import refuses undocumented tables or edge kinds.
CREATE TABLE ontology_tables (
    table_name TEXT PRIMARY KEY,
    layer TEXT NOT NULL CHECK (layer IN ('provenance', 'mechanical', 'cross_binary', 'assets', 'knowledge', 'ontology')),
    grain TEXT NOT NULL,
    primary_key_desc TEXT NOT NULL,
    meaning TEXT NOT NULL,
    caveats TEXT NOT NULL DEFAULT ''
) STRICT;

CREATE TABLE ontology_edge_kinds (
    table_name TEXT NOT NULL,
    edge_kind TEXT NOT NULL,
    source_desc TEXT NOT NULL,
    target_desc TEXT NOT NULL,
    meaning TEXT NOT NULL,
    row_count INTEGER NOT NULL DEFAULT 0 CHECK (row_count >= 0),
    PRIMARY KEY (table_name, edge_kind)
) STRICT;

-- Full-text search over curated knowledge, hooks, and asset formats (F5).
CREATE VIRTUAL TABLE knowledge_fts USING fts5(
    entity_type,
    entity_id,
    title,
    body
);

-- Convenience views for common Stage 1 / Stage 2 queries.
CREATE VIEW v_unresolved_claim_support AS
SELECT claim_id, fact_kind, fact_key, role, resolved_detail
FROM claim_support
WHERE resolved = 0;

CREATE VIEW v_ngp_patched_rbr_functions AS
SELECT
    bh.target_artifact_id,
    bh.target_func_va,
    bh.target_func_hex,
    f.name AS target_func_name,
    f.size_bytes AS target_func_size,
    COUNT(*) AS hook_site_count,
    GROUP_CONCAT(DISTINCT NULLIF(bh.source_module_label, '')) AS ngp_modules
FROM binary_hooks bh
LEFT JOIN functions f
    ON f.artifact_id = bh.target_artifact_id
   AND f.address_space = 'ram'
   AND f.entry_va = bh.target_func_va
WHERE bh.source_artifact_id = 'ngp_dll'
  AND bh.hook_kind IN ('patch_site', 'exe_ref', 'call_patch', 'inline_jmp', 'vtable_swap', 'data_patch', 'code_patch')
  AND bh.target_func_va IS NOT NULL
GROUP BY bh.target_artifact_id, bh.target_func_va, bh.target_func_hex, f.name, f.size_bytes
ORDER BY hook_site_count DESC;

COMMIT;
