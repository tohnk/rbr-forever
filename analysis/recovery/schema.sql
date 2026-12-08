-- RSF RBR Recovery Map — Schema v2
-- Requires SQLite >= 3.38 (STRICT tables, generated columns, FTS5).
-- Always enable PRAGMA foreign_keys = ON on every connection.
-- Incorporates proven lessons from NBA 2K14 (F1-F6, F8-F9) and ATS (Schema 2):
--   - Multi-binary artifact provenance with SHA-256 identity
--   - Single canonical INTEGER virtual addresses across all layers (+ stored hex)
--   - First-class cross-binary binary_hooks table for NGP/RSF patches into RBR
--   - Full Ghidra 12.2 headless call graph, direct PE MSVC RTTI/vtable/ctor map,
--     and non-destructive function_triage layer (Schema v2, zero row deletion)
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
INSERT INTO metadata(key, value) VALUES ('schema_version', '2');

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
    origin TEXT NOT NULL CHECK (origin IN ('rea', 'ghidra_headless', 'static_probe', 'manual_analysis', 'sdk_header', 'rerbr_reference')),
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

-- Exact non-overlapping function body intervals [start_va, end_va) -> entry_va.
-- Uses exact Ghidra AddressRange lists when exported, otherwise clamped pre-int3 ranges.
CREATE TABLE function_ranges (
    artifact_id TEXT NOT NULL REFERENCES artifacts(id),
    start_va INTEGER NOT NULL CHECK (start_va >= 0),
    end_va INTEGER NOT NULL CHECK (end_va > start_va),
    entry_va INTEGER NOT NULL CHECK (entry_va >= 0),
    PRIMARY KEY (artifact_id, start_va)
) STRICT;
CREATE INDEX function_ranges_entry ON function_ranges(artifact_id, entry_va);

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

-- Observed intra-binary call edges (REA + full Ghidra 12.2 headless CFG + RTTI ctor->vtable).
CREATE TABLE call_edges (
    artifact_id TEXT NOT NULL REFERENCES artifacts(id),
    caller_va INTEGER NOT NULL CHECK (caller_va >= 0),
    callee_space TEXT NOT NULL DEFAULT 'ram' CHECK (callee_space IN ('ram', 'external')),
    callee_va INTEGER NOT NULL CHECK (callee_va >= 0),
    callee_name TEXT NOT NULL DEFAULT '',
    callee_ns TEXT NOT NULL DEFAULT '',
    edge_kind TEXT NOT NULL CHECK (edge_kind IN ('direct', 'indirect', 'external', 'tail', 'vtable', 'fnptr', 'iat')),
    evidence_id TEXT REFERENCES evidence(id),
    PRIMARY KEY (artifact_id, caller_va, callee_space, callee_va, edge_kind)
) STRICT;
CREATE INDEX call_edges_callee ON call_edges(artifact_id, callee_space, callee_va);

-- Contiguous statically-linked third-party library bands detected in .text (d3dx9, zlib, Lua, Boost, CRT).
CREATE TABLE static_lib_bands (
    artifact_id TEXT NOT NULL REFERENCES artifacts(id),
    start_va INTEGER NOT NULL CHECK (start_va >= 0),
    end_va INTEGER NOT NULL CHECK (end_va > start_va),
    start_hex TEXT GENERATED ALWAYS AS (printf('0x%08x', start_va)) STORED,
    end_hex TEXT GENERATED ALWAYS AS (printf('0x%08x', end_va)) STORED,
    size_bytes INTEGER GENERATED ALWAYS AS (end_va - start_va) STORED,
    lib_label TEXT NOT NULL,
    PRIMARY KEY (artifact_id, start_va)
) STRICT;

-- Direct PE .rdata MSVC RTTI classes & vtable descriptors (plus x64 Ghidra vftables).
CREATE TABLE rtti_classes (
    artifact_id TEXT NOT NULL REFERENCES artifacts(id),
    vtable_va INTEGER NOT NULL CHECK (vtable_va >= 0),
    vtable_hex TEXT GENERATED ALWAYS AS (printf('0x%08x', vtable_va)) STORED,
    col_va INTEGER NOT NULL DEFAULT 0 CHECK (col_va >= 0),
    vtable_offset INTEGER NOT NULL DEFAULT 0 CHECK (vtable_offset >= 0),
    demangled_name TEXT NOT NULL,
    raw_mangled TEXT NOT NULL,
    domain TEXT NOT NULL,
    bases_json TEXT NOT NULL DEFAULT '[]',
    slot_count INTEGER NOT NULL CHECK (slot_count >= 0),
    ctor_count INTEGER NOT NULL CHECK (ctor_count >= 0),
    covered_fns INTEGER NOT NULL CHECK (covered_fns >= 0),
    total_own_bytes INTEGER NOT NULL CHECK (total_own_bytes >= 0),
    evidence_id TEXT REFERENCES evidence(id),
    PRIMARY KEY (artifact_id, vtable_va)
) STRICT;
CREATE INDEX rtti_classes_domain ON rtti_classes(artifact_id, domain);

-- Individual virtual method slots recovered from PE .rdata vtables.
CREATE TABLE vtable_slots (
    artifact_id TEXT NOT NULL REFERENCES artifacts(id),
    class_name TEXT NOT NULL,
    vtable_va INTEGER NOT NULL CHECK (vtable_va >= 0),
    slot_idx INTEGER NOT NULL CHECK (slot_idx >= 0),
    func_va INTEGER NOT NULL CHECK (func_va >= 0),
    evidence_id TEXT REFERENCES evidence(id),
    PRIMARY KEY (artifact_id, vtable_va, slot_idx)
) STRICT;
CREATE INDEX vtable_slots_func ON vtable_slots(artifact_id, func_va);

-- Constructors/destructors referencing a class vtable pointer in .text.
CREATE TABLE class_ctors (
    artifact_id TEXT NOT NULL REFERENCES artifacts(id),
    class_name TEXT NOT NULL,
    vtable_va INTEGER NOT NULL CHECK (vtable_va >= 0),
    func_va INTEGER NOT NULL CHECK (func_va >= 0),
    evidence_id TEXT REFERENCES evidence(id),
    PRIMARY KEY (artifact_id, vtable_va, func_va)
) STRICT;
CREATE INDEX class_ctors_func ON class_ctors(artifact_id, func_va);

-- Function -> string literal xrefs exported by Ghidra 12.2 headless analysis.
CREATE TABLE func_strings (
    artifact_id TEXT NOT NULL REFERENCES artifacts(id),
    func_va INTEGER NOT NULL CHECK (func_va >= 0),
    str_va INTEGER NOT NULL CHECK (str_va >= 0),
    value TEXT NOT NULL,
    evidence_id TEXT REFERENCES evidence(id),
    PRIMARY KEY (artifact_id, func_va, str_va)
) STRICT;
CREATE INDEX func_strings_func ON func_strings(artifact_id, func_va);

-- Function -> imported DLL API calls (resolved directly and through import thunks).
CREATE TABLE func_imports (
    artifact_id TEXT NOT NULL REFERENCES artifacts(id),
    func_va INTEGER NOT NULL CHECK (func_va >= 0),
    dll_name TEXT NOT NULL,
    api_name TEXT NOT NULL,
    evidence_id TEXT REFERENCES evidence(id),
    PRIMARY KEY (artifact_id, func_va, dll_name, api_name)
) STRICT;
CREATE INDEX func_imports_func ON func_imports(artifact_id, func_va);

-- Non-destructive coverage triage overlay (1:1 with Ghidra RAM functions; zero raw rows deleted).
-- Strictly one-way: depends ONLY on binary/Ghidra/PE facts and curated binary symbols.jsonl
-- (never reads out/codeql/ours.sqlite).
CREATE TABLE function_triage (
    artifact_id TEXT NOT NULL REFERENCES artifacts(id),
    entry_va INTEGER NOT NULL CHECK (entry_va >= 0),
    entry_hex TEXT GENERATED ALWAYS AS (printf('0x%08x', entry_va)) STORED,
    ghidra_name TEXT NOT NULL,
    ghidra_ns TEXT NOT NULL DEFAULT '',
    ghidra_source TEXT NOT NULL DEFAULT 'DEFAULT',
    is_thunk INTEGER NOT NULL DEFAULT 0 CHECK (is_thunk IN (0, 1)),
    is_eh INTEGER NOT NULL DEFAULT 0 CHECK (is_eh IN (0, 1)),
    body_bytes INTEGER NOT NULL DEFAULT 0 CHECK (body_bytes >= 0),
    body_ranges INTEGER NOT NULL DEFAULT 0 CHECK (body_ranges >= 0),
    insn_count INTEGER NOT NULL DEFAULT 0 CHECK (insn_count >= 0),
    indirect_calls INTEGER NOT NULL DEFAULT 0 CHECK (indirect_calls >= 0),
    in_deg INTEGER NOT NULL DEFAULT 0 CHECK (in_deg >= 0),
    out_deg INTEGER NOT NULL DEFAULT 0 CHECK (out_deg >= 0),
    rtti_class TEXT NOT NULL DEFAULT '',
    rtti_role TEXT NOT NULL DEFAULT '',
    rtti_domain TEXT NOT NULL DEFAULT '',
    string_derived_name TEXT NOT NULL DEFAULT '',
    display_name TEXT NOT NULL,
    inferred_subsystem TEXT REFERENCES subsystems(id),
    is_ngp_patched INTEGER NOT NULL DEFAULT 0 CHECK (is_ngp_patched IN (0, 1)),
    ngp_patch_sites INTEGER NOT NULL DEFAULT 0 CHECK (ngp_patch_sites >= 0),
    ngp_patch_modules TEXT NOT NULL DEFAULT '',
    ngp_bypass_status TEXT NOT NULL DEFAULT '',
    is_hook_handler INTEGER NOT NULL DEFAULT 0 CHECK (is_hook_handler IN (0, 1)),
    ep_direct_reachable INTEGER NOT NULL DEFAULT 0 CHECK (ep_direct_reachable IN (0, 1)),
    ep_vtable_reachable INTEGER NOT NULL DEFAULT 0 CHECK (ep_vtable_reachable IN (0, 1)),
    duplicate_of TEXT NOT NULL DEFAULT '',
    triage_bucket TEXT NOT NULL CHECK (triage_bucket IN (
        'in_scope_game', 'unclassified_app', 'third_party_lib', 'compiler_eh_thunk',
        'trivial_or_signal_glue', 'ui_menu_widget', 'plugin_infra_or_patcher',
        'cross_binary_duplicate', 'platform_hal', 'replaced_by_ngp', 'out_of_scope'
    )),
    triage_reason TEXT NOT NULL,
    island_id INTEGER,
    PRIMARY KEY (artifact_id, entry_va)
) STRICT;
CREATE INDEX function_triage_bucket ON function_triage(artifact_id, triage_bucket);
CREATE INDEX function_triage_sub ON function_triage(inferred_subsystem);
CREATE INDEX function_triage_rtti ON function_triage(artifact_id, rtti_class);

-- Connected call-graph components ("islands") over active engine & unclassified procedures.
CREATE TABLE call_islands (
    artifact_id TEXT NOT NULL REFERENCES artifacts(id),
    island_id INTEGER NOT NULL CHECK (island_id >= 1),
    fn_count INTEGER NOT NULL CHECK (fn_count >= 0),
    total_bytes INTEGER NOT NULL CHECK (total_bytes >= 0),
    l34_count INTEGER NOT NULL CHECK (l34_count >= 0),
    ngp_patched_count INTEGER NOT NULL CHECK (ngp_patched_count >= 0),
    dominant_bucket TEXT NOT NULL,
    top_classes TEXT NOT NULL DEFAULT '',
    top_subsystems TEXT NOT NULL DEFAULT '',
    top_strings TEXT NOT NULL DEFAULT '',
    PRIMARY KEY (artifact_id, island_id)
) STRICT;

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
-- Uses va=0 sentinel for artifact-wide claims (va_hex is NULL when va=0), matching gap_artifacts.
CREATE TABLE claim_subjects (
    claim_id TEXT NOT NULL REFERENCES claims(id),
    artifact_id TEXT NOT NULL REFERENCES artifacts(id),
    va INTEGER NOT NULL DEFAULT 0 CHECK (va >= 0),
    va_hex TEXT GENERATED ALWAYS AS (
        CASE WHEN va = 0 THEN NULL ELSE printf('0x%08x', va) END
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

-- Curated semantic dispositions for uncovered binary procedures/clusters
-- (source of truth: analysis/knowledge/triage_dispositions.jsonl).
-- Strictly one-way: depends ONLY on shipped binaries/assets and verified manual RE.
CREATE TABLE triage_dispositions (
    artifact_id TEXT NOT NULL REFERENCES artifacts(id),
    entry_va INTEGER NOT NULL CHECK (entry_va >= 0),
    entry_hex TEXT GENERATED ALWAYS AS (printf('0x%08x', entry_va)) STORED,
    verdict TEXT NOT NULL CHECK (verdict IN (
        'ported_unlogged', 'plumbing_irrelevant', 'missing_consequential', 'out_of_scope'
    )),
    cluster_ref TEXT NOT NULL DEFAULT '',
    subsystem_id TEXT REFERENCES subsystems(id),
    rationale TEXT NOT NULL CHECK (length(trim(rationale)) > 0),
    evidence_ref TEXT NOT NULL DEFAULT '',
    PRIMARY KEY (artifact_id, entry_va)
) STRICT;
CREATE INDEX triage_dispositions_verdict ON triage_dispositions(verdict, artifact_id);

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

-- Schema v2 non-destructive coverage & gap triage views.
CREATE VIEW v_core_engine_summary AS
SELECT
    ft.artifact_id,
    COUNT(*) AS core_fns,
    ROUND(SUM(ft.body_bytes) / 1024.0, 1) AS core_kb,
    SUM(CASE WHEN ft.body_bytes > 128 THEN 1 ELSE 0 END) AS substantive_fns_gt128,
    ROUND(SUM(CASE WHEN ft.body_bytes > 128 THEN ft.body_bytes ELSE 0 END) / 1024.0, 1) AS substantive_kb,
    SUM(CASE WHEN f.coverage_level IN ('L3', 'L4') THEN 1 ELSE 0 END) AS l34_fns,
    ROUND(SUM(CASE WHEN f.coverage_level IN ('L3', 'L4') THEN ft.body_bytes ELSE 0 END) / 1024.0, 1) AS l34_kb,
    ROUND(
        100.0 * SUM(CASE WHEN f.coverage_level IN ('L3', 'L4') THEN ft.body_bytes ELSE 0 END)
        / MAX(SUM(ft.body_bytes), 1),
        1
    ) AS l34_pct_kb
FROM function_triage ft
LEFT JOIN functions f
    ON f.artifact_id = ft.artifact_id
   AND f.address_space = 'ram'
   AND f.entry_va = ft.entry_va
WHERE ft.triage_bucket = 'in_scope_game'
GROUP BY ft.artifact_id;

CREATE VIEW v_subsystem_coverage AS
SELECT
    COALESCE(ft.inferred_subsystem, '(unassigned)') AS subsystem_id,
    COUNT(*) AS core_fns,
    ROUND(SUM(ft.body_bytes) / 1024.0, 1) AS core_kb,
    SUM(CASE WHEN ft.body_bytes > 128 THEN 1 ELSE 0 END) AS substantive_fns,
    SUM(CASE WHEN f.coverage_level IN ('L3', 'L4') THEN 1 ELSE 0 END) AS l34_fns,
    ROUND(SUM(CASE WHEN f.coverage_level IN ('L3', 'L4') THEN ft.body_bytes ELSE 0 END) / 1024.0, 1) AS l34_kb,
    ROUND(
        100.0 * SUM(CASE WHEN f.coverage_level IN ('L3', 'L4') THEN ft.body_bytes ELSE 0 END)
        / MAX(SUM(ft.body_bytes), 1),
        1
    ) AS l34_pct_kb
FROM function_triage ft
LEFT JOIN functions f
    ON f.artifact_id = ft.artifact_id
   AND f.address_space = 'ram'
   AND f.entry_va = ft.entry_va
WHERE ft.triage_bucket = 'in_scope_game'
GROUP BY COALESCE(ft.inferred_subsystem, '(unassigned)')
ORDER BY core_kb DESC;

-- Effective semantic verdict for every in_scope_game and unclassified_app procedure.
-- Mutually exclusive partition: ported_verified | ported_unlogged | missing_consequential
-- | plumbing_irrelevant | out_of_scope | undecided.
CREATE VIEW v_function_effective_verdict AS
SELECT
    ft.artifact_id,
    ft.entry_va,
    ft.entry_hex,
    ft.body_bytes,
    ft.triage_bucket,
    ft.triage_reason,
    ft.display_name,
    ft.rtti_class,
    ft.rtti_role,
    ft.island_id,
    COALESCE(
        td.subsystem_id,
        ft.inferred_subsystem,
        CASE WHEN ft.triage_bucket = 'unclassified_app' THEN '(unclassified_app)' ELSE '(unassigned)' END
    ) AS effective_subsystem,
    CASE
        WHEN f.coverage_level IN ('L3', 'L4') THEN 'ported_verified'
        WHEN td.verdict IS NOT NULL THEN td.verdict
        ELSE 'undecided'
    END AS effective_verdict,
    COALESCE(td.cluster_ref, '') AS cluster_ref,
    COALESCE(td.rationale, '') AS rationale,
    COALESCE(td.evidence_ref, '') AS evidence_ref
FROM function_triage ft
LEFT JOIN functions f
    ON f.artifact_id = ft.artifact_id
   AND f.address_space = 'ram'
   AND f.entry_va = ft.entry_va
LEFT JOIN triage_dispositions td
    ON td.artifact_id = ft.artifact_id
   AND td.entry_va = ft.entry_va
WHERE ft.triage_bucket IN ('in_scope_game', 'unclassified_app');

CREATE VIEW v_l34_frontier AS
SELECT
    ft2.artifact_id,
    ft2.entry_hex,
    ft2.body_bytes,
    COALESCE(ft2.inferred_subsystem, '(unassigned)') AS inferred_subsystem,
    COALESCE(ft2.inferred_subsystem, '(unassigned)') AS effective_subsystem,
    ft2.display_name,
    COUNT(DISTINCT ce.caller_va) AS called_by_l34_count,
    GROUP_CONCAT(DISTINCT ft1.display_name) AS calling_l34_fns,
    ft2.is_ngp_patched,
    (SELECT GROUP_CONCAT(value, ' | ') FROM (
        SELECT value FROM func_strings fs
        WHERE fs.artifact_id = ft2.artifact_id AND fs.func_va = ft2.entry_va
        ORDER BY fs.str_va LIMIT 2
    )) AS sample_strings
FROM call_edges ce
JOIN function_triage ft1
    ON ft1.artifact_id = ce.artifact_id AND ft1.entry_va = ce.caller_va
JOIN functions f1
    ON f1.artifact_id = ce.artifact_id AND f1.address_space = 'ram' AND f1.entry_va = ce.caller_va
JOIN function_triage ft2
    ON ft2.artifact_id = ce.artifact_id AND ft2.entry_va = ce.callee_va
LEFT JOIN functions f2
    ON f2.artifact_id = ce.artifact_id AND f2.address_space = 'ram' AND f2.entry_va = ce.callee_va
LEFT JOIN triage_dispositions td2
    ON td2.artifact_id = ft2.artifact_id AND td2.entry_va = ft2.entry_va
WHERE ce.callee_space = 'ram'
  AND ce.edge_kind IN ('direct', 'tail', 'vtable', 'fnptr')
  AND f1.coverage_level IN ('L3', 'L4')
  AND COALESCE(f2.coverage_level, 'L0') NOT IN ('L3', 'L4')
  AND td2.entry_va IS NULL
  AND ft2.triage_bucket = 'in_scope_game'
  AND ft2.body_bytes > 128
GROUP BY ft2.artifact_id, ft2.entry_va
ORDER BY called_by_l34_count DESC, ft2.body_bytes DESC;

CREATE VIEW v_unmapped_ngp_targets AS
SELECT
    ft.artifact_id,
    ft.entry_hex,
    ft.body_bytes,
    ft.ngp_patch_sites,
    ft.ngp_patch_modules,
    ft.ngp_bypass_status,
    ft.triage_bucket,
    COALESCE(
        ft.inferred_subsystem,
        CASE WHEN ft.triage_bucket = 'unclassified_app' THEN '(unclassified_app)' ELSE '(unassigned)' END
    ) AS effective_subsystem,
    ft.rtti_domain,
    ft.display_name,
    ft.in_deg,
    ft.out_deg,
    (SELECT GROUP_CONCAT(value, ' | ') FROM (
        SELECT value FROM func_strings fs
        WHERE fs.artifact_id = ft.artifact_id AND fs.func_va = ft.entry_va
        ORDER BY fs.str_va LIMIT 3
    )) AS sample_strings
FROM function_triage ft
LEFT JOIN functions f
    ON f.artifact_id = ft.artifact_id
   AND f.address_space = 'ram'
   AND f.entry_va = ft.entry_va
LEFT JOIN triage_dispositions td
    ON td.artifact_id = ft.artifact_id
   AND td.entry_va = ft.entry_va
WHERE ft.triage_bucket IN ('in_scope_game', 'unclassified_app')
  AND ft.is_ngp_patched = 1
  AND COALESCE(f.coverage_level, 'L0') NOT IN ('L3', 'L4')
  AND td.entry_va IS NULL
ORDER BY ft.body_bytes DESC;

CREATE VIEW v_uncovered_rtti_classes AS
WITH rtti_meta AS (
    SELECT
        rc.artifact_id,
        rc.demangled_name,
        printf(
            '0x%08x',
            COALESCE(MIN(CASE WHEN rc.vtable_offset = 0 THEN rc.vtable_va END), MIN(rc.vtable_va))
        ) AS vtable_hex,
        MIN(rc.domain) AS domain,
        SUM(rc.slot_count) AS slot_count,
        CASE
            WHEN EXISTS (
                SELECT 1 FROM class_ctors cc
                WHERE cc.artifact_id = rc.artifact_id
                  AND cc.class_name = rc.demangled_name
            ) THEN (
                SELECT COUNT(DISTINCT cc.func_va)
                FROM class_ctors cc
                WHERE cc.artifact_id = rc.artifact_id
                  AND cc.class_name = rc.demangled_name
            )
            ELSE MAX(rc.ctor_count)
        END AS ctor_count,
        COALESCE(MAX(CASE WHEN rc.vtable_offset = 0 THEN rc.bases_json END), MAX(rc.bases_json)) AS bases_json
    FROM rtti_classes rc
    GROUP BY rc.artifact_id, rc.demangled_name
)
SELECT
    v.artifact_id,
    COALESCE(rm.domain, 'app_other') AS domain,
    v.rtti_class AS demangled_name,
    COALESCE(rm.vtable_hex, '-') AS vtable_hex,
    COALESCE(rm.slot_count, 0) AS slot_count,
    COALESCE(rm.ctor_count, 0) AS ctor_count,
    COUNT(*) AS undec_fns,
    ROUND(SUM(v.body_bytes) / 1024.0, 2) AS undec_kb,
    ROUND(SUM(v.body_bytes) / 1024.0, 2) AS own_kb,
    CASE
        WHEN COUNT(DISTINCT v.effective_subsystem) = 1 THEN MIN(v.effective_subsystem)
        ELSE '(mixed)'
    END AS effective_subsystem,
    COALESCE(rm.bases_json, '[]') AS bases_json
FROM v_function_effective_verdict v
LEFT JOIN rtti_meta rm
    ON rm.artifact_id = v.artifact_id
   AND rm.demangled_name = v.rtti_class
WHERE v.rtti_class <> ''
  AND v.effective_verdict = 'undecided'
  AND NOT EXISTS (
      SELECT 1
      FROM v_function_effective_verdict v2
      WHERE v2.artifact_id = v.artifact_id
        AND v2.rtti_class = v.rtti_class
        AND v2.effective_verdict IN ('ported_verified', 'ported_unlogged')
  )
GROUP BY v.artifact_id, v.rtti_class
ORDER BY SUM(v.body_bytes) DESC, v.rtti_class;

CREATE VIEW v_ngp_core_uncovered AS
SELECT
    ft.entry_hex,
    ft.body_bytes,
    COALESCE(ft.inferred_subsystem, '(unassigned)') AS effective_subsystem,
    ft.in_deg,
    ft.out_deg,
    ft.is_hook_handler,
    ft.display_name,
    (SELECT GROUP_CONCAT(value, ' | ') FROM (
        SELECT value FROM func_strings fs
        WHERE fs.artifact_id = ft.artifact_id AND fs.func_va = ft.entry_va
        ORDER BY fs.str_va LIMIT 3
    )) AS sample_strings
FROM function_triage ft
LEFT JOIN functions f
    ON f.artifact_id = ft.artifact_id
   AND f.address_space = 'ram'
   AND f.entry_va = ft.entry_va
LEFT JOIN triage_dispositions td
    ON td.artifact_id = ft.artifact_id
   AND td.entry_va = ft.entry_va
WHERE ft.artifact_id = 'ngp_dll'
  AND ft.triage_bucket = 'in_scope_game'
  AND COALESCE(f.coverage_level, 'L0') NOT IN ('L3', 'L4')
  AND td.entry_va IS NULL
ORDER BY ft.body_bytes DESC;

CREATE VIEW v_gray_zone_audit AS
SELECT
    ft.artifact_id,
    ft.entry_hex,
    ft.body_bytes,
    COALESCE(ft.inferred_subsystem, '(unclassified_app)') AS effective_subsystem,
    ft.in_deg,
    ft.out_deg,
    ft.island_id,
    ft.display_name,
    (SELECT GROUP_CONCAT(value, ' | ') FROM (
        SELECT value FROM func_strings fs
        WHERE fs.artifact_id = ft.artifact_id AND fs.func_va = ft.entry_va
        ORDER BY fs.str_va LIMIT 3
    )) AS sample_strings
FROM function_triage ft
LEFT JOIN functions f
    ON f.artifact_id = ft.artifact_id
   AND f.address_space = 'ram'
   AND f.entry_va = ft.entry_va
LEFT JOIN triage_dispositions td
    ON td.artifact_id = ft.artifact_id
   AND td.entry_va = ft.entry_va
WHERE ft.triage_bucket = 'unclassified_app'
  AND COALESCE(f.coverage_level, 'L0') NOT IN ('L3', 'L4')
  AND td.entry_va IS NULL
ORDER BY ft.body_bytes DESC;

CREATE VIEW v_consequential_coverage AS
SELECT
    artifact_id,
    triage_bucket,
    COUNT(*) AS total_fns,
    ROUND(SUM(body_bytes) / 1024.0, 1) AS total_kb,
    SUM(CASE WHEN effective_verdict = 'ported_verified' THEN 1 ELSE 0 END) AS ported_verified_fns,
    ROUND(SUM(CASE WHEN effective_verdict = 'ported_verified' THEN body_bytes ELSE 0 END) / 1024.0, 1) AS ported_verified_kb,
    SUM(CASE WHEN effective_verdict = 'ported_unlogged' THEN 1 ELSE 0 END) AS ported_unlogged_fns,
    ROUND(SUM(CASE WHEN effective_verdict = 'ported_unlogged' THEN body_bytes ELSE 0 END) / 1024.0, 1) AS ported_unlogged_kb,
    SUM(CASE WHEN effective_verdict = 'missing_consequential' THEN 1 ELSE 0 END) AS missing_consequential_fns,
    ROUND(SUM(CASE WHEN effective_verdict = 'missing_consequential' THEN body_bytes ELSE 0 END) / 1024.0, 1) AS missing_consequential_kb,
    SUM(CASE WHEN effective_verdict = 'plumbing_irrelevant' THEN 1 ELSE 0 END) AS plumbing_irrelevant_fns,
    ROUND(SUM(CASE WHEN effective_verdict = 'plumbing_irrelevant' THEN body_bytes ELSE 0 END) / 1024.0, 1) AS plumbing_irrelevant_kb,
    SUM(CASE WHEN effective_verdict = 'out_of_scope' THEN 1 ELSE 0 END) AS out_of_scope_fns,
    ROUND(SUM(CASE WHEN effective_verdict = 'out_of_scope' THEN body_bytes ELSE 0 END) / 1024.0, 1) AS out_of_scope_kb,
    SUM(CASE WHEN effective_verdict = 'undecided' THEN 1 ELSE 0 END) AS undecided_fns,
    ROUND(SUM(CASE WHEN effective_verdict = 'undecided' THEN body_bytes ELSE 0 END) / 1024.0, 1) AS undecided_kb,
    SUM(CASE WHEN effective_verdict = 'undecided' AND body_bytes > 128 THEN 1 ELSE 0 END) AS undecided_gt128_fns,
    ROUND(SUM(CASE WHEN effective_verdict = 'undecided' AND body_bytes > 128 THEN body_bytes ELSE 0 END) / 1024.0, 1) AS undecided_gt128_kb,
    ROUND(
        100.0 * SUM(CASE WHEN effective_verdict <> 'undecided' THEN body_bytes ELSE 0 END)
        / MAX(SUM(body_bytes), 1),
        1
    ) AS decided_pct_kb,
    CASE
        WHEN SUM(CASE WHEN effective_verdict IN ('ported_verified', 'ported_unlogged', 'missing_consequential', 'undecided') THEN body_bytes ELSE 0 END) = 0
        THEN NULL
        ELSE ROUND(
            100.0 * SUM(CASE WHEN effective_verdict IN ('ported_verified', 'ported_unlogged') THEN body_bytes ELSE 0 END)
            / SUM(CASE WHEN effective_verdict IN ('ported_verified', 'ported_unlogged', 'missing_consequential', 'undecided') THEN body_bytes ELSE 0 END),
            1
        )
    END AS min_consequential_pct_kb,
    CASE
        WHEN SUM(CASE WHEN effective_verdict IN ('ported_verified', 'ported_unlogged', 'missing_consequential', 'undecided') THEN body_bytes ELSE 0 END) = 0
        THEN NULL
        ELSE ROUND(
            100.0 * SUM(CASE WHEN effective_verdict IN ('ported_verified', 'ported_unlogged', 'undecided') THEN body_bytes ELSE 0 END)
            / SUM(CASE WHEN effective_verdict IN ('ported_verified', 'ported_unlogged', 'missing_consequential', 'undecided') THEN body_bytes ELSE 0 END),
            1
        )
    END AS max_consequential_pct_kb,
    CASE
        WHEN SUM(CASE WHEN effective_verdict IN ('ported_verified', 'ported_unlogged', 'missing_consequential') THEN body_bytes ELSE 0 END) = 0
        THEN NULL
        ELSE ROUND(
            100.0 * SUM(CASE WHEN effective_verdict IN ('ported_verified', 'ported_unlogged') THEN body_bytes ELSE 0 END)
            / SUM(CASE WHEN effective_verdict IN ('ported_verified', 'ported_unlogged', 'missing_consequential') THEN body_bytes ELSE 0 END),
            1
        )
    END AS consequential_pct_kb
FROM v_function_effective_verdict
GROUP BY artifact_id, triage_bucket
ORDER BY triage_bucket, total_kb DESC;

CREATE VIEW v_consequential_coverage_by_subsystem AS
SELECT
    effective_subsystem AS subsystem_id,
    COUNT(*) AS total_fns,
    ROUND(SUM(body_bytes) / 1024.0, 1) AS total_kb,
    SUM(CASE WHEN effective_verdict = 'ported_verified' THEN 1 ELSE 0 END) AS ported_verified_fns,
    ROUND(SUM(CASE WHEN effective_verdict = 'ported_verified' THEN body_bytes ELSE 0 END) / 1024.0, 1) AS ported_verified_kb,
    SUM(CASE WHEN effective_verdict = 'ported_unlogged' THEN 1 ELSE 0 END) AS ported_unlogged_fns,
    ROUND(SUM(CASE WHEN effective_verdict = 'ported_unlogged' THEN body_bytes ELSE 0 END) / 1024.0, 1) AS ported_unlogged_kb,
    SUM(CASE WHEN effective_verdict = 'missing_consequential' THEN 1 ELSE 0 END) AS missing_consequential_fns,
    ROUND(SUM(CASE WHEN effective_verdict = 'missing_consequential' THEN body_bytes ELSE 0 END) / 1024.0, 1) AS missing_consequential_kb,
    SUM(CASE WHEN effective_verdict = 'plumbing_irrelevant' THEN 1 ELSE 0 END) AS plumbing_irrelevant_fns,
    ROUND(SUM(CASE WHEN effective_verdict = 'plumbing_irrelevant' THEN body_bytes ELSE 0 END) / 1024.0, 1) AS plumbing_irrelevant_kb,
    SUM(CASE WHEN effective_verdict = 'out_of_scope' THEN 1 ELSE 0 END) AS out_of_scope_fns,
    ROUND(SUM(CASE WHEN effective_verdict = 'out_of_scope' THEN body_bytes ELSE 0 END) / 1024.0, 1) AS out_of_scope_kb,
    SUM(CASE WHEN effective_verdict = 'undecided' THEN 1 ELSE 0 END) AS undecided_fns,
    ROUND(SUM(CASE WHEN effective_verdict = 'undecided' THEN body_bytes ELSE 0 END) / 1024.0, 1) AS undecided_kb,
    SUM(CASE WHEN effective_verdict = 'undecided' AND body_bytes > 128 THEN 1 ELSE 0 END) AS undecided_gt128_fns,
    ROUND(SUM(CASE WHEN effective_verdict = 'undecided' AND body_bytes > 128 THEN body_bytes ELSE 0 END) / 1024.0, 1) AS undecided_gt128_kb,
    ROUND(
        100.0 * SUM(CASE WHEN effective_verdict <> 'undecided' THEN body_bytes ELSE 0 END)
        / MAX(SUM(body_bytes), 1),
        1
    ) AS decided_pct_kb,
    CASE
        WHEN SUM(CASE WHEN effective_verdict IN ('ported_verified', 'ported_unlogged', 'missing_consequential', 'undecided') THEN body_bytes ELSE 0 END) = 0
        THEN NULL
        ELSE ROUND(
            100.0 * SUM(CASE WHEN effective_verdict IN ('ported_verified', 'ported_unlogged') THEN body_bytes ELSE 0 END)
            / SUM(CASE WHEN effective_verdict IN ('ported_verified', 'ported_unlogged', 'missing_consequential', 'undecided') THEN body_bytes ELSE 0 END),
            1
        )
    END AS min_consequential_pct_kb,
    CASE
        WHEN SUM(CASE WHEN effective_verdict IN ('ported_verified', 'ported_unlogged', 'missing_consequential', 'undecided') THEN body_bytes ELSE 0 END) = 0
        THEN NULL
        ELSE ROUND(
            100.0 * SUM(CASE WHEN effective_verdict IN ('ported_verified', 'ported_unlogged', 'undecided') THEN body_bytes ELSE 0 END)
            / SUM(CASE WHEN effective_verdict IN ('ported_verified', 'ported_unlogged', 'missing_consequential', 'undecided') THEN body_bytes ELSE 0 END),
            1
        )
    END AS max_consequential_pct_kb,
    CASE
        WHEN SUM(CASE WHEN effective_verdict IN ('ported_verified', 'ported_unlogged', 'missing_consequential') THEN body_bytes ELSE 0 END) = 0
        THEN NULL
        ELSE ROUND(
            100.0 * SUM(CASE WHEN effective_verdict IN ('ported_verified', 'ported_unlogged') THEN body_bytes ELSE 0 END)
            / SUM(CASE WHEN effective_verdict IN ('ported_verified', 'ported_unlogged', 'missing_consequential') THEN body_bytes ELSE 0 END),
            1
        )
    END AS consequential_pct_kb
FROM v_function_effective_verdict
GROUP BY effective_subsystem
ORDER BY undecided_gt128_kb DESC, total_kb DESC;

-- 1-hop undecided active-pool functions adjacent (caller OR callee) to ANY already-decided
-- active function (ported_verified, ported_unlogged, missing_consequential, plumbing_irrelevant,
-- or out_of_scope). Built to drive Wave 3+ call-graph expansion once RTTI/string handles thin out.
CREATE VIEW v_decided_frontier AS
WITH decided_nbrs AS (
    SELECT
        u.artifact_id,
        u.entry_va AS undec_va,
        d.entry_va AS nbr_va,
        d.effective_verdict AS nbr_verdict,
        d.display_name AS nbr_name,
        'calls' AS dir
    FROM v_function_effective_verdict u
    JOIN call_edges ce
        ON ce.artifact_id = u.artifact_id
       AND ce.caller_va = u.entry_va
       AND ce.callee_space = 'ram'
       AND ce.edge_kind IN ('direct', 'tail', 'vtable', 'fnptr')
    JOIN v_function_effective_verdict d
        ON d.artifact_id = ce.artifact_id
       AND d.entry_va = ce.callee_va
       AND d.effective_verdict <> 'undecided'
    WHERE u.effective_verdict = 'undecided'
      AND d.entry_va <> u.entry_va
    UNION
    SELECT
        u.artifact_id,
        u.entry_va AS undec_va,
        d.entry_va AS nbr_va,
        d.effective_verdict AS nbr_verdict,
        d.display_name AS nbr_name,
        'called_by' AS dir
    FROM v_function_effective_verdict u
    JOIN call_edges ce
        ON ce.artifact_id = u.artifact_id
       AND ce.callee_space = 'ram'
       AND ce.callee_va = u.entry_va
       AND ce.edge_kind IN ('direct', 'tail', 'vtable', 'fnptr')
    JOIN v_function_effective_verdict d
        ON d.artifact_id = ce.artifact_id
       AND d.entry_va = ce.caller_va
       AND d.effective_verdict <> 'undecided'
    WHERE u.effective_verdict = 'undecided'
      AND d.entry_va <> u.entry_va
),
dedup_nbrs AS (
    SELECT
        artifact_id,
        undec_va,
        nbr_va,
        MIN(nbr_verdict) AS nbr_verdict,
        MIN(nbr_name) AS nbr_name,
        CASE WHEN COUNT(*) > 1 THEN 'both' ELSE MIN(dir) END AS dir
    FROM decided_nbrs
    GROUP BY artifact_id, undec_va, nbr_va
)
SELECT
    u.artifact_id,
    u.entry_va,
    u.entry_hex,
    u.body_bytes,
    u.triage_bucket,
    u.effective_subsystem,
    u.display_name,
    u.rtti_class,
    u.island_id,
    ft.is_ngp_patched,
    CASE
        WHEN u.rtti_class <> '' OR EXISTS (
            SELECT 1 FROM func_strings fs
            WHERE fs.artifact_id = u.artifact_id AND fs.func_va = u.entry_va
        ) THEN 1 ELSE 0
    END AS has_rtti_or_strings,
    COUNT(*) AS decided_neighbor_count,
    SUM(CASE WHEN dn.nbr_verdict IN ('ported_verified', 'ported_unlogged', 'missing_consequential') THEN 1 ELSE 0 END) AS conseq_neighbor_count,
    SUM(CASE WHEN dn.nbr_verdict IN ('plumbing_irrelevant', 'out_of_scope') THEN 1 ELSE 0 END) AS plumbing_neighbor_count,
    GROUP_CONCAT(dn.dir || ':' || dn.nbr_name || '[' || dn.nbr_verdict || ']', ', ') AS decided_neighbors,
    (SELECT GROUP_CONCAT(value, ' | ') FROM (
        SELECT value FROM func_strings fs
        WHERE fs.artifact_id = u.artifact_id AND fs.func_va = u.entry_va
        ORDER BY fs.str_va LIMIT 2
    )) AS sample_strings
FROM v_function_effective_verdict u
JOIN function_triage ft
    ON ft.artifact_id = u.artifact_id AND ft.entry_va = u.entry_va
JOIN dedup_nbrs dn
    ON dn.artifact_id = u.artifact_id AND dn.undec_va = u.entry_va
WHERE u.effective_verdict = 'undecided'
GROUP BY u.artifact_id, u.entry_va
ORDER BY conseq_neighbor_count DESC, decided_neighbor_count DESC, u.body_bytes DESC;

COMMIT;
